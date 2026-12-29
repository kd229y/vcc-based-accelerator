// Build engine for environment format v0 (PLE-CSE cse_env_mem write port).
// Bit-exact with sw_rrtc/fx/fx_env.c::fx_env_build for every input it accepts:
//   * one representative per fine cell (3.125 cm): smallest S=4 centre distance, ties keep the first
//   * points ordered by query-cell Morton key, then by fine-cell Morton key inside the query cell
//   * CELL slots in query-cell Morton order: {base, count, AABB as 11-bit offsets from the cell origin}
//     AABB offsets are kept with 8 bits (low 3 dropped) and written rounded outward (lo & ~7, hi | 7):
//     the box only grows, so CSE culling is more conservative and every query answer is unchanged.
//   * the hash slot keeps only {valid, q}; the selector distance d is recomputed from q[8:5]
//   * PTS words are 11-bit offsets from the query-cell origin (33 bits, lossless; CSE adds the origin back)
//   * DIR (20^3, index (z*20+y)*20+x) = {occ, slot}; HDR = {err,valid}, n_pts, n_cells, glo, ghi
//
// Input: 32-bit words, one point per beat, two (pt2) or four (pt4, L = 4) points per beat; L stage-A lanes.
// Filter: NB hash banks (filter_bank_v0), split by x mod NB of the query cell; each bank has its own FIFO,
// hash, tmap, masks and bitmaps and takes one kept point per cycle, so up to NB kept points per cycle; the
// points of one fine cell always go to the same bank in input order.
// Phases: [CLEAR: hash, tmap, occupancy bitmap; only after reset or a failed build] -> FILTER (pipelined
// hash: 1 cycle per point, +1 per extra probe; the first kept point of a query cell allocates a temporary
// slot (tmap) and sets the cell's bit in a Morton-order occupancy bitmap; each new fine cell sets its bit
// in the 64-bit occupancy mask of that slot; meanwhile the 8000 DIR words are written 0 through the idle
// environment port) -> PREFIX (only occupied query cells, in Morton order from the bitmap: popcount ->
// base, final slot, DIR word; the bitmap is zeroed as it is read) -> SCATTER (each kept point goes
// straight to PTS[base + rank], rank = popcount of the mask below its fine cell; AABBs accumulated per
// slot; pipelined, 1 point per cycle over the occupied hash slots only (hash-slot bitmap set in the filter);
// hash table and bitmap cleared on the way) -> CELLS (final slot order; the cell's tmap word is zeroed) -> HDR.
// So a successful build leaves every table clean and the next one starts filtering at once.
// Per-cell state (mask, base/count, AABB) lives at the temporary slot, so only occupied query cells
// (<= NCELL) take memory; no point array is kept inside the engine.
//
// Limits (reported as CAPACITY, hdr err = 1): kept points > min(MAXPTS, NPT), kept points of one bank > BANK_MAX,
// occupied query cells > NCELL or > NCELL / NB in one bank.
`timescale 1ns/1ps
module build_engine_v0_selected #(
  parameter NB       = 2,               // hash banks (2 or 4)
  parameter L        = 2,               // stage-A lanes (2 or 4; 4 needs the pt4 input)
  parameter HASH_AW  = 13,              // hash slot address width of one bank
  parameter HASH_N   = 6144,            // hash slots per bank (<= 2^HASH_AW, any value)
  parameter MAXPTS   = 10240,           // kept points in total
  parameter BANK_MAX = 5632,            // kept points in one bank
  parameter HASH_MODE = 0,              // stage A hash function (1 = test mode, see stage_a_v0)
  parameter NPT      = 16384,           // cse_env_mem PT_DEPTH
  parameter NCELL    = 1024,            // cse_env_mem CELL_DEPTH
  parameter RAM_STYLE = "block"
) (
  input  wire          clk,
  input  wire          rst,
  input  wire          start,
  input  wire [31:0]   npoints,
  input  wire          wbuf,            // environment buffer to write (0/1)
  // raw points: 32-bit words (x, y, z, ...) or one point per beat
  input  wire          w_valid,
  output wire          w_ready,
  input  wire [31:0]   w_data,
  input  wire          pt_valid,
  output wire          pt_ready,
  input  wire [95:0]   pt_data,         // x [31:0], y [63:32], z [95:64]
  input  wire          pt2_valid,       // two points per beat (the second is ignored when only one is left)
  output wire          pt2_ready,
  input  wire [191:0]  pt2_data,        // point n [95:0], point n+1 [191:96]
  input  wire          pt4_valid,       // four points per beat (L = 4; the missing ones are ignored at the end)
  output wire          pt4_ready,
  input  wire [383:0]  pt4_data,
  // status
  output reg           busy,
  output reg           done_pulse,
  output reg  [3:0]    status,          // 0 SUCCESS, 4 CAPACITY_EXCEEDED, 5 INVALID_INPUT
  output reg  [15:0]   kept,
  output reg  [12:0]   ncells,
  output reg  [31:0]   culled,
  output reg  [31:0]   probes,
  output reg  [31:0]   cycles,
  output reg  [31:0]   cyc_clear,       // per-phase cycles of the last build (sum = cycles)
  output reg  [31:0]   cyc_filter,
  output reg  [31:0]   cyc_prefix,
  output reg  [31:0]   cyc_scatter,
  output reg  [31:0]   cyc_tail,        // CELL + HDR + finish
  input  wire          resume_filter,
  input  wire [1:0]    insert_age,
  output wire          insert_done,
  output wire [1:0]    selected_age,
  output wire [13:0]   selected_slot,
  input  wire [13:0]   lookup_slot,
  output wire [47:0]   lookup_point,
  output wire          selected_valid,
  output wire [47:0]   selected_q,
  // cse_env_mem write port (same encoding: region 0 HDR, 1 DIR, 2 CELL, 3 PTS)
  output reg           env_wr_en,
  output reg           env_wr_buf,
  output reg  [1:0]    env_wr_region,
  output reg  [15:0]   env_wr_addr,
  output reg  [127:0]  env_wr_data
);
  localparam C = HASH_N;
  localparam [3:0] ST_OK = 4'd0, ST_CAP = 4'd4, ST_INV = 4'd5;
  localparam [1:0] R_HDR = 2'd0, R_DIR = 2'd1, R_CELL = 2'd2, R_PTS = 2'd3;
  localparam NQ = 8000;
  localparam BB = (NB == 4) ? 2 : 1;          // bank bits of qidx
  localparam NQB = (NQ + NB - 1) / NB;
  localparam NCB = NCELL / NB;                // temporary slots per bank
  localparam TB = (NCB > 1) ? $clog2(NCB) : 1;
  localparam HW_N = (C + 63) / 64;            // hash-slot bitmap words per bank
  localparam OW = 64 / NB;
  localparam RW = 48 + 10 + HASH_AW + 12 + 6;
  localparam CLR_N = (C > NQB) ? C : NQB;

  localparam [4:0]
    B_IDLE = 5'd0, B_CLEAR = 5'd1, F_RUN = 5'd2, PF_RD = 5'd3, PF_RUN = 5'd4, PF_DRAIN = 5'd5, PF_LD = 5'd14,
    SC_RD = 5'd6, SC_LD = 5'd7, SC_RUN = 5'd8, SC_DRAIN = 5'd9, CL_RUN = 5'd10, HD_RUN = 5'd11,
    B_FIN = 5'd12;
  reg [4:0] st;

  // ---------------- helpers ----------------
  function [12:0] qidx_of; input [47:0] q;          // (z*20 + y)*20 + x of the query cell
    qidx_of = ({8'd0, q[47:43]} * 13'd400) + ({8'd0, q[31:27]} * 13'd20) + {8'd0, q[15:11]};
  endfunction
  function [5:0] low6_of; input [47:0] q;
    low6_of = {q[42], q[26], q[10], q[41], q[25], q[9]};
  endfunction
  function [5:0] lsb64; input [63:0] v; integer i;              // index of the lowest set bit
    begin lsb64 = 6'd0; for (i = 63; i >= 0; i = i - 1) if (v[i]) lsb64 = i; end
  endfunction
  function [6:0] popc64; input [63:0] v; integer i;
    begin popc64 = 7'd0; for (i = 0; i < 64; i = i + 1) popc64 = popc64 + v[i]; end
  endfunction
  function [1:0] kbank; input [5:0] k6;                          // bank of a Morton key (x mod NB)
    kbank = (NB == 4) ? {k6[3], k6[0]} : {1'b0, k6[0]};
  endfunction
  function [4:0] kbit; input [5:0] k6;                           // bit inside that bank's bitmap word
    kbit = (NB == 4) ? {1'b0, k6[5], k6[4], k6[2], k6[1]} : k6[5:1];
  endfunction
  function [7:0] umin8; input [7:0] a, b; umin8 = (a < b) ? a : b; endfunction
  function [7:0] umax8; input [7:0] a, b; umax8 = (a > b) ? a : b; endfunction
  function [15:0] umin16; input [15:0] a, b; umin16 = (a < b) ? a : b; endfunction
  function [15:0] umax16; input [15:0] a, b; umax16 = (a > b) ? a : b; endfunction

  // ---------------- engine memories (indexed by final slot, Morton order) ----------------
  reg        tf_we; reg [9:0] tf_waddr, tf_raddr; reg [9:0] tf_wdata; wire [9:0] tf_rdata;   // {bank, local} -> final
  ram_sdp #(.DW(10), .AW(10), .RAM_STYLE(RAM_STYLE)) u_t2f (
    .clk(clk), .we(tf_we), .waddr(tf_waddr), .wdata(tf_wdata), .raddr(tf_raddr), .rdata(tf_rdata));
  reg        q_we; reg [9:0] q_waddr, q_raddr; reg [12:0] q_wdata; wire [12:0] q_rdata;     // final -> qidx
  ram_sdp #(.DW(13), .AW(10), .DEPTH(NCELL), .RAM_STYLE(RAM_STYLE)) u_fq (
    .clk(clk), .we(q_we), .waddr(q_waddr), .wdata(q_wdata), .raddr(q_raddr), .rdata(q_rdata));
  reg        sb_we; reg [9:0] sb_waddr, sb_raddr; reg [22:0] sb_wdata; wire [22:0] sb_rdata;
  ram_sdp #(.DW(23), .AW(10), .RAM_STYLE(RAM_STYLE)) u_sbase (
    .clk(clk), .we(sb_we), .waddr(sb_waddr), .wdata(sb_wdata), .raddr(sb_raddr), .rdata(sb_rdata));
  reg        sx_we; reg [9:0] sx_waddr, sx_raddr; reg [47:0] sx_wdata; wire [47:0] sx_rdata;
  ram_sdp #(.DW(48), .AW(10), .RAM_STYLE(RAM_STYLE)) u_sbox (
    .clk(clk), .we(sx_we), .waddr(sx_waddr), .wdata(sx_wdata), .raddr(sx_raddr), .rdata(sx_rdata));

  // ---------------- input: word assembler + L stage-A lanes ----------------
  reg  [31:0] wx, wy;
  reg  [1:0]  wcnt;
  reg  [31:0] words_left;
  wire        in_filter = (st == F_RUN);
  wire        sa_in_ready;
  wire        use_pt4 = (L == 4) && pt4_valid && (wcnt == 2'd0);
  wire        use_pt2 = !use_pt4 && pt2_valid && (wcnt == 2'd0);
  wire        use_pt  = !use_pt4 && !use_pt2 && pt_valid && (wcnt == 2'd0);
  wire        in_ok   = in_filter && (words_left != 0) && sa_in_ready;
  assign pt4_ready = (L == 4) && in_ok && (wcnt == 2'd0);
  assign pt2_ready = in_ok && (wcnt == 2'd0) && !use_pt4;
  assign pt_ready  = in_ok && (wcnt == 2'd0) && !use_pt4 && !pt2_valid;
  assign w_ready   = in_filter && (words_left != 0) && !use_pt && !use_pt2 && !use_pt4 &&
                     ((wcnt != 2'd2) || sa_in_ready);
  wire        sa_in_valid = in_filter && (words_left != 0) && (use_pt4 || use_pt2 || use_pt || (w_valid && (wcnt == 2'd2)));
  wire        sa_ready;

  wire [L-1:0]    ln_valid, ln_tag, ln_abort, ln_cull;
  wire [L*48-1:0] ln_q;  wire [L*10-1:0] ln_d; wire [L*16-1:0] ln_hash; wire [L*13-1:0] ln_qidx; wire [L*6-1:0] ln_low6;
  wire            sa_in_ready_unused [0:L-1];
  genvar gl;
  generate for (gl = 0; gl < L; gl = gl + 1) begin : g_lane
    wire [95:0] pin = (gl == 0) ? (use_pt4 ? pt4_data[95:0] : use_pt2 ? pt2_data[95:0] : use_pt ? pt_data : {w_data, wy, wx})
                    : (gl == 1) ? (use_pt4 ? pt4_data[191:96] : pt2_data[191:96])
                    : pt4_data[96*gl +: 96];
    wire tag_in = (gl == 0) ? 1'b1
                : (gl == 1) ? ((use_pt4 || use_pt2) && (words_left > 32'd1))
                : (use_pt4 && (words_left > gl));
    wire rdy;
    stage_a_v0 #(.HASH_AW(HASH_AW), .HASH_N(HASH_N), .HASH_MODE(HASH_MODE)) u_sa (
      .clk(clk), .rst(rst || st == B_IDLE),
      .in_valid(sa_in_valid), .in_ready(rdy),
      .in_x(pin[31:0]), .in_y(pin[63:32]), .in_z(pin[95:64]), .in_tag(tag_in),
      .out_valid(ln_valid[gl]), .out_ready(sa_ready), .out_tag(ln_tag[gl]), .out_abort(ln_abort[gl]),
      .out_cull(ln_cull[gl]), .out_q(ln_q[gl*48 +: 48]), .out_d(ln_d[gl*10 +: 10]), .out_hash(ln_hash[gl*16 +: 16]),
      .out_qidx(ln_qidx[gl*13 +: 13]), .out_low6(ln_low6[gl*6 +: 6]));
    if (gl == 0) begin : g_rdy assign sa_in_ready = rdy; end
  end endgenerate
  wire sa_valid = ln_valid[0];

  // ---------------- registers ----------------
  reg               wbuf_r;
  reg [31:0]        consumed, npts;
  reg [3:0]         err;
  reg               dirty;
  reg [15:0]        count;
  reg [15:0]        bcount [0:NB-1];
  reg [15:0]        k;
  reg [13:0]        dclr;
  reg [8:0]         pw;
  reg [63:0]        pword;
  reg               p1v, p2v, p3v;
  reg [1:0]         p1b, p2b, p3b;
  reg [12:0]        p1i, p2i, p3i;
  reg [9:0]         p2ts, p3ts;
  reg [6:0]         p3c;
  reg [15:0]        sum;
  reg [10:0]        nslot;
  reg [1:0]         sbank;
  reg [7:0]         sw;
  reg [63:0]        sword;
  reg               s1v, s2v, s3v, s4v, s5v, w1v, w2v;
  reg [1:0]         s1b, s2b, s3b;
  reg [47:0]        s2q, s3q, s4q, s5q;
  reg [6:0]         s4rank, s5rank;
  reg [9:0]         s4fs, s5fs, w1fs, w2fs;
  reg [15:0]        s5base;
  reg [47:0]        s5box, w1box, w2box;
  reg [47:0]        glo, ghi;
  reg               c1v;
  reg [9:0]         c1i;
  integer           ia, ib, ic, idx, is;

  // ---------------- lanes -> banks (sequential semantics: a lane counts only if no earlier lane aborted) ----
  wire        err_ok = (err == ST_OK);
  reg  [L-1:0] ln_go, ln_sv;
  reg  [1:0]   ln_bank [0:L-1];
  reg  [3:0]   need [0:NB-1];
  reg          any_abort;
  reg  [2:0]   n_present, n_culled;
  always @* begin
    any_abort = 1'b0; n_present = 3'd0; n_culled = 3'd0;
    for (ia = 0; ia < NB; ia = ia + 1) need[ia] = 4'd0;
    for (ia = 0; ia < L; ia = ia + 1) begin
      ln_bank[ia] = (NB == 4) ? ln_qidx[ia*13 +: 2] : {1'b0, ln_qidx[ia*13]};
      ln_go[ia]   = err_ok && ln_tag[ia] && !any_abort;             // present and nothing aborted before it
      ln_sv[ia]   = ln_go[ia] && !ln_abort[ia] && !ln_cull[ia];
      if (ln_tag[ia]) n_present = n_present + 3'd1;
      if (ln_go[ia] && !ln_abort[ia] && ln_cull[ia]) n_culled = n_culled + 3'd1;
      if (ln_sv[ia]) need[ln_bank[ia]] = need[ln_bank[ia]] + 4'd1;
      if (ln_tag[ia] && ln_abort[ia]) any_abort = 1'b1;
    end
  end
  wire              run = (st == F_RUN);
  wire [NB*4-1:0]   fcnt_v;
  reg               room;
  always @* begin
    room = 1'b1;
    for (ib = 0; ib < NB; ib = ib + 1) if ({1'b0, fcnt_v[ib*4 +: 4]} + {1'b0, need[ib]} > 5'd8) room = 1'b0;
  end
  assign sa_ready = run && room;
  wire sa_acc = sa_valid && sa_ready;
  wire [L*RW-1:0] recs;
  generate for (gl = 0; gl < L; gl = gl + 1) begin : g_rec
    wire [12:0] qloc = ln_qidx[gl*13 +: 13] >> BB;
    assign recs[gl*RW +: RW] = {ln_q[gl*48 +: 48], ln_d[gl*10 +: 10], ln_hash[gl*16 +: HASH_AW],
                                qloc[11:0], ln_low6[gl*6 +: 6]};
  end endgenerate

  // ---------------- banks ----------------
  wire [NB-1:0]     idle_v, cmp_v, new_v, full_v;
  wire [NB*OW-1:0]  o_rd;
  wire [NB*11-1:0]  t_rd;
  wire [NB*64-1:0]  m_rd, g_rd;
  wire [NB*49-1:0]  h_rd;
  wire [NB*2-1:0] age_rd;
  reg lookup_bank;
  always @(posedge clk) lookup_bank <= lookup_slot[13];
  assign lookup_point = lookup_bank ? h_rd[96:49] : h_rd[47:0];
  assign insert_done = (|new_v) || (|full_v) || !err_ok;
  reg [13:0] slot1, slot2, slot3, slot4, slot5;
  reg [1:0] age2, age3, age4, age5;
  assign selected_age = age5;
  assign selected_slot = slot5;
  wire [NB*11-1:0]  nts_unused;
  reg  [8:0]  x_o_raddr;  reg x_o_zero;
  reg  [11:0] x_t_raddr, x_t_waddr; reg [NB-1:0] x_t_zero;
  reg  [9:0]  x_m_raddr;
  reg  [HASH_AW-1:0] x_h_raddr; reg [NB-1:0] x_h_zero;
  reg  [7:0]  x_g_raddr;  reg [NB-1:0] x_g_zero;
  genvar gb;
  generate for (gb = 0; gb < NB; gb = gb + 1) begin : g_bank
    reg [L-1:0] push;
    integer pj;
    always @* for (pj = 0; pj < L; pj = pj + 1) push[pj] = sa_acc && ln_sv[pj] && (ln_bank[pj] == gb);
    filter_bank_v0 #(.HASH_AW(HASH_AW), .HASH_N(HASH_N), .NCELL(NCB), .NB(NB), .L(L), .RAM_STYLE(RAM_STYLE)) u (
      .clk(clk), .rst(rst), .start(st == B_IDLE && start && !resume_filter),
      .insert_age(insert_age), .read_age(age_rd[gb*2 +: 2]), .run(run), .err_ok(err_ok),
      .push(push), .rec(recs), .fcnt(fcnt_v[gb*4 +: 4]), .idle(idle_v[gb]), .ev_cmp(cmp_v[gb]), .ev_new(new_v[gb]),
      .ev_full(full_v[gb]), .ntslot(nts_unused[gb*11 +: 11]),
      .clr(st == B_CLEAR), .clr_k(k),
      .x_o_raddr(x_o_raddr), .o_rdata(o_rd[gb*OW +: OW]), .x_o_zero(x_o_zero),
      .x_t_raddr(x_t_raddr), .t_rdata(t_rd[gb*11 +: 11]), .x_t_zero(x_t_zero[gb]), .x_t_waddr(x_t_waddr),
      .x_m_raddr(x_m_raddr), .m_rdata(m_rd[gb*64 +: 64]),
      .x_h_raddr(x_h_raddr), .x_h_zero(x_h_zero[gb]), .h_rdata(h_rd[gb*49 +: 49]),
      .x_g_raddr(x_g_raddr), .x_g_zero(x_g_zero[gb]), .g_rdata(g_rd[gb*64 +: 64]));
  end endgenerate

  // prefix: next occupied query cell = lowest set bit of the current (merged) bitmap word
  wire [63:0] o_merged;
  for (genvar bit_index = 0; bit_index < 64; bit_index = bit_index + 1) begin : g_merge_query_bits
    localparam [5:0] KEY = bit_index;
    assign o_merged[bit_index] = o_rd[kbank(KEY) * OW + kbit(KEY)];
  end
  wire        e_v   = (st == PF_RUN) && (pword != 64'd0);
  wire [14:0] e_key = {pw, lsb64(pword)};
  wire [4:0]  mx = {e_key[12], e_key[9], e_key[6], e_key[3], e_key[0]};
  wire [4:0]  my = {e_key[13], e_key[10], e_key[7], e_key[4], e_key[1]};
  wire [4:0]  mz = {e_key[14], e_key[11], e_key[8], e_key[5], e_key[2]};
  wire [12:0] m_idx = ({8'd0, mz} * 13'd400) + ({8'd0, my} * 13'd20) + {8'd0, mx};
  wire [10:0] p1t = t_rd[p1b*11 +: 11];
  wire [63:0] p2m = m_rd[p2b*64 +: 64];

  // scatter
  wire        se_v  = (st == SC_RUN) && (sword != 64'd0);
  wire [13:0] se_s  = {sw, lsb64(sword)};
  wire [48:0] s1h   = h_rd[s1b*49 +: 49];
  wire [10:0] s2t   = t_rd[s2b*11 +: 11];
  wire [63:0] s3m   = m_rd[s3b*64 +: 64];
  assign selected_valid = env_wr_en && env_wr_region == R_PTS;
  assign selected_q = s5q;
  wire [47:0] s5src = (w1v && w1fs == s5fs) ? w1box : (w2v && w2fs == s5fs) ? w2box : s5box;
  wire [7:0]  ox = s5q[10:3], oy = s5q[26:19], oz = s5q[42:35];
  wire [47:0] box_upd = {umax8(s5src[47:40], oz), umax8(s5src[39:32], oy), umax8(s5src[31:24], ox),
                         umin8(s5src[23:16], oz), umin8(s5src[15:8], oy), umin8(s5src[7:0], ox)};

  // filter events
  reg  [15:0] count_nx;
  reg         cap_now;
  reg  [3:0]  n_cmp;
  always @* begin
    count_nx = count; cap_now = 1'b0; n_cmp = 4'd0;
    for (ic = 0; ic < NB; ic = ic + 1) begin
      count_nx = count_nx + {15'd0, new_v[ic]};
      n_cmp = n_cmp + {3'd0, cmp_v[ic]};
      if (bcount[ic] + {15'd0, new_v[ic]} > BANK_MAX || full_v[ic]) cap_now = 1'b1;
    end
    if (count_nx > MAXPTS || count_nx > NPT) cap_now = 1'b1;
  end

  // ---------------- combinational memory / env port control ----------------
  always @* begin
    tf_we = 1'b0; tf_waddr = p3b * NCB + p3ts; tf_wdata = nslot[9:0]; tf_raddr = s2b * NCB + s2t[TB-1:0];
    q_we = 1'b0; q_waddr = nslot[9:0]; q_wdata = p3i; q_raddr = k[9:0];
    sb_we = 1'b0; sb_waddr = nslot[9:0]; sb_wdata = {p3c, sum}; sb_raddr = tf_rdata;
    sx_we = 1'b0; sx_waddr = s5fs; sx_wdata = box_upd; sx_raddr = tf_rdata;
    x_o_raddr = pw; x_o_zero = 1'b0;
    x_t_raddr = m_idx >> BB; x_t_waddr = q_rdata >> BB; x_t_zero = {NB{1'b0}};
    x_m_raddr = p1t[9:0];
    x_h_raddr = (st == B_IDLE) ? lookup_slot[12:0] : se_s[HASH_AW-1:0]; x_h_zero = {NB{1'b0}};
    x_g_raddr = sw; x_g_zero = {NB{1'b0}};
    env_wr_en = 1'b0; env_wr_buf = wbuf_r; env_wr_region = R_HDR; env_wr_addr = 16'd0; env_wr_data = 128'd0;
    case (st)
      F_RUN: if (dclr < NQ) begin
        env_wr_en = 1'b1; env_wr_region = R_DIR; env_wr_addr = {2'd0, dclr}; env_wr_data = 128'd0;
      end
      PF_RD, PF_LD, PF_RUN, PF_DRAIN: begin
        x_o_zero = 1'b0;
        if (p3v) begin
          env_wr_en = 1'b1; env_wr_region = R_DIR; env_wr_addr = {3'd0, p3i};
          env_wr_data = {112'd0, 1'b1, 3'd0, 2'd0, nslot[9:0]};
          if (nslot < NCELL) begin
            tf_we = 1'b1; q_we = 1'b1; sb_we = 1'b1;
            sx_we = 1'b1; sx_waddr = nslot[9:0]; sx_wdata = {24'd0, {24{1'b1}}};
          end
        end
      end
      SC_RD, SC_LD, SC_RUN, SC_DRAIN: begin
        
        
        x_t_raddr = qidx_of(s1h[47:0]) >> BB;
        x_m_raddr = s2t[9:0];
        if (s5v) begin
          env_wr_en = 1'b1; env_wr_region = R_PTS; env_wr_addr = s5base + {9'd0, s5rank};
          env_wr_data = {95'd0, s5q[42:32], s5q[26:16], s5q[10:0]};
          sx_we = 1'b1;
        end
      end
      CL_RUN: begin
        sb_raddr = k[9:0]; sx_raddr = k[9:0];
        if (c1v) begin
          
          env_wr_en = 1'b1; env_wr_region = R_CELL; env_wr_addr = {6'd0, c1i};
          env_wr_data = {36'd0, sx_rdata[47:40], 3'b111, sx_rdata[39:32], 3'b111, sx_rdata[31:24], 3'b111,
                                sx_rdata[23:16], 3'b000, sx_rdata[15:8], 3'b000, sx_rdata[7:0], 3'b000,
                         3'd0, sb_rdata[22:16], sb_rdata[15:0]};
        end
      end
      HD_RUN: begin
        env_wr_en = 1'b1; env_wr_region = R_HDR; env_wr_addr = k;
        case (k[3:0])
          4'd0: env_wr_data = (err == ST_OK) ? 128'd1 : 128'd2;
          4'd1: env_wr_data = (err == ST_OK) ? {112'd0, count} : 128'd0;
          4'd2: env_wr_data = (err == ST_OK) ? {117'd0, nslot} : 128'd0;
          4'd3: env_wr_data = (err == ST_OK) ? {112'd0, glo[15:0]}  : 128'd0;
          4'd4: env_wr_data = (err == ST_OK) ? {112'd0, glo[31:16]} : 128'd0;
          4'd5: env_wr_data = (err == ST_OK) ? {112'd0, glo[47:32]} : 128'd0;
          4'd6: env_wr_data = (err == ST_OK) ? {112'd0, ghi[15:0]}  : 128'd0;
          4'd7: env_wr_data = (err == ST_OK) ? {112'd0, ghi[31:16]} : 128'd0;
          default: env_wr_data = (err == ST_OK) ? {112'd0, ghi[47:32]} : 128'd0;
        endcase
      end
      default: ;
    endcase
  end

  // ---------------- main FSM ----------------
  always @(posedge clk) begin
    if (rst) begin
      st <= B_IDLE; busy <= 1'b0; done_pulse <= 1'b0; status <= ST_OK; dirty <= 1'b1;
      s1v <= 1'b0; s2v <= 1'b0; s3v <= 1'b0; s4v <= 1'b0; s5v <= 1'b0; w1v <= 1'b0; w2v <= 1'b0; c1v <= 1'b0;
      kept <= 0; ncells <= 0; culled <= 0; probes <= 0; cycles <= 0; wcnt <= 2'd0; words_left <= 0;
      cyc_clear <= 0; cyc_filter <= 0; cyc_prefix <= 0; cyc_scatter <= 0; cyc_tail <= 0;
      err <= ST_OK; wbuf_r <= 1'b0; p1v <= 1'b0; p2v <= 1'b0; p3v <= 1'b0;
    end else begin
      done_pulse <= 1'b0;
      if (busy) begin
        cycles <= cycles + 32'd1;
        case (st)
          B_CLEAR:                 cyc_clear   <= cyc_clear + 32'd1;
          F_RUN:                   cyc_filter  <= cyc_filter + 32'd1;
          PF_RD, PF_LD, PF_RUN, PF_DRAIN: cyc_prefix <= cyc_prefix + 32'd1;
          SC_RD, SC_LD, SC_RUN, SC_DRAIN: cyc_scatter <= cyc_scatter + 32'd1;
          default:                 cyc_tail    <= cyc_tail + 32'd1;
        endcase
      end
      if (pt_valid && pt_ready) words_left <= words_left - 32'd1;
      if (pt2_valid && pt2_ready) words_left <= words_left - ((words_left >= 32'd2) ? 32'd2 : 32'd1);
      if (pt4_valid && pt4_ready) words_left <= words_left - ((words_left >= 32'd4) ? 32'd4 : words_left);
      if (w_valid && w_ready) begin
        case (wcnt)
          2'd0: begin wx <= w_data; wcnt <= 2'd1; end
          2'd1: begin wy <= w_data; wcnt <= 2'd2; end
          default: begin wcnt <= 2'd0; words_left <= words_left - 32'd1; end
        endcase
      end

      case (st)
        B_IDLE: if (start) begin
          busy <= 1'b1; status <= ST_OK; err <= ST_OK; wbuf_r <= wbuf;
          kept <= 0; ncells <= 0; culled <= 0; probes <= 0; cycles <= 0;
          cyc_clear <= 0; cyc_filter <= 0; cyc_prefix <= 0; cyc_scatter <= 0; cyc_tail <= 0;
          if (!resume_filter) begin
            count <= 0;
            for (is = 0; is < NB; is = is + 1) bcount[is] <= 16'd0;
          end
          consumed <= 0; npts <= npoints; words_left <= npoints;
          wcnt <= 2'd0; glo <= {48{1'b1}}; ghi <= 48'd0; k <= 16'd0; dclr <= 14'd0;
          st <= resume_filter ? F_RUN : B_CLEAR;
        end

        B_CLEAR: begin
          k <= k + 16'd1;
          if (k == CLR_N - 1) begin dirty <= 1'b0; st <= F_RUN; end
        end

        F_RUN: begin
          probes <= probes + {28'd0, n_cmp};
          if (dclr < NQ) dclr <= dclr + 14'd1;
          count <= count_nx;
          for (is = 0; is < NB; is = is + 1) bcount[is] <= bcount[is] + {15'd0, new_v[is]};
          if (err == ST_OK && cap_now) err <= ST_CAP;
          if (sa_acc) begin
            consumed <= consumed + {29'd0, n_present};
            if (err == ST_OK) begin
              if (any_abort) err <= ST_INV;
              culled <= culled + {29'd0, n_culled};
            end
          end
          if (consumed == npts && (&idle_v) && dclr == NQ) begin
            k <= 16'd0;
            if (err != ST_OK) st <= HD_RUN;
            else begin
              p1v <= 1'b0; p2v <= 1'b0; p3v <= 1'b0; sum <= 16'd0; nslot <= 11'd0; pw <= 9'd0; st <= PF_RD;
            end
          end
        end

        PF_RD, PF_LD, PF_RUN, PF_DRAIN: begin
          p1v <= e_v; p1i <= m_idx; p1b <= kbank(e_key[5:0]);
          p2v <= p1v; p2i <= p1i; p2b <= p1b; p2ts <= p1t[9:0];
          p3v <= p2v; p3i <= p2i; p3b <= p2b; p3ts <= p2ts; p3c <= popc64(p2m);
          if (p3v) begin
            if (nslot >= NCELL) err <= ST_CAP;
            nslot <= nslot + 11'd1;
            sum <= sum + {9'd0, p3c};
          end
          case (st)
            PF_RD: st <= PF_LD;
            PF_LD: begin pword <= o_merged; st <= PF_RUN; end
            PF_RUN:
              if (pword != 64'd0) pword <= pword & (pword - 64'd1);
              else if (pw == 9'd511) st <= PF_DRAIN;
              else begin pw <= pw + 9'd1; st <= PF_RD; end
            default:
              if (!p1v && !p2v && !p3v) begin
                sbank <= 2'd0; sw <= 8'd0;
                s1v <= 1'b0; s2v <= 1'b0; s3v <= 1'b0; s4v <= 1'b0; s5v <= 1'b0; w1v <= 1'b0; w2v <= 1'b0;
                st <= (err != ST_OK) ? HD_RUN : SC_RD; k <= 16'd0;
              end
          endcase
        end

        SC_RD, SC_LD, SC_RUN, SC_DRAIN: begin
          s1v <= se_v; s1b <= sbank;
          slot1 <= {sbank[0], se_s[12:0]};
          slot2 <= slot1; slot3 <= slot2; slot4 <= slot3; slot5 <= slot4;
          age2 <= age_rd[s1b*2 +: 2]; age3 <= age2; age4 <= age3; age5 <= age4;
          s2v <= s1v; s2b <= s1b; s2q <= s1h[47:0];
          s3v <= s2v; s3b <= s2b; s3q <= s2q;
          s4v <= s3v; s4q <= s3q; s4rank <= popc64(s3m & ((64'd1 << low6_of(s3q)) - 64'd1)); s4fs <= tf_rdata;
          s5v <= s4v; s5q <= s4q; s5rank <= s4rank; s5fs <= s4fs; s5base <= sb_rdata[15:0]; s5box <= sx_rdata;
          w1v <= s5v; w1fs <= s5fs; w1box <= box_upd;
          w2v <= w1v; w2fs <= w1fs; w2box <= w1box;
          if (s5v) begin
            glo <= {umin16(glo[47:32], s5q[47:32]), umin16(glo[31:16], s5q[31:16]), umin16(glo[15:0], s5q[15:0])};
            ghi <= {umax16(ghi[47:32], s5q[47:32]), umax16(ghi[31:16], s5q[31:16]), umax16(ghi[15:0], s5q[15:0])};
          end
          case (st)
            SC_RD: st <= SC_LD;
            SC_LD: begin sword <= g_rd[sbank*64 +: 64]; st <= SC_RUN; end
            SC_RUN:
              if (sword != 64'd0) sword <= sword & (sword - 64'd1);
              else if (sw != HW_N - 1) begin sw <= sw + 8'd1; st <= SC_RD; end
              else if (sbank != NB - 1) begin sbank <= sbank + 2'd1; sw <= 8'd0; st <= SC_RD; end
              else st <= SC_DRAIN;
            default:
              if (!s1v && !s2v && !s3v && !s4v && !s5v) begin k <= 16'd0; c1v <= 1'b0; st <= CL_RUN; end
          endcase
        end

        CL_RUN: begin
          c1v <= (k < nslot); c1i <= k[9:0];
          if (k < nslot) k <= k + 16'd1;
          else if (!c1v) begin k <= 16'd0; st <= HD_RUN; end
        end

        HD_RUN: begin
          k <= k + 16'd1;
          if (k == 16'd8) st <= B_FIN;
        end

        B_FIN: begin
          busy <= 1'b0; done_pulse <= 1'b1; status <= err;
          kept <= (err == ST_OK) ? count : 16'd0;
          ncells <= (err == ST_OK) ? nslot[9:0] : 13'd0;
          if (err != ST_OK) dirty <= 1'b1;
          st <= B_IDLE;
        end
        default: st <= B_IDLE;
      endcase
    end
  end
endmodule
