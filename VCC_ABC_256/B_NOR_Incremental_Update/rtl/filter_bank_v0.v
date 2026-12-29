// One hash bank of the build engine filter (build_engine_v0 instantiates NB = 2 or 4).
// The banks split the query cells by x mod NB of the query cell (bank = qidx mod NB; 400 and 20 are multiples
// of 4, so this is qidx[BB-1:0] = Morton key bits {3, 0} for NB = 4, bit 0 for NB = 2), so
// every per-query-cell structure (tmap word, occupancy mask, query-cell bitmap bit) and every fine cell lives
// in exactly one bank: the banks never share a memory port, and the points of one fine cell keep their input
// order (they all go through the same FIFO), so "smallest distance, ties keep the first" is unchanged.
//
// Per bank:
//   FIFO     8 entries, up to L pushes (one per input lane, in lane order) and 1 pop per cycle
//   stage C  hash compare with the slot read last cycle (+ forwarding of last cycle's write), linear probing;
//            the first kept point of a query cell allocates a local temporary slot (tmap)
//   stage D  occupancy-mask read-modify-write, query-cell bitmap and hash-slot bitmap updates
//   memories hash HASH_N x 49, tmap ceil(8000/NB) x 11 (index qidx / NB), mask NCELL x 64, query-cell
//            bitmap 512 x 64/NB (Morton key [14:6] -> word, the key bits [5:0] without the bank bits -> bit),
//            hash-slot bitmap ceil(HASH_N/64) x 64
// Outside the filter (run = 0) the memories are read and zeroed through the x_* ports (prefix, scatter,
// cells); clr zeroes hash, tmap and both bitmaps with the counter clr_k (after reset / a failed build).
`timescale 1ns/1ps
module filter_bank_v0 #(
  parameter HASH_AW   = 13,
  parameter HASH_N    = 6144,
  parameter NCELL     = 1024,          // local temporary slots
  parameter NB        = 2,             // number of banks (2 or 4)
  parameter L         = 2,             // input lanes (pushes per cycle)
  parameter RAM_STYLE = "block"
) (
  input  wire               clk,
  input  wire               rst,
  input wire [1:0]          insert_age,
  output wire [1:0]         read_age,
  input  wire               start,         // build start: empty the FIFO, reset the local counters
  input  wire               run,           // filter phase
  input  wire               err_ok,        // no error so far (engine)
  // FIFO input: rec = {q[47:0], d[9:0], hash[HASH_AW-1:0], qloc[11:0], low6[5:0]}
  input  wire [L-1:0]       push,          // lane i pushes rec[i] (lane order = input order)
  input  wire [L*(48 + 10 + HASH_AW + 12 + 6)-1:0]    rec,
  output reg  [3:0]         fcnt,
  output wire               idle,          // FIFO empty, stages C and D empty
  // events of this cycle
  output wire               ev_cmp,        // stage C compared a slot (probe counter)
  output wire               ev_new,        // new fine cell inserted
  output wire               ev_full,       // probed the whole table / no local slot left (capacity)
  output reg  [10:0]        ntslot,        // local temporary slots allocated
  // clear
  input  wire               clr,
  input  wire [15:0]        clr_k,
  // external access (run = 0)
  input  wire [8:0]         x_o_raddr,     // query-cell bitmap
  output wire [(64/NB)-1:0] o_rdata,
  input  wire               x_o_zero,      // write 0 at x_o_raddr
  input  wire [11:0]        x_t_raddr,     // tmap
  output wire [10:0]        t_rdata,
  input  wire               x_t_zero,
  input  wire [11:0]        x_t_waddr,
  input  wire [9:0]         x_m_raddr,     // mask
  output wire [63:0]        m_rdata,
  input  wire [HASH_AW-1:0] x_h_raddr,     // hash (read and zero the same slot)
  input  wire               x_h_zero,
  output wire [48:0]        h_rdata,
  input  wire [7:0]         x_g_raddr,     // hash-slot bitmap
  input  wire               x_g_zero,
  output wire [63:0]        g_rdata
);
  localparam RW   = 48 + 10 + HASH_AW + 12 + 6;
  localparam C    = HASH_N;
  localparam NQB  = (8000 + NB - 1) / NB;
  localparam HW_N = (C + 63) / 64;
  localparam OW   = 64 / NB;               // query-cell bitmap word width
  localparam TW   = (NCELL > 1) ? $clog2(NCELL) : 1;

  // ---------------- memories ----------------
  reg               h_we;  reg [HASH_AW-1:0] h_waddr, h_raddr; reg [48:0] h_wdata;
  ram_sdp_split #(.DW(2), .AW(HASH_AW), .DEPTH(C)) u_age (
    .clk(clk), .we(h_we), .waddr(h_waddr), .wdata(insert_age),
    .raddr(h_raddr), .rdata(read_age));
  ram_sdp_split #(.DW(49), .AW(HASH_AW), .DEPTH(C), .RAM_STYLE(RAM_STYLE)) u_hash (
    .clk(clk), .we(h_we), .waddr(h_waddr), .wdata(h_wdata), .raddr(h_raddr), .rdata(h_rdata));
  reg               t_we;  reg [11:0] t_waddr, t_raddr; reg [10:0] t_wdata;
  ram_sdp #(.DW(11), .AW(12), .DEPTH(NQB), .RAM_STYLE(RAM_STYLE)) u_tmap (
    .clk(clk), .we(t_we), .waddr(t_waddr), .wdata(t_wdata), .raddr(t_raddr), .rdata(t_rdata));
  reg               m_we;  reg [9:0] m_waddr, m_raddr; reg [63:0] m_wdata;
  ram_sdp #(.DW(64), .AW(10), .DEPTH(NCELL), .RAM_STYLE(RAM_STYLE)) u_mask (
    .clk(clk), .we(m_we), .waddr(m_waddr), .wdata(m_wdata), .raddr(m_raddr), .rdata(m_rdata));
  reg               o_we;  reg [8:0] o_waddr, o_raddr; reg [OW-1:0] o_wdata;
  ram_sdp #(.DW(OW), .AW(9), .RAM_STYLE(RAM_STYLE)) u_occ (
    .clk(clk), .we(o_we), .waddr(o_waddr), .wdata(o_wdata), .raddr(o_raddr), .rdata(o_rdata));
  reg               g_we;  reg [7:0] g_waddr, g_raddr; reg [63:0] g_wdata;
  // The small hash-slot bitmap uses LUTRAM with the same registered read port.
  ram_sdp #(.DW(64), .AW(8), .DEPTH(HW_N), .RAM_STYLE("distributed")) u_hocc (
    .clk(clk), .we(g_we), .waddr(g_waddr), .wdata(g_wdata), .raddr(g_raddr), .rdata(g_rdata));

  // ---------------- helpers ----------------
  function [7:0] esq; input [3:0] o; reg signed [5:0] t;
    begin t = $signed({1'b0, o, 1'b1}) - 6'sd16; esq = t * t; end
  endfunction
  function [9:0] dsel; input [47:0] q;
    dsel = esq(q[8:5]) + esq(q[24:21]) + esq(q[40:37]);
  endfunction
  function [4:0] obit; input [5:0] key6;      // bit of a key inside this bank's bitmap word
    obit = (NB == 4) ? {1'b0, key6[5], key6[4], key6[2], key6[1]} : key6[5:1];
  endfunction
  function [14:0] morton5; input [4:0] x, y, z; integer b;
    begin for (b = 0; b < 5; b = b + 1) begin
      morton5[3*b] = x[b]; morton5[3*b+1] = y[b]; morton5[3*b+2] = z[b]; end end
  endfunction

  // ---------------- FIFO ----------------
  reg [RW-1:0] fifo [0:7];
  reg [2:0]    f_rp, f_wp;
  wire [RW-1:0] head = fifo[f_rp];
  wire [47:0]        hd_q    = head[RW-1 -: 48];
  wire [9:0]         hd_d    = head[RW-49 -: 10];
  wire [HASH_AW-1:0] hd_hash = head[RW-59 -: HASH_AW];
  wire [11:0]        hd_qloc = head[17:6];
  wire [5:0]         hd_low6 = head[5:0];

  // ---------------- stage C / D registers ----------------
  reg               c_v, d_v, d_fresh;
  reg [47:0]        cur_q;
  reg [9:0]         cur_d;
  reg [11:0]        cur_qloc;
  reg [5:0]         cur_low6;
  reg [HASH_AW-1:0] probe;
  reg [HASH_AW:0]   tries;
  reg [9:0]         d_ts;
  reg [5:0]         d_low6;
  reg [8:0]         d_ow;
  reg [4:0]         d_ob;
  integer           li;
  reg [2:0]         wpos;
  reg [3:0]         npush;
  reg [7:0]         d_gw;
  reg [5:0]         d_gb;
  reg               hw_v, mw_v, tw_v, ow_v, gw_v;
  reg [HASH_AW-1:0] hw_a;
  reg [48:0]        hw_d;
  reg [9:0]         mw_a;
  reg [63:0]        mw_d;
  reg [11:0]        tw_a;
  reg [10:0]        tw_d;
  reg [8:0]         ow_a;
  reg [OW-1:0]      ow_d;
  reg [7:0]         gw_a;
  reg [63:0]        gw_d;

  wire [48:0] hf     = (hw_v && hw_a == probe) ? hw_d : h_rdata;
  wire [10:0] tf     = (tw_v && tw_a == cur_qloc) ? tw_d : t_rdata;
  wire [63:0] mf     = (mw_v && mw_a == d_ts) ? mw_d : m_rdata;
  wire [OW-1:0] of   = (ow_v && ow_a == d_ow) ? ow_d : o_rdata;
  wire [63:0] gf     = (gw_v && gw_a == d_gw) ? gw_d : g_rdata;
  wire [14:0] c_key  = morton5(cur_q[15:11], cur_q[31:27], cur_q[47:43]);
  wire        hv     = hf[48];
  wire [9:0]  hdist  = dsel(hf[47:0]);
  wire [47:0] hq     = hf[47:0];
  wire        hmatch = (hq[47:41] == cur_q[47:41]) && (hq[31:25] == cur_q[31:25]) && (hq[15:9] == cur_q[15:9]);
  wire [HASH_AW-1:0] probe_nx = (probe == C - 1) ? {HASH_AW{1'b0}} : probe + 1'b1;
  wire        c_ok    = c_v && err_ok;
  wire        c_probe = c_ok && hv && !hmatch && (tries + 1 < C);
  wire        c_alloc = !tf[10];
  wire        c_slotx = c_alloc && (ntslot >= NCELL);           // no local temporary slot left
  wire        c_new   = c_ok && !hv && !c_slotx;
  wire        c_repl  = c_ok && hv && hmatch && (cur_d < hdist);
  wire [9:0]  c_ts    = c_alloc ? ntslot[9:0] : tf[9:0];
  wire        pop     = run && !c_probe && (fcnt != 4'd0);

  assign idle    = (fcnt == 4'd0) && !c_v && !d_v;
  assign ev_cmp  = run && c_v;
  assign ev_new  = run && c_new;
  assign ev_full = run && !c_probe && ((c_ok && !hv && c_slotx) || (c_ok && hv && !hmatch));

  // ---------------- memory control ----------------
  always @* begin
    h_we = 1'b0; h_waddr = probe; h_wdata = {1'b1, cur_q}; h_raddr = x_h_raddr;
    t_we = 1'b0; t_waddr = cur_qloc; t_wdata = {1'b1, ntslot[9:0]}; t_raddr = x_t_raddr;
    m_we = 1'b0; m_waddr = d_ts; m_wdata = (d_fresh ? 64'd0 : mf) | (64'd1 << d_low6); m_raddr = x_m_raddr;
    o_we = 1'b0; o_waddr = d_ow; o_wdata = of | ({{(OW-1){1'b0}}, 1'b1} << d_ob); o_raddr = x_o_raddr;
    g_we = 1'b0; g_waddr = d_gw; g_wdata = gf | (64'd1 << d_gb); g_raddr = x_g_raddr;
    if (clr) begin
      h_we = (clr_k < C);    h_waddr = clr_k[HASH_AW-1:0]; h_wdata = 49'd0;
      t_we = (clr_k < NQB);  t_waddr = clr_k[11:0];        t_wdata = 11'd0;
      o_we = (clr_k < 512);  o_waddr = clr_k[8:0];         o_wdata = {OW{1'b0}};
      g_we = (clr_k < HW_N); g_waddr = clr_k[7:0];         g_wdata = 64'd0;
    end else if (run) begin
      h_we = c_new || c_repl;
      t_we = c_new && c_alloc;
      m_we = d_v;
      o_we = d_v && d_fresh;
      g_we = d_v;
      h_raddr = c_probe ? probe_nx : hd_hash;
      t_raddr = c_probe ? cur_qloc : hd_qloc;
      m_raddr = c_ts;
      o_raddr = c_key[14:6];
      g_raddr = probe[HASH_AW-1:6];
    end else begin
      if (x_h_zero) begin h_we = 1'b1; h_waddr = x_h_raddr; h_wdata = 49'd0; end
      if (x_t_zero) begin t_we = 1'b1; t_waddr = x_t_waddr; t_wdata = 11'd0; end
      if (x_o_zero) begin o_we = 1'b1; o_waddr = x_o_raddr; o_wdata = {OW{1'b0}}; end
      if (x_g_zero) begin g_we = 1'b1; g_waddr = x_g_raddr; g_wdata = 64'd0; end
    end
  end

  // ---------------- sequential ----------------
  always @(posedge clk) begin
    if (rst) begin
      fcnt <= 4'd0; f_rp <= 3'd0; f_wp <= 3'd0; c_v <= 1'b0; d_v <= 1'b0; ntslot <= 11'd0;
      hw_v <= 1'b0; mw_v <= 1'b0; tw_v <= 1'b0; ow_v <= 1'b0; gw_v <= 1'b0;
    end else begin
      hw_v <= h_we; hw_a <= h_waddr; hw_d <= h_wdata;
      mw_v <= m_we; mw_a <= m_waddr; mw_d <= m_wdata;
      tw_v <= t_we; tw_a <= t_waddr; tw_d <= t_wdata;
      ow_v <= o_we; ow_a <= o_waddr; ow_d <= o_wdata;
      gw_v <= g_we; gw_a <= g_waddr; gw_d <= g_wdata;
      if (start) begin
        fcnt <= 4'd0; f_rp <= 3'd0; f_wp <= 3'd0; c_v <= 1'b0; d_v <= 1'b0; ntslot <= 11'd0;
      end else if (run) begin
        // stage C -> D
        d_v <= c_new; d_ts <= c_ts; d_low6 <= cur_low6; d_fresh <= c_alloc;
        d_ow <= c_key[14:6]; d_ob <= obit(c_key[5:0]); d_gw <= probe[HASH_AW-1:6]; d_gb <= probe[5:0];
        // stage C
        if (c_probe) begin probe <= probe_nx; tries <= tries + 1'b1; end
        else begin
          c_v <= 1'b0;
          if (c_new && c_alloc) ntslot <= ntslot + 11'd1;
        end
        // FIFO head -> stage C
        if (pop) begin
          c_v <= 1'b1;
          cur_q <= hd_q; cur_d <= hd_d; cur_qloc <= hd_qloc; cur_low6 <= hd_low6;
          probe <= hd_hash; tries <= 0;
          f_rp <= f_rp + 3'd1;
        end
        // pushes in lane order
        wpos = f_wp; npush = 4'd0;
        for (li = 0; li < L; li = li + 1)
          if (push[li]) begin
            fifo[wpos] <= rec[li*RW +: RW];
            wpos = wpos + 3'd1;
            npush = npush + 4'd1;
          end
        f_wp <= wpos;
        fcnt <= fcnt + npush - {3'd0, pop};
      end
    end
  end
endmodule
