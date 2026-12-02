// Per-memory access counters for tb_sys_v2 (docs/PLAN_SCENE_RT_MEMORY.md 4.3, M2). Testbench only: it watches the
// RAM control signals of ple_cse_build_top by hierarchical reference and changes nothing in the design.
//   write          : write enable of the RAM (words written)
//   logical read   : a read whose data the datapath uses (counted in the cycle the data is used, address of the
//                    read issued one cycle earlier for the 1-cycle BRAMs)
//   physical read  : RAM read operations; a BRAM without a read enable reads every cycle
// Phases (from the build engine state and the planner): 0 idle, 1 clear, 2 filter, 3 prefix, 4 scatter,
// 5 tail (CELL, HDR), 6 plan. One MEM line per memory per scene: tb calls scene_begin / scene_end.
// +trace=<prefix>: binary trace <prefix>_p<prob>.bin of the logical reads and writes of the traced memories,
// two little-endian 32-bit words per access: cycle from scene start, {id[7:0], write, port[2:0], addr[19:0]}.
`timescale 1ns/1ps

// ---------------------------------------------------------------- one memory
module memcnt #(
    parameter string NAME  = "",
    parameter int    ID    = 0,
    parameter int    DEPTH = 1,      // entries (usage: highest written address, distinct entries written)
    parameter int    WIDTH = 1,      // bits per entry
    parameter string KIND  = "bram"  // bram, lutram, rom
) (
    input logic        clk,
    input logic [2:0]  ph,
    input int          nw,           // words written this cycle
    input logic [31:0] wa,           // address of the (first) write
    input int          nrl,          // logical reads this cycle
    input int          nrp           // physical reads this cycle
);
  longint unsigned w[8], rl[8], rp[8];
  int unsigned maxa, uniq, win_n, win_t, pk_b, pk_p;
  bit seen[DEPTH];
  bit any_w;

  function automatic void clear();
    foreach (w[i]) begin w[i] = 0; rl[i] = 0; rp[i] = 0; end
    foreach (seen[i]) seen[i] = 1'b0;
    maxa = 0; uniq = 0; any_w = 1'b0; win_n = 0; win_t = 0; pk_b = 0; pk_p = 0;
  endfunction
  initial clear();

  // 1 us windows (75 cycles at 75 MHz): peak accesses (writes + logical reads) per window, build and plan apart
  always @(posedge clk) begin
    w[ph] += longint'(nw);
    rl[ph] += longint'(nrl);
    rp[ph] += longint'(nrp);
    if (nw > 0) begin
      if (wa < DEPTH && !seen[wa]) begin seen[wa] = 1'b1; uniq++; end
      if (!any_w || wa > maxa) maxa = wa;
      any_w = 1'b1;
    end
    win_n += nw + nrl;
    win_t++;
    if (win_t == 75) begin
      if (ph >= 1 && ph <= 5) begin if (win_n > pk_b) pk_b = win_n; end
      else if (ph == 6) begin if (win_n > pk_p) pk_p = win_n; end
      win_n = 0; win_t = 0;
    end
  end

  function automatic string csv(input longint unsigned v[8]);
    string r = "";
    for (int i = 0; i < 7; ++i) r = {r, (i == 0) ? "" : ",", $sformatf("%0d", v[i])};
    return r;
  endfunction
  function automatic void report(input int prob);
    $display("MEM prob=%0d id=%0d name=%s kind=%s depth=%0d width=%0d w=%s rl=%s rp=%s maxa=%0d uniq=%0d peak_build=%0d peak_plan=%0d",
             prob, ID, NAME, KIND, DEPTH, WIDTH, csv(w), csv(rl), csv(rp), any_w ? int'(maxa) : -1, uniq, pk_b, pk_p);
  endfunction
endmodule

// ---------------------------------------------------------------- the probe
module sys_mem_probe (input logic clk);
  // engine state (build_engine_v0 encoding) -> phase
  logic [4:0] be_st;
  logic [2:0] ph;
  assign be_st = tb_sys_v2.dut.u_be.st;
  always_comb begin
    unique case (be_st)
      5'd1:                       ph = 3'd1;
      5'd2:                       ph = 3'd2;
      5'd3, 5'd4, 5'd5, 5'd14:    ph = 3'd3;
      5'd6, 5'd7, 5'd8, 5'd9:     ph = 3'd4;
      5'd10, 5'd11, 5'd12:        ph = 3'd5;
      default:                    ph = tb_sys_v2.dut.plan_active ? 3'd6 : 3'd0;
    endcase
  end

  // ---------------------------------------------------------------- trace
  int fd = 0, ntr = 0;
  longint unsigned t0 = 0;
  string trace_pfx;
  bit tracing;
  initial tracing = $value$plusargs("trace=%s", trace_pfx);
  function automatic void tr(input int id, input bit wr, input int port, input logic [31:0] addr);
    if (fd == 0) return;
    $fwrite(fd, "%u%u", 32'(tb_sys_v2.cyc - t0), {8'(id), wr, 3'(port), addr[19:0]});
    ntr++;
  endfunction

  // ---------------------------------------------------------------- build engine: banks
  // ids: hash 0/1, tmap 2/3, mask 4/5, occ 6/7, hocc 8/9 (bank 0/1); t2f 10, fq 11, sbase 12, sbox 13
  `define FB tb_sys_v2.dut.u_be
  logic [1:0] h_rl, t_rl, m_rl, o_rl, g_rl;
  logic [1:0][31:0] h_ra, t_ra, m_ra;
  logic [1:0][12:0] h_raq;
  logic [1:0][11:0] t_raq;
  logic [1:0][9:0]  m_raq;
  logic run_q;
  // per-bank "data used this cycle" conditions; the read was issued the cycle before
  for (genvar b = 0; b < 2; ++b) begin : g_fb
    if (b == 0) begin : g_s
      `define FBK tb_sys_v2.dut.u_be.g_bank[0].u
      always_ff @(posedge clk) begin h_raq[b] <= `FBK.h_raddr; t_raq[b] <= `FBK.t_raddr; m_raq[b] <= `FBK.m_raddr; end
      assign h_rl[b] = `FBK.ev_cmp || (`FB.s1v && `FB.s1b == 2'(b));
      assign t_rl[b] = (`FBK.run && `FBK.c_v && !`FBK.c_probe) || (`FB.p1v && `FB.p1b == 2'(b)) || (`FB.s2v && `FB.s2b == 2'(b));
      assign m_rl[b] = (`FBK.run && `FBK.d_v) || (`FB.p2v && `FB.p2b == 2'(b)) || (`FB.s3v && `FB.s3b == 2'(b));
      assign o_rl[b] = (`FBK.run && `FBK.d_v && `FBK.d_fresh) || (`FB.st == 5'd14);
      assign g_rl[b] = (`FBK.run && `FBK.d_v) || (`FB.st == 5'd7 && `FB.sbank == 2'(b));
      memcnt #(.NAME("be.hash0"), .ID(0), .DEPTH(6144), .WIDTH(49)) c_h (.clk, .ph, .nw(int'(`FBK.h_we)), .wa(32'(`FBK.h_waddr)), .nrl(int'(h_rl[b])), .nrp(2));
      memcnt #(.NAME("be.tmap0"), .ID(2), .DEPTH(4000), .WIDTH(11)) c_t (.clk, .ph, .nw(int'(`FBK.t_we)), .wa(32'(`FBK.t_waddr)), .nrl(int'(t_rl[b])), .nrp(1));
      memcnt #(.NAME("be.mask0"), .ID(4), .DEPTH(512), .WIDTH(64)) c_m (.clk, .ph, .nw(int'(`FBK.m_we)), .wa(32'(`FBK.m_waddr)), .nrl(int'(m_rl[b])), .nrp(1));
      memcnt #(.NAME("be.occ0"), .ID(6), .DEPTH(512), .WIDTH(32)) c_o (.clk, .ph, .nw(int'(`FBK.o_we)), .wa(32'(`FBK.o_waddr)), .nrl(int'(o_rl[b])), .nrp(1));
      memcnt #(.NAME("be.hocc0"), .ID(8), .DEPTH(96), .WIDTH(64)) c_g (.clk, .ph, .nw(int'(`FBK.g_we)), .wa(32'(`FBK.g_waddr)), .nrl(int'(g_rl[b])), .nrp(1));
      always @(posedge clk) begin
        if (`FBK.h_we) tr(0, 1, 0, 32'(`FBK.h_waddr));
        if (h_rl[b]) tr(0, 0, 0, 32'(h_raq[b]));
        if (`FBK.t_we) tr(2, 1, 0, 32'(`FBK.t_waddr));
        if (t_rl[b]) tr(2, 0, 0, 32'(t_raq[b]));
        if (`FBK.m_we) tr(4, 1, 0, 32'(`FBK.m_waddr));
        if (m_rl[b]) tr(4, 0, 0, 32'(m_raq[b]));
      end
      `undef FBK
    end else begin : g_s
      `define FBK tb_sys_v2.dut.u_be.g_bank[1].u
      always_ff @(posedge clk) begin h_raq[b] <= `FBK.h_raddr; t_raq[b] <= `FBK.t_raddr; m_raq[b] <= `FBK.m_raddr; end
      assign h_rl[b] = `FBK.ev_cmp || (`FB.s1v && `FB.s1b == 2'(b));
      assign t_rl[b] = (`FBK.run && `FBK.c_v && !`FBK.c_probe) || (`FB.p1v && `FB.p1b == 2'(b)) || (`FB.s2v && `FB.s2b == 2'(b));
      assign m_rl[b] = (`FBK.run && `FBK.d_v) || (`FB.p2v && `FB.p2b == 2'(b)) || (`FB.s3v && `FB.s3b == 2'(b));
      assign o_rl[b] = (`FBK.run && `FBK.d_v && `FBK.d_fresh) || (`FB.st == 5'd14);
      assign g_rl[b] = (`FBK.run && `FBK.d_v) || (`FB.st == 5'd7 && `FB.sbank == 2'(b));
      memcnt #(.NAME("be.hash1"), .ID(1), .DEPTH(6144), .WIDTH(49)) c_h (.clk, .ph, .nw(int'(`FBK.h_we)), .wa(32'(`FBK.h_waddr)), .nrl(int'(h_rl[b])), .nrp(2));
      memcnt #(.NAME("be.tmap1"), .ID(3), .DEPTH(4000), .WIDTH(11)) c_t (.clk, .ph, .nw(int'(`FBK.t_we)), .wa(32'(`FBK.t_waddr)), .nrl(int'(t_rl[b])), .nrp(1));
      memcnt #(.NAME("be.mask1"), .ID(5), .DEPTH(512), .WIDTH(64)) c_m (.clk, .ph, .nw(int'(`FBK.m_we)), .wa(32'(`FBK.m_waddr)), .nrl(int'(m_rl[b])), .nrp(1));
      memcnt #(.NAME("be.occ1"), .ID(7), .DEPTH(512), .WIDTH(32)) c_o (.clk, .ph, .nw(int'(`FBK.o_we)), .wa(32'(`FBK.o_waddr)), .nrl(int'(o_rl[b])), .nrp(1));
      memcnt #(.NAME("be.hocc1"), .ID(9), .DEPTH(96), .WIDTH(64)) c_g (.clk, .ph, .nw(int'(`FBK.g_we)), .wa(32'(`FBK.g_waddr)), .nrl(int'(g_rl[b])), .nrp(1));
      always @(posedge clk) begin
        if (`FBK.h_we) tr(1, 1, 0, 32'(`FBK.h_waddr));
        if (h_rl[b]) tr(1, 0, 0, 32'(h_raq[b]));
        if (`FBK.t_we) tr(3, 1, 0, 32'(`FBK.t_waddr));
        if (t_rl[b]) tr(3, 0, 0, 32'(t_raq[b]));
        if (`FBK.m_we) tr(5, 1, 0, 32'(`FBK.m_waddr));
        if (m_rl[b]) tr(5, 0, 0, 32'(m_raq[b]));
      end
      `undef FBK
    end
  end

  // ---------------------------------------------------------------- build engine: per-slot tables
  logic t2f_rl, fq_rl, sb_rl, sx_rl;
  logic [9:0] tf_raq, q_raq, sb_raq, sx_raq;
  always_ff @(posedge clk) begin tf_raq <= `FB.tf_raddr; q_raq <= `FB.q_raddr; sb_raq <= `FB.sb_raddr; sx_raq <= `FB.sx_raddr; end
  assign t2f_rl = `FB.s3v;
  assign fq_rl  = (`FB.st == 5'd10) && `FB.c1v;
  assign sb_rl  = `FB.s4v || ((`FB.st == 5'd10) && `FB.c1v);
  assign sx_rl  = `FB.s4v || ((`FB.st == 5'd10) && `FB.c1v);
  memcnt #(.NAME("be.t2f"), .ID(10), .DEPTH(1024), .WIDTH(10)) c_t2f (.clk, .ph, .nw(int'(`FB.tf_we)), .wa(32'(`FB.tf_waddr)), .nrl(int'(t2f_rl)), .nrp(1));
  memcnt #(.NAME("be.fq"), .ID(11), .DEPTH(1024), .WIDTH(13)) c_fq (.clk, .ph, .nw(int'(`FB.q_we)), .wa(32'(`FB.q_waddr)), .nrl(int'(fq_rl)), .nrp(1));
  memcnt #(.NAME("be.sbase"), .ID(12), .DEPTH(1024), .WIDTH(23)) c_sb (.clk, .ph, .nw(int'(`FB.sb_we)), .wa(32'(`FB.sb_waddr)), .nrl(int'(sb_rl)), .nrp(1));
  memcnt #(.NAME("be.sbox"), .ID(13), .DEPTH(1024), .WIDTH(48)) c_sx (.clk, .ph, .nw(int'(`FB.sx_we)), .wa(32'(`FB.sx_waddr)), .nrl(int'(sx_rl)), .nrp(1));

  // ---------------------------------------------------------------- environment memory (2 buffers)
  // ids: DIR 16/17, CELL 18/19, PTS 20/21 (buffer 0/1); trace port = CU index (writes: port 7)
  `define TOP tb_sys_v2.dut
  `define CU(i) tb_sys_v2.dut.u_cse.g_cu[i].u_cu
  logic [3:0] cu_buf;
  logic [3:0] cu_dr, cu_cr, cu_pr;
  assign cu_buf = `TOP.u_cse.cu_rd_buf;
  assign cu_dr = {`CU(3).mem_dir_req && `CU(3).mem_dir_grant, `CU(2).mem_dir_req && `CU(2).mem_dir_grant,
                  `CU(1).mem_dir_req && `CU(1).mem_dir_grant, `CU(0).mem_dir_req && `CU(0).mem_dir_grant};
  assign cu_cr = {`CU(3).mem_cell_req && `CU(3).mem_cell_grant, `CU(2).mem_cell_req && `CU(2).mem_cell_grant,
                  `CU(1).mem_cell_req && `CU(1).mem_cell_grant, `CU(0).mem_cell_req && `CU(0).mem_cell_grant};
  assign cu_pr = {`CU(3).pt_issue, `CU(2).pt_issue, `CU(1).pt_issue, `CU(0).pt_issue};
  logic [3:0][31:0] cu_da, cu_ca, cu_pa;
  assign cu_da = {32'(`CU(3).mem_dir_addr), 32'(`CU(2).mem_dir_addr), 32'(`CU(1).mem_dir_addr), 32'(`CU(0).mem_dir_addr)};
  assign cu_ca = {32'(`CU(3).mem_cell_addr), 32'(`CU(2).mem_cell_addr), 32'(`CU(1).mem_cell_addr), 32'(`CU(0).mem_cell_addr)};
  assign cu_pa = {32'(`CU(3).mem_pt_addr), 32'(`CU(2).mem_pt_addr), 32'(`CU(1).mem_pt_addr), 32'(`CU(0).mem_pt_addr)};
  function automatic int cnt_buf(input logic [3:0] v, input bit b);
    int n = 0;
    for (int i = 0; i < 4; ++i) n += int'(v[i] && cu_buf[i] == b);
    return n;
  endfunction
  logic [1:0][2:0] env_we;                                  // [buffer][DIR, CELL, PTS]
  for (genvar b = 0; b < 2; ++b) begin : g_envw
    assign env_we[b][0] = `TOP.be_wr_en && `TOP.be_wr_buf == 1'(b) && `TOP.be_wr_region == 2'd1;
    assign env_we[b][1] = `TOP.be_wr_en && `TOP.be_wr_buf == 1'(b) && `TOP.be_wr_region == 2'd2;
    assign env_we[b][2] = `TOP.be_wr_en && `TOP.be_wr_buf == 1'(b) && `TOP.be_wr_region == 2'd3;
  end
  // env_tdp_ram: port B reads every cycle, port A reads in every cycle it does not write
  memcnt #(.NAME("env.dir0"), .ID(16), .DEPTH(8000), .WIDTH(12)) c_dir0 (.clk, .ph, .nw(int'(env_we[0][0])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_dr, 0)), .nrp(2 - int'(env_we[0][0])));
  memcnt #(.NAME("env.dir1"), .ID(17), .DEPTH(8000), .WIDTH(12)) c_dir1 (.clk, .ph, .nw(int'(env_we[1][0])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_dr, 1)), .nrp(2 - int'(env_we[1][0])));
  memcnt #(.NAME("env.cell0"), .ID(18), .DEPTH(1024), .WIDTH(92)) c_cell0 (.clk, .ph, .nw(int'(env_we[0][1])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_cr, 0)), .nrp(2 - int'(env_we[0][1])));
  memcnt #(.NAME("env.cell1"), .ID(19), .DEPTH(1024), .WIDTH(92)) c_cell1 (.clk, .ph, .nw(int'(env_we[1][1])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_cr, 1)), .nrp(2 - int'(env_we[1][1])));
  // PTS: two banks (8192 + 2048), each reads on both ports every cycle
  memcnt #(.NAME("env.pts0"), .ID(20), .DEPTH(10240), .WIDTH(33)) c_pts0 (.clk, .ph, .nw(int'(env_we[0][2])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_pr, 0)), .nrp(4 - int'(env_we[0][2])));
  memcnt #(.NAME("env.pts1"), .ID(21), .DEPTH(10240), .WIDTH(33)) c_pts1 (.clk, .ph, .nw(int'(env_we[1][2])), .wa(32'(`TOP.be_wr_addr)), .nrl(cnt_buf(cu_pr, 1)), .nrp(4 - int'(env_we[1][2])));
  always @(posedge clk) begin
    for (int b = 0; b < 2; ++b)
      for (int k = 0; k < 3; ++k) if (env_we[b][k]) tr(16 + 2 * k + b, 1, 7, 32'(`TOP.be_wr_addr));
    for (int i = 0; i < 4; ++i) begin
      if (cu_dr[i]) tr(16 + int'(cu_buf[i]), 0, i, cu_da[i]);
      if (cu_cr[i]) tr(18 + int'(cu_buf[i]), 0, i, cu_ca[i]);
      if (cu_pr[i]) tr(20 + int'(cu_buf[i]), 0, i, cu_pa[i]);
    end
  end

  // ---------------------------------------------------------------- CSE context tables (LUTRAM, 4 entries per CU)
  // write: query accepted; read: c_bnd when a CELL word returns (box test), c_pt when a point returns (distance)
  logic [3:0] cx_w, cb_r, cp_r, cb_rq;
  assign cx_w = {`CU(3).q_fire, `CU(2).q_fire, `CU(1).q_fire, `CU(0).q_fire};
  always_ff @(posedge clk) cb_rq <= cu_cr;
  assign cb_r = cb_rq;
  assign cp_r = {`CU(3).pt_return_valid, `CU(2).pt_return_valid, `CU(1).pt_return_valid, `CU(0).pt_return_valid};
  memcnt #(.NAME("cse.ctx_bnd"), .ID(24), .DEPTH(16), .WIDTH(110), .KIND("lutram")) c_cb (.clk, .ph, .nw($countones(cx_w)), .wa(0), .nrl($countones(cb_r)), .nrp($countones(cb_r)));
  memcnt #(.NAME("cse.ctx_pt"), .ID(25), .DEPTH(16), .WIDTH(103), .KIND("lutram")) c_cp (.clk, .ph, .nw($countones(cx_w)), .wa(0), .nrl($countones(cp_r)), .nrp($countones(cp_r)));

  // ---------------------------------------------------------------- PLE
  // ids: JOINT copy A 32 (controller), copy B 33 (NNU rows), PARENT 34, RAD 35, QD PSM 36, FKU ROM 37
  `define TR tb_sys_v2.dut.u_ple.u_core.u_tree
  `define QD tb_sys_v2.dut.u_ple.u_core.u_evu.u_qd
  `define FK tb_sys_v2.dut.u_ple.u_core.u_evu.u_fku
  logic [31:0] node_w, node_r, row_r, rad_w;
  assign node_w = 32'({`TR.wr_tree, `TR.wr_idx});
  assign node_r = 32'({`TR.rd_tree, `TR.rd_idx});
  assign row_r  = 32'(`TR.nn_row_a);
  assign rad_w  = 32'(`TR.rm_wa);
  logic [31:0] psm_w, psm_r;
  assign psm_w = 32'({`QD.wr_slot, `QD.wr_cnt});
  assign psm_r = 32'({`QD.a_slot, `QD.a_sph[6:2]});
  // JOINT: 4 lanes per row; a node read reads its row in all 4 lanes, an NNU read uses all 4
  memcnt #(.NAME("ple.joint_a"), .ID(32), .DEPTH(2048), .WIDTH(112)) c_ja (.clk, .ph, .nw(int'(`TR.wr_en)), .wa(node_w), .nrl(int'(`TR.rd_en)), .nrp(4 * int'(`TR.rd_en)));
  memcnt #(.NAME("ple.joint_b"), .ID(33), .DEPTH(2048), .WIDTH(112)) c_jb (.clk, .ph, .nw(int'(`TR.wr_en)), .wa(node_w), .nrl(4 * int'(`TR.nn_en)), .nrp(4 * int'(`TR.nn_en)));
  memcnt #(.NAME("ple.parent"), .ID(34), .DEPTH(2048), .WIDTH(10)) c_pa (.clk, .ph, .nw(int'(`TR.wr_en)), .wa(node_w), .nrl(int'(`TR.rd_en)), .nrp(int'(`TR.rd_en)));
  memcnt #(.NAME("ple.rad"), .ID(35), .DEPTH(2048), .WIDTH(32)) c_ra (.clk, .ph, .nw(int'(`TR.rm_we)), .wa(rad_w), .nrl(int'(`TR.rd_en)), .nrp(int'(`TR.rd_en)));
  // QD pose-sphere memory: 4 LUTRAM banks (sphere mod 4) written together, one 4-sphere row (216 bit) per cycle;
  // one sphere read per query sent to the CSE. Address {slot, row}: 8 slots x 18 rows used of 256
  memcnt #(.NAME("ple.qd_psm"), .ID(36), .DEPTH(256), .WIDTH(216), .KIND("lutram")) c_qd (.clk, .ph, .nw(int'(`QD.wr_busy)), .wa(psm_w), .nrl(int'(`QD.a_adv)), .nrp(int'(`QD.a_adv)));
  // FKU sin + cos ROM: read every cycle, used in the first 7 cycles of an FK
  memcnt #(.NAME("ple.fku_rom"), .ID(37), .DEPTH(2048), .WIDTH(34), .KIND("rom")) c_fk (.clk, .ph, .nw(0), .wa(0), .nrl(2 * int'(`FK.run && `FK.t < 6'd7)), .nrp(2));
  always @(posedge clk) begin
    if (`TR.wr_en) begin tr(32, 1, 0, node_w); tr(33, 1, 0, node_w); tr(34, 1, 0, node_w); end
    if (`TR.rm_we) tr(35, 1, 0, rad_w);
    if (`TR.rd_en) begin tr(32, 0, 0, node_r); tr(34, 0, 0, node_r); tr(35, 0, 0, node_r); end
    if (`TR.nn_en) tr(33, 0, 0, row_r);
  end

  // ---------------------------------------------------------------- scene control
  function automatic void scene_begin(input int prob);
    c_h_all_clear();
    t0 = tb_sys_v2.cyc;
    ntr = 0;
    if (tracing) begin
      fd = $fopen($sformatf("%s_p%0d.bin", trace_pfx, prob), "wb");
      if (fd == 0) $fatal(1, "sys_mem_probe: cannot open the trace file");
    end
  endfunction
  function automatic void c_h_all_clear();
    g_fb[0].g_s.c_h.clear(); g_fb[0].g_s.c_t.clear(); g_fb[0].g_s.c_m.clear(); g_fb[0].g_s.c_o.clear(); g_fb[0].g_s.c_g.clear();
    g_fb[1].g_s.c_h.clear(); g_fb[1].g_s.c_t.clear(); g_fb[1].g_s.c_m.clear(); g_fb[1].g_s.c_o.clear(); g_fb[1].g_s.c_g.clear();
    c_t2f.clear(); c_fq.clear(); c_sb.clear(); c_sx.clear();
    c_dir0.clear(); c_dir1.clear(); c_cell0.clear(); c_cell1.clear(); c_pts0.clear(); c_pts1.clear();
    c_cb.clear(); c_cp.clear();
    c_ja.clear(); c_jb.clear(); c_pa.clear(); c_ra.clear(); c_qd.clear(); c_fk.clear();
  endfunction
  function automatic void scene_end(input int prob);
    g_fb[0].g_s.c_h.report(prob); g_fb[1].g_s.c_h.report(prob);
    g_fb[0].g_s.c_t.report(prob); g_fb[1].g_s.c_t.report(prob);
    g_fb[0].g_s.c_m.report(prob); g_fb[1].g_s.c_m.report(prob);
    g_fb[0].g_s.c_o.report(prob); g_fb[1].g_s.c_o.report(prob);
    g_fb[0].g_s.c_g.report(prob); g_fb[1].g_s.c_g.report(prob);
    c_t2f.report(prob); c_fq.report(prob); c_sb.report(prob); c_sx.report(prob);
    c_dir0.report(prob); c_dir1.report(prob); c_cell0.report(prob); c_cell1.report(prob); c_pts0.report(prob); c_pts1.report(prob);
    c_cb.report(prob); c_cp.report(prob);
    c_ja.report(prob); c_jb.report(prob); c_pa.report(prob); c_ra.report(prob); c_qd.report(prob); c_fk.report(prob);
    $display("MEMSCENE prob=%0d cycles=%0d trace_records=%0d", prob, tb_sys_v2.cyc - t0, ntr);
    if (fd != 0) begin $fclose(fd); fd = 0; end
  endfunction

  `undef CU
  `undef TOP
  `undef FB
  `undef TR
  `undef QD
  `undef FK
endmodule
