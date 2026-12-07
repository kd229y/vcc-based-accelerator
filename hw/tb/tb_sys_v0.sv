// System test: our build_engine_v0 writes the environment into PLE-CSE's ple_cse_top (real RTL CSE,
// N_CU from the command line), then the PLE plans over AXI-Lite. Every run is compared with PLE-CSE's golden
// fx_ref_solve (status, iterations, tree sizes, edges, DD rejects, NN queries, path length and every waypoint).
// Consecutive problems alternate environment buffers (built in one, MODE.env_buf selects it).
//   +probs=<comma-free list via +p0=.. +p1=..>  +vec=<hw/vectors_v0 dir>  +iters=<max> (default 3000)
//   +first=i +last=j [+stride=s] (all-problem mode)  +seed=N  +overlap=1 (double buffering: build n+1 while planning n)
module tb_sys_v0;
  import ple_pkg::*;
  import ple_cse_pkg::*;

  import "DPI-C" function int fx_ref_env_load(input int i, input int flat);
  import "DPI-C" function int fx_ref_solve(input int i, input int seed, input int max_iter, input int range_h, output int stats[8],
                                           output shortint sg[14], output int shift[7], output shortint path[448]);
  import "DPI-C" function int sys_n_problems();
  import "DPI-C" function int sys_load(input int i);
  import "DPI-C" function int unsigned sys_word(input int k);
  import "DPI-C" function int sys_golden_valid();
  import "DPI-C" function int sys_golden_pts();
  import "DPI-C" function int sys_golden_cells();

  parameter int N_CU = 1;
  parameter int N_PT = 10240;
  parameter int NB = 2, LN = 2;
  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  // ---------------- AXI-Lite ----------------
  logic [11:0] s_axil_awaddr = '0, s_axil_araddr = '0;
  logic s_axil_awvalid = 0, s_axil_awready, s_axil_wvalid = 0, s_axil_wready, s_axil_bvalid, s_axil_bready = 0;
  logic [31:0] s_axil_wdata = '0, s_axil_rdata;
  logic [3:0] s_axil_wstrb = '0;
  logic [1:0] s_axil_bresp, s_axil_rresp;
  logic s_axil_arvalid = 0, s_axil_arready, s_axil_rvalid, s_axil_rready = 0, irq;

  // ---------------- build engine -> environment write port ----------------
  logic         be_start = 0, be_wbuf = 0, be_ptv = 0, be_ptr, be_busy, be_done, be_wr_en, be_wr_buf;
  logic [31:0]  be_n = 0;
  logic [95:0]  be_pt = '0;
  logic [3:0]   be_status;
  logic [15:0]  be_kept;
  logic [12:0]  be_cells;
  logic [31:0]  be_culled, be_probes, be_cycles;
  logic [1:0]   be_wr_region;
  logic [15:0]  be_wr_addr;
  logic [127:0] be_wr_data;
  logic         w_ready_unused;
  logic         be_pt2v, be_pt2r;
  logic [191:0] be_pt2;
  bit           pair_in = 1'b0, quad_in = 1'b0;
  logic         be_pt4v, be_pt4r;
  logic [383:0] be_pt4;

  build_engine_v0 #(.NB(NB), .L(LN), .HASH_AW(NB == 4 ? 12 : 13), .HASH_N(NB == 4 ? 4096 : 6144), .MAXPTS(N_PT), .BANK_MAX(NB == 4 ? 3584 : 5632), .NPT(N_PT), .NCELL(CELL_DEPTH)) u_be (
    .clk(clk), .rst(!rst_n), .start(be_start), .npoints(be_n), .wbuf(be_wbuf),
    .w_valid(1'b0), .w_ready(w_ready_unused), .w_data(32'd0), .pt_valid(be_ptv), .pt_ready(be_ptr), .pt_data(be_pt),
    .pt2_valid(be_pt2v), .pt2_ready(be_pt2r), .pt2_data(be_pt2),
    .pt4_valid(be_pt4v), .pt4_ready(be_pt4r), .pt4_data(be_pt4),
    .busy(be_busy), .done_pulse(be_done), .status(be_status), .kept(be_kept), .ncells(be_cells),
    .culled(be_culled), .probes(be_probes), .cycles(be_cycles),
    .env_wr_en(be_wr_en), .env_wr_buf(be_wr_buf), .env_wr_region(be_wr_region), .env_wr_addr(be_wr_addr),
    .env_wr_data(be_wr_data));

  ple_cse_top #(.N_CU(N_CU), .N_PT(N_PT), .PACK_VCC_CELL(N_PT <= 16384)) u_dut (
    .clk, .rst_n,
    .s_axil_awaddr, .s_axil_awvalid, .s_axil_awready, .s_axil_wdata, .s_axil_wstrb, .s_axil_wvalid, .s_axil_wready,
    .s_axil_bresp, .s_axil_bvalid, .s_axil_bready, .s_axil_araddr, .s_axil_arvalid, .s_axil_arready,
    .s_axil_rdata, .s_axil_rresp, .s_axil_rvalid, .s_axil_rready, .irq,
    .env_wr_en(be_wr_en), .env_wr_buf(be_wr_buf), .env_wr_region(env_region_e'(be_wr_region)),
    .env_wr_addr(be_wr_addr), .env_wr_data(be_wr_data));

  int errs = 0;
  task automatic check(input string what, input longint rtl, input longint gold);
    if (rtl != gold) begin
      if (errs < 30) $display("ERROR %s rtl=%0d expected=%0d", what, rtl, gold);
      errs++;
    end
  endtask

  task automatic axw(input logic [11:0] a, input logic [31:0] d);
    @(negedge clk);
    s_axil_awaddr = a; s_axil_wdata = d; s_axil_wstrb = 4'hF; s_axil_awvalid = 1; s_axil_wvalid = 1;
    do @(posedge clk); while (!(s_axil_awready && s_axil_wready));
    @(negedge clk);
    s_axil_awvalid = 0; s_axil_wvalid = 0; s_axil_bready = 1;
    do @(posedge clk); while (!s_axil_bvalid);
    @(negedge clk);
    s_axil_bready = 0;
  endtask
  task automatic axr(input logic [11:0] a, output logic [31:0] d);
    @(negedge clk);
    s_axil_araddr = a; s_axil_arvalid = 1;
    do @(posedge clk); while (!s_axil_arready);
    @(negedge clk);
    s_axil_arvalid = 0; s_axil_rready = 1;
    do @(posedge clk); while (!s_axil_rvalid);
    d = s_axil_rdata;
    @(negedge clk);
    s_axil_rready = 0;
  endtask
  function automatic logic [31:0] pair(input shortint a, input shortint b);
    return {b, a};
  endfunction

  // ---------------- point stream (one point per cycle) ----------------
  logic [31:0] win [0:700000];
  logic [31:0] meta [0:3];
  int widx = 0, npts = 0;
  always @(posedge clk) begin
    if (be_ptv && be_ptr) widx <= widx + 3;
    if (be_pt2v && be_pt2r) widx <= widx + 6;
    if (be_pt4v && be_pt4r) widx <= widx + 12;
  end
  always_comb begin
    be_ptv  = !pair_in && !quad_in && (widx < 3 * npts) && be_busy;
    be_pt   = {win[widx + 2], win[widx + 1], win[widx]};
    be_pt2v = pair_in && !quad_in && (widx < 3 * npts) && be_busy;
    be_pt4v = quad_in && (widx < 3 * npts) && be_busy;
    for (int qq = 0; qq < 12; ++qq) be_pt4[32*qq +: 32] = win[widx + qq];
    be_pt2  = {win[widx + 5], win[widx + 4], win[widx + 3], win[widx + 2], win[widx + 1], win[widx]};
  end

  longint cyc = 0, t_begin, t_end, last_plan_drained;
  longint concurrent_cycles = 0;
  longint dir_waits = 0, cell_waits = 0, pt_waits = 0;
  bit plan_active = 0, plan_buffer;
  always @(posedge clk) cyc <= cyc + 1;
  always @(posedge clk) begin
    if (be_busy && plan_active) begin
      assert (be_wbuf != plan_buffer) else $fatal(1, "overlap is using the same environment buffer");
      concurrent_cycles <= concurrent_cycles + 1;
    end
  end
  always @(posedge clk) begin
    if (rst_n) begin
      dir_waits <= dir_waits + longint'($countones(u_dut.u_cse.cu_dir_req & ~u_dut.u_cse.cu_dir_grant));
      cell_waits <= cell_waits + longint'($countones(u_dut.u_cse.cu_cell_req & ~u_dut.u_cse.cu_cell_grant));
      pt_waits <= pt_waits + longint'($countones(u_dut.u_cse.cu_pt_req & ~u_dut.u_cse.cu_pt_grant));
      if (be_wr_en) begin
        assert ((u_dut.u_cse.cu_dir_grant & ~(u_dut.u_cse.cu_dir_buf ^ {N_CU{be_wr_buf}})) == '0)
          else $fatal(1, "DIR granted in the environment buffer being built");
        assert ((u_dut.u_cse.cu_cell_grant & ~(u_dut.u_cse.cu_cell_buf ^ {N_CU{be_wr_buf}})) == '0)
          else $fatal(1, "CELL granted in the environment buffer being built");
        assert ((u_dut.u_cse.cu_pt_grant & ~(u_dut.u_cse.cu_pt_buf ^ {N_CU{be_wr_buf}})) == '0)
          else $fatal(1, "PTS granted in the environment buffer being built");
      end
    end
  end
  int fixed_seed = -1;
  string key;
  int stride = 1;
  int overlap = 0, first = -1, last = -1, iters = 3000, nprob = 0, plist[16];
  int st[8], sh[7];
  shortint sg[14], path[448];
  string vec;
  longint total_build = 0, total_plan = 0, total_raw = 0, total_edges = 0, total_iters = 0, total_queries = 0;
  longint ph[5] = '{0, 0, 0, 0, 0};
  int solved = 0, nrun = 0;
  int b_kept[int], b_cells[int], b_cyc[int], b_raw[int];

  int hash_points[NB], hash_compares[NB], fifo_full[NB], fifo_stall[NB];
  int stage_stall, input_stall;
  always @(posedge clk) begin
    if (!rst_n || be_start) begin
      hash_points <= '{default: 0};
      hash_compares <= '{default: 0};
      fifo_full <= '{default: 0};
      fifo_stall <= '{default: 0};
      stage_stall <= 0;
      input_stall <= 0;
    end else if (u_be.run) begin
      for (int bank = 0; bank < NB; ++bank) begin
        if (u_be.sa_acc) hash_points[bank] <= hash_points[bank] + int'(u_be.need[bank]);
        if (u_be.cmp_v[bank]) hash_compares[bank] <= hash_compares[bank] + 1;
        if (u_be.fcnt_v[4*bank +: 4] == 8) fifo_full[bank] <= fifo_full[bank] + 1;
        if (u_be.sa_valid && int'(u_be.fcnt_v[4*bank +: 4]) + int'(u_be.need[bank]) > 8)
          fifo_stall[bank] <= fifo_stall[bank] + 1;
      end
      if (u_be.sa_valid && !u_be.room) stage_stall <= stage_stall + 1;
      if (be_pt2v && !be_pt2r && !u_be.sa_in_ready) input_stall <= input_stall + 1;
    end
  end

  function automatic int prob_of(input int p);
    return (first >= 0) ? first + p * stride : plist[p];
  endfunction

  // raw cloud + expected counts of problem pi -> win / meta
  task automatic load_problem(input int pi);
    string d;
    if (first >= 0) begin
      npts = sys_load(pi);
      for (int k = 0; k < 3 * npts; ++k) win[k] = sys_word(k);
      meta[0] = npts; meta[1] = sys_golden_valid(); meta[2] = sys_golden_pts(); meta[3] = sys_golden_cells();
    end else begin
      d = $sformatf("%s/p%0d", vec, pi);
      $readmemh({d, "/meta.hex"}, meta);
      npts = int'(meta[0]);
      $readmemh({d, "/points_in.hex"}, win, 0, 3 * npts - 1);
    end
  endtask

  task automatic build_problem(input int pi, input int b);
    @(negedge clk); widx = 0; be_n = meta[0]; be_wbuf = b[0]; be_start = 1; @(negedge clk); be_start = 0;
    wait (be_done); @(negedge clk);
    check($sformatf("p%0d build status", pi), be_status, 0);
    check($sformatf("p%0d build kept", pi), be_kept, meta[2]);
    check($sformatf("p%0d build cells", pi), be_cells, meta[3]);
    if (NB == 2 && pair_in) begin
      check("hash compare total", hash_compares[0] + hash_compares[1], be_probes);
      check("hash accepted total", hash_points[0] + hash_points[1], int'(be_n - be_culled));
      $display("TB_SYS_HASH,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
               pi, be_n, be_cycles, u_be.cyc_filter, hash_points[0], hash_points[1],
               hash_compares[0], hash_compares[1], fifo_full[0], fifo_full[1],
               fifo_stall[0], fifo_stall[1], stage_stall, input_stall);
    end
    b_kept[pi] = be_kept; b_cells[pi] = be_cells; b_cyc[pi] = be_cycles; b_raw[pi] = int'(meta[0]);
    ph[0] += u_be.cyc_clear; ph[1] += u_be.cyc_filter; ph[2] += u_be.cyc_prefix; ph[3] += u_be.cyc_scatter;
    ph[4] += u_be.cyc_tail;
  endtask

  // Use a persistent worker for overlap; Verilator 5.032 can crash when the
  // per-problem fork/join resumes these timing tasks.
  bit build_pending = 0;
  int next_build_problem, next_build_buffer;
  initial forever begin
    wait (build_pending);
    build_problem(next_build_problem, next_build_buffer);
    build_pending = 0;
  end

  // plan on buffer b with the golden run in st / sg / sh / path, compare everything
  task automatic plan_problem(input int pi, input int b);
    logic [31:0] v, pcyc, nq;
    for (int k = 0; k < 4; ++k) begin
      axw(12'h040 + 12'(4 * k), k < 3 ? pair(sg[2*k], sg[2*k+1]) : {16'd0, sg[6]});
      axw(12'h050 + 12'(4 * k), k < 3 ? pair(sg[7+2*k], sg[7+2*k+1]) : {16'd0, sg[13]});
    end
    for (int j = 0; j < 7; ++j) axw(12'h060 + 12'(4 * j), sh[j]);
    axw(12'h028, iters);
    axw(12'h010, 32'hC | b);                              // MODE: dd + balance, env_buf = b
    plan_buffer = b[0];
    plan_active = 1;
    axw(12'h000, 32'h5);                                  // start + irq enable
    while (!irq) @(negedge clk);
    while (!u_dut.cse_idle) @(negedge clk);               // CSE drained: the buffer is free again
    plan_active = 0;
    last_plan_drained = cyc;
    axr(12'h004, v); check("result", v[7:4], st[0]);
    axr(12'h080, v); check("iterations", v, st[1]);
    axr(12'h084, v); check("size_start", v[15:0], st[2]); check("size_goal", v[31:16], st[3]);
    axr(12'h088, v); check("path_len", v, st[7]);
    axr(12'h0C4, v); check("edges", v, st[5]);
    axr(12'h0D8, v); check("dd_rejects", v, st[4]);
    axr(12'h0DC, v); check("nn_queries", v, st[6]);
    axr(12'h0C0, pcyc);
    axr(12'h0CC, nq);
    for (int i = 0; i < st[7]; ++i)
      for (int k = 0; k < 4; ++k) begin
        axr(12'h400 + 12'(16 * i + 4 * k), v);
        check($sformatf("path[%0d] word %0d", i, k), v,
              k < 3 ? pair(path[i*7+2*k], path[i*7+2*k+1]) : {16'd0, path[i*7+6]});
      end
    axw(12'h008, 32'h1);
    total_build += b_cyc[pi]; total_plan += pcyc; total_raw += b_raw[pi]; total_edges += st[5];
    total_iters += st[1]; total_queries += nq; solved += int'(st[0] == 0); nrun++;
    $display("TB_SYS p%0d buf%0d: raw=%0d build kept=%0d cells=%0d cycles=%0d | plan result=%0d iters=%0d edges=%0d queries=%0d path=%0d cycles=%0d errs=%0d",
             pi, b, b_raw[pi], b_kept[pi], b_cells[pi], b_cyc[pi], st[0], st[1], st[5], nq, st[7], pcyc, errs);
  endtask

  initial begin
    void'($value$plusargs("iters=%d", iters));
    void'($value$plusargs("seed=%d", fixed_seed));     // +seed=N: same seed for every problem (default: problem index)
    void'($value$plusargs("overlap=%d", overlap));
    pair_in = $test$plusargs("pair");
    quad_in = $test$plusargs("quad");                  // +quad: four points per beat (needs LN = 4)                     // +pair: two points per beat into the build engine     // +overlap=1: build problem n+1 while planning problem n
    if (!$value$plusargs("vec=%s", vec)) vec = "hw/vectors_v0";
    for (int k = 0; k < 16; ++k) begin
      key = $sformatf("p%0d=%%d", k);
      if ($value$plusargs(key, plist[k])) nprob = k + 1; else break;
    end
    // all-problem mode: +first=<i> +last=<j> (clouds and golden counts from the C model through DPI)
    void'($value$plusargs("stride=%d", stride));       // +stride=s: every s-th problem from first to last
    if ($value$plusargs("first=%d", first) && $value$plusargs("last=%d", last)) nprob = (last - first) / stride + 1;
    else if (nprob == 0) begin plist[0] = 0; nprob = 1; end
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    repeat (3) @(posedge clk);

    t_begin = cyc;
    load_problem(prob_of(0));
    build_problem(prob_of(0), 0);
    for (int p = 0; p < nprob; ++p) begin
      int b, pi, sd;
      b = p % 2;
      pi = prob_of(p);
      sd = (fixed_seed >= 0) ? fixed_seed : (first >= 0) ? pi : p;
      // golden first (zero time; the C model's globals are not touched while the RTL runs)
      if (p + 1 < nprob && overlap) load_problem(prob_of(p + 1));
      if (fx_ref_env_load(pi, 0) < 0) $fatal(1, "golden environment build failed");
      void'(fx_ref_solve(pi, sd, iters, 1 << 24, st, sg, sh, path));
      if (p + 1 < nprob && overlap) begin
        next_build_problem = prob_of(p + 1);
        next_build_buffer = (p + 1) % 2;
        build_pending = 1;
        plan_problem(pi, b);
        wait (!build_pending);
      end else begin
        plan_problem(pi, b);
        if (p + 1 < nprob) begin load_problem(prob_of(p + 1)); build_problem(prob_of(p + 1), (p + 1) % 2); end
      end
    end
    t_end = cyc;
    if (overlap) begin
      $display("TB_SYS_OVERLAP problems=%0d wall_cycles=%0d -> %0.0f cycles/problem (build+plan sum %0.0f)",
               nrun, t_end - t_begin, real'(t_end - t_begin) / nrun, real'(total_build + total_plan) / nrun);
      $display("TB_SYS_OVERLAP_DRAIN problems=%0d wall_cycles=%0d concurrent_cycles=%0d",
               nrun, last_plan_drained - t_begin, concurrent_cycles);
      $display("TB_SYS_SHARED_WAIT dir=%0d cell=%0d pts=%0d", dir_waits, cell_waits, pt_waits);
    end
    $display("TB_SYS_PHASE avg build phases: clear %0.0f filter %0.0f prefix %0.0f scatter %0.0f tail %0.0f",
             real'(ph[0]) / nrun, real'(ph[1]) / nrun, real'(ph[2]) / nrun, real'(ph[3]) / nrun, real'(ph[4]) / nrun);
    $display("TB_SYS N_CU=%0d problems=%0d solved=%0d build_cycles=%0d plan_cycles=%0d errors=%0d -> %s",
             N_CU, nrun, solved, total_build, total_plan, errs, errs == 0 ? "PASS" : "FAIL");
    $display("TB_SYS_AVG build: %0.2f cycles/raw point, %0.0f cycles/problem | plan: %0.0f cycles/problem, %0.0f cycles/edge, %0.0f cycles/iteration, %0.1f cycles/query",
             real'(total_build) / real'(total_raw), real'(total_build) / nrun, real'(total_plan) / nrun,
             real'(total_plan) / real'(total_edges), real'(total_plan) / real'(total_iters), real'(total_plan) / real'(total_queries));
    $finish;
  end
endmodule
