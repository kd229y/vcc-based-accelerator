// ple_cse_build_top system test: raw point cloud -> build_engine_v0 -> environment buffer -> PLE + 4-CU CSE.
// Every build is compared word by word with the golden fx_env_build (HDR, DIR, CELL with the engine's outward AABB
// rounding, PTS offsets) and every plan with golden fx_solve (status, iterations, tree sizes, edges, DD rejects,
// NN queries, path). The build interlock is tested with directed starts.
//   +pfirst=<i> +plast=<j> +pstep=<k>  problems (default the 14 problems of tb_core)   +seed=<s> (0)
//   +iters=<max> (3000)  +flat=1  +overlap=1 (build problem n+1 while planning n, alternating buffers)
//   +rate=<points per 100 cycles> (default 200: two points per beat, the engine's limit; <= 100: one point per beat)
//   +interlock=0 skips the directed interlock test   +capacity=0 skips the capacity / INVALID builds
//   +noplan=1 builds only (rate sweeps)   +samples=<n> points per primitive (default 10000; point-count sweep)
//   +DEFINE MEMPROBE: per-memory access counters (tb/sys_mem_probe.sv), +trace=<prefix> dumps access traces
// The default list ends with problem 535 (9672 kept points: PTS bank 1) so that it is built into buffer 1.
// One SYS line per problem; last line TB_SYS ... errors=<n>.
`timescale 1ns/1ps
module tb_sys_v2;
  import ple_pkg::*;
  import ple_cse_pkg::*;

  import "DPI-C" function int fx_ref_env_load(input int i, input int flat);
  import "DPI-C" function int fx_ref_env_word(input int region, input int addr, input int w);
  import "DPI-C" function int fx_ref_env_status();
  import "DPI-C" function int fx_ref_raw_n();
  import "DPI-C" function int fx_ref_raw_word(input int i, input int k);
  import "DPI-C" function int fx_ref_prob_valid(input int i);
  import "DPI-C" function void fx_ref_raw_put(input int i, input int xb, input int yb, input int zb);
  import "DPI-C" function int fx_ref_env_custom(input int n);
  import "DPI-C" function void fx_ref_set_samples(input int n);
  import "DPI-C" function int fx_ref_solve(input int i, input int seed, input int max_iter, input int range_h, output int stats[8],
                                           output shortint sg[14], output int shift[7], output shortint path[448]);

  localparam int N_PT = 10240, N_CELL = 1024, MAXRAW = 1100000;
  localparam int RANGE = 1 << 24;

  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;
  longint unsigned cyc = 0;
  always @(posedge clk) cyc <= cyc + 1;

  // ---------------------------------------------------------------- DUT
  logic [11:0] s_axil_awaddr = '0, s_axil_araddr = '0;
  logic s_axil_awvalid = 0, s_axil_awready, s_axil_wvalid = 0, s_axil_wready, s_axil_bvalid, s_axil_bready = 0;
  logic [31:0] s_axil_wdata = '0, s_axil_rdata;
  logic [3:0] s_axil_wstrb = '0;
  logic [1:0] s_axil_bresp, s_axil_rresp;
  logic s_axil_arvalid = 0, s_axil_arready, s_axil_rvalid, s_axil_rready = 0, irq;
  logic build_start = 0, build_wbuf = 0, build_owns, build_buf, build_pending, build_done, plan_rejected, build_rejected;
  logic [31:0] build_npoints = '0;
  logic [3:0] build_status;
  logic [15:0] build_kept;
  logic [12:0] build_ncells;
  logic [31:0] build_culled, build_probes, build_cycles, build_cyc_clear, build_cyc_filter, build_cyc_prefix,
               build_cyc_scatter, build_cyc_tail;
  logic w_valid = 0, w_ready, pt_valid = 0, pt_ready, pt2_valid = 0, pt2_ready;
  logic [31:0] w_data = '0;
  logic [95:0] pt_data = '0;
  logic [191:0] pt2_data = '0;

  ple_cse_build_top #(.N_PT(N_PT), .N_CELL(N_CELL)) dut (.*);
`ifdef MEMPROBE
  sys_mem_probe probe (.clk);
`endif

  int errs = 0;
  task automatic check(input string what, input longint rtl, input longint gold);
    if (rtl != gold) begin
      if (errs < 30) $display("ERROR %s rtl=%0d expected=%0d", what, rtl, gold);
      errs++;
    end
  endtask

  // ---------------------------------------------------------------- AXI-Lite host tasks
  task automatic axw(input logic [11:0] a, input logic [31:0] d);
    @(negedge clk);
    s_axil_awaddr = a; s_axil_wdata = d; s_axil_wstrb = 4'hF;
    s_axil_awvalid = 1; s_axil_wvalid = 1;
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

  // ---------------------------------------------------------------- golden data of one problem
  typedef struct {
    int prob, nraw, env_status, st[8], sh[7];
    shortint sg[14], path[448];
  } gold_t;
  int unsigned raw[MAXRAW * 3];

  // loads problem p into the golden model, keeps its raw cloud and its plan result
  task automatic gold_load(input int p, input int seed, input int iters, input int flat, output gold_t g);
    void'(fx_ref_env_load(p, flat));
    g.prob = p;
    g.nraw = fx_ref_raw_n();
    g.env_status = fx_ref_env_status();
    if (g.nraw > MAXRAW) $fatal(1, "TB_SYS problem %0d has %0d raw points (> %0d)", p, g.nraw, MAXRAW);
    for (int i = 0; i < g.nraw; ++i)
      for (int k = 0; k < 3; ++k) raw[3 * i + k] = fx_ref_raw_word(i, k);
    begin
      int st[8], sh[7];
      shortint sg[14], path[448];
      void'(fx_ref_solve(p, seed, iters, RANGE, st, sg, sh, path));
      g.st = st; g.sh = sh; g.sg = sg; g.path = path;
    end
  endtask

  // ---------------------------------------------------------------- build: request + point stream at a given rate
  int rate = 200;                                          // points per 100 cycles
  task automatic build(input gold_t g, input bit b, output longint unsigned t_req);
    int credit = 0, i = 0;
    @(negedge clk);
    build_npoints = 32'(g.nraw); build_wbuf = b; build_start = 1;
    t_req = cyc;
    @(negedge clk);
    build_start = 0;
    while (i < g.nraw) begin
      if (rate > 100) begin                                // two points per beat
        pt2_valid = 1;
        pt2_data = {raw[3*(i+1)+2], raw[3*(i+1)+1], raw[3*(i+1)], raw[3*i+2], raw[3*i+1], raw[3*i]};
        do @(posedge clk); while (!pt2_ready);
        @(negedge clk);
        pt2_valid = 0;
        i += 2;
        credit -= 200;
        while (credit < 0 && rate < 200) begin credit += rate; @(negedge clk); end
      end else begin                                       // one point per beat, valid every 100/rate cycles
        credit += rate;
        if (credit >= 100) begin
          pt_valid = 1;
          pt_data = {raw[3*i+2], raw[3*i+1], raw[3*i]};
          do @(posedge clk); while (!pt_ready);
          @(negedge clk);
          pt_valid = 0;
          i++;
          credit -= 100;
        end else @(negedge clk);
      end
    end
  endtask

  task automatic wait_build(input string what);
    int w = 0;
    while (!build_done) begin
      @(posedge clk); w++;
      if (w > 20000000) $fatal(1, "TB_SYS %s: build did not finish", what);
    end
    @(negedge clk);
  endtask

  // ---------------------------------------------------------------- environment compare (buffer b vs golden)
  function automatic logic [127:0] gold_word(input int region, input int a);
    return {32'(fx_ref_env_word(region, a, 3)), 32'(fx_ref_env_word(region, a, 2)),
            32'(fx_ref_env_word(region, a, 1)), 32'(fx_ref_env_word(region, a, 0))};
  endfunction
  function automatic logic [127:0] round_box(input logic [127:0] c);      // engine: lo & ~7, hi | 7
    logic [127:0] r = c;
    for (int a = 0; a < 3; ++a) begin
      r[26 + 11 * a +: 3] = 3'b000;
      r[59 + 11 * a +: 3] = 3'b111;
    end
    return r;
  endfunction
  function automatic logic [15:0] rd_dir(input bit b, input int i);
    logic [11:0] m = b ? dut.u_env_mem.g_buf[1].g_cp[0].u_dir.mem[i] : dut.u_env_mem.g_buf[0].g_cp[0].u_dir.mem[i];
    return {m[11], 3'd0, m[10] ? 12'hfff : {2'd0, m[9:0]}};
  endfunction
  function automatic logic [91:0] rd_cell(input bit b, input int i);
    return b ? dut.u_env_mem.g_buf[1].g_cp[0].u_cell.mem[i] : dut.u_env_mem.g_buf[0].g_cp[0].u_cell.mem[i];
  endfunction
  function automatic logic [32:0] rd_pt(input bit b, input int i);
    if (i < 8192) return b ? dut.u_env_mem.g_buf[1].g_cp[0].u_pt0.mem[i] : dut.u_env_mem.g_buf[0].g_cp[0].u_pt0.mem[i];
    return b ? dut.u_env_mem.g_buf[1].g_cp[0].g_pt1.u_pt1.mem[i - 8192] : dut.u_env_mem.g_buf[0].g_cp[0].g_pt1.u_pt1.mem[i - 8192];
  endfunction
  function automatic logic [31:0] rd_hdr(input bit b, input int i);
    return b ? dut.u_env_mem.g_buf[1].hdr[i] : dut.u_env_mem.g_buf[0].hdr[i];
  endfunction

  task automatic check_env(input gold_t g, input bit b);
    int np = fx_ref_env_word(0, 1, 0), nc = fx_ref_env_word(0, 2, 0), e0 = errs;
    check($sformatf("p%0d build status", g.prob), build_status, g.env_status);
    if (g.env_status != 0) return;
    check($sformatf("p%0d kept", g.prob), build_kept, np);
    check($sformatf("p%0d ncells", g.prob), build_ncells, nc);
    for (int k = 0; k < HDR_WORDS; ++k) check($sformatf("p%0d HDR[%0d]", g.prob, k), rd_hdr(b, k), fx_ref_env_word(0, k, 0));
    for (int i = 0; i < ENV_NCELL && errs - e0 < 10; ++i)
      check($sformatf("p%0d DIR[%0d]", g.prob, i), rd_dir(b, i), fx_ref_env_word(1, i, 0) & 32'hffff);
    for (int i = 0; i < nc && errs - e0 < 10; ++i)
      if (128'(rd_cell(b, i)) != round_box(gold_word(2, i))) begin
        if (errs < 30) $display("ERROR p%0d CELL[%0d] rtl=%h expected=%h", g.prob, i, rd_cell(b, i), round_box(gold_word(2, i)));
        errs++;
      end
    for (int i = 0; i < np && errs - e0 < 10; ++i) begin
      int xy = fx_ref_env_word(3, i, 0), z = fx_ref_env_word(3, i, 1);
      check($sformatf("p%0d PTS[%0d]", g.prob, i), rd_pt(b, i), {z[10:0], xy[26:16], xy[10:0]});
    end
  endtask

  // ---------------------------------------------------------------- plan
  int iters = 3000, flat = 0;
  task automatic program_plan(input gold_t g, input bit b);
    axw(12'h010, {28'd0, 1'b1, 1'b1, 1'(flat), b});         // MODE: balance, dd, flat, env_buf
    for (int k = 0; k < 4; ++k) begin
      axw(12'h040 + 12'(4 * k), k < 3 ? pair(g.sg[2*k], g.sg[2*k+1]) : {16'd0, g.sg[6]});
      axw(12'h050 + 12'(4 * k), k < 3 ? pair(g.sg[7+2*k], g.sg[7+2*k+1]) : {16'd0, g.sg[13]});
    end
    for (int j = 0; j < 7; ++j) axw(12'h060 + 12'(4 * j), g.sh[j]);
    axw(12'h028, iters);
    axw(12'h008, 32'd1);                                    // clear a pending IRQ
    axw(12'h000, 32'h5);                                    // start, irq enable
  endtask

  task automatic wait_plan(input string what);
    int w = 0;
    while (!irq) begin
      @(negedge clk); w++;
      if (w > 50000000) $fatal(1, "TB_SYS %s: no interrupt", what);
    end
  endtask

  task automatic check_plan(input gold_t g, output int plan_cyc);
    logic [31:0] v;
    axr(12'h004, v); check($sformatf("p%0d result", g.prob), v[7:4], g.st[0]);
    axr(12'h080, v); check($sformatf("p%0d iterations", g.prob), v, g.st[1]);
    axr(12'h084, v); check($sformatf("p%0d size_start", g.prob), v[15:0], g.st[2]);
    check($sformatf("p%0d size_goal", g.prob), v[31:16], g.st[3]);
    axr(12'h088, v); check($sformatf("p%0d path_len", g.prob), v, g.st[7]);
    axr(12'h0C4, v); check($sformatf("p%0d edges", g.prob), v, g.st[5]);
    axr(12'h0D8, v); check($sformatf("p%0d dd_rejects", g.prob), v, g.st[4]);
    axr(12'h0DC, v); check($sformatf("p%0d nn_queries", g.prob), v, g.st[6]);
    for (int i = 0; i < g.st[7]; ++i)
      for (int k = 0; k < 4; ++k) begin
        axr(12'h400 + 12'(16 * i + 4 * k), v);
        check($sformatf("p%0d path[%0d] word %0d", g.prob, i, k), v,
              k < 3 ? pair(g.path[7*i+2*k], g.path[7*i+2*k+1]) : {16'd0, g.path[7*i+6]});
      end
    axr(12'h0C0, v); plan_cyc = int'(v);
    axw(12'h008, 32'd1);
  endtask

  // ---------------------------------------------------------------- directed interlock test
  task automatic interlock_test(input gold_t g0, input gold_t g1);
    logic [31:0] v;
    longint unsigned t;
    int pc;
    // planner on buffer 0 (env of g0 built there): a build request for buffer 0 waits for the run to end
    program_plan(g0, 1'b0);
    @(negedge clk);
    build_npoints = 32'(g0.nraw); build_wbuf = 1'b0; build_start = 1;
    @(negedge clk); build_start = 0;
    repeat (20) @(negedge clk);
    check("interlock: build waits while the planner uses its buffer", build_pending, 1);
    wait_plan("interlock run");
    check_plan(g0, pc);
    repeat (5) @(negedge clk);
    check("interlock: build starts once the planner is done", build_pending, 0);
    check("interlock: build owns buffer 0", build_owns && build_buf == 1'b0, 1);
    // buffer 0 is being built: a PLE start on buffer 0 is dropped and flagged
    axw(12'h010, {28'd0, 1'b1, 1'b1, 1'(flat), 1'b0});
    axw(12'h000, 32'h5);
    axr(12'h004, v);
    check("interlock: start on the buffer being built is dropped", v[0], 0);
    check("interlock: plan_rejected set", plan_rejected, 1);
    @(negedge clk);
    build_npoints = 32'(g0.nraw); build_wbuf = 1'b1; build_start = 1;
    @(negedge clk); build_start = 0;
    @(negedge clk);
    check("interlock: a build request while a build owns the engine is rejected", build_rejected, 1);
    check("interlock: the rejected request did not change the buffer", build_buf, 0);
    // finish that build with the real points (same cloud as g0), then a start on buffer 0 is accepted
    begin
      int credit = 0;
      for (int i = 0; i < g0.nraw; i += 2) begin
        pt2_valid = 1;
        pt2_data = {raw[3*(i+1)+2], raw[3*(i+1)+1], raw[3*(i+1)], raw[3*i+2], raw[3*i+1], raw[3*i]};
        do @(posedge clk); while (!pt2_ready);
        @(negedge clk);
        pt2_valid = 0;
      end
    end
    wait_build("interlock build");
    check_env(g0, 1'b0);
    t = cyc;
    program_plan(g0, 1'b0);
    @(negedge clk);
    check("interlock: plan_rejected cleared by an accepted start", plan_rejected, 0);
    wait_plan("interlock rerun");
    check_plan(g0, pc);
    $display("SYS interlock checked (pending build, dropped start, rerun) errors=%0d", errs);
  endtask


  // ---------------------------------------------------------------- capacity / INVALID builds (directed clouds)
  // fine-cell centre q = qc * 2048 + f * 512 + 256 (q = floor(world * 2^14) + 19497), one point per fine cell
  function automatic int unsigned qbits(input int q);     // binary32 bits of (q - 19497) / 2^14 (exact)
    int v = q - 19497, m, e = 0;
    if (v == 0) return 0;
    m = v < 0 ? -v : v;
    while ((m >> (e + 1)) != 0) e++;                      // m < 2^16: e = floor(log2 m)
    return {v < 0, 8'(e - 14 + 127), 23'((m << (23 - e)) & 32'h7f_ffff)};
  endfunction
  int ncust;
  task automatic cust_point(input int qx, input int qy, input int qz);
    raw[3 * ncust] = qbits(qx); raw[3 * ncust + 1] = qbits(qy); raw[3 * ncust + 2] = qbits(qz);
    fx_ref_raw_put(ncust, int'(raw[3 * ncust]), int'(raw[3 * ncust + 1]), int'(raw[3 * ncust + 2]));
    ncust++;
  endtask
  // n fine cells in query cells with x parity par (bank par), query cells 6..13 on every axis (inside the sphere)
  task automatic cust_fill(input int n, input int par);
    int k = 0;
    for (int cz = 6; cz <= 13 && k < n; ++cz)
      for (int cy = 6; cy <= 13 && k < n; ++cy)
        for (int cx = 6 + par; cx <= 13 && k < n; cx += 2)
          for (int f = 0; f < 64 && k < n; ++f) begin
            cust_point(cx * 2048 + (f % 4) * 512 + 256, cy * 2048 + ((f / 4) % 4) * 512 + 256, cz * 2048 + (f / 16) * 512 + 256);
            k++;
          end
  endtask
  // one point in each of n query cells with x parity par (the fine cell nearest the origin, inside the sphere)
  task automatic cust_cells(input int n, input int par);
    int k = 0;
    for (int cz = 0; cz < 20 && k < n; ++cz)
      for (int cy = 0; cy < 20 && k < n; ++cy)
        for (int cx = par; cx < 20 && k < n; cx += 2) begin
          int q[3], c[3];
          longint nrm = 0;
          c = '{cx, cy, cz};
          for (int a = 0; a < 3; ++a) begin
            int best = 0;
            for (int f = 1; f < 4; ++f)
              if ((c[a] * 2048 + f * 512 + 256 - 19497) ** 2 < (c[a] * 2048 + best * 512 + 256 - 19497) ** 2) best = f;
            q[a] = c[a] * 2048 + best * 512 + 256;
            nrm += longint'(q[a] - 19497) * longint'(q[a] - 19497);
          end
          if (nrm < longint'(19000) * 19000) begin cust_point(q[0], q[1], q[2]); k++; end
        end
    if (k < n) $fatal(1, "TB_SYS cust_cells: only %0d query cells of parity %0d inside the sphere", k, par);
  endtask
  task automatic cap_case(input string name, input int expect_status);
    gold_t g;
    longint unsigned t;
    g.prob = -1;
    g.nraw = ncust;
    g.env_status = fx_ref_env_custom(ncust);
    check($sformatf("capacity case %s: golden status", name), g.env_status, expect_status);
    build(g, 1'b1, t);
    wait_build(name);
    check_env(g, 1'b1);
    $display("SYS capacity %s raw=%0d golden_status=%0d build_status=%0d kept=%0d cells=%0d errors=%0d", name, ncust,
             g.env_status, build_status, build_kept, build_ncells, errs);
  endtask
  task automatic capacity_test();
    ncust = 0; cust_fill(5632, 0);                          cap_case("bank0_5632", 0);
    ncust = 0; cust_fill(5633, 0);                          cap_case("bank0_5633", 4);
    ncust = 0; cust_fill(5120, 0); cust_fill(5120, 1);      cap_case("total_10240", 0);
    ncust = 0; cust_fill(5121, 0); cust_fill(5120, 1);      cap_case("total_10241", 4);
    ncust = 0; cust_cells(512, 0); cust_cells(512, 1);      cap_case("cells_1024", 0);
    ncust = 0; cust_cells(513, 0); cust_cells(512, 1);      cap_case("cells_1025", 4);
    ncust = 0; cust_fill(100, 0);
    raw[3 * 50] = 32'h7fc0_0000;                            // NaN x of point 50
    fx_ref_raw_put(50, int'(raw[150]), int'(raw[151]), int'(raw[152]));
    cap_case("nan", 5);
    check("build_rejected cleared by accepted requests", build_rejected, 0);
  endtask

  // ---------------------------------------------------------------- main
  initial begin
    int plist[15] = '{1, 40, 100, 160, 210, 260, 320, 380, 410, 470, 530, 600, 650, 690, 535};
    int probs[$];
    int pfirst, plast, pstep = 1, seed = 0, overlap = 0, interlock = 1, capacity = 1, runs = 0, solved = 0;
    int noplan = 0, samples = 10000;
    longint unsigned t_prev;
    longint unsigned t0, t_all0, tb_req, t_done;
    gold_t g, gn;
    void'($value$plusargs("seed=%d", seed));
    void'($value$plusargs("iters=%d", iters));
    void'($value$plusargs("flat=%d", flat));
    void'($value$plusargs("overlap=%d", overlap));
    void'($value$plusargs("rate=%d", rate));
    void'($value$plusargs("interlock=%d", interlock));
    void'($value$plusargs("capacity=%d", capacity));
    void'($value$plusargs("noplan=%d", noplan));
    if ($value$plusargs("samples=%d", samples)) fx_ref_set_samples(samples);
    void'($value$plusargs("pstep=%d", pstep));
    if ($value$plusargs("pfirst=%d", pfirst) && $value$plusargs("plast=%d", plast)) begin
      for (int p = pfirst; p <= plast; p += pstep) if (fx_ref_prob_valid(p) != 0) probs.push_back(p);
    end else foreach (plist[k]) if (fx_ref_prob_valid(plist[k]) != 0) probs.push_back(plist[k]);
    repeat (5) @(negedge clk);
    rst_n = 1;
    repeat (5) @(negedge clk);

    t_all0 = cyc;
    if (overlap == 0) begin
      foreach (probs[n]) begin
        bit b;
        int pc;
        b = 1'(n);
        gold_load(probs[n], seed, iters, flat, g);
`ifdef MEMPROBE
        probe.scene_begin(g.prob);
`endif
        t0 = cyc;
        build(g, b, tb_req);
        wait_build($sformatf("p%0d", g.prob));
        check_env(g, b);
        if (g.env_status != 0 || noplan != 0) begin
          $display("SYS prob=%0d seed=%0d buf=%0d raw=%0d kept=%0d cells=%0d build=%0d clear=%0d filter=%0d prefix=%0d scatter=%0d tail=%0d build_status=%0d rate=%0d samples=%0d (no plan) errors=%0d",
                   g.prob, seed, b, g.nraw, build_kept, build_ncells, build_cycles, build_cyc_clear, build_cyc_filter,
                   build_cyc_prefix, build_cyc_scatter, build_cyc_tail, build_status, rate, samples, errs);
`ifdef MEMPROBE
          probe.scene_end(g.prob);
`endif
          continue;
        end
        program_plan(g, b);
        wait_plan($sformatf("p%0d", g.prob));
        t_done = cyc;
        check_plan(g, pc);
        runs++; solved += int'(g.st[0] == 0);
`ifdef MEMPROBE
        probe.scene_end(g.prob);
`endif
        $display("SYS prob=%0d seed=%0d buf=%0d raw=%0d kept=%0d cells=%0d build=%0d clear=%0d filter=%0d prefix=%0d scatter=%0d tail=%0d plan=%0d status=%0d iterations=%0d scene=%0d errors=%0d",
                 g.prob, seed, b, g.nraw, build_kept, build_ncells, build_cycles, build_cyc_clear, build_cyc_filter,
                 build_cyc_prefix, build_cyc_scatter, build_cyc_tail, pc, g.st[0], g.st[1], t_done - t0, errs);
        $display("SYS2 prob=%0d seed=%0d rate=%0d nodes=%0d edges=%0d dd=%0d nn=%0d path=%0d", g.prob, seed, rate,
                 g.st[2] + g.st[3], g.st[5], g.st[4], g.st[6], g.st[7]);
      end
    end else begin
      // overlap: plan n on buffer n%2 while building n+1 into the other buffer
      int pc;
      gold_t gl[$];
      foreach (probs[n]) begin gold_load(probs[n], seed, iters, flat, g); gl.push_back(g); end
      // the golden env of the problem under build must be loaded for check_env: reload per build
      gold_load(probs[0], seed, iters, flat, g);
      build(g, 1'b0, tb_req);
      wait_build("first");
      check_env(g, 1'b0);
      t_prev = cyc;
      foreach (probs[n]) begin
        bit b;
        int bc;
        b = 1'(n);
        bc = 0;
        program_plan(gl[n], b);
        if (n + 1 < probs.size()) begin
          gold_load(probs[n + 1], seed, iters, flat, gn);
          build(gn, !b, tb_req);
          wait_build($sformatf("p%0d", gn.prob));
          check_env(gn, !b);
          bc = int'(build_cycles);
        end
        wait_plan($sformatf("p%0d", gl[n].prob));
        t_done = cyc;
        check_plan(gl[n], pc);
        runs++; solved += int'(gl[n].st[0] == 0);
        $display("SYS overlap prob=%0d buf=%0d plan=%0d status=%0d iterations=%0d next_build=%0d interval=%0d rate=%0d errors=%0d",
                 gl[n].prob, b, pc, gl[n].st[0], gl[n].st[1], bc, t_done - t_prev, rate, errs);
        t_prev = t_done;
      end
    end
    $display("SYS total_cycles=%0d problems=%0d rate=%0d overlap=%0d", cyc - t_all0, probs.size(), rate, overlap);

    if (interlock != 0 && probs.size() >= 1) begin
      gold_t g0;
      gold_load(probs[0], seed, iters, flat, g0);
      build(g0, 1'b0, tb_req);
      wait_build("interlock setup");
      check_env(g0, 1'b0);
      interlock_test(g0, g0);
    end
    if (capacity != 0) capacity_test();
    $display("TB_SYS runs=%0d solved=%0d flat=%0d rate=%0d overlap=%0d errors=%0d", runs, solved, flat, rate, overlap, errs);
    $finish;
  end

endmodule
