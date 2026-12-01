module tb_cse_vcc_build;
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;

  localparam int MAXW = 200000;
  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst_n = 1'b0;

  string dir;
  logic [31:0] meta [0:13];
  logic [31:0] win [0:MAXW-1];
  logic [63:0] qv [0:4095];
  logic [0:0] qe [0:4095];

  logic build_start, build_ready;
  logic [31:0] build_npoints;
  logic point_word_valid, point_word_ready;
  logic [31:0] point_word_data;
  logic point_valid, point_ready;
  logic [95:0] point_data;
  logic build_busy, build_done, env_valid;
  logic [3:0] build_status;
  logic [VCC_PT_AW:0] env_kept;
  logic [VCC_CELL_AW:0] env_ncells;
  logic [31:0] build_culled, build_probes, build_cycles;
  logic [47:0] env_glo, env_ghi;

  logic q_valid, q_ready, q_kill_on_hit, q_env_buf;
  logic [TAG_W-1:0] q_tag, r_tag, k_tag;
  logic [USER_W-1:0] q_user, r_user;
  logic signed [COORD_W-1:0] q_cx, q_cy, q_cz;
  logic [RQ_W-1:0] q_r;
  logic r_valid, r_ready, k_valid, k_ready, k_all, cse_idle, cse_err;
  logic [1:0] r_status;

  cse_vcc_build_system dut (.*);

  int port1_dir_reads = 0, port1_cell_reads = 0, port1_pt_reads = 0;
  always @(posedge clk) if (rst_n) begin
    if (|dut.u_cse.u_cse.g_shared_env.g_two_reads.u_dir_rr.rsp_owner[1]) port1_dir_reads++;
    if (|dut.u_cse.u_cse.g_shared_env.g_two_reads.u_cell_rr.rsp_owner[1]) port1_cell_reads++;
    if (|dut.u_cse.u_cse.g_shared_env.g_two_reads.u_pt_rr.rsp_owner[1]) port1_pt_reads++;
  end

  task automatic run_query(input int i, inout int errors, inout int hits);
    status_e expected;
    int watchdog;
    begin
      expected = (build_status != 0) ? ST_ERROR : (qe[i][0] ? ST_HIT : ST_MISS);
      @(negedge clk);
      q_tag = TAG_W'(i);
      q_user = USER_W'(i);
      q_kill_on_hit = 1'b0;
      q_env_buf = 1'b0;
      // V2 PLE and VCC both use world-Q14 + 32768.  No origin shift is needed.
      q_cx = $signed({1'b0, qv[i][15:0]});
      q_cy = $signed({1'b0, qv[i][31:16]});
      q_cz = $signed({1'b0, qv[i][47:32]});
      // VCC query_engine adds point radius 41 and conversion epsilon 2 internally.
      // PLE/CSE receives an already-expanded radius, so reproduce the same 43 here.
      q_r = RQ_W'(qv[i][63:48]) + RQ_W'(43);
      q_valid = 1'b1;
      while (!q_ready) @(negedge clk);
      @(posedge clk);
      @(negedge clk);
      q_valid = 1'b0;

      watchdog = 0;
      while (!r_valid) begin
        @(negedge clk);
        watchdog++;
        if (watchdog > 100000) $fatal(1, "query %0d timeout", i);
      end
      if (r_tag != TAG_W'(i) || r_user != USER_W'(i) || r_status != expected) begin
        errors++;
        if (errors < 20)
          $display("QUERY MISMATCH %0d tag=%0d user=%0d status=%0d expected=%0d",
                   i, r_tag, r_user, r_status, expected);
      end
      if (r_status == ST_HIT) hits++;
      @(posedge clk);
    end
  endtask

  task automatic run_burst(input int nq, inout int errors);
    localparam int BURST_MAX = 32;
    int ids[BURST_MAX];
    bit seen[BURST_MAX];
    int target, sent, received, watchdog;
    target = 0;
    sent = 0;
    received = 0;
    watchdog = 0;
    for (int i = 0; i < BURST_MAX; ++i) seen[i] = 1'b0;
    for (int i = 0; i < nq && target < BURST_MAX; ++i)
      if ((qv[i][63:48] + 17'd43) <= R_MAX) begin
        ids[target] = i;
        target++;
      end
    while (received < target) begin
      @(negedge clk);
      if (sent < target) begin
        int i;
        i = ids[sent];
        q_valid = 1'b1;
        q_tag = TAG_W'(sent);
        q_user = USER_W'(16'h8000 + sent);
        q_kill_on_hit = 1'b0;
        q_env_buf = 1'b0;
        q_cx = $signed({1'b0, qv[i][15:0]});
        q_cy = $signed({1'b0, qv[i][31:16]});
        q_cz = $signed({1'b0, qv[i][47:32]});
        q_r = RQ_W'(qv[i][63:48]) + RQ_W'(43);
      end else q_valid = 1'b0;
      @(posedge clk);
      if (q_valid && q_ready) sent++;
      if (r_valid && r_ready) begin
        int id;
        id = int'(r_user) - 'h8000;
        if (id < 0 || id >= target) begin
          $display("BURST unexpected user=%0h", r_user);
          errors++;
        end else if (seen[id] || r_tag != TAG_W'(id) ||
                     r_status != (qe[ids[id]][0] ? ST_HIT : ST_MISS)) begin
          $display("BURST mismatch id=%0d tag=%0d status=%0d", id, r_tag, r_status);
          errors++;
        end else seen[id] = 1'b1;
        received++;
      end
      watchdog++;
      if (watchdog > 200000) $fatal(1, "burst query timeout");
    end
    @(negedge clk);
    q_valid = 1'b0;
    wait (cse_idle);
    $display("TB_CSE_VCC_BURST sent=%0d received=%0d errors=%0d", sent, received, errors);
  endtask

  initial begin
    int n, nq, widx, errors, hits, skipped;
    build_start = 1'b0; build_npoints = '0;
    point_word_valid = 1'b0; point_word_data = '0;
    point_valid = 1'b0; point_data = '0;
    q_valid = 1'b0; q_tag = '0; q_user = '0; q_kill_on_hit = 1'b0; q_env_buf = 1'b0;
    q_cx = '0; q_cy = '0; q_cz = '0; q_r = '0; r_ready = 1'b1;
    k_valid = 1'b0; k_all = 1'b0; k_tag = '0;
    errors = 0; hits = 0; skipped = 0;

    if (!$value$plusargs("dir=%s", dir)) $fatal(1, "+dir is required");
    $readmemh({dir, "/meta.hex"}, meta);
    n = meta[0];
    nq = meta[4];
    if (n != 0) $readmemh({dir, "/points_in.hex"}, win);
    $readmemh({dir, "/queries.hex"}, qv);
    $readmemh({dir, "/exp_query.hex"}, qe);

    repeat (5) @(posedge clk);
    rst_n = 1'b1;
    @(negedge clk);
    if (!build_ready) $fatal(1, "build_ready low while idle");
    build_npoints = n;
    build_start = 1'b1;
    #1;
    if (q_ready) $fatal(1, "query was not blocked in the build-start cycle");
    @(negedge clk);
    build_start = 1'b0;

    widx = 0;
    while (widx < 3*n) begin
      point_valid = 1'b1;
      point_data = {win[widx+2], win[widx+1], win[widx]};
      @(posedge clk);
      if (point_ready) widx += 3;
      @(negedge clk);
    end
    point_valid = 1'b0;

    while (!build_done) @(negedge clk);
    if (build_status != meta[1] || env_kept != meta[2] || env_ncells != meta[3]) begin
      $display("BUILD MISMATCH status=%0d/%0d kept=%0d/%0d cells=%0d/%0d",
               build_status, meta[1], env_kept, meta[2], env_ncells, meta[3]);
      errors++;
    end
    if (!env_valid && build_status == 0) begin
      $display("BUILD MISMATCH successful build did not set env_valid");
      errors++;
    end

    for (int i = 0; i < nq; ++i) begin
      // VCC vectors also contain 16-bit stress radii outside the PLE contract.
      if (((qv[i][63:48] + 17'd43) <= R_MAX)) run_query(i, errors, hits);
      else skipped++;
    end
    wait (cse_idle);
    if (build_status == 0) run_burst(nq, errors);
    if ((build_status == 0) && cse_err) begin $display("unexpected cse_err"); errors++; end
    if ((build_status != 0) && !cse_err) begin $display("failed build did not propagate cse_err"); errors++; end
    $display("TB_CSE_VCC_BUILD n=%0d kept=%0d cells=%0d queries=%0d skipped=%0d hits=%0d errors=%0d",
             n, env_kept, env_ncells, nq, skipped, hits, errors);
    $display("TB_CSE_VCC_DUAL port1_dir=%0d port1_cell=%0d port1_pt=%0d",
             port1_dir_reads, port1_cell_reads, port1_pt_reads);
    if (n == 12000 && (port1_dir_reads == 0 || port1_cell_reads == 0 || port1_pt_reads == 0))
      $fatal(1, "dual read port 1 was not exercised in dense scene");
    if (errors != 0) $fatal(1, "integrated VCC build/CSE test failed");
    $finish;
  end

  logic unused;
  assign unused = ^{point_word_ready, build_busy, build_culled, build_probes, build_cycles,
                    env_glo, env_ghi, k_ready};
endmodule
