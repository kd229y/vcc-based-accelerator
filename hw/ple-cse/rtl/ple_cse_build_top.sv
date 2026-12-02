// PLE + CSE (4 CUs) + build engine build_engine_v0 (hw/rtl, kd229y), double-buffered environment memory.
// docs/PLAN_SCENE_RT_MEMORY.md section 3: v1 coordinates (w_min = -19497, 20 query cells per axis), PTS as 11-bit
// offsets, one true dual-port copy per buffer shared by the 4 CUs through cse_mem_rr_arb2 (two reads per table
// per cycle), write-or-read port A (env_tdp_ram).
//
// Build control (ports; an AXI-Lite slave for the SoC is not part of this top):
//   build_start (pulse) with build_wbuf and build_npoints requests a build of buffer build_wbuf; it is ignored
//   while a build is pending or running (build_owns) and then sets build_rejected (sticky, cleared by the next
//   accepted request). Raw points come on one of the engine's three streams.
// Buffer interlock (rules of hw/rtl/vcc_v0_top.sv):
//   * a pending build of buffer b starts only when no planning run uses b (PLE busy or CSE not idle, MODE.env_buf = b)
//   * a PLE start (CTRL bit 0) while a build is pending or running on MODE.env_buf is dropped; plan_rejected is set
//     (sticky, cleared by the next accepted PLE start)
module ple_cse_build_top
  import ple_cse_pkg::*;
#(
    parameter int unsigned N_CU      = 4,
    parameter int unsigned Q_DEPTH   = 2,     // CSE input FIFO depth
    parameter int unsigned N_PT      = 10240, // points per environment buffer (build_engine_v0 capacity)
    parameter int unsigned N_CELL    = 1024,  // occupied query cells per buffer
    parameter int unsigned NB        = 2,     // build engine hash banks (2 or 4)
    parameter int unsigned HASH_AW   = 13,
    parameter int unsigned HASH_N    = 6144,
    parameter int unsigned BANK_MAX  = 5632
) (
    input  logic                      clk,
    input  logic                      rst_n,

    // PLE host interface (ple_top register map)
    input  logic [11:0]               s_axil_awaddr,
    input  logic                      s_axil_awvalid,
    output logic                      s_axil_awready,
    input  logic [31:0]               s_axil_wdata,
    input  logic [3:0]                s_axil_wstrb,
    input  logic                      s_axil_wvalid,
    output logic                      s_axil_wready,
    output logic [1:0]                s_axil_bresp,
    output logic                      s_axil_bvalid,
    input  logic                      s_axil_bready,
    input  logic [11:0]               s_axil_araddr,
    input  logic                      s_axil_arvalid,
    output logic                      s_axil_arready,
    output logic [31:0]               s_axil_rdata,
    output logic [1:0]                s_axil_rresp,
    output logic                      s_axil_rvalid,
    input  logic                      s_axil_rready,
    output logic                      irq,

    // build control and status
    input  logic                      build_start,
    input  logic                      build_wbuf,
    input  logic [31:0]               build_npoints,
    output logic                      build_owns,        // a build is pending or running (on build_buf)
    output logic                      build_buf,
    output logic                      build_pending,     // waiting for the planner to leave build_buf
    output logic                      build_done,        // pulse
    output logic [3:0]                build_status,      // 0 SUCCESS, 4 CAPACITY_EXCEEDED, 5 INVALID_INPUT
    output logic [15:0]               build_kept,
    output logic [12:0]               build_ncells,
    output logic [31:0]               build_culled,
    output logic [31:0]               build_probes,
    output logic [31:0]               build_cycles,
    output logic [31:0]               build_cyc_clear,
    output logic [31:0]               build_cyc_filter,
    output logic [31:0]               build_cyc_prefix,
    output logic [31:0]               build_cyc_scatter,
    output logic [31:0]               build_cyc_tail,
    output logic                      plan_rejected,
    output logic                      build_rejected,

    // raw points (binary32): 32-bit words x, y, z, ...; one point per beat; two points per beat
    input  logic                      w_valid,
    output logic                      w_ready,
    input  logic [31:0]               w_data,
    input  logic                      pt_valid,
    output logic                      pt_ready,
    input  logic [95:0]               pt_data,
    input  logic                      pt2_valid,
    output logic                      pt2_ready,
    input  logic [191:0]              pt2_data
);

  localparam int MEM_PORTS = 2;

  // ---------------------------------------------------------------- PLE
  logic                      q_valid, q_ready, q_kill_on_hit, q_env_buf;
  logic [TAG_W-1:0]          q_tag, r_tag, k_tag;
  logic [USER_W-1:0]         q_user, r_user;
  logic signed [COORD_W-1:0] q_cx, q_cy, q_cz;
  logic [RQ_W-1:0]           q_r;
  logic                      r_valid, r_ready;
  logic [1:0]                r_status;
  logic                      k_valid, k_ready, k_all;
  logic                      cse_idle, cse_err;
  logic                      ple_busy, ple_env_buf, start_inhibit, start_dropped, start_taken;

  ple_top u_ple (
      .clk, .rst_n,
      .s_axil_awaddr, .s_axil_awvalid, .s_axil_awready,
      .s_axil_wdata, .s_axil_wstrb, .s_axil_wvalid, .s_axil_wready,
      .s_axil_bresp, .s_axil_bvalid, .s_axil_bready,
      .s_axil_araddr, .s_axil_arvalid, .s_axil_arready,
      .s_axil_rdata, .s_axil_rresp, .s_axil_rvalid, .s_axil_rready, .irq,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf,
      .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status,
      .k_valid, .k_ready, .k_all, .k_tag, .cse_idle, .cse_err,
      .start_inhibit, .start_dropped, .start_taken, .ple_busy, .ple_env_buf
  );

  // ---------------------------------------------------------------- CSE and environment memory
  logic [MEM_PORTS-1:0][2:0]           rd_buf;
  logic [MEM_PORTS-1:0][DIR_AW-1:0]    dir_addr;
  logic [MEM_PORTS-1:0][15:0]          dir_data;
  logic [MEM_PORTS-1:0][SLOT_W-1:0]    cell_addr;
  logic [MEM_PORTS-1:0][127:0]         cell_data;
  logic [MEM_PORTS-1:0][PT_AW-1:0]     pt_addr;
  logic [MEM_PORTS-1:0][PT_DATA_W-1:0] pt_data_m;
  logic [1:0]                          hdr_valid, hdr_err;
  logic [1:0][PT_AW-1:0]               hdr_n_pts;
  logic [1:0][SLOT_W:0]                hdr_n_cells;
  logic [1:0][2:0][PT_W-1:0]           hdr_glo, hdr_ghi;
  logic                                be_wr_en, be_wr_buf;
  logic [1:0]                          be_wr_region;
  logic [15:0]                         be_wr_addr;
  logic [127:0]                        be_wr_data;

  cse_top #(.N_CU(N_CU), .SHARED_ENV(1'b1), .SHARED_ENV_PORTS(MEM_PORTS), .N_BUF(2), .INPUT_FIFO_DEPTH(Q_DEPTH)) u_cse (
      .clk, .rst_n,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf, .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status,
      .k_valid, .k_ready, .k_all, .k_tag, .cse_idle, .cse_err,
      .rd_buf, .dir_addr, .dir_data, .cell_addr, .cell_data, .pt_addr, .pt_data(pt_data_m),
      .hdr_valid, .hdr_err, .hdr_n_pts, .hdr_glo, .hdr_ghi);

  cse_env_mem #(.NRD(MEM_PORTS), .N_BUF(2), .N_CELL(N_CELL), .N_PT(N_PT)) u_env_mem (
      .clk, .rd_buf,
      .dir_addr, .dir_data,
      .cell_addr, .cell_data,
      .pt_addr, .pt_data(pt_data_m),
      .hdr_valid, .hdr_err, .hdr_n_pts, .hdr_n_cells, .hdr_glo, .hdr_ghi,
      .wr_en(be_wr_en), .wr_buf(be_wr_buf), .wr_region(env_region_e'(be_wr_region)), .wr_addr(be_wr_addr),
      .wr_data(be_wr_data));

  // ---------------------------------------------------------------- build engine
  logic be_start, be_busy, be_req, req_buf, pt4_ready;
  logic [12:0] be_ncells;                                // engine output: nslot[9:0], so 1024 reads 0
  build_engine_v0 #(.NB(NB), .L(NB), .HASH_AW(HASH_AW), .HASH_N(HASH_N), .MAXPTS(N_PT), .BANK_MAX(BANK_MAX),
                    .NPT(N_PT), .NCELL(N_CELL)) u_be (
      .clk, .rst(!rst_n), .start(be_start), .npoints(build_npoints), .wbuf(req_buf),
      .w_valid, .w_ready, .w_data, .pt_valid, .pt_ready, .pt_data,
      .pt2_valid, .pt2_ready, .pt2_data, .pt4_valid(1'b0), .pt4_ready(pt4_ready), .pt4_data(384'd0),
      .busy(be_busy), .done_pulse(build_done), .status(build_status), .kept(build_kept), .ncells(be_ncells),
      .culled(build_culled), .probes(build_probes), .cycles(build_cycles),
      .cyc_clear(build_cyc_clear), .cyc_filter(build_cyc_filter), .cyc_prefix(build_cyc_prefix),
      .cyc_scatter(build_cyc_scatter), .cyc_tail(build_cyc_tail),
      .env_wr_en(be_wr_en), .env_wr_buf(be_wr_buf), .env_wr_region(be_wr_region), .env_wr_addr(be_wr_addr),
      .env_wr_data(be_wr_data));

  // ---------------------------------------------------------------- buffer interlock
  logic plan_active, be_go;
  assign plan_active   = ple_busy || !cse_idle;                 // PLE run or CSE queries still in flight
  assign build_owns    = be_req || be_start || be_busy;          // req_buf: buffer of the pending/running build
  assign build_buf     = req_buf;
  assign build_pending = be_req;
  assign be_go         = be_req && !be_busy && !be_start && !(plan_active && ple_env_buf == req_buf);
  assign start_inhibit = build_owns && req_buf == ple_env_buf;    // MODE is frozen while the PLE is busy

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      be_req <= 1'b0; req_buf <= 1'b0; be_start <= 1'b0; plan_rejected <= 1'b0; build_rejected <= 1'b0;
    end else begin
      be_start <= 1'b0;
      if (be_go) begin be_start <= 1'b1; be_req <= 1'b0; end
      else if (build_start && !build_owns) begin be_req <= 1'b1; req_buf <= build_wbuf; end
      if (build_start) build_rejected <= build_owns;
      if (start_dropped) plan_rejected <= 1'b1;
      else if (start_taken) plan_rejected <= 1'b0;
    end
  end

`ifndef SYNTHESIS
  // the interlock must keep every table write away from any buffer a query may still read (env_tdp_ram port A
  // either writes or reads): the planner's buffer while it runs, and the buffers of the queries still in the CSE
  logic [1:0] q_bufs;                                    // buffers of the queries accepted since the CSE was idle
  always_ff @(posedge clk)
    if (!rst_n) q_bufs <= '0;
    else q_bufs <= (cse_idle ? 2'b00 : q_bufs) | ((q_valid && q_ready) ? (2'b01 << q_env_buf) : 2'b00);
  always_ff @(posedge clk)
    if (rst_n && be_wr_en && be_wr_region != 2'd0 &&
        ((plan_active && be_wr_buf == ple_env_buf) || (!cse_idle && q_bufs[be_wr_buf])))
      $error("ple_cse_build_top: build writes buffer %0d while the planner or a query uses it", be_wr_buf);
`endif

  // occupied query cells of the last build from the header it wrote (11-bit nslot), not the engine's 10-bit output
  assign build_ncells = (build_status == 4'd0) ? 13'(hdr_n_cells[req_buf]) : 13'd0;

  logic unused;
  assign unused = ^{be_ncells, pt4_ready};

endmodule
