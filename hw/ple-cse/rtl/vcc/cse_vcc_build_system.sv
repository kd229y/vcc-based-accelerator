// VCC build engine plus an unmodified format-v0 CSE behind the thin wiring
// adapter.  The build engine owns all environment memories while it is busy.
module cse_vcc_build_system
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;
(
    input  logic                      clk,
    input  logic                      rst_n,

    input  logic                      build_start,
    output logic                      build_ready,
    input  logic [31:0]               build_npoints,
    input  logic                      point_word_valid,
    output logic                      point_word_ready,
    input  logic [31:0]               point_word_data,
    input  logic                      point_valid,
    output logic                      point_ready,
    input  logic [95:0]               point_data,
    output logic                      build_busy,
    output logic                      build_done,
    output logic [3:0]                build_status,
    output logic                      env_valid,
    output logic [VCC_PT_AW:0]        env_kept,
    output logic [VCC_CELL_AW:0]      env_ncells,
    output logic [31:0]               build_culled,
    output logic [31:0]               build_probes,
    output logic [31:0]               build_cycles,
    output logic [47:0]               env_glo,
    output logic [47:0]               env_ghi,

    input  logic                      q_valid,
    output logic                      q_ready,
    input  logic [TAG_W-1:0]          q_tag,
    input  logic [USER_W-1:0]         q_user,
    input  logic                      q_kill_on_hit,
    input  logic                      q_env_buf,
    input  logic signed [COORD_W-1:0] q_cx,
    input  logic signed [COORD_W-1:0] q_cy,
    input  logic signed [COORD_W-1:0] q_cz,
    input  logic [RQ_W-1:0]           q_r,
    output logic                      r_valid,
    input  logic                      r_ready,
    output logic [TAG_W-1:0]          r_tag,
    output logic [USER_W-1:0]         r_user,
    output logic [1:0]                r_status,
    input  logic                      k_valid,
    output logic                      k_ready,
    input  logic                      k_all,
    input  logic [TAG_W-1:0]          k_tag,
    output logic                      cse_idle,
    output logic                      cse_err
);

  logic cell_overflow;
  logic [15:0] unused_cnt_data;
  logic [1:0][VCC_CID_AW-1:0] env_cid_addr;
  logic [1:0][15:0] env_cid_data;
  logic [1:0][VCC_CELL_AW-1:0] env_cell_addr;
  logic [1:0][31:0] env_sc_data;
  logic [1:0][95:0] env_box_data;
  logic [1:0][VCC_PT_AW-1:0] env_pt_addr;
  logic [1:0][47:0] env_pt_data;
  logic memory_busy;

  assign build_ready = !build_busy && cse_idle;
  // Claim the memory in the accepted build-start cycle as well as while busy.
  assign memory_busy = build_busy || (build_start && build_ready);

  build_engine #(
      .HASH_AW(VCC_PT_AW),
      .PTS_AW(VCC_PT_AW),
      .CELL_AW(VCC_CELL_AW),
      .DUAL_EXT_READ(1)
  ) u_build (
      .clk, .rst(!rst_n), .start(build_start && build_ready), .npoints(build_npoints),
      .w_valid(point_word_valid), .w_ready(point_word_ready), .w_data(point_word_data),
      .pt_valid(point_valid), .pt_ready(point_ready), .pt_data(point_data),
      .busy(build_busy), .env_valid, .done_pulse(build_done), .status(build_status),
      .cell_overflow, .kept(env_kept), .ncells(env_ncells), .culled(build_culled),
      .probes(build_probes), .cycles(build_cycles), .glo(env_glo), .ghi(env_ghi),
      .ext_p_raddr(env_pt_addr[0]), .ext_p_rdata(env_pt_data[0]),
      .ext_p_raddr2(env_pt_addr[1]), .ext_p_rdata2(env_pt_data[1]),
      .ext_cnt_raddr('0), .ext_cnt_rdata(unused_cnt_data),
      .ext_cid_raddr(env_cid_addr[0]), .ext_cid_rdata(env_cid_data[0]),
      .ext_cid_raddr2(env_cid_addr[1]), .ext_cid_rdata2(env_cid_data[1]),
      .ext_cell_raddr(env_cell_addr[0]), .ext_sc_rdata(env_sc_data[0]), .ext_box_rdata(env_box_data[0]),
      .ext_cell_raddr2(env_cell_addr[1]), .ext_sc_rdata2(env_sc_data[1]), .ext_box_rdata2(env_box_data[1])
  );

  cse_vcc_system u_cse (
      .clk, .rst_n,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf, .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status,
      .k_valid, .k_ready, .k_all, .k_tag, .cse_idle, .cse_err,
      .build_busy(memory_busy), .env_valid, .env_error(build_status != 0), .env_kept,
      .env_glo, .env_ghi, .env_cid_addr, .env_cid_data,
      .env_cell_addr, .env_sc_data, .env_box_data, .env_pt_addr, .env_pt_data
  );

`ifndef SYNTHESIS
  always_ff @(posedge clk)
    if (rst_n && build_start && !build_ready)
      $error("cse_vcc_build_system: build_start while build_ready is low");
`endif

  logic unused;
  assign unused = cell_overflow ^ ^unused_cnt_data;
endmodule
