// Four-CU PLE/CSE integration with one round-robin read port per VCC memory.
// The build engine owns the memories during construction; CSE reads when idle.
module ple_cse_vcc_build_top
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;
(
    input  logic                      clk,
    input  logic                      rst_n,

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
    output logic [47:0]               env_ghi
);

  logic                      q_valid, q_ready, q_kill_on_hit, q_env_buf;
  logic [TAG_W-1:0]          q_tag, r_tag, k_tag;
  logic [USER_W-1:0]         q_user, r_user;
  logic signed [COORD_W-1:0] q_cx, q_cy, q_cz;
  logic [RQ_W-1:0]           q_r;
  logic                      r_valid, r_ready;
  logic [1:0]                r_status;
  logic                      k_valid, k_ready, k_all;
  logic                      cse_idle, cse_err;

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
      .start_inhibit(1'b0), .start_dropped(), .start_taken(), .ple_busy(), .ple_env_buf()
  );

  cse_vcc_build_system u_env_cse (
      .clk, .rst_n,
      .build_start, .build_ready, .build_npoints,
      .point_word_valid, .point_word_ready, .point_word_data,
      .point_valid, .point_ready, .point_data,
      .build_busy, .build_done, .build_status, .env_valid, .env_kept, .env_ncells,
      .build_culled, .build_probes, .build_cycles, .env_glo, .env_ghi,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf,
      .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status,
      .k_valid, .k_ready, .k_all, .k_tag, .cse_idle, .cse_err
  );

endmodule
