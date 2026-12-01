// Four CSE CUs share the VCC build engine's single native read port per table.
// The build engine owns those ports while build_busy.
module cse_vcc_system
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;
(
    input  logic                      clk,
    input  logic                      rst_n,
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
    output logic                      cse_err,

    input  logic                      build_busy,
    input  logic                      env_valid,
    input  logic                      env_error,
    input  logic [VCC_PT_AW:0]        env_kept,
    input  logic [47:0]               env_glo,
    input  logic [47:0]               env_ghi,
    output logic [VCC_CID_AW-1:0]     env_cid_addr,
    input  logic [15:0]               env_cid_data,
    output logic [VCC_CELL_AW-1:0]    env_cell_addr,
    input  logic [31:0]               env_sc_data,
    input  logic [95:0]               env_box_data,
    output logic [VCC_PT_AW-1:0]      env_pt_addr,
    input  logic [47:0]               env_pt_data
);

  logic top_q_ready, top_cse_idle;
  logic [0:0]                       rd_buf;
  logic [0:0][DIR_AW-1:0]          dir_addr;
  logic [0:0][15:0]                dir_data;
  logic [0:0][SLOT_W-1:0]          cell_addr;
  logic [0:0][127:0]               cell_data;
  logic [0:0][PT_AW-1:0]           pt_addr;
  logic [0:0][PT_DATA_W-1:0]       pt_data;
  logic [1:0]                       hdr_valid, hdr_err;
  logic [1:0][PT_AW-1:0]           hdr_n_pts;
  logic [1:0][2:0][PT_W-1:0]       hdr_glo, hdr_ghi;

  assign q_ready = !build_busy && top_q_ready;
  assign cse_idle = top_cse_idle;

  cse_vcc_adapter u_adapter (
      .cse_dir_addr(dir_addr[0]), .cse_dir_data(dir_data[0]),
      .cse_cell_addr(cell_addr[0]), .cse_cell_data(cell_data[0]),
      .cse_pt_addr(pt_addr[0]), .cse_pt_data(pt_data[0]),
      .vcc_cid_addr(env_cid_addr), .vcc_cid_data(env_cid_data),
      .vcc_cell_addr(env_cell_addr), .vcc_sc_data(env_sc_data), .vcc_box_data(env_box_data),
      .vcc_pt_addr(env_pt_addr), .vcc_pt_data(env_pt_data)
  );

  always_comb begin
    hdr_valid = '0;
    hdr_err = '0;
    hdr_n_pts = '0;
    hdr_glo = '0;
    hdr_ghi = '0;
    hdr_valid[0] = env_valid;
    hdr_err[0] = env_error;
    hdr_n_pts[0] = PT_AW'(env_kept);
    hdr_glo[0][0] = env_glo[15:0];
    hdr_glo[0][1] = env_glo[31:16];
    hdr_glo[0][2] = env_glo[47:32];
    hdr_ghi[0][0] = env_ghi[15:0];
    hdr_ghi[0][1] = env_ghi[31:16];
    hdr_ghi[0][2] = env_ghi[47:32];
  end

  cse_top #(.N_CU(4), .N_BUF(1), .SHARED_ENV(1'b1), .INPUT_FIFO_DEPTH(2)) u_cse (
      .clk, .rst_n,
      .q_valid(q_valid && !build_busy), .q_ready(top_q_ready),
      .q_tag, .q_user, .q_kill_on_hit, .q_env_buf, .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status,
      .k_valid, .k_ready, .k_all, .k_tag,
      .cse_idle(top_cse_idle), .cse_err,
      .rd_buf, .dir_addr, .dir_data, .cell_addr, .cell_data,
      .pt_addr, .pt_data, .hdr_valid, .hdr_err, .hdr_n_pts, .hdr_glo, .hdr_ghi
  );

`ifndef SYNTHESIS
  always_ff @(posedge clk)
    if (rst_n && build_busy && !top_cse_idle)
      $error("cse_vcc_system: build_busy asserted while CSE has outstanding work");
`endif

  logic unused;
  assign unused = rd_buf[0];
endmodule
