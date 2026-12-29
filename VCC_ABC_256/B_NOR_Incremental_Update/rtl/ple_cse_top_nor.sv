// PLE + CSE accelerator: ple_top (AXI-Lite slave) driving cse_top over Q/R/K, environment memory outside the CSE core.
// The environment is written through env_wr_* (a loader or DMA in the SoC; port layout of cse_env_mem).
module ple_cse_top_nor
  import ple_cse_pkg::*;
#(
    parameter int unsigned N_CU = 2,
    parameter int          N_PT = ple_cse_pkg::PT_DEPTH,     // environment memory depth (points per buffer)
    parameter int          N_CELL = ple_cse_pkg::CELL_DEPTH, // environment memory depth (cells per buffer)
    parameter bit          QUAD_READ = 1'b0,
    parameter bit          PACK_VCC_CELL = 1'b0
) (
    output logic [13:0] scratch_addr,
    input logic [32:0] scratch_data,
    input logic history_req,
    input logic [9:0] history_slot,
    input logic [5:0] history_pos,
    output logic history_valid, history_last,
    output logic [6:0] history_length,
    output logic [47:0] history_q,
    input logic flash_begin, flash_commit, flash_buf, flash_sram,
    input logic [15:0] flash_kept,
    output logic flash_busy, flash_failed,
    output logic [1:0] flash_valid,
    output logic [31:0] flash_cycles, flash_hits, flash_fills,
    output logic [6:0] flash_debug_fill_count, flash_debug_fill_offset,
    output logic [4:0] flash_debug_state,
    output logic flash_cs_n, flash_sck,
    input logic [3:0] flash_dq_i,
    output logic [3:0] flash_dq_o, flash_dq_oe,
    input  logic              clk,
    input  logic              rst_n,
    input  logic [11:0]       s_axil_awaddr,
    input  logic              s_axil_awvalid,
    output logic              s_axil_awready,
    input  logic [31:0]       s_axil_wdata,
    input  logic [3:0]        s_axil_wstrb,
    input  logic              s_axil_wvalid,
    output logic              s_axil_wready,
    output logic [1:0]        s_axil_bresp,
    output logic              s_axil_bvalid,
    input  logic              s_axil_bready,
    input  logic [11:0]       s_axil_araddr,
    input  logic              s_axil_arvalid,
    output logic              s_axil_arready,
    output logic [31:0]       s_axil_rdata,
    output logic [1:0]        s_axil_rresp,
    output logic              s_axil_rvalid,
    input  logic              s_axil_rready,
    output logic              irq,
    input  logic              env_wr_en,
    input  logic              env_wr_buf,
    input  env_region_e       env_wr_region,
    input  logic [PT_AW-1:0]  env_wr_addr,
    input  logic [127:0]      env_wr_data
);

  logic                      q_valid, q_ready, q_kill_on_hit, q_env_buf;
  logic [TAG_W-1:0]          q_tag, r_tag, k_tag;
  logic [USER_W-1:0]         q_user, r_user;
  logic signed [COORD_W-1:0] q_cx, q_cy, q_cz;
  logic [RQ_W-1:0]           q_r;
  logic                      r_valid, r_ready, k_valid, k_ready, k_all, cse_idle, cse_err;
  logic [1:0]                r_status;

  // One true dual-port copy per environment buffer.
  localparam int MEM_PORTS = 2;
  logic [MEM_PORTS-1:0]           rd_buf, dir_rd_buf, cell_rd_buf;
  logic [3:0]                     pt_rd_buf;
  logic [MEM_PORTS-1:0][DIR_AW-1:0]    dir_addr;
  logic [MEM_PORTS-1:0][15:0]          dir_data;
  logic [MEM_PORTS-1:0][SLOT_W-1:0]    cell_addr;
  logic [MEM_PORTS-1:0][127:0]         cell_data;
  logic [3:0][PT_AW-1:0]          pt_addr;
  logic [3:0][PT_DATA_W-1:0]      pt_data;
  logic [1:0]                     hdr_valid, hdr_err;
  logic [1:0][PT_AW-1:0]          hdr_n_pts;
  logic [1:0][SLOT_W:0]           hdr_n_cells;
  logic [1:0][2:0][PT_W-1:0]      hdr_glo, hdr_ghi;

  ple_top u_ple (
      .clk, .rst_n,
      .s_axil_awaddr, .s_axil_awvalid, .s_axil_awready, .s_axil_wdata, .s_axil_wstrb, .s_axil_wvalid, .s_axil_wready,
      .s_axil_bresp, .s_axil_bvalid, .s_axil_bready, .s_axil_araddr, .s_axil_arvalid, .s_axil_arready,
      .s_axil_rdata, .s_axil_rresp, .s_axil_rvalid, .s_axil_rready, .irq,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf, .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status, .k_valid, .k_ready, .k_all, .k_tag, .cse_idle(cse_idle && !flash_busy), .cse_err);

  logic [N_CU-1:0] nor_req, nor_buf, nor_grant;
  logic [N_CU-1:0][PT_AW-1:0] nor_addr, nor_base;
  logic [N_CU-1:0][6:0] nor_count;
  logic [N_CU-1:0][PT_DATA_W-1:0] nor_data;

  nor_pts_store #(.LINES(32), .LINE_POINTS(64), .N_CU(N_CU), .N_PT(N_PT), .QUAD_READ(QUAD_READ)) u_flash (
      .clk, .rst(!rst_n), .begin_frame(flash_begin), .commit(flash_commit), .commit_sram(flash_sram), .frame_buf(flash_buf),
      .scratch_addr, .scratch_data,
      .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
      .dir_we(env_wr_en && env_wr_region == ENV_DIR),
      .cell_we(env_wr_en && env_wr_region == ENV_CELL),
      .stage_we(env_wr_en && env_wr_region == ENV_PTS), .stage_address(env_wr_addr),
      .stage_data(env_wr_data[32:0]), .kept(flash_kept), .req(nor_req), .req_buf(nor_buf),
      .req_addr(nor_addr), .req_base(nor_base), .req_count(nor_count), .grant(nor_grant), .data(nor_data),
      .busy(flash_busy), .failed(flash_failed), .map_valid(flash_valid), .flash_cycles,
      .hits(flash_hits), .fills(flash_fills), .debug_fill_count(flash_debug_fill_count),
      .debug_fill_offset(flash_debug_fill_offset), .debug_state(flash_debug_state),
      .cs_n(flash_cs_n), .sck(flash_sck),
      .dq_i(flash_dq_i), .dq_o(flash_dq_o), .dq_oe(flash_dq_oe));

  cse_top_nor #(.N_CU(N_CU), .N_BUF(2), .SHARED_ENV(1'b1),
            .SHARED_ENV_PORTS(MEM_PORTS), .PTS_INTERLEAVED(1'b1), .INPUT_FIFO_DEPTH(2)) u_cse (
      .nor_req, .nor_buf, .nor_addr, .nor_base, .nor_count, .nor_grant, .nor_data,
      .clk, .rst_n,
      .q_valid, .q_ready, .q_tag, .q_user, .q_kill_on_hit, .q_env_buf, .q_cx, .q_cy, .q_cz, .q_r,
      .r_valid, .r_ready, .r_tag, .r_user, .r_status, .k_valid, .k_ready, .k_all, .k_tag, .cse_idle, .cse_err,
      .rd_buf, .dir_rd_buf, .cell_rd_buf, .pt_rd_buf,
      .dir_addr, .dir_data, .cell_addr, .cell_data, .pt_addr, .pt_data,
      .hdr_valid, .hdr_err, .hdr_n_pts, .hdr_glo, .hdr_ghi);

  cse_env_mem #(.NRD(MEM_PORTS), .N_PT(N_PT), .N_CELL(N_CELL),
                .PACK_VCC_CELL(PACK_VCC_CELL), .SPLIT_RD_BUF(1'b1), .PTS_INTERLEAVED(1'b1)) u_env (
      .clk, .rd_buf, .dir_rd_buf, .cell_rd_buf, .pt_rd_buf,
      .dir_addr, .dir_data, .cell_addr, .cell_data, .pt_addr, .pt_data,
      .hdr_valid, .hdr_err, .hdr_n_pts, .hdr_n_cells, .hdr_glo, .hdr_ghi,
      .wr_en(env_wr_en && env_wr_region != ENV_PTS), .wr_buf(env_wr_buf), .wr_region(env_wr_region), .wr_addr(env_wr_addr), .wr_data(env_wr_data));

  logic unused_cells;
  assign unused_cells = ^hdr_n_cells;

endmodule
