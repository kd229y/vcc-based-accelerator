// Single map: BE_WBUF is read-only zero. Build and plan cannot overlap.
module vcc_overlay_uart_top #(
  parameter bit QUAD_READ = 1'b0,
  parameter int N_CU         = 1,
  parameter int N_PT         = 10240,       // points per environment buffer (max 9817 over the 700 MBM problems)
  parameter int CLKS_PER_BIT = 54,          // 50 MHz / 921600 baud
  parameter int IDLE_BITS    = 23
) (
  input  logic       clk,                   // 100 MHz board clock
  input  logic       rst_btn,
  input  logic       uart_rx,
  output logic       uart_tx,
  output logic [3:0] led
);
  import ple_cse_pkg::*;

  // ---------------- clock: 100 -> 50 MHz ----------------
  logic clk_fb, clk50_u, clk50, locked;
`ifdef SIM_NO_MMCM
  assign clk50 = clk; assign locked = 1'b1;
`else
  MMCME2_BASE #(.CLKIN1_PERIOD(10.0), .CLKFBOUT_MULT_F(9.0), .DIVCLK_DIVIDE(1), .CLKOUT0_DIVIDE_F(18.0)) u_mmcm (
    .CLKIN1(clk), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb), .CLKOUT0(clk50_u), .LOCKED(locked), .PWRDWN(1'b0), .RST(1'b0),
    .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(),
    .CLKOUT6(), .CLKFBOUTB());
  BUFG u_bufg (.I(clk50_u), .O(clk50));
`endif
  logic [3:0] rs = 4'hF;
  always_ff @(posedge clk50) rs <= {rs[2:0], rst_btn | ~locked};
  wire rst = rs[3];

  // ---------------- UART bridge ----------------
  logic        req, we, ack;
  logic [23:0] addr;
  logic [31:0] wd, rd;
  uart_bridge #(.CLKS_PER_BIT(CLKS_PER_BIT), .IDLE_BITS(IDLE_BITS)) u_br (
    .clk(clk50), .rst(rst), .rx(uart_rx), .tx(uart_tx),
    .bus_req(req), .bus_we(we), .bus_addr(addr), .bus_wdata(wd), .bus_ack(ack), .bus_rdata(rd));

  logic be_req, plan_rej;
  localparam logic req_buf = 1'b0;

  // ---------------- build engine ----------------
  logic        be_start, be_busy, be_done, be_wr_en, be_wr_buf, w_valid, w_ready, pt_ready;
  logic [31:0] be_npts, be_culled, be_probes, be_cycles, pt_word;

  logic [3:0]  be_status;
  logic [15:0] be_kept;
  logic [12:0] be_cells;
  logic [31:0] cyc_clear, cyc_filter, cyc_prefix, cyc_scatter, cyc_tail;
  logic [1:0]  be_wr_region;
  logic [15:0] be_wr_addr;
  logic [127:0] be_wr_data;
  logic be_new_sequence, reset_map_after_flash_error;
  logic dyn_rebuild, dyn_repacked, dyn_map_valid;
  logic [31:0] dyn_changed, dyn_union;
  logic [13:0] scratch_addr;
  logic [32:0] scratch_data;
  logic history_req, history_valid, history_last;
  logic [9:0] history_slot;
  logic [5:0] history_pos;
  logic [6:0] history_length;
  logic [47:0] history_q;
  vcc_dynamic_build #(.N_PT(N_PT), .N_CELL(CELL_DEPTH)) u_be (
    .scratch_addr, .scratch_data, .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
    .new_sequence(be_new_sequence || reset_map_after_flash_error), .rebuild(dyn_rebuild), .repacked(dyn_repacked),
    .map_valid(dyn_map_valid), .changed(dyn_changed), .union_count(dyn_union),
    .clk(clk50), .rst(rst), .start(be_start), .npoints(be_npts), .wbuf(req_buf),
    .w_valid(w_valid), .w_ready(w_ready), .w_data(pt_word), .pt_valid(1'b0), .pt_ready(pt_ready), .pt_data(96'd0),
    .pt2_valid(1'b0), .pt2_ready(), .pt2_data(192'd0),
    .busy(be_busy), .done_pulse(be_done), .status(be_status), .kept(be_kept), .ncells(be_cells),
    .culled(be_culled), .probes(be_probes), .cycles(be_cycles),
    .cyc_clear(cyc_clear), .cyc_filter(cyc_filter), .cyc_prefix(cyc_prefix), .cyc_scatter(cyc_scatter),
    .cyc_tail(cyc_tail),
    .env_wr_en(be_wr_en), .env_wr_buf(be_wr_buf), .env_wr_region(be_wr_region), .env_wr_addr(be_wr_addr),
    .env_wr_data(be_wr_data));

  // ---------------- PLE + CSE ----------------
  logic [11:0] awaddr, araddr;
  logic        awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready, irq;
  logic [31:0] wdata, rdata;
  logic [1:0]  bresp, rresp;
  logic flash_busy, flash_failed, flash_cs_n, flash_sck, config_done;
  logic [1:0] flash_valid;
  logic flash_failed_d;
  always_ff @(posedge clk50) begin
    if (rst) flash_failed_d <= 1'b0;
    else flash_failed_d <= flash_failed;
  end
  assign reset_map_after_flash_error = flash_failed && !flash_failed_d;
  logic [31:0] flash_cycles, flash_hits, flash_fills;
  assign config_done = 1'b1;
  logic [3:0] flash_dq_o, flash_dq_oe;
  ple_cse_top_nor #(.QUAD_READ(QUAD_READ), .N_CU(N_CU), .N_PT(N_PT), .PACK_VCC_CELL(N_PT <= 16384)) u_pc (
    .scratch_addr, .scratch_data, .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
    .flash_begin(be_start), .flash_commit(be_done && be_status == 0), .flash_buf(req_buf), .flash_sram(!dyn_rebuild),
    .flash_kept(be_kept), .flash_busy, .flash_failed, .flash_valid, .flash_cycles, .flash_hits, .flash_fills,
    .flash_cs_n, .flash_sck, .flash_dq_i(4'b0), .flash_dq_o, .flash_dq_oe,
    .clk(clk50), .rst_n(!rst),
    .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready), .s_axil_wdata(wdata),
    .s_axil_wstrb(4'hF), .s_axil_wvalid(wvalid), .s_axil_wready(wready), .s_axil_bresp(bresp),
    .s_axil_bvalid(bvalid), .s_axil_bready(bready), .s_axil_araddr(araddr), .s_axil_arvalid(arvalid),
    .s_axil_arready(arready), .s_axil_rdata(rdata), .s_axil_rresp(rresp), .s_axil_rvalid(rvalid),
    .s_axil_rready(rready), .irq(irq),
    .env_wr_en(be_wr_en), .env_wr_buf(be_wr_buf), .env_wr_region(env_region_e'(be_wr_region)),
    .env_wr_addr(be_wr_addr), .env_wr_data(be_wr_data));

  // ---------------- buffer interlock ----------------
  wire plan_active = u_pc.u_ple.st_busy || !u_pc.cse_idle;      // PLE run or CSE queries still in flight
  wire plan_buf    = u_pc.u_ple.mode[0];                         // config is frozen while PLE is busy
  wire flash_wait = flash_busy || (be_done && be_status == 0);
  wire  be_owns    = be_req || be_start || be_busy || flash_wait;              // req_buf is the buffer of the pending/running build
  wire  be_go      = be_req && !be_busy && !be_start && !plan_active && !flash_wait && !reset_map_after_flash_error && config_done;

  // ---------------- bus decode ----------------
  typedef enum logic [2:0] {S_IDLE, S_AXW, S_AXB, S_AXR, S_AXRD, S_PT, S_RD} bst_e;
  bst_e bs;
  logic aw_done, w_done, pt_pend;
  logic [23:0] a;
  wire  is_ple = (addr[23:12] == 12'h000);
  assign w_valid = pt_pend;
  assign be_new_sequence = bs == S_IDLE && req && we && addr == 24'h010000 && wd[1] && !be_owns;

  always_ff @(posedge clk50) begin
    if (rst) begin
      bs <= S_IDLE; ack <= 0; be_start <= 0; be_npts <= 0;  pt_pend <= 0;
      be_req <= 0;  plan_rej <= 0;
      awvalid <= 0; wvalid <= 0; bready <= 0; arvalid <= 0; rready <= 0;
    end else begin
      ack <= 0; be_start <= 0;
      if (be_go) begin be_start <= 1'b1; be_req <= 1'b0; end
      if (pt_pend && w_ready) pt_pend <= 0;
      unique case (bs)
        S_IDLE: if (req) begin
          a <= addr;
          if (is_ple) begin
            if (we && addr[11:0] == 12'h000 && wd[0] && (be_owns || !flash_valid[plan_buf])) begin
              plan_rej <= 1'b1; ack <= 1;                             // PLE start on the buffer being built: drop
            end else if (we) begin
              if (addr[11:0] == 12'h000 && wd[0]) plan_rej <= 1'b0;
              awaddr <= addr[11:0]; wdata <= wd; awvalid <= 1; wvalid <= 1; aw_done <= 0; w_done <= 0; bs <= S_AXW;
            end
            else begin araddr <= addr[11:0]; arvalid <= 1; bs <= S_AXR; end
          end else if (we) begin
            unique case (addr[7:0])
              8'h00: begin if (wd[0] && !wd[1] && !be_owns) begin be_req <= 1'b1;  end ack <= 1; end
              8'h08: begin be_npts <= wd; ack <= 1; end
              8'h0C: begin /* single map */ ack <= 1; end
              8'h3C: begin pt_word <= wd; pt_pend <= 1; bs <= S_PT; end
              default: ack <= 1;
            endcase
          end else bs <= S_RD;
        end
        S_PT: if (!pt_pend || w_ready) begin ack <= 1; bs <= S_IDLE; end
        S_AXW: begin
          if (awvalid && awready) begin awvalid <= 0; aw_done <= 1; end
          if (wvalid && wready) begin wvalid <= 0; w_done <= 1; end
          if ((aw_done || (awvalid && awready)) && (w_done || (wvalid && wready))) begin bready <= 1; bs <= S_AXB; end
        end
        S_AXB: if (bvalid) begin bready <= 0; ack <= 1; bs <= S_IDLE; end
        S_AXR: if (arready) begin arvalid <= 0; rready <= 1; bs <= S_AXRD; end
        S_AXRD: if (rvalid) begin rd <= rdata; rready <= 0; ack <= 1; bs <= S_IDLE; end
        S_RD: begin
          unique case (a[7:0])
            8'h04: rd <= {24'd0, (flash_failed ? 4'd6 : be_status), 1'b0, be_req, plan_rej, be_owns};
            8'h08: rd <= be_npts;
            8'h0C: rd <= 32'd0;
            8'h10: rd <= {16'd0, be_kept};
            8'h14: rd <= {19'd0, be_cells};
            8'h18: rd <= be_culled;
            8'h1C: rd <= be_cycles;
            8'h20: rd <= be_probes;
            8'h24: rd <= cyc_clear;
            8'h28: rd <= cyc_filter;
            8'h2C: rd <= cyc_prefix;
            8'h30: rd <= cyc_scatter;
            8'h34: rd <= cyc_tail;
            8'h40: rd <= flash_cycles;
            8'h44: rd <= flash_hits;
            8'h48: rd <= flash_fills;
            8'h4C: rd <= {28'd0, flash_failed, flash_busy, flash_valid};
            8'h50: rd <= {29'd0, dyn_map_valid && flash_valid[req_buf], dyn_repacked, dyn_rebuild};
            8'h54: rd <= dyn_changed;
            8'h58: rd <= dyn_union;
            8'hFC: rd <= {8'h5C, 8'hF3, 8'(N_CU), 8'd50};
            default: rd <= 32'd0;
          endcase
          ack <= 1; bs <= S_IDLE;
        end
        default: bs <= S_IDLE;
      endcase
    end
  end

  logic [25:0] hb;
  always_ff @(posedge clk50) hb <= hb + 1'b1;
  assign led = {hb[25], irq, u_pc.u_ple.busy, be_busy};
endmodule
