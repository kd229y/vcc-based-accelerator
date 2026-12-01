// Board wrapper for the external "PLE-CSE hash49 75 MHz" design (ple_cse_build_top from the 1119 zip),
// so it can be checked on a Nexys A7 over UART with the same host flow as vcc_v0_uart_top.
//   100 MHz board clock -> MMCM -> 75 MHz
//   0x000000-0x000FFF  PLE AXI-Lite (native map)
//   0x010000 BE_CTRL   W  bit0: start a build (buffer = BE_WBUF, points = BE_NPTS)
//   0x010004 BE_STATUS R  [0] busy (request pending or building) [7:4] build_status of the last build
//   0x010008 BE_NPTS   RW   0x01000C BE_WBUF RW   0x01001C CYCLES R (cycles from build accept to done)
//   0x01003C BE_PT     W  binary32 words x, y, z, x, ... (three words -> one point_xyz beat)
//   0x0100FC ID        R  {0x5C, 0x49, N_CU=2, 75}
module vcc_zip_top #(
  parameter int CLKS_PER_BIT = 81,
  parameter int IDLE_BITS    = 23
) (
  input  logic       clk,
  input  logic       rst_btn,
  input  logic       uart_rx,
  output logic       uart_tx,
  output logic [3:0] led
);
  logic clk_fb, clk75_u, clk75, locked;
`ifdef SIM_NO_MMCM
  assign clk75 = clk; assign locked = 1'b1;
`else
  MMCME2_BASE #(.CLKIN1_PERIOD(10.0), .CLKFBOUT_MULT_F(9.0), .DIVCLK_DIVIDE(1), .CLKOUT0_DIVIDE_F(12.0)) u_mmcm (
    .CLKIN1(clk), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb), .CLKOUT0(clk75_u), .LOCKED(locked), .PWRDWN(1'b0), .RST(1'b0),
    .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(),
    .CLKOUT6(), .CLKFBOUTB());
  BUFG u_bufg (.I(clk75_u), .O(clk75));
`endif
  logic [3:0] rs = 4'hF;
  always_ff @(posedge clk75) rs <= {rs[2:0], rst_btn | ~locked};
  wire rst = rs[3];

  logic        req, we, ack;
  logic [23:0] addr;
  logic [31:0] wd, rd;
  uart_bridge #(.CLKS_PER_BIT(CLKS_PER_BIT), .IDLE_BITS(IDLE_BITS)) u_br (
    .clk(clk75), .rst(rst), .rx(uart_rx), .tx(uart_tx),
    .bus_req(req), .bus_we(we), .bus_addr(addr), .bus_wdata(wd), .bus_ack(ack), .bus_rdata(rd));

  // ---------------- design under test ----------------
  logic        build_valid, build_ready, build_done, point_valid, point_ready;
  logic        be_wbuf;
  logic [31:0] be_npts, be_cycles;
  logic [3:0]  build_status, last_status;
  logic [95:0] point_xyz;
  logic [11:0] awaddr, araddr;
  logic        awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready, irq;
  logic [31:0] wdata, rdata;
  logic [1:0]  bresp, rresp;
  ple_cse_build_top u_dut (
    .clk(clk75), .rst_n(!rst),
    .build_valid, .build_buf(be_wbuf), .build_npoints(be_npts), .build_ready, .build_done, .build_status,
    .point_valid, .point_xyz, .point_ready,
    .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready), .s_axil_wdata(wdata),
    .s_axil_wstrb(4'hF), .s_axil_wvalid(wvalid), .s_axil_wready(wready), .s_axil_bresp(bresp),
    .s_axil_bvalid(bvalid), .s_axil_bready(bready), .s_axil_araddr(araddr), .s_axil_arvalid(arvalid),
    .s_axil_arready(arready), .s_axil_rdata(rdata), .s_axil_rresp(rresp), .s_axil_rvalid(rvalid),
    .s_axil_rready(rready), .irq(irq));

  // build state: request pending until accepted, busy until build_done
  logic building, counting;
  always_ff @(posedge clk75) begin
    if (rst) begin building <= 1'b0; counting <= 1'b0; be_cycles <= 0; last_status <= 4'd0; end
    else begin
      if (build_valid && build_ready) begin counting <= 1'b1; be_cycles <= 0; end
      else if (counting) be_cycles <= be_cycles + 32'd1;
      if (build_done) begin building <= 1'b0; counting <= 1'b0; last_status <= build_status; end
      if (build_valid) building <= 1'b1;
    end
  end

  // ---------------- bus decode ----------------
  typedef enum logic [2:0] {S_IDLE, S_AXW, S_AXB, S_AXR, S_AXRD, S_PT, S_RD} bst_e;
  bst_e bs;
  logic aw_done, w_done;
  logic [1:0] wcnt;
  logic [23:0] a;
  wire  is_ple = (addr[23:12] == 12'h000);

  always_ff @(posedge clk75) begin
    if (rst) begin
      bs <= S_IDLE; ack <= 0; build_valid <= 0; be_npts <= 0; be_wbuf <= 0; point_valid <= 0; wcnt <= 0;
      awvalid <= 0; wvalid <= 0; bready <= 0; arvalid <= 0; rready <= 0;
    end else begin
      ack <= 0;
      if (build_valid && build_ready) build_valid <= 1'b0;
      if (point_valid && point_ready) point_valid <= 1'b0;
      unique case (bs)
        S_IDLE: if (req) begin
          a <= addr;
          if (is_ple) begin
            if (we) begin awaddr <= addr[11:0]; wdata <= wd; awvalid <= 1; wvalid <= 1; aw_done <= 0; w_done <= 0; bs <= S_AXW; end
            else begin araddr <= addr[11:0]; arvalid <= 1; bs <= S_AXR; end
          end else if (we) begin
            unique case (addr[7:0])
              8'h00: begin if (wd[0]) build_valid <= 1'b1; wcnt <= 0; ack <= 1; end
              8'h08: begin be_npts <= wd; ack <= 1; end
              8'h0C: begin be_wbuf <= wd[0]; ack <= 1; end
              8'h3C: begin
                case (wcnt)
                  2'd0: begin point_xyz[31:0]  <= wd; wcnt <= 2'd1; ack <= 1; end
                  2'd1: begin point_xyz[63:32] <= wd; wcnt <= 2'd2; ack <= 1; end
                  default: begin point_xyz[95:64] <= wd; wcnt <= 2'd0; point_valid <= 1'b1; bs <= S_PT; end
                endcase
              end
              default: ack <= 1;
            endcase
          end else bs <= S_RD;
        end
        S_PT: if (!point_valid || point_ready) begin ack <= 1; bs <= S_IDLE; end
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
            8'h04: rd <= {24'd0, last_status, 3'd0, building | build_valid};
            8'h08: rd <= be_npts;
            8'h0C: rd <= {31'd0, be_wbuf};
            8'h1C: rd <= be_cycles;
            8'hFC: rd <= {8'h5C, 8'h49, 8'd2, 8'd75};
            default: rd <= 32'd0;
          endcase
          ack <= 1; bs <= S_IDLE;
        end
        default: bs <= S_IDLE;
      endcase
    end
  end

  logic [25:0] hb;
  always_ff @(posedge clk75) hb <= hb + 1'b1;
  assign led = {hb[25], irq, build_valid | building, point_valid};
endmodule
