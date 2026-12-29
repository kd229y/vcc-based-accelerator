// Simple dual-port RAM of any depth as two power-of-two banks (DEPTH = B0 + B1, B0 = largest power of two
// below DEPTH, B1 = the rest, also a power of two for the depths used here: 12288 = 8192 + 4096,
// 10240 = 8192 + 2048). Vivado maps a non-power-of-two depth with primitives of the next power of two
// (16K-deep x 2-bit for 12288 x 49 = 25 RAMB36); two banks map at their own depth (8K x 4 + 4K x 9).
// Same behaviour as ram_sdp: 1-cycle read latency, read-old-data on a same-address collision.
`timescale 1ns/1ps
module ram_sdp_split #(
  parameter DW = 32,
  parameter AW = 14,
  parameter DEPTH = 12288,
  parameter RAM_STYLE = "block"
) (
  input  wire          clk,
  input  wire          we,
  input  wire [AW-1:0] waddr,
  input  wire [DW-1:0] wdata,
  input  wire [AW-1:0] raddr,
  output wire [DW-1:0] rdata
);
  function integer pow2_floor; input integer n; integer p;
    begin p = 1; while (p * 2 <= n) p = p * 2; pow2_floor = p; end
  endfunction
  function integer clog2; input integer n; integer w;
    begin w = 0; while ((1 << w) < n) w = w + 1; clog2 = w; end
  endfunction
  localparam B0 = pow2_floor(DEPTH);
  localparam B1 = DEPTH - B0;
  localparam A0 = clog2(B0);
  localparam A1 = (B1 > 1) ? clog2(B1) : 1;

  generate if (B1 == 0) begin : g_one
    ram_sdp #(.DW(DW), .AW(AW), .DEPTH(DEPTH), .RAM_STYLE(RAM_STYLE)) u0 (
      .clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(raddr), .rdata(rdata));
  end else begin : g_two
    wire [DW-1:0] r0, r1;
    wire w_hi = (waddr >= B0), r_hi = (raddr >= B0);
    wire [AW-1:0] wa1 = waddr - B0, ra1 = raddr - B0;
    reg  sel;
    always @(posedge clk) sel <= r_hi;
    ram_sdp #(.DW(DW), .AW(A0), .DEPTH(B0), .RAM_STYLE(RAM_STYLE)) u0 (
      .clk(clk), .we(we && !w_hi), .waddr(waddr[A0-1:0]), .wdata(wdata), .raddr(raddr[A0-1:0]), .rdata(r0));
    ram_sdp #(.DW(DW), .AW(A1), .DEPTH(B1), .RAM_STYLE(RAM_STYLE)) u1 (
      .clk(clk), .we(we && w_hi), .waddr(wa1[A1-1:0]), .wdata(wdata), .raddr(ra1[A1-1:0]), .rdata(r1));
    assign rdata = sel ? r1 : r0;
  end endgenerate
endmodule
