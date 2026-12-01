// Simple dual-port RAM: one synchronous write port, one synchronous read port
// (1-cycle read latency, read-old-data on same-address collision).
// Infers BRAM (or URAM on UltraScale+ when RAM_STYLE="ultra") in Vivado.
`timescale 1ns/1ps
module ram_sdp #(
  parameter DW = 32,
  parameter AW = 10,
  parameter DEPTH = (1 << AW),
  parameter RAM_STYLE = "block"
) (
  input  wire          clk,
  input  wire          we,
  input  wire [AW-1:0] waddr,
  input  wire [DW-1:0] wdata,
  input  wire [AW-1:0] raddr,
  output reg  [DW-1:0] rdata
);
  (* ram_style = RAM_STYLE *) reg [DW-1:0] mem [0:DEPTH-1];
  always @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
    rdata <= mem[raddr];
  end
endmodule

// True dual-port RAM. Port A writes during build and reads after build;
// port B is a synchronous read port in both phases. Read latency is one cycle.
module ram_tdp_1w2r #(
  parameter DW = 32,
  parameter AW = 10,
  parameter DEPTH = (1 << AW),
  parameter RAM_STYLE = "block"
) (
  input wire clk,
  input wire we_a,
  input wire [AW-1:0] addr_a,
  input wire [DW-1:0] wdata_a,
  output reg [DW-1:0] rdata_a,
  input wire [AW-1:0] addr_b,
  output reg [DW-1:0] rdata_b
);
  (* ram_style = RAM_STYLE *) reg [DW-1:0] mem [0:DEPTH-1];
  always @(posedge clk) begin
    if (we_a) mem[addr_a] <= wdata_a;
    rdata_a <= mem[addr_a];
  end
  always @(posedge clk) rdata_b <= mem[addr_b];
endmodule
