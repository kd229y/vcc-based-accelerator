// True dual-port RAM in the form that ran on the Nexys A7 (hw/REPORT_v0_opt.md section 8): port A writes or
// reads, never both in one cycle (the read-first form passed simulation but read no obstacles on the board);
// port B only reads. Read latency 1.
module env_tdp_ram #(
    parameter int DW    = 8,
    parameter int DEPTH = 1024,
    parameter int AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [DW-1:0] wdata,
    input  logic [AW-1:0] raddr_a,
    output logic [DW-1:0] rdata_a,
    input  logic [AW-1:0] raddr_b,
    output logic [DW-1:0] rdata_b
);
  (* ram_style = "block" *) logic [DW-1:0] mem [DEPTH];
  logic [AW-1:0] addr_a;
  assign addr_a = we ? waddr : raddr_a;
  always_ff @(posedge clk) begin
    if (we) mem[addr_a] <= wdata;
    else rdata_a <= mem[addr_a];
  end
  always_ff @(posedge clk) rdata_b <= mem[raddr_b];
endmodule
