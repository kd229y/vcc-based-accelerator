// Full board path in simulation: UART -> vcc_v0_uart_top (interlock, word input) -> build -> PLE + CSE (N_CU
// as on the board), then compare the plan with the golden run. Compile with -DSIM_NO_MMCM.
//   +dir=hw/vectors_v0/p100 +plan=plan_s1.txt
module tb_v0_uart_plan;
  localparam int CPB = 4;
  parameter int N_CU = 4;
  logic clk = 0; always #5 clk = ~clk;
  logic rst_btn = 1, rx = 1;
  wire tx; wire [3:0] led;
  vcc_v0_uart_top #(.N_CU(N_CU), .CLKS_PER_BIT(CPB), .IDLE_BITS(12)) dut (.clk, .rst_btn, .uart_rx(rx), .uart_tx(tx), .led);

  task automatic sendb(input logic [7:0] b);
    rx = 0; repeat (CPB) @(posedge clk);
    for (int k = 0; k < 8; k++) begin rx = b[k]; repeat (CPB) @(posedge clk); end
    rx = 1; repeat (CPB) @(posedge clk);
  endtask
  task automatic send32(input logic [31:0] w); for (int k = 0; k < 4; k++) sendb(w[8*k +: 8]); endtask
  task automatic recvb(output logic [7:0] b);
    @(negedge tx); repeat (CPB + CPB / 2) @(posedge clk);
    for (int k = 0; k < 8; k++) begin b[k] = tx; repeat (CPB) @(posedge clk); end
  endtask
  task automatic recv32(output logic [31:0] w); logic [7:0] b; for (int k = 0; k < 4; k++) begin recvb(b); w[8*k +: 8] = b; end endtask
  task automatic wr(input logic [23:0] a, input logic [31:0] d);
    logic [7:0] k; sendb("W"); send32({8'd0, a}); send32(d); recvb(k);
  endtask
  task automatic rd(input logic [23:0] a, output logic [31:0] d);
    fork begin sendb("R"); send32({8'd0, a}); end recv32(d); join
  endtask

  logic [31:0] win [0:700000];
  logic [31:0] meta [0:3];
  int plan[0:600];
  int errs = 0;
  task automatic check(input string what, input longint got, input longint e);
    if (got != e) begin $display("ERROR %s got %0d expected %0d", what, got, e); errs++; end
    else $display("  ok %s = %0d", what, got);
  endtask

  initial begin
    logic [31:0] v; logic [7:0] k; int n, fd, i; string dir, pf;
    if (!$value$plusargs("dir=%s", dir)) dir = "hw/vectors_v0/p100";
    if (!$value$plusargs("plan=%s", pf)) pf = "plan_s1.txt";
    $readmemh({dir, "/meta.hex"}, meta);
    n = meta[0];
    $readmemh({dir, "/points_in.hex"}, win, 0, 3 * n - 1);
    fd = $fopen({dir, "/", pf}, "r"); i = 0;
    while (!$feof(fd) && i < 600) begin if ($fscanf(fd, "%d", plan[i]) == 1) i++; end
    $fclose(fd);
    repeat (20) @(posedge clk); rst_btn = 0; repeat (20) @(posedge clk);
    rd(24'h0100FC, v); $display("ID %h", v);
    wr(24'h010008, n); wr(24'h01000C, 0); wr(24'h010000, 1);
    sendb("P"); send32(24'h01003C); send32(3 * n);
    for (int j = 0; j < 3 * n; j++) send32(win[j]);
    recvb(k);
    do rd(24'h010004, v); while (v[0]);
    check("build status", v[7:4], 0);
    rd(24'h010010, v); check("kept", v, meta[2]);
    rd(24'h010014, v); check("cells", v, meta[3]);
    for (int q = 0; q < 9; q++) $display("  hdr buf0[%0d] = %h", q, dut.u_pc.u_env.g_buf[0].hdr[q]);
    for (int q = 0; q < 4; q++) begin
      wr(24'h000040 + 4 * q, q < 3 ? {plan[2*q+1][15:0], plan[2*q][15:0]} : {16'd0, plan[6][15:0]});
      wr(24'h000050 + 4 * q, q < 3 ? {plan[7+2*q+1][15:0], plan[7+2*q][15:0]} : {16'd0, plan[13][15:0]});
    end
    for (int j = 0; j < 7; j++) wr(24'h000060 + 4 * j, plan[14 + j]);
    wr(24'h000028, 3000);
    wr(24'h000010, 32'hC);
    wr(24'h000000, 32'h5);
    do rd(24'h000004, v); while (!v[1]);
    check("result", v[7:4], plan[21]);
    rd(24'h000080, v); check("iterations", v, plan[22]);
    rd(24'h000088, v); check("path_len", v, plan[28]);
    rd(24'h0000C0, v); $display("  plan cycles %0d", v);
    $display("TB_V0_UART_PLAN %s (%0d errors)", errs == 0 ? "PASS" : "FAIL", errs);
    $finish;
  end
endmodule
