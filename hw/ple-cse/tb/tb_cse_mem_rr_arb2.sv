module tb_cse_mem_rr_arb2;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;
  logic [3:0] req, grant;
  logic [3:0][7:0] req_addr;
  logic [1:0][7:0] mem_addr;
  logic [1:0][3:0] rsp_owner;
  int errors = 0;

  cse_mem_rr_arb2 #(.N_CU(4), .AW(8)) dut (.*);

  task automatic check(input int a, input int b);
    logic [3:0] ga, gb;
    ga = 4'(1 << a);
    gb = (b < 0) ? '0 : 4'(1 << b);
    #1;
    if (grant !== (ga | gb) || mem_addr[0] !== req_addr[a] ||
        (b >= 0 && mem_addr[1] !== req_addr[b])) begin
      $display("ERROR grant a=%0d b=%0d got=%b", a, b, grant);
      errors++;
    end
    @(posedge clk);
    #1;
    if (rsp_owner[0] !== ga || rsp_owner[1] !== gb) begin
      $display("ERROR response a=%0d b=%0d got=%b/%b", a, b, rsp_owner[0], rsp_owner[1]);
      errors++;
    end
    @(negedge clk);
  endtask

  initial begin
    req = '0;
    for (int i=0; i<4; ++i) req_addr[i] = 8'(16+i);
    repeat (2) @(negedge clk);
    rst_n = 1'b1;
    req = '1;
    check(0,1); check(2,3); check(0,1); check(2,3);
    req = 4'b1010;
    check(1,3); check(1,3);
    req = 4'b0100;
    check(2,-1); check(2,-1);
    req = '0;
    @(posedge clk);
    #1;
    if (grant !== '0 || rsp_owner !== '0) begin
      $display("ERROR idle grant=%b response=%b", grant, rsp_owner);
      errors++;
    end
    $display("TB_CSE_MEM_RR2 errors=%0d", errors);
    if (errors != 0) $fatal(1, "dual-read arbitration failed");
    $finish;
  end
endmodule
