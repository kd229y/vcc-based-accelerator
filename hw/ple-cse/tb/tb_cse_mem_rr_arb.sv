module tb_cse_mem_rr_arb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;
  logic [3:0] req, grant, rsp_valid;
  logic [3:0][7:0] req_addr;
  logic [7:0] mem_addr;
  int errors = 0;

  cse_mem_rr_arb #(.N_CU(4), .AW(8)) dut (.*);

  task automatic check_grant(input int owner);
    if (grant !== (4'b0001 << owner) || mem_addr !== req_addr[owner]) begin
      $display("ERROR grant owner=%0d got=%b addr=%h", owner, grant, mem_addr);
      errors++;
    end
  endtask

  initial begin
    req = '0;
    for (int i = 0; i < 4; ++i) req_addr[i] = 8'(16 + i);
    repeat (2) @(negedge clk);
    rst_n = 1'b1;
    req = '1;
    for (int k = 0; k < 8; ++k) begin
      #1; check_grant(k % 4);
      @(posedge clk);
      #1;
      if (rsp_valid !== (4'b0001 << (k % 4))) begin
        $display("ERROR response owner step=%0d got=%b", k, rsp_valid);
        errors++;
      end
      @(negedge clk);
    end
    req = 4'b1010;
    for (int k = 0; k < 8; ++k) begin
      int owner;
      owner = (k % 2 == 0) ? 1 : 3;
      #1; check_grant(owner);
      @(posedge clk);
      #1;
      if (rsp_valid !== (4'b0001 << owner)) begin
        $display("ERROR sparse response owner step=%0d got=%b", k, rsp_valid);
        errors++;
      end
      @(negedge clk);
    end
    req = '0;
    @(posedge clk);
    #1;
    if (grant !== '0 || rsp_valid !== '0) begin
      $display("ERROR idle grant=%b response=%b", grant, rsp_valid);
      errors++;
    end
    $display("TB_CSE_MEM_RR errors=%0d", errors);
    if (errors != 0) $fatal(1, "round-robin arbitration failed");
    $finish;
  end
endmodule
