// Two independent synchronous reads per table, assigned fairly to CUs.
// grant is the union of port owners; rsp_owner is delayed by one cycle.
module cse_mem_rr_arb2 #(
    parameter int unsigned N_CU = 4,
    parameter int unsigned AW = 15
) (
    input  logic                        clk,
    input  logic                        rst_n,
    input  logic [N_CU-1:0]             req,
    input  logic [N_CU-1:0][AW-1:0]     req_addr,
    output logic [N_CU-1:0]             grant,
    output logic [1:0][AW-1:0]          mem_addr,
    output logic [1:0][N_CU-1:0]        rsp_owner
);
  localparam int IW = (N_CU < 2) ? 1 : $clog2(N_CU);
  logic [IW-1:0] head, head_next;
  logic [1:0][N_CU-1:0] issued;
  logic any_grant;

  always_comb begin
    int unsigned count;
    grant = '0;
    issued = '0;
    mem_addr = '0;
    head_next = head;
    count = 0;
    for (int off = 0; off < N_CU; ++off) begin
      int unsigned idx;
      idx = int'(head) + off;
      if (idx >= N_CU) idx -= N_CU;
      if (req[idx] && count < 2) begin
        grant[idx] = 1'b1;
        issued[count][idx] = 1'b1;
        mem_addr[count] = req_addr[idx];
        head_next = IW'((idx == N_CU-1) ? 0 : idx+1);
        count++;
      end
    end
    any_grant = (count != 0);
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      head <= '0;
      rsp_owner <= '0;
    end else begin
      rsp_owner <= issued;
      if (any_grant) head <= head_next;
    end
  end
endmodule
