// One synchronous read port shared fairly by N_CU requesters.
// A grant samples the address at this edge; rsp_valid identifies the owner of
// the memory data during the following cycle.
module cse_mem_rr_arb #(
    parameter int unsigned N_CU = 4,
    parameter int unsigned AW = 15
) (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic [N_CU-1:0]              req,
    input  logic [N_CU-1:0][AW-1:0]      req_addr,
    output logic [N_CU-1:0]              grant,
    output logic [AW-1:0]                mem_addr,
    output logic [N_CU-1:0]              rsp_valid
);
  localparam int IW = (N_CU < 2) ? 1 : $clog2(N_CU);
  logic [IW-1:0] head, head_next;
  logic found;

  always_comb begin
    grant = '0;
    mem_addr = '0;
    head_next = head;
    found = 1'b0;
    for (int off = 0; off < N_CU; ++off) begin
      int unsigned idx;
      idx = int'(head) + off;
      if (idx >= N_CU) idx -= N_CU;
      if (!found && req[idx]) begin
        found = 1'b1;
        grant[idx] = 1'b1;
        mem_addr = req_addr[idx];
        head_next = IW'((idx == N_CU - 1) ? 0 : idx + 1);
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      head <= '0;
      rsp_valid <= '0;
    end else begin
      rsp_valid <= grant;
      if (found) head <= head_next;
    end
  end
endmodule
