`timescale 1ns/1ps
module tb_pts_interleaved;
  import ple_cse_pkg::*;
  localparam int N_PT = 10240;
  bit clk = 0;
  always #5 clk = ~clk;
  logic wr_en = 0, wr_buf;
  logic [PT_AW-1:0] wr_addr;
  logic [127:0] wr_data;
  logic [3:0] pt_rd_buf;
  logic [3:0][PT_AW-1:0] pt_addr;
  logic [3:0][PT_DATA_W-1:0] pt_data;
  cse_env_mem #(.NRD(2), .N_PT(N_PT), .SPLIT_RD_BUF(1), .PTS_INTERLEAVED(1)) dut (
    .clk, .rd_buf('0), .dir_rd_buf('0), .cell_rd_buf('0),
    .dir_addr('0), .dir_data(), .cell_addr('0), .cell_data(),
    .pt_rd_buf, .pt_addr, .pt_data,
    .hdr_valid(), .hdr_err(), .hdr_n_pts(), .hdr_n_cells(), .hdr_glo(), .hdr_ghi(),
    .wr_en, .wr_buf, .wr_region(ENV_PTS), .wr_addr, .wr_data
  );

  function automatic logic [PT_DATA_W-1:0] test_point(input int index, input bit buffer_id);
    return PT_DATA_W'({buffer_id, 32'h9234_0000 ^ (index * 7919)});
  endfunction

  task automatic check_reads;
    @(posedge clk);
    @(negedge clk);
    for (int port_id = 0; port_id < 4; ++port_id) begin
      logic [PT_DATA_W-1:0] expected;
      expected = int'(pt_addr[port_id]) < N_PT
                 ? test_point(int'(pt_addr[port_id]), pt_rd_buf[port_id]) : '0;
      if (pt_data[port_id] !== expected)
        $fatal(1, "PTS port %0d buffer %0d addr %0d expected %h got %h",
          port_id, pt_rd_buf[port_id], pt_addr[port_id], expected, pt_data[port_id]);
    end
  endtask

  initial begin
    @(negedge clk);
    for (int buffer_id = 0; buffer_id < 2; ++buffer_id) begin
      for (int index = 0; index < N_PT; ++index) begin
        wr_en = 1;
        wr_buf = 1'(buffer_id);
        wr_addr = PT_AW'(index);
        wr_data = 128'(test_point(index, wr_buf));
        if (buffer_id == 1) begin
          pt_rd_buf = '0;
          for (int port_id = 0; port_id < 4; ++port_id)
            pt_addr[port_id] = PT_AW'(2 * ((index + 3*port_id) % (N_PT/2)) + port_id/2);
          check_reads();
        end else begin
          @(negedge clk);
        end
      end
    end
    wr_en = 0;
    for (int index = 0; index <= N_PT/2; ++index) begin
      pt_rd_buf = index[0] ? 4'b0011 : 4'b1100;
      for (int port_id = 0; port_id < 4; ++port_id)
        pt_addr[port_id] = PT_AW'(2 * ((index + 3*port_id) % (N_PT/2 + 1)) + port_id/2);
      check_reads();
    end
    $display("PASS: PTS four-port reads, both environment buffers, 8192 split and 10240 bounds");
    $finish;
  end
endmodule
