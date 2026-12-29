`timescale 1ns/1ps
// 50 MHz FPGA stand-in for the burst array. Only a completed burst is
// visible to the controller. Prefetch one 256-bit word per clock, then
// release it at ceil((300 + 5*(length-1))/20) clocks. Program takes 20 us.
// Only one map is accessible while the builder and planner are interlocked.
module fpga_flash #(
    parameter int WORDS = 1463,
    localparam int AW = $clog2(WORDS)
) (
    input logic clk, rst, rd_en, wr_en, verify,
    input logic [AW-1:0] address,
    input logic [4:0] length,
    input logic [15:0][255:0] tx,
    output logic [15:0][255:0] rx,
    output logic rd_busy, wr_busy, verify_error
);
    // Seven 33-bit point offsets. The 25 padding bits always read zero.
    (* ram_style = "block" *) logic [230:0] memory [0:WORDS-1];
    logic [230:0] word_q;
    logic [AW-1:0] cursor;
    logic [4:0] remaining, index;
    logic [3:0] response_index;
    logic return_word, checking;
    logic [9:0] delay_left;
    wire transfer = remaining != 0;

    always_ff @(posedge clk) begin
        if (transfer && wr_busy) memory[cursor] <= tx[index[3:0]][230:0];
        if (transfer && rd_busy) word_q <= memory[cursor];
        if (return_word) rx[response_index] <= {25'd0, word_q};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            {rd_busy, wr_busy, return_word, verify_error, checking} <= '0;
            remaining <= 0;
            delay_left <= 0;
        end else begin
            return_word <= transfer && rd_busy;
            response_index <= index[3:0];
            if (rd_en || wr_en) begin
                rd_busy <= rd_en;
                wr_busy <= wr_en;
                cursor <= address;
                remaining <= length;
                index <= 0;
                checking <= verify;
                verify_error <= 0;
                delay_left <= wr_en ? 10'd1000 : 10'd15 + ((10'(length) + 2) >> 2);
            end else begin
                if (return_word && checking && word_q != tx[response_index][230:0])
                    verify_error <= 1;
                if (transfer) begin
                    cursor <= cursor + 1'b1;
                    index <= index + 1'b1;
                    remaining <= remaining - 1'b1;
                end
                if (delay_left != 0) begin
                    delay_left <= delay_left - 1'b1;
                    if (delay_left == 1) begin
                        rd_busy <= 0;
                        wr_busy <= 0;
                    end
                end
            end
        end
    end
endmodule
