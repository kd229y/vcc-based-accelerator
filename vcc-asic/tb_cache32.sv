`timescale 1ns/1ps
// Compile with VCC_DELTA and VCC_FPGA. Exercise every physical cache
// address, eviction on the 33rd cell, and a change at the final offset.
module tb_cache32;
    logic clk = 0, rst = 1, begin_frame = 0, commit = 0, commit_sram = 0, frame_buf = 0;
    logic dir_we = 0, cell_we = 0, stage_we = 0, changed = 0;
    logic [15:0] stage_address;
    logic [32:0] stage_data, scratch_data, scratch_pipe;
    wire [13:0] scratch_addr;
    logic req = 0;
    logic [15:0] req_addr, req_base;
    wire grant, busy, failed;
    wire [1:0] map_valid;
    wire [32:0] data;
    wire [31:0] fills;
    always #5 clk = !clk;

    function automatic logic [32:0] point(input int addr);
        return {changed && addr == 2047, 32'(addr)};
    endfunction
    always_ff @(posedge clk) begin
        scratch_pipe <= point(int'(scratch_addr));
        scratch_data <= scratch_pipe;
    end

    nor_pts_store #(.N_CU(1), .LINES(32), .LINE_POINTS(64)) dut (
        .clk, .rst, .begin_frame, .commit, .commit_sram, .frame_buf, .kept(16'd2112),
        .dir_we, .cell_we, .stage_we, .stage_address, .stage_data, .scratch_addr, .scratch_data,
        .history_req(1'b0), .history_slot('0), .history_pos('0),
        .history_valid(), .history_last(), .history_length(), .history_q(),
        .req, .req_buf(frame_buf), .req_addr, .req_base, .req_count(7'd64), .grant, .data,
        .busy, .failed, .map_valid, .fills, .hits(), .flash_cycles(), .debug_fill_offset(),
        .debug_fill_count(), .debug_state(), .cs_n(), .sck(), .dq_i('0), .dq_o(), .dq_oe());

    task automatic publish(input int frame);
        frame_buf = frame[0];
        changed = frame == 2;
        commit_sram = frame != 0;
        begin_frame = 1;
        @(negedge clk);
        begin_frame = 0;
        dir_we = 1;
        for (int i = 0; i < 33; i++) begin
            // Inverse Morton order, so cell slots and spatial keys agree.
            stage_address = 16'((i&1) + 2*((i>>3)&1) + 20*(((i>>1)&1) + 2*((i>>4)&1))
                              + 400*(((i>>2)&1) + 2*((i>>5)&1)));
            stage_data = 33'(32768+i);
            @(negedge clk);
        end
        dir_we = 0;
        cell_we = 1;
        for (int i = 0; i < 33; i++) begin
            stage_address = 16'(i);
            stage_data = {10'b0, 7'd64, 16'(64*i)};
            @(negedge clk);
        end
        cell_we = 0;
        stage_we = 1;
        for (int i = 0; i < 2112; i++) begin
            stage_address = 16'(i);
            stage_data = point(i);
            @(negedge clk);
        end
        stage_we = 0;
        commit = 1;
        @(negedge clk);
        commit = 0;
        while (busy) @(negedge clk);
        if (failed || !map_valid[frame_buf]) $fatal(1, "Publication failed");
    endtask

    task automatic read_point(input int addr);
        req_base = 16'(addr & ~63);
        req_addr = 16'(addr);
        req = 1;
        #1;
        while (!grant) @(negedge clk);
        @(negedge clk);
        req = 0;
        if (data !== point(addr)) $fatal(1, "Mismatch at point %0d", addr);
    endtask

    initial begin
        repeat (3) @(negedge clk);
        rst = 0;
        publish(0);
        for (int pass = 0; pass < 2; pass++)
            for (int i = 0; i < 2048; i++) read_point(i);
        if (fills != 32 || dut.evictions != 0) $fatal(1, "32 full cells did not fit");
        publish(1);
        if (dut.retained_lines != 32) $fatal(1, "Retag of full lines failed");
        read_point(63);     // Touch cell 0, making cell 1 the oldest.
        read_point(2111);   // Cell 32 evicts cell 1.
        read_point(0);
        if (fills != 33 || dut.evictions != 1) $fatal(1, "Incorrect eviction");
        read_point(127);
        if (fills != 34 || dut.evictions != 2) $fatal(1, "Incorrect LRU victim");
        publish(2);
        if (dut.retained_lines != 31 || dut.delta_points != 64) $fatal(1, "Missed last-point change");
        read_point(2047);
        if (dut.stage_fills != 1 || fills != 34) $fatal(1, "Expected patch refill");
        $display("PASS: 32 x 64 cache, LRU eviction, cross-frame reuse and patch at offset 63");
        $finish;
    end
    initial #2000000 $fatal(1, "Cache test timeout");
endmodule
