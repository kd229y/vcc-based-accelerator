`timescale 1ns/1ps

module tb_nor_pts_store;
    logic clk = 0;
    always #5 clk = !clk;
    logic rst = 1, frame_begin = 0, commit = 0, buf_id = 0, stage_we = 0;
    logic [15:0] stage_addr, kept;
    logic [32:0] stage_data;
    logic [3:0] req = 0, req_buf = 0, grant;
    logic [3:0][15:0] req_addr, req_base;
    logic [3:0][6:0] req_count;
    logic [3:0][32:0] data;
    logic busy, failed, cs_n, sck, miso = 0;
    logic [1:0] map_valid;
    logic [31:0] flash_cycles, hits, fills;
    logic [3:0] dq_o, dq_oe;
    logic wel = 0;
    bit corrupt = 0;
    byte flash [0:2047];
    int bytes_in_frame, programs = 0, erases = 0;

    nor_pts_store #(.N_PT(128)) dut (
        .clk, .rst, .begin_frame(frame_begin), .commit, .frame_buf(buf_id),
        .stage_we, .stage_address(stage_addr), .kept, .stage_data,
        .req, .req_buf, .req_addr, .req_base, .req_count, .grant, .data,
        .busy, .failed, .map_valid, .flash_cycles, .hits, .fills,
        .cs_n, .sck, .dq_i({2'b11, miso, 1'b0}), .dq_o, .dq_oe
    );

    task automatic receive(output logic [7:0] value);
        for (int bit_id = 7; bit_id >= 0; bit_id--) begin
            @(posedge sck);
            if (!dq_oe[0]) $fatal(1, "Flash command bit was not driven");
            value[bit_id] = dq_o[0];
        end
    endtask

    task automatic transmit(input logic [7:0] value);
        for (int bit_id = 7; bit_id >= 0; bit_id--) begin
            @(negedge sck);
            miso = value[bit_id];
            @(posedge sck);
        end
    endtask

    initial forever begin
        logic [7:0] opcode, rx;
        logic [23:0] address;
        int slot, offset, length;
        @(negedge cs_n);
        receive(opcode);
        if (opcode == 8'hD8 || opcode == 8'h02 || opcode == 8'h0B) begin
            receive(address[23:16]); receive(address[15:8]); receive(address[7:0]);
            if (address[23:18] != 6'h20 && address[23:18] != 6'h21)
                $fatal(1, "Address outside the reserved slots: %h", address);
            slot = address[18] ? 1024 : 0;
            offset = int'(address[9:0]);
        end
        case (opcode)
            8'h06: wel = 1;
            8'h05: transmit({6'd0, wel, 1'b0});
            8'hD8: begin
                if (!wel || offset != 0) $fatal(1, "Unarmed or misaligned erase");
                for (int i = 0; i < 1024; i++) flash[slot+i] = 8'hFF;
                erases++;
                wel = 0;
            end
            8'h02: begin
                if (!wel || offset % 256 != 0) $fatal(1, "Unarmed or misaligned page program");
                length = bytes_in_frame - offset < 256 ? bytes_in_frame - offset : 256;
                for (int i = 0; i < length; i++) begin
                    receive(rx);
                    flash[slot+offset+i] &= rx;
                end
                if (corrupt) flash[slot+offset] ^= 8'h01;
                programs++;
                wel = 0;
            end
            8'h0B: begin
                repeat (8) @(posedge sck);
                // Reads can terminate on any byte boundary. Do not issue data after CS rises.
                fork : read_until_cs
                    begin
                        for (int i = offset; i < 1024; i++) transmit(flash[slot+i]);
                    end
                    begin
                        @(posedge cs_n);
                    end
                join_any
                disable read_until_cs;
            end
            default: $fatal(1, "Unexpected Flash command: %h", opcode);
        endcase
        wait (cs_n);
    end

    function automatic logic [32:0] point(input int index, revision);
        return {1'b1, (32'hA12340BC + 32'(index + 1000 * revision))};
    endfunction

    task automatic make_map(input bit buffer_id, input int count, revision, input bit expect_failure = 0);
        @(negedge clk);
        buf_id = buffer_id;
        frame_begin = 1;
        kept = 16'(count);
        bytes_in_frame = count * 5;
        @(negedge clk);
        frame_begin = 0;
        stage_we = 1;
        // Scatter may write points in any order.
        for (int index = count-1; index >= 0; index--) begin
            stage_addr = 16'(index);
            stage_data = point(index, revision);
            @(negedge clk);
        end
        stage_we = 0;
        commit = 1;
        @(negedge clk);
        commit = 0;
        wait (!busy);
        @(negedge clk);
        if (failed !== expect_failure || map_valid[buffer_id] === expect_failure)
            $fatal(1, "Commit failed=%b valid=%b", failed, map_valid);
    endtask

    task automatic read_cell(input bit buffer_id, input int base, count, revision);
        @(negedge clk);
        req_buf = {4{buffer_id}};
        req_base = {4{16'(base)}};
        req_count = {4{7'(count)}};
        req_addr = {16'(base+1), 16'(base), 16'(base+1), 16'(base)};
        req = 4'hF;
        do @(posedge clk); while (grant != 4'hF);
        @(negedge clk);
        req = 0;
        if (data !== {point(base+1, revision), point(base, revision), point(base+1, revision), point(base, revision)})
            $fatal(1, "Incorrect point data: %h", data);
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst = 0;
        make_map(0, 65, 0);
        if (programs != 2 || erases != 1) $fatal(1, "Page split was incorrect");
        read_cell(0, 49, 16, 0); // crosses an SPI program page boundary
        read_cell(0, 49, 16, 0);
        repeat (3) @(negedge clk); // allow the registered telemetry to retire
        if (fills != 1 || hits != 8) $fatal(1, "Cache fill/reuse or multicast failed");
        // Issue a hit, then cancel before the three lookup stages can grant it.
        req = 4'hF;
        @(negedge clk);
        req = 0;
        repeat (5) @(negedge clk);
        if (hits != 8 || grant != 0) $fatal(1, "Canceled lookup was counted or granted");
        make_map(1, 65, 1);
        read_cell(1, 49, 16, 1);
        read_cell(0, 49, 16, 0);
        make_map(0, 65, 2);
        read_cell(0, 49, 16, 2);
        corrupt = 1;
        make_map(0, 2, 3, 1);
        if (!map_valid[1]) $fatal(1, "Failed write invalidated the other slot");
        $display("PASS NOR erase/program/verify, two slots, tile cache and four-CU multicast");
        $finish;
    end

    initial begin
        #10_000_000;
        $fatal(1, "Simulation timeout");
    end
endmodule
