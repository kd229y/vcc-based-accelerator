`timescale 1ns/1ps

// Simulation replacement for the SPI store. The original CSE expects a point
// on the clock after grant. Only the owning CU advances on a cache hit.
module nor_pts_store #(
    parameter int N_CU = 4,
    parameter int N_PT = 10240,
    parameter bit QUAD_READ = 0, // unused SPI compatibility ports
    parameter int LINES = 32,
    parameter int LINE_POINTS = 64
) (
    input logic clk, rst, begin_frame, commit, commit_sram, frame_buf,
    output logic pts_ready,
    input logic stage_we,
    input logic [15:0] stage_address, kept,
    input logic [32:0] stage_data,
    input logic [N_CU-1:0] req, req_buf,
    input logic [N_CU-1:0][15:0] req_addr, req_base,
    input logic [N_CU-1:0][6:0] req_count,
    output logic [N_CU-1:0] grant,
    output logic [N_CU-1:0][32:0] data,
    output logic busy, failed,
    output logic [1:0] map_valid,
    output logic [31:0] flash_cycles, hits, fills,
    output logic [6:0] debug_fill_count, debug_fill_offset,
    output logic [4:0] debug_state,
    output logic cs_n, sck,
    input logic [3:0] dq_i,
    output logic [3:0] dq_o, dq_oe
);
    localparam int WORD_POINTS = 7;  // 7 x 33 bits per 256-bit word
    localparam int BURST = 16;
    localparam int SLOT_WORDS = (N_PT + WORD_POINTS - 1) / WORD_POINTS;
    localparam int AW = $clog2(N_PT);
    localparam int LW = $clog2(LINES);
    // A 4x4x4 cell can contain 64 points. Counts need 7 bits, but its
    // zero-based point offsets only need 6. Keep flash lanes independent.
    localparam int OW = $clog2(LINE_POINTS);
    localparam int CACHE_AW = LW + OW;
`ifndef SYNTHESIS
    initial begin
        if (LINES < 2 || (1 << LW) != LINES || LINE_POINTS < 64 || (1 << OW) != LINE_POINTS)
            $fatal(1, "Invalid PTS cache geometry: %0d x %0d", LINES, LINE_POINTS);
    end
`endif
    typedef enum logic [4:0] {
        IDLE, PACK_POINT, PROGRAM, WAIT_PROGRAM, VERIFY, WAIT_VERIFY,
        READ_CELL, WAIT_CELL, COPY_FLASH, PROBE, LOCATE, WAIT_PROBE, NEXT_BURST
    } state_t;
    state_t state;
    assign {cs_n, sck, dq_o, dq_oe} = {1'b1, 9'b0};
    assign busy = state != IDLE;
    // On a failed verify, drain the builder but never publish this map.
    assign pts_ready = state == IDLE;
    assign debug_state = state;

    logic [BURST-1:0][255:0] tx, rx;
    logic [255:0] read_word;
    logic rd_valid, rd_last, rd_busy, wr_busy, wr_done;
    logic rd_en, wr_en;
    localparam int WORD_AW = $clog2(SLOT_WORDS);
    localparam int GROUPS = (SLOT_WORDS + BURST - 1) / BURST;
    logic [WORD_AW-1:0] word_base, previous_words;
    logic [4:0] word_count;
    int rx_index, points, packed_count;
    int programs, read_words, read_bursts, stage_fills, evictions;
    assign wr_en = state == PROGRAM;
    logic compare_start;
    int probe_words, verified_words, skipped_programs;
    logic verify_error;
    wire [WORD_AW-1:0] end_word = word_base + WORD_AW'(word_count);
    // A shorter final burst can match a prefix of a longer old burst.
    // Never reject that prefix based on the signature of the whole old burst.
    wire same_span = word_count == 5'd16 || end_word == previous_words;
    wire in_previous = end_word <= previous_words;
    int transfer_len;
    assign rd_en = state == READ_CELL || state == VERIFY || compare_start;
    assign transfer_len = int'(word_count);

`ifdef VCC_FPGA
    fpga_flash #(.WORDS(SLOT_WORDS)) flash (
        .clk, .rst, .rd_en, .wr_en, .verify(state == VERIFY || compare_start),
        .address(11'(word_base)),
        .length(5'(transfer_len)), .tx, .rx, .rd_busy, .wr_busy, .verify_error
    );
`else
    // Both the FPGA proxy and the array use one physical point slot.
    mem_array_model_burst #(.DEPTH(SLOT_WORDS)
`ifdef VCC_READ_NS
        , .READ_LATENCY_NS(`VCC_READ_NS)
`endif
    ) flash (
        .rst_n(!rst), .rd_en, .wr_en, .burst_en(1'b1),
        .burst_len(8'(transfer_len)), .addr(19'(word_base)),
        .wr_data(tx[0]), .wr_burst_data(tx), .rd_data(read_word),
        .rd_valid, .rd_last, .rd_busy, .wr_done, .wr_busy
    );

    // Same exact equality rule as the FPGA proxy, including padding in the array.
    always_comb begin
        verify_error = 0;
        for (int j=0;j<BURST;j++)
            if (j < word_count && rx[j] !== tx[j]) verify_error = 1;
    end

    // Check that the simulator actually serviced the sub-clock events.
    time read_start, write_start;
    int requested_words;
    always @(posedge rd_en) begin
        read_start = $time;
        requested_words = transfer_len;
    end
    always @(posedge wr_en) write_start = $time;
    always @(posedge wr_done)
        if ($time - write_start != 64'(flash.PROGRAM_LATENCY_NS))
            $fatal(1, "Unexpected program duration");

    // The array pulses valid for 1 ns. Capture on the array side, then drain
    // a completed burst at one point per SRAM write, not 256 bits per 5 ns.
    always @(posedge rd_valid or posedge rst) begin
        if (rst) rx_index <= 0;
        else begin
            if ($time - read_start != 64'(flash.READ_LATENCY_NS) +
                64'(rx_index) * flash.BURST_WORD_INTERVAL_NS)
                $fatal(1, "Unexpected burst timing");
            if (rd_last != (rx_index == requested_words - 1)) $fatal(1, "Bad burst length");
            rx[rx_index] <= read_word;
            rx_index <= rd_last ? 0 : rx_index + 1;
        end
    end

`endif
    logic [32:0] cache_q, fill_data;
    logic [LW-1:0] fill_line, hit_line, victim;
    logic [CACHE_AW-1:0] cache_addr, cache_read_addr;
    logic [16:0] tags [LINES];
    logic [LINES-1:0] valid;
    int age [LINES];
    int stamp, head, owner, base, offset, count, lane;
    bit lru, hit;
    // The CU retries the same point after a refill. Count it once, as a miss.
    logic retry;
    logic [16:0] missed_point;
    int direct_hits;
    // Negative filter only. Equality MUST go to a full NOR probe and comparison.
    // A zero point has zero contribution, as does any zero padding in a word.
    // The previous_words watermark invalidates all tags on reset/verify failure.
    (* ram_style = "distributed" *) logic [11:0] signatures [0:GROUPS-1];
    logic [11:0] saved_sig, pack_sig;
    wire [11:0] folded = stage_data[11:0] ^ stage_data[23:12] ^ {stage_data[32:24],3'b0};
    wire [11:0] next_sig = pack_sig ^ (lane[0] ? {folded[8:0],folded[11:9]} : folded);
    wire probe_allowed = in_previous && (!same_span || saved_sig == pack_sig);
    always_ff @(posedge clk) begin
        if (rst || begin_frame || state == NEXT_BURST) pack_sig <= 0;
        else if (stage_we && pts_ready && !failed) begin
            if (lane == 0) saved_sig <= signatures[word_base[WORD_AW-1:4]];
            pack_sig <= next_sig;
        end
        if (state == NEXT_BURST && !rst)
            signatures[word_base[WORD_AW-1:4]] <= pack_sig;
    end
`ifdef VCC_FPGA
    // newer[i][j] means line i was touched after j. A valid line with
    // no older peers is the victim. This avoids a serial age scan.
    logic [LINES-1:0] newer [LINES];
    logic [LW-1:0] touched;
    assign lru = 1;
    assign touched = state == IDLE ? hit_line : fill_line;
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int i = 0; i < LINES; ++i) newer[i] <= '0;
        end else if ((|grant) || ((state == COPY_FLASH) && offset+1 == count)) begin
            for (int i = 0; i < LINES; ++i) begin
                if (touched == LW'(i)) newer[i] <= ~(LINES'(1) << i);
                else newer[i][touched] <= 0;
            end
        end
    end
`else
    initial lru = $test$plusargs("lru") || $test$plusargs("reuse-lru");
`endif
    assign debug_fill_count = 7'(count);
    assign debug_fill_offset = 7'(offset);
    assign compare_start = state == PROBE;
    assign cache_read_addr = cache_addr;
    `ifndef SYNTHESIS
    logic [32:0] expected_pts [N_PT];
    always_ff @(posedge clk) if (stage_we && int'(stage_address) < N_PT)
        expected_pts[stage_address[AW-1:0]] <= stage_data;
`endif
    wire [3:0] lane_word = 4'((7'(lane) * 15'd147) >> 10);
    wire [2:0] lane_point = 3'(lane - int'(lane_word)*7);
    assign fill_data = rx[lane_word][lane_point*33 +: 33];
    ram_sdp #(.DW(33), .AW(CACHE_AW), .DEPTH(LINES*LINE_POINTS)) cache (
        .clk, .we(state == COPY_FLASH),
        .waddr({fill_line, OW'(offset)}), .wdata(fill_data),
        .raddr(cache_read_addr), .rdata(cache_q)
    );
    for (genvar cu = 0; cu < N_CU; ++cu) assign data[cu] = cache_q;

    // One port shared round-robin, fully associative tags. FIFO timestamps
    // change only on fills. LRU refreshes them on every granted access.
    always_comb begin
        owner = head;
        for (int n = N_CU-1; n >= 0; --n)
            if (req[(head+n)%N_CU]) owner = (head+n)%N_CU;
        hit = 0;
        hit_line = 0;
        victim = 0;
        for (int i = 0; i < LINES; ++i) begin
            if (valid[i] && tags[i] == {req_buf[owner],req_base[owner]}) begin
                hit = 1;
                hit_line = LW'(i);
            end
`ifdef VCC_FPGA
            if (!valid[i] || ((&valid) && !(|newer[i]))) victim = LW'(i);
`else
            if (!valid[i] || (valid[victim] && age[i] < age[victim])) victim = LW'(i);
`endif
        end
        cache_addr = {hit_line, OW'(req_addr[owner] - req_base[owner])};
        grant = '0;
        if (state == IDLE && !begin_frame && !commit && req[owner] &&
            map_valid[req_buf[owner]] && hit) grant[owner] = 1;
    end

    // For 1..105 points, ceil(n/7) = floor((n+6)*147/1024).
    // Saturate longer PACK requests at 16 words. A cell never needs over 70 points.
    function automatic logic [4:0] small_words(input logic [6:0] n);
        logic [14:0] product;
        product = 15'(n + 7'd6) * 15'd147;
        return product[14:10];
    endfunction
    function automatic logic [4:0] burst_words(input int remaining);
        return remaining > 105 ? 5'd16 : small_words(remaining[6:0]);
    endfunction
    // 8 mod 7 = 1. Five octal digits sum to at most 31. Compute
    // the remainder separately from the quotient to shorten the LOCATE path.
    function automatic logic [2:0] rem7(input logic [13:0] a);
        logic [4:0] s;
        s = 5'(a[2:0])+5'(a[5:3])+5'(a[8:6])+5'(a[11:9])+5'(a[13:12]);
        case (s)
            0,7,14,21,28: return 0;
            1,8,15,22,29: return 1;
            2,9,16,23,30: return 2;
            3,10,17,24,31: return 3;
            4,11,18,25: return 4;
            5,12,19,26: return 5;
            default: return 6;
        endcase
    endfunction
    wire [2:0] start_lane = rem7(base[13:0]);
    wire [28:0] base_product = 29'(base[13:0]) * 29'd18725;
    wire [6:0] cell_points = count[6:0] + {4'd0,start_lane};
    wire [4:0] cell_words = small_words(cell_points);
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (!rst && state == LOCATE) begin
        if (int'(base_product[28:17]) != base/7 || int'(start_lane) != base%7 ||
            int'(cell_words) != (base%7 + count + 6)/7)
            $fatal(1,"Bad burst arithmetic");
    end
`endif

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            {map_valid, valid, failed, hits, fills, flash_cycles} <= '0;
            head <= 0;
            stamp <= 0;
            packed_count <= 0;
            previous_words <= 0;
            probe_words <= 0;
            verified_words <= 0;
            skipped_programs <= 0;
            programs <= 0;
            read_words <= 0;
            read_bursts <= 0;
            stage_fills <= 0;
            evictions <= 0;
            retry <= 0;
            direct_hits <= 0;
        end else if (begin_frame) begin
`ifndef SYNTHESIS
            if (busy) $fatal(1, "Frame started during memory transfer");
`endif
            valid <= '0;
            map_valid <= '0;
            stamp <= 0;
            word_base <= 0;
            packed_count <= 0;
            lane <= 0;
            tx <= '0;
            flash_cycles <= 0;
            failed <= 0;
            head <= 0;
            retry <= 0;
        end else begin
            if (!req[head] || {req_buf[head], req_addr[head]} != missed_point)
                retry <= 0;
`ifndef SYNTHESIS
            if (stage_we && !failed && (!pts_ready || int'(stage_address) != packed_count ||
                stage_address >= kept || int'(kept) > N_PT)) $fatal(1,"Out-of-order PTS stream");
            if (commit && !pts_ready) $fatal(1,"Commit before burst drained");
`endif
            if ((state >= PACK_POINT && state <= WAIT_VERIFY) || state == PROBE || state == WAIT_PROBE || state == NEXT_BURST)
                flash_cycles <= flash_cycles + 1;
            case (state)
                IDLE: if (commit) begin
                    if (failed || commit_sram || int'(kept) > N_PT || packed_count != int'(kept))
                        failed <= 1;
                    else begin
                        if (kept == 0) previous_words <= 0;
                        map_valid[frame_buf] <= 1;
                    end
                end else if (stage_we && !failed) begin
                    if (lane == 0) begin
                        points <= int'(kept);
                        word_count <= burst_words(int'(kept) - packed_count);
                    end
                    tx[lane_word][lane_point*33 +: 33] <= stage_data;
                    packed_count <= packed_count + 1;
                    lane <= lane + 1;
                    if (packed_count+1 == int'(kept) || lane+1 == BURST*WORD_POINTS)
                        state <= PACK_POINT;
                end else if (req[owner] && map_valid[req_buf[owner]]) begin
`ifndef SYNTHESIS
                    if (req_count[owner] == 0 || int'(req_count[owner]) > LINE_POINTS ||
                        req_addr[owner] < req_base[owner] ||
                        int'(req_addr[owner]) >= int'(req_base[owner]) + int'(req_count[owner]) ||
                        int'(req_base[owner]) + int'(req_count[owner]) > N_PT)
                        $fatal(1, "Bad CSE point address");
`endif
                    if (hit) begin
                        hits <= hits + 1;
                        if (!retry || owner != head || {req_buf[owner], req_addr[owner]} != missed_point)
                            direct_hits <= direct_hits + 1;
                        retry <= 0;
                        if (lru) age[hit_line] <= stamp;
                        stamp <= stamp + 1;
                        head <= (owner + 1) % N_CU;
                    end else begin
                        retry <= 1;
                        missed_point <= {req_buf[owner], req_addr[owner]};
                        base <= int'(req_base[owner]);
                        count <= int'(req_count[owner]);
                        offset <= 0;
                        fill_line <= victim;
                        tags[victim] <= {req_buf[owner],req_base[owner]};
                        valid[victim] <= 0;
                        if (valid[victim]) evictions <= evictions + 1;
                        head <= owner;
                        fills <= fills + 1;
                        state <= LOCATE;
                    end
                end
                LOCATE: begin
                    word_base <= WORD_AW'(base_product[28:17]);
                    lane <= int'(start_lane);
                    word_count <= cell_words;
                    state <= READ_CELL;
                end
                PACK_POINT: state <= probe_allowed ? PROBE : PROGRAM;
                PROBE: begin
                    probe_words <= probe_words + int'(word_count);
                    state <= WAIT_PROBE;
                end
                WAIT_PROBE: if (!rd_busy) begin
                    if (verify_error) state <= PROGRAM;
                    else begin
                        skipped_programs <= skipped_programs + 1;
                        state <= NEXT_BURST;
                    end
                end
                PROGRAM: begin
                    programs <= programs + 1;
                    state <= WAIT_PROGRAM;
                end
                WAIT_PROGRAM: if (!wr_busy) state <= VERIFY;
                VERIFY: begin
                    verified_words <= verified_words + int'(word_count);
                    state <= WAIT_VERIFY;
                end
                WAIT_VERIFY: if (!rd_busy) begin
                    if (verify_error) begin
                        failed <= 1;
                        previous_words <= 0;
                        state <= IDLE;
                    end else state <= NEXT_BURST;
                end
                NEXT_BURST: begin
                    if (packed_count == points) previous_words <= end_word;
                    word_base <= end_word;
                    lane <= 0;
                    tx <= '0;
                    state <= IDLE;
                end
                READ_CELL: begin
                    read_words <= read_words + int'(word_count);
                    read_bursts <= read_bursts + 1;
                    state <= WAIT_CELL;
                end
                WAIT_CELL: if (!rd_busy) state <= COPY_FLASH;
                COPY_FLASH: begin
`ifndef SYNTHESIS
                    if (offset < 0 || offset >= LINE_POINTS || offset >= count)
                        $fatal(1, "Bad cache fill offset %0d, length %0d", offset, count);
                    // Simulation scoreboard only. The current replay never queries
                    // the old buffer after swapping to a new frame.
                    if (tags[fill_line][16] == frame_buf && fill_data !== expected_pts[base+offset])
                        $fatal(1, "Cache refill differs from built PTS at %0d", base+offset);
`endif
                    if (offset + 1 == count) begin
                        age[fill_line] <= stamp;
                        stamp <= stamp + 1;
                        valid[fill_line] <= 1;
                        state <= IDLE;
                    end else begin
                        offset <= offset + 1;
                        if (lane + 1 == BURST*WORD_POINTS) begin
                            word_base <= end_word;
                            word_count <= burst_words(count - offset - 1);
                            lane <= 0;
                            state <= READ_CELL;
                        end else lane <= lane + 1;
                    end
                end
                default: begin
                    failed <= 1;
                    state <= IDLE;
                end
            endcase
        end
    end
endmodule
