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
    input logic stage_we,
    input logic [15:0] stage_address, kept,
    input logic [32:0] stage_data,
`ifdef VCC_DELTA
    input logic dir_we, cell_we,
    output logic [13:0] scratch_addr,
    input logic [32:0] scratch_data,
    input logic history_req,
    input logic [9:0] history_slot,
    input logic [5:0] history_pos,
    output logic history_valid, history_last,
    output logic [6:0] history_length,
    output logic [47:0] history_q,
`endif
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
        IDLE, PACK_READ, PACK_POINT, PROGRAM, WAIT_PROGRAM, VERIFY, WAIT_VERIFY,
        READ_CELL, WAIT_CELL, COPY_FLASH, STAGE_READ, COPY_STAGE, UPDATE, LOCATE, WAIT_SOURCE, PACK_HASH
    } state_t;
    state_t state;
    assign {cs_n, sck, dq_o, dq_oe} = {1'b1, 9'b0};
    assign busy = state != IDLE;
    assign debug_state = state;

    logic [BURST-1:0][255:0] tx, rx;
    logic [255:0] read_word;
    logic rd_valid, rd_last, rd_busy, wr_busy, wr_done;
    logic rd_en, wr_en;
    int word_base, word_count, rx_index, points, packed_count;
    int programs, read_words, read_bursts, stage_fills, evictions;
    assign wr_en = state == PROGRAM;
    logic compare_start;
    int compare_base, compare_len, transfer_len;
    assign rd_en = state == READ_CELL || state == VERIFY || compare_start;
    assign transfer_len = compare_start ? compare_len : word_count;

`ifdef VCC_FPGA
    logic verify_error;
    fpga_flash #(.WORDS(SLOT_WORDS)) flash (
        .clk, .rst, .rd_en, .wr_en, .verify(state == VERIFY),
        .address(11'(compare_start ? compare_base : word_base)),
        .length(5'(transfer_len)), .tx, .rx, .rd_busy, .wr_busy, .verify_error
    );
`else
    // Slide 4. Only one physical NOR base, matching the FPGA proxy.
    mem_array_model_burst #(.DEPTH(SLOT_WORDS)
`ifdef VCC_READ_NS
        , .READ_LATENCY_NS(`VCC_READ_NS)
`endif
    ) flash (
        .rst_n(!rst), .rd_en, .wr_en, .burst_en(1'b1),
        .burst_len(8'(transfer_len)), .addr(19'((compare_start ? compare_base : word_base))),
        .wr_data(tx[0]), .wr_burst_data(tx), .rd_data(read_word),
        .rd_valid, .rd_last, .rd_busy, .wr_done, .wr_busy
    );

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
    logic [32:0] stage_q, cache_q, fill_data;
    logic [AW-1:0] stage_index;
    logic [LW-1:0] fill_line, hit_line, victim;
    logic [CACHE_AW-1:0] cache_addr, cache_read_addr;
    logic [16:0] tags [LINES];
    logic [LINES-1:0] valid;
    logic [1:0] staged;
    int age [LINES];
    int stamp, head, owner, base, offset, count, lane;
    bit lru, hit;
    // The CU retries the same point after a refill. Count it once, as a miss.
    logic retry;
    logic [16:0] missed_point;
    int direct_hits;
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
        end else if ((|grant) || ((state == COPY_FLASH || state == COPY_STAGE) && offset+1 == count)) begin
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
    assign stage_index = AW'(state == STAGE_READ ? base + offset :
                             (state == PACK_READ || state == PACK_HASH) ? packed_count : 0);
`ifdef VCC_DELTA
    logic ready, replace_base, retag, located, from_patch;
    logic history_fetch;
    int history_words;
    logic [CACHE_AW-1:0] check_addr;
    logic [LW-1:0] retag_line;
    logic [15:0] retag_base;
    logic [13:0] update_addr;
    logic [32:0] patch_q;
    logic [LINES-1:0] inherited;
    int delta_points, compare_words, retained_lines, reused_lines, rebases, delta_cycles;
    int physical_base, logical_base;
    wire [10:0] physical_word = 11'((14'(physical_base) * 29'd18725) >> 17);
    wire [2:0] physical_lane = 3'(physical_base - 7 * int'(physical_word));
    assign scratch_addr = state == UPDATE ? update_addr : stage_index;
    assign stage_q = state == COPY_STAGE ? patch_q : scratch_data;
    assign cache_read_addr = state == UPDATE ? check_addr : cache_addr;
    cell_overlay #(.LINES(LINES), .LINE_POINTS(LINE_POINTS)) overlay (
        .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q, .history_fetch,
        .clk, .rst, .begin_frame, .publish(commit), .incremental(commit_sram),
        .dir_we, .cell_we, .write_addr(stage_address), .write_data(stage_data[22:0]), .kept,
        .ready, .replace_base, .patch_points(delta_points), .scratch_addr(update_addr), .scratch_data,
        .compare_start, .compare_base, .compare_len, .rd_busy, .rx, .valid, .check_addr, .cache_q,
        .retag, .retag_line, .retag_base, .locate(state == LOCATE),
        .logical_base(16'(logical_base)), .logical_count(7'(count)), .fill_line, .located,
        .from_patch, .physical_base, .patch_addr(stage_index), .patch_q
    );

`ifndef SYNTHESIS
    // Independent simulation-only oracle. Never feeds the datapath or a tag.
    logic [32:0] expected_pts [N_PT];
    logic check_response;
    int expected_address;
`ifndef VCC_FPGA
    // Check the actual reused value, including unused lanes and tag/slot.
    always_ff @(posedge clk) if (!rst && overlay.reuse_word) begin
        if (overlay.prefix_word !== flash.mem[int'(overlay.first_word)])
            $fatal(1, "Wrong shared NOR word %0d", overlay.first_word);
    end
`endif
    always_ff @(posedge clk) begin
        if (stage_we && int'(stage_address) < N_PT) expected_pts[stage_address[AW-1:0]] <= stage_data;
        if (!rst && check_response && cache_q !== expected_pts[expected_address])
            $fatal(1, "Stale cached point at %0d", expected_address);
        check_response <= !rst && |grant;
        if (|grant) expected_address <= int'(req_addr[owner]);
        if (state == PACK_POINT && stage_q !== expected_pts[packed_count])
            $fatal(1, "Bad scratch read at %0d", packed_count);
    end
`endif
`else
    assign compare_start = 0;
    assign compare_base = 0;
    assign compare_len = 0;
    assign cache_read_addr = cache_addr;
    ram_sdp #(.DW(33), .AW(AW), .DEPTH(N_PT)) staging (
        .clk, .we(stage_we), .waddr(stage_address[AW-1:0]), .wdata(stage_data),
        .raddr(stage_index), .rdata(stage_q)
    );
`endif
    wire [3:0] lane_word = 4'((7'(lane) * 15'd147) >> 10);
    wire [2:0] lane_point = 3'(lane - int'(lane_word)*7);
    assign fill_data = state == COPY_STAGE ? stage_q : rx[lane_word][lane_point*33 +: 33];
    ram_sdp #(.DW(33), .AW(CACHE_AW), .DEPTH(LINES*LINE_POINTS)) cache (
        .clk, .we(state == COPY_FLASH || state == COPY_STAGE),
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

    function automatic int burst_words(input int remaining);
        int words;
        // ceil(n/7), exact for n <= 10240.
        words = int'(((14'(remaining) + 29'd6) * 29'd18725) >> 17);
        return words > BURST ? BURST : words;
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            {map_valid, staged, valid, failed, hits, fills, flash_cycles} <= '0;
            head <= 0;
            stamp <= 0;
            packed_count <= 0;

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
`ifdef VCC_DELTA
            map_valid <= 0;
            inherited <= 0;
            retained_lines <= 0;
            reused_lines <= 0;
            compare_words <= 0;
            history_words <= 0;
            rebases <= 0;
            delta_cycles <= 0;
`else
            valid <= '0;
            map_valid <= map_valid & ~staged & ~(2'b01 << frame_buf);
            stamp <= 0;
`endif
            staged <= 0;
            flash_cycles <= 0;
            failed <= 0;
            head <= 0;
            retry <= 0;
        end else begin
`ifdef VCC_DELTA
            if (history_fetch) history_words <= history_words + compare_len;
`endif
            if (!req[head] || {req_buf[head], req_addr[head]} != missed_point)
                retry <= 0;
`ifndef SYNTHESIS
            if (stage_we && int'(stage_address) >= N_PT) $fatal(1, "Staging overflow");
`endif
            if (state >= PACK_READ && state <= WAIT_VERIFY)
                flash_cycles <= flash_cycles + 1;
            case (state)
                IDLE: if (commit) begin
                    if (int'(kept) > N_PT) failed <= 1;
`ifdef VCC_DELTA
                    else begin
                        valid <= 0;
                        state <= UPDATE;
                    end
`else
                    else if (commit_sram || kept == 0) begin
                        staged[frame_buf] <= commit_sram;
                        map_valid[frame_buf] <= 1;
                    end else begin

                        word_base <= 0;
                        packed_count <= 0;
                        points <= int'(kept);
                        word_count <= burst_words(int'(kept));
                        tx <= '0;
                        lane <= 0;
                        state <= PACK_READ;
                    end
`endif
                end else if (req[owner] && map_valid[req_buf[owner]]) begin
`ifndef SYNTHESIS
                    if (req_count[owner] == 0 || int'(req_count[owner]) > LINE_POINTS ||
                        req_addr[owner] < req_base[owner] ||
                        int'(req_addr[owner]) >= int'(req_base[owner]) + int'(req_count[owner]) ||
                        int'(req_base[owner]) + int'(req_count[owner]) > N_PT)
                        $fatal(1, "Bad CSE point address");
`endif
                    if (hit) begin
`ifdef VCC_DELTA
                        if (inherited[hit_line]) begin
                            reused_lines <= reused_lines + 1;
                            inherited[hit_line] <= 0;
                        end
`endif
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
`ifdef VCC_DELTA
                        inherited[victim] <= 0;
                        logical_base <= int'(req_base[owner]);
                        state <= LOCATE;
`else
                        if (staged[req_buf[owner]]) begin
                            stage_fills <= stage_fills + 1;
                            state <= STAGE_READ;
                        end else begin
                            fills <= fills + 1;

                            word_base <= int'(req_base[owner]) / WORD_POINTS;
                            lane <= int'(req_base[owner]) % WORD_POINTS;
                            word_count <= burst_words(int'(req_base[owner]) % WORD_POINTS +
                                                      int'(req_count[owner]));
                            state <= READ_CELL;
                        end
`endif
                    end
                end
`ifdef VCC_DELTA
                UPDATE: begin
                    delta_cycles <= delta_cycles + 1;
                    if (compare_start) compare_words <= compare_words + compare_len;
                    if (retag) begin
                        tags[retag_line] <= {frame_buf,retag_base};
                        valid[retag_line] <= 1;
                        inherited[retag_line] <= 1;
                        retained_lines <= retained_lines + 1;
                    end
                    if (ready) begin
                        if (replace_base) begin
                            if (commit_sram) rebases <= 1;
                            valid <= 0;
                            inherited <= 0;
                            retained_lines <= 0;
                            stamp <= 0;
                        end
                        if (!replace_base || kept == 0) begin
                            map_valid[frame_buf] <= 1;
                            state <= IDLE;
                        end else begin



                            word_base <= 0;
                            packed_count <= 0;
                            points <= int'(kept);
                            word_count <= burst_words(int'(kept));
                            tx <= '0;
                            lane <= 0;
                            state <= PACK_READ;
                        end
                    end
                end
                LOCATE: state <= WAIT_SOURCE;
                WAIT_SOURCE: if (located) begin
                    base <= physical_base;
                    if (from_patch) begin
                        stage_fills <= stage_fills + 1;
                        state <= STAGE_READ;
                    end else begin
                        fills <= fills + 1;
                        word_base <= int'(physical_word);
                        lane <= int'(physical_lane);
                        word_count <= burst_words(int'(physical_lane) + count);
                        state <= READ_CELL;
                    end
                end
`endif
`ifdef VCC_DELTA
                PACK_READ: state <= PACK_HASH;
                PACK_HASH: state <= PACK_POINT;
`else
                PACK_READ: state <= PACK_POINT;
`endif
                PACK_POINT: begin
                    tx[lane_word][lane_point*33 +: 33] <= stage_q;
                    packed_count <= packed_count + 1;
                    lane <= lane + 1;
                    state <= (packed_count + 1 == points || lane + 1 == BURST*WORD_POINTS)
                             ? PROGRAM : PACK_READ;
                end
                PROGRAM: begin
                    programs <= programs + 1;
                    state <= WAIT_PROGRAM;
                end
                WAIT_PROGRAM: if (!wr_busy) state <= VERIFY;
                VERIFY: state <= WAIT_VERIFY;
                WAIT_VERIFY: if (!rd_busy) begin
`ifdef VCC_FPGA
                    if (verify_error) begin
                        failed <= 1;
                        state <= IDLE;
                    end else
`else
                    for (int i = 0; i < BURST; ++i)
                        if (i < word_count && rx[i] !== tx[i]) $fatal(1, "Flash verify failed");
`endif
                    if (packed_count == points) begin
                        map_valid[frame_buf] <= 1;
                        state <= IDLE;
                    end else begin
                        word_base <= word_base + word_count;
                        word_count <= burst_words(points - packed_count);
                        lane <= 0;
                        tx <= '0;
                        state <= PACK_READ;
                    end
                end
                READ_CELL: begin
                    read_words <= read_words + word_count;
                    read_bursts <= read_bursts + 1;
                    state <= WAIT_CELL;
                end
                WAIT_CELL: if (!rd_busy) state <= COPY_FLASH;
                STAGE_READ: state <= COPY_STAGE;
                COPY_STAGE, COPY_FLASH: begin
`ifndef SYNTHESIS
                    if (offset < 0 || offset >= LINE_POINTS || offset >= count)
                        $fatal(1, "Bad cache fill offset %0d, length %0d", offset, count);
                    // Simulation scoreboard only. The current replay never queries
                    // the old buffer after swapping to a new frame.
`ifdef VCC_DELTA
                    if (fill_data !== expected_pts[logical_base+offset])
                        $fatal(1, "Overlay refill differs from built PTS at %0d", logical_base+offset);
`else
                    if (tags[fill_line][16] == frame_buf && fill_data !== staging.mem[base+offset])
                        $fatal(1, "Cache refill differs from built PTS at %0d", base+offset);
`endif
`endif
                    if (offset + 1 == count) begin
                        age[fill_line] <= stamp;
                        stamp <= stamp + 1;
                        valid[fill_line] <= 1;
                        state <= IDLE;
                    end else begin
                        offset <= offset + 1;
                        if (state == COPY_STAGE) state <= STAGE_READ;
                        else if (lane + 1 == BURST*WORD_POINTS) begin
                            word_base <= word_base + word_count;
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
