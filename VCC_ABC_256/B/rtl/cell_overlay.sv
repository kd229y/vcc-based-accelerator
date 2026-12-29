`timescale 1ns/1ps

// Current DIR/CELL controls membership. A missing cell therefore deletes its
// entire base range. Each remaining cell points to NOR or one exact replacement
// in the bounded patch RAM. No patch ever refers to an older patch.
module cell_overlay #(
    parameter int LINES = 32,
    parameter int LINE_POINTS = 64,
    parameter int PATCH_POINTS = 2048,
    localparam int OW = $clog2(LINE_POINTS),
    localparam int LW = $clog2(LINES)
) (
    input logic clk, rst, begin_frame, publish, incremental,
    input logic dir_we, cell_we,
    input logic [15:0] write_addr,
    input logic [22:0] write_data,
    input logic [15:0] kept,
    output logic ready, replace_base,
    output int patch_points,
    output logic [13:0] scratch_addr,
    input logic [32:0] scratch_data,
    input logic history_req,
    input logic [9:0] history_slot,
    input logic [5:0] history_pos,
    output logic history_valid, history_last, history_fetch,
    output logic [6:0] history_length,
    output logic [47:0] history_q,
    output logic compare_start,
    output int compare_base, compare_len,
    input logic rd_busy,
    input logic [15:0][255:0] rx,
    input logic [LINES-1:0] valid,
    output logic [LW+OW-1:0] check_addr,
    input logic [32:0] cache_q,
    output logic retag,
    output logic [LW-1:0] retag_line,
    output logic [15:0] retag_base,
    input logic locate,
    input logic [15:0] logical_base,
    input logic [6:0] logical_count,
    input logic [LW-1:0] fill_line,
    output logic located, from_patch,
    output int physical_base,
    input logic [13:0] patch_addr,
    output logic [32:0] patch_q
);
    typedef struct packed {
        logic [14:0] key;
        logic [13:0] first;
        logic [6:0] length;
    } descriptor_t;
    typedef struct packed {
        logic patch;
        logic [13:0] first;
    } source_t;
    typedef enum logic [4:0] {
        IDLE, LOAD, MATCH, FETCH, WAIT_READ, POINT_ADDR, POINT_TEST, FINISH_CELL,
        PATCH_ADDR, PATCH_WRITE, NEXT_CELL, COPY_DIR, PUBLISH,
        SEARCH, CHECK_SLOT, FOUND, POINT_HASH, PATCH_HASH,
        H_META, H_FETCH, H_WAIT, H_ADDR, H_VALID
    } state_t;
    state_t state;
    descriptor_t cur, orig;
    source_t source;
    logic [32:0] patch_ram [PATCH_POINTS];
    logic [14:0] line_key [LINES];
    logic [6:0] line_size [LINES];
    logic [LINES-1:0] previous;
    int current_n, original_n, idx, old_idx, pos;
    logic [2:0] first_lane;
    int lower, upper, mid;
    logic same_flash, same_cache, candidate;
    logic [LW-1:0] candidate_line;
`ifdef VCC_FPGA
    wire reuse = 1'b1;
`else
    bit reuse;
    initial reuse = $test$plusargs("reuse");
`endif

    // DIR is addressed by x+20y+400z. The builder emits slots in Morton order.
    function automatic logic [14:0] spatial_key(input int address);
        logic [4:0] x, y, z;
        logic [8:0] row;
        // Exact constant quotients over the 8000-entry directory.
        row = 9'((13'(address) * 26'd6554) >> 17);
        z = 5'((13'(address) * 27'd10486) >> 22);
        x = 5'(address - 20 * int'(row));
        y = 5'(int'(row) - 20 * int'(z));
        for (int bit_id = 0; bit_id < 5; ++bit_id)
            spatial_key[3*bit_id +: 3] = {z[bit_id],y[bit_id],x[bit_id]};
    endfunction

    // DIR and CELL arrive in separate passes. Keep each write port full-width
    // so Vivado infers synchronous block RAM instead of a register per bit.
    wire [9:0] search_addr = 10'((lower + upper) / 2);
    wire [9:0] read_slot = state == SEARCH ? search_addr : idx[9:0];
    wire [14:0] current_key;
    wire [20:0] current_range;
    wire [35:0] original_word;
    wire [14:0] source_word;
    assign cur = {current_key, current_range};
    assign orig = original_word;
    assign source = source_word;

    ram_sdp #(.DW(15), .AW(10)) current_keys (
        .clk, .we(dir_we && write_data[15]), .waddr(write_data[9:0]),
        .wdata(spatial_key(int'(write_addr))), .raddr(read_slot), .rdata(current_key));
    ram_sdp #(.DW(21), .AW(10)) current_ranges (
        .clk, .we(cell_we), .waddr(write_addr[9:0]), .wdata({write_data[13:0],write_data[22:16]}),
        .raddr(read_slot), .rdata(current_range));

    // COPY_DIR reads slot i while writing the registered result for i-1.
    // The idx == current_n cycle drains the final word, including slot 1023.
    wire copy_we = state == COPY_DIR && idx != 0;
    wire [9:0] copy_addr = idx[9:0] - 10'd1;
    ram_sdp #(.DW(36), .AW(10)) original_cells (
        .clk, .we(copy_we), .waddr(copy_addr), .wdata({current_key,current_range}),
        .raddr(old_idx[9:0]), .rdata(original_word));
    wire delta_we = state == FINISH_CELL &&
                    (same_flash || patch_points + int'(cur.length) <= PATCH_POINTS);
    wire [14:0] target = same_flash ? {1'b0,orig.first} : {1'b1,patch_points[13:0]};
    ram_sdp #(.DW(15), .AW(10)) cell_sources (
        .clk, .we(copy_we || delta_we), .waddr(copy_we ? copy_addr : idx[9:0]),
        .wdata(copy_we ? {1'b0,cur.first} : target),
        .raddr(history_req ? history_slot : search_addr), .rdata(source_word));

    // The next builder overwrites current_* before it scans the old map.
    // Preserve just the old cell coordinates and lengths. Its point sources
    // remain valid until publication. One NOR burst covers a whole cell
    // (at most 64 points plus 6 leading lanes), even with backpressure.
    wire [14:0] old_key;
    wire [6:0] old_length;
    ram_sdp #(.DW(22), .AW(10)) published_cells (
        .clk, .we(copy_we || delta_we), .waddr(copy_we ? copy_addr : idx[9:0]),
        .wdata({cur.key,cur.length}), .raddr(history_slot), .rdata({old_key,old_length}));
    wire [13:0] patch_read = history_req ? source.first + 14'(history_pos) : patch_addr;
    logic [32:0] nor_offset;
    wire [32:0] old_offset = source.patch ? patch_q : nor_offset;
    for (genvar axis = 0; axis < 3; axis++) begin : g_history
        assign history_q[16*axis +: 11] = old_offset[11*axis +: 11];
        for (genvar b = 0; b < 5; b++)
            assign history_q[16*axis+11+b] = old_key[3*b+axis];
    end
    assign history_valid = state == H_VALID;
    assign history_length = old_length;
    assign history_last = 7'(history_pos) + 7'd1 == old_length;
    assign history_fetch = state == H_FETCH && compare_start;

    always_comb begin
        candidate = 0;
        candidate_line = 0;
        for (int i = 0; i < LINES; ++i)
            if (previous[i] && line_key[i] == cur.key && line_size[i] == cur.length) begin
                candidate = 1;
                candidate_line = LW'(i);
            end
    end
    assign check_addr = {candidate_line, OW'(pos)};
    assign scratch_addr = cur.first + 14'(pos);
    // Decode the descriptor once before FETCH. Keep the builder's request
    // comparator and the divide by seven off the wide receive mux path.
    wire [13:0] read_first = state == H_META ? source.first : orig.first;
    wire [10:0] base_word = 11'((read_first * 29'd18725) >> 17);
    logic [6:0] read_length;
    wire [7:0] rounded_length = {5'd0,first_lane} + {1'b0,read_length} + 8'd6;
    wire [4:0] span_words = 5'((rounded_length * 16'd147) >> 10);
    // A burst can end in the same word where the next cell begins.
    // Only history and base comparison use this buffer. Each phase reads
    // a single immutable NOR slot, and starts with the tag invalid.
`ifdef VCC_FPGA
`ifdef VCC_LAST_WORD
    wire word_enabled = 1'b1;
`else
    wire word_enabled = 1'b0;
`endif
`else
    bit word_enabled;
    initial word_enabled = $test$plusargs("reuse-lru-word");
`endif
    logic [10:0] first_word, tail_tag;
    logic [3:0] tail_index;
    logic tail_valid, prefix_valid;
    logic [255:0] prefix_word;
    wire fetch = state == FETCH || state == H_FETCH;
    wire reuse_word = fetch && word_enabled && tail_valid && tail_tag == first_word;
    wire [4:0] pending_words = span_words - 5'(reuse_word);
    assign compare_start = fetch && pending_words != 0;
    assign compare_base = int'(first_word) + int'(reuse_word);
    assign compare_len = int'(pending_words);

    // rx retains the previous burst until a subsequent read returns.
    // Snapshot its tail before issuing the next burst. A full hit leaves
    // rx and its tag intact, even for several one-point cells in one word.
    always_ff @(posedge clk) begin
        if (rst || begin_frame || publish || state == PUBLISH) begin
            tail_valid <= 0;
            prefix_valid <= 0;
            tail_index <= 0;
        end else begin
            if (state == MATCH || (state == H_META && history_pos == 0))
                prefix_word <= rx[tail_index];
            if (fetch) prefix_valid <= reuse_word;
            if (compare_start) begin
                tail_valid <= 1;
                tail_tag <= first_word + 11'(span_words) - 11'd1;
                tail_index <= 4'(pending_words - 5'd1);
            end
        end
    end
    wire [6:0] point_index = 7'(first_lane) + (state == H_ADDR ? 7'(history_pos) : 7'(pos));
    wire [3:0] word_index = 4'((point_index * 15'd147) >> 10);
    wire [2:0] lane_index = 3'(point_index - word_index * 7);
    wire [3:0] rx_index = word_index - 4'(prefix_valid);
    wire [255:0] selected_word = (prefix_valid && word_index == 0) ? prefix_word : rx[rx_index];
    assign retag = state == FINISH_CELL && same_cache;
    assign retag_line = candidate_line;
    assign retag_base = 16'(cur.first);
    assign ready = state == PUBLISH;
    assign located = state == FOUND;
    assign from_patch = source.patch;
    assign physical_base = int'(source.first);

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            original_n <= 0;
            current_n <= 0;
            patch_points <= 0;
            replace_base <= 0;
        end else begin
            // A repack starts with another DIR clear in the same frame.
            if (begin_frame || (dir_we && !write_data[15] && write_addr == 0))
                current_n <= 0;
            if (cell_we) current_n <= int'(write_addr) + 1;
            if (int'(patch_read) < PATCH_POINTS)
                patch_q <= patch_ram[patch_read[$clog2(PATCH_POINTS)-1:0]];
            if (state == H_META || state == MATCH) begin
                first_word <= base_word;
                first_lane <= 3'(read_first - 14'(base_word) * 14'd7);
                read_length <= state == H_META ? old_length : orig.length;
            end
            // Share the registered word/lane select. POINT_HASH already
            // waits for the second SRAM read, so this adds no stall.
            if (state == H_ADDR || state == POINT_HASH)
                nor_offset <= selected_word[lane_index*33 +: 33];
`ifndef SYNTHESIS
            if (cell_we && (write_data[22:16] == 0 || int'(write_data[22:16]) > LINE_POINTS))
                $fatal(1, "Cell length %0d cannot fit cache line", write_data[22:16]);
            if (compare_start && (compare_len < 1 || compare_len > 16))
                $fatal(1, "Invalid burst %0d at word %0d for %0d points",
                       compare_len, compare_base, read_length);
`endif
            case (state)
                IDLE: if (publish) begin
                    previous <= reuse && incremental ? valid : '0;
                    patch_points <= 0;
                    old_idx <= 0;
                    idx <= 0;
                    replace_base <= !incremental;
                    state <= incremental ? LOAD : COPY_DIR;
                end else if (history_req) state <= H_META;
                else if (locate) begin
                    lower <= 0;
                    upper <= current_n;
                    state <= SEARCH;
                end
                H_META: begin
`ifndef SYNTHESIS
                    if (7'(history_pos) >= old_length || old_length > 64 ||
                        (source.patch && int'(patch_read) >= PATCH_POINTS))
                        $fatal(1, "Invalid history read at cell %0d point %0d", history_slot, history_pos);
`endif
                    state <= (!source.patch && history_pos == 0) ? H_FETCH : H_ADDR;
                end
                H_FETCH: state <= H_WAIT;
                H_WAIT: if (!rd_busy) state <= H_ADDR;
                H_ADDR: state <= H_VALID;
                H_VALID: state <= IDLE;
                LOAD: if (idx == current_n) state <= PUBLISH;
                else begin
                    pos <= 0;
                    state <= MATCH;
                end
                MATCH: if (old_idx < original_n && orig.key < cur.key) begin
                    old_idx <= old_idx + 1;
                    state <= LOAD;
                end else begin
                    same_cache <= candidate;
                    same_flash <= 0;
                    if (old_idx < original_n && orig.key == cur.key && orig.length == cur.length) begin
                        same_flash <= 1;
                        state <= FETCH;
                    end else state <= candidate ? POINT_ADDR : FINISH_CELL;
                end
                FETCH: state <= WAIT_READ;
                WAIT_READ: if (!rd_busy) state <= POINT_ADDR;
                POINT_ADDR: state <= POINT_HASH;
                POINT_HASH: state <= POINT_TEST;
                POINT_TEST: begin
                    if (same_cache && cache_q !== scratch_data) same_cache <= 0;
                    if (same_flash && nor_offset !== scratch_data)
                        same_flash <= 0;
                    if (pos + 1 == int'(cur.length)) state <= FINISH_CELL;
                    else begin
                        pos <= pos + 1;
                        state <= POINT_ADDR;
                    end
                end
                FINISH_CELL: if (same_flash) begin
                    state <= NEXT_CELL;
                end else if (patch_points + int'(cur.length) > PATCH_POINTS) begin
                    // Publish a new verified base before releasing any queries.
                    replace_base <= 1;
                    patch_points <= 0;
                    idx <= 0;
                    state <= COPY_DIR;
                end else begin
                    pos <= 0;
                    state <= PATCH_ADDR;
                end
                PATCH_ADDR: state <= PATCH_HASH;
                PATCH_HASH: state <= PATCH_WRITE;
                PATCH_WRITE: begin
                    patch_ram[patch_points] <= scratch_data;
                    patch_points <= patch_points + 1;
                    if (pos + 1 == int'(cur.length)) state <= NEXT_CELL;
                    else begin
                        pos <= pos + 1;
                        state <= PATCH_ADDR;
                    end
                end
                NEXT_CELL: begin
                    idx <= idx + 1;
                    if (old_idx < original_n && orig.key == cur.key) old_idx <= old_idx + 1;
                    state <= LOAD;
                end
                COPY_DIR: if (idx == current_n) begin
                    original_n <= current_n;
                    state <= PUBLISH;
                end else begin
                    idx <= idx + 1;
                end
                PUBLISH: begin
`ifndef SYNTHESIS
                    if ((kept == 0) != (current_n == 0)) $fatal(1, "Missing cell metadata");
`endif
                    state <= IDLE;
                end
                // On a miss, translate the newly packed logical address only
                // once per cell. The cache hit path needs no directory search.
                SEARCH: begin
`ifndef SYNTHESIS
                    if (lower >= upper) $fatal(1, "Missing PTS address");
`endif
                    mid <= (lower + upper) / 2;
                    state <= CHECK_SLOT;
                end
                CHECK_SLOT: if (16'(cur.first) == logical_base) begin
`ifndef SYNTHESIS
                    if (cur.length != logical_count) $fatal(1, "Bad cell length");
`endif
                    line_key[fill_line] <= cur.key;
                    line_size[fill_line] <= cur.length;
                    state <= FOUND;
                end else begin
                    if (16'(cur.first) < logical_base) lower <= mid + 1;
                    else upper <= mid;
                    state <= SEARCH;
                end
                FOUND: state <= IDLE;
                default: state <= IDLE;
            endcase
        end
    end
endmodule
