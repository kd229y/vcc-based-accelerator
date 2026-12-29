`timescale 1ns/1ps

// Frame-to-map updater for the format-v0 build engine. The original packed table
// is usable immediately after a full rebuild. A small update repacks only when
// old points need to survive this frame. No writes target the active CSE buffer.
module vcc_dynamic_build #(
    parameter int N_PT = 10240,
    parameter int N_CELL = 1024
) (
    input logic clk, rst, start, new_sequence,
    input logic [31:0] npoints,
    input logic wbuf,
    input logic w_valid,
    output logic w_ready,
    input logic [31:0] w_data,
    input logic pt_valid,
    output logic pt_ready,
    input logic [95:0] pt_data,
    input logic pt2_valid,
    output logic pt2_ready,
    input logic [191:0] pt2_data,
    output logic busy, done_pulse,
    output logic [3:0] status,
    output logic [15:0] kept,
    output logic [12:0] ncells,
    output logic [31:0] culled, probes, cycles,
    output logic [31:0] cyc_clear, cyc_filter, cyc_prefix, cyc_scatter, cyc_tail,
    output logic rebuild, repacked, map_valid,
    output logic [31:0] changed, union_count,
    output logic env_wr_en, env_wr_buf,
    output logic [1:0] env_wr_region,
    output logic [15:0] env_wr_addr,
    output logic [127:0] env_wr_data
`ifdef VCC_DELTA
    , input logic [$clog2(N_PT)-1:0] scratch_addr,
    output logic [32:0] scratch_data,
    output logic history_req,
    output logic [9:0] history_slot,
    output logic [5:0] history_pos,
    input logic history_valid, history_last,
    input logic [6:0] history_length,
    input logic [47:0] history_q
`endif
);
    // Match Stage A: workspace q is unsigned Q14, origin -19497, fine cells q>>9.
    localparam int G = 77;
    localparam int GRID = (G + 3) / 4;
    localparam int TILES = GRID ** 3;
    localparam int DIR_W = $clog2(TILES);
    localparam int SLOT_W = $clog2(N_CELL + 1);
    localparam int INDEX_W = $clog2(N_PT);
    localparam logic [3:0] CAPACITY = 4'd4;

    typedef enum logic [5:0] {
        IDLE, RAW_START, RAW, RAW_DRAIN, ROW_LOAD, ROW_POINT,
        INSERT_TILE, INSERT_DIR, INSERT_LOOKUP, INSERT_MASK, INSERT_WRITE,
        SCAN_LOAD, SCAN_POINT, SCAN_OFFSET, SCAN_TILE, SCAN_DIR, SCAN_LOOKUP, SCAN_MASK,
        SCAN_ACCUM, DECIDE, COMPACT_LOAD, COMPACT_POINT,
        COPY_LOAD, COPY_POINT, REPACK_START, REPACK_LOAD, REPACK_CENTER, REPACK_MAG, REPACK_FLOAT, REPACK_SEND,
        REPACK_WAIT, COMMIT, ROW_HASH, SCAN_HASH, WAIT_INSERT
    } state_t;
    state_t state;

    // Each directory entry is zero or a one-based slot for a 4x4x4 fine-voxel mask.
    (* ram_style = "block" *) logic [SLOT_W-1:0] dir_0 [0:TILES-1], dir_1 [0:TILES-1];
    (* ram_style = "block" *) logic [63:0] masks_0 [0:N_CELL-1], masks_1 [0:N_CELL-1];
    logic [47:0] fresh_read;
    logic [49:0] map_read;
    logic [DIR_W-1:0] clear_dir, dir_addr, dir_write_addr;
    logic [SLOT_W-1:0] dir_read_0, dir_read_1, dir_read, dir_write_data;
    logic [SLOT_W-1:0] used_slots, insert_slot, mask_addr, mask_write_addr;
    logic [63:0] mask_read_0, mask_read_1, mask_read, mask_write_data;
`ifndef VCC_DELTA
    logic [INDEX_W-1:0] map_write_addr;
    logic [49:0] map_write_data;
    logic map_write;
`endif
    logic dir_write, mask_write, read_bank;
    logic map_bank, scan_fresh, dir_cleared, bank_target, scan_done;
    logic insert_retained, insert_new, neighbor_in_grid, neighbor_present, center_check;
    logic [2:0] tile_select, crossing;
    logic [2:0][3:0] axis_bits;
    logic [63:0] neighborhood;
    // A 3-voxel interval crosses at most one tile boundary per axis.
    function automatic logic [3:0] axis_mask(input logic [6:0] v, input logic adjacent);
        case (v[1:0])
            0: axis_mask = adjacent ? 4'b1000 : (v == 7'(G-1) ? 4'b0001 : 4'b0011);
            1: axis_mask = 4'b0111;
            2: axis_mask = 4'b1110;
            default: axis_mask = adjacent ? 4'b0001 : 4'b1100;
        endcase
    endfunction
    function automatic logic signed [7:0] anchor(input logic [6:0] v, input logic adjacent);
        anchor = $signed({1'b0,v}) + (adjacent ? (v[0] ? 8'sd1 : -8'sd1) : 8'sd0);
    endfunction
    logic [5:0] checked_bit;
    logic [2:0][6:0] scan_voxel;
    logic signed [7:0] neighbor_x, neighbor_y, neighbor_z;
    logic [DIR_W-1:0] scan_tile_xy, scan_tile_z;
    logic [DIR_W-1:0] insert_tile_xy, insert_tile_z, insert_dir_addr;
    logic [SLOT_W-1:0] scan_mask_addr;
    logic [1:0] next_miss;
    logic [47:0] insert_q, scan_q;
    logic [2:0][17:0] replay_centered, replay_signed_mag;
    logic [95:0] replay_point;
    logic [15:0] fresh_count, map_count, index, appended, retained, exact_common;
    logic [31:0] raw_count, far_count, unseen_count;
    logic has_neighbor, has_exact;

    logic be_w_ready, be_pt_ready, be_pt2_ready, be_done, selected_valid;
    logic [47:0] selected_q;
    logic [3:0] be_status;
    logic [15:0] be_kept;
    logic [12:0] be_cells;
    logic [31:0] be_culled, be_probes, be_clear, be_filter, be_prefix, be_scatter, be_tail;

    assign insert_dir_addr = insert_tile_xy + insert_tile_z;

    // A workspace Q14 integer is exactly representable in binary32. Replaying
    // selected points through the same builder preserves the fixed-point offsets.
    function automatic logic [17:0] center_q(input logic [15:0] offset);
        return {2'b00, offset} - 18'd19497;
    endfunction

    function automatic logic [17:0] signed_magnitude(input logic [17:0] centered);
        return {centered[17], centered[17] ? -centered[16:0] : centered[16:0]};
    endfunction

    function automatic logic [31:0] magnitude_to_float(input logic [17:0] signed_mag);
        logic [16:0] magnitude;
        logic [7:0] exponent;
        logic [31:0] leading;
        integer high_bit;
        magnitude = signed_mag[16:0];
        high_bit = 0;
        for (int bit_index = 0; bit_index < 17; bit_index++)
            if (magnitude[bit_index]) high_bit = bit_index;
        exponent = 8'(113 + high_bit);
        leading = {15'd0, magnitude} << (23 - high_bit);
        return magnitude == 0 ? 32'd0 : {signed_mag[17], exponent, leading[22:0]};
    endfunction

    function automatic logic [31:0] q_to_float(input logic [15:0] offset);
        return magnitude_to_float(signed_magnitude(center_q(offset)));
    endfunction

    assign busy = state != IDLE;
    assign w_ready = state == RAW && be_w_ready;
    assign pt_ready = state == RAW && be_pt_ready;
    assign pt2_ready = state == RAW && be_pt2_ready;
    assign scan_q = scan_fresh ? fresh_read : map_read[47:0];
    assign read_bank = scan_fresh && (state == SCAN_LOOKUP || state == SCAN_ACCUM) ? map_bank : !map_bank;
    assign dir_read = read_bank ? dir_read_1 : dir_read_0;
    assign mask_read = read_bank ? mask_read_1 : mask_read_0;
    assign has_neighbor = neighbor_present && (|(mask_read & neighborhood));
    assign has_exact = center_check && neighbor_present && mask_read[checked_bit];
    assign scan_done = has_neighbor || tile_select == crossing;
    assign next_miss = has_exact ? 2'd3 : has_neighbor ? 2'd0 : map_read[49:48] + 2'd1;

    always_comb begin
        dir_addr = '0;
        dir_write_addr = clear_dir;
        dir_write_data = '0;
        mask_addr = dir_read == 0 ? '0 : dir_read - 1'b1;
        mask_write_addr = insert_slot;
        mask_write_data = '0;
        dir_write = 1'b0;
        mask_write = 1'b0;
`ifndef VCC_DELTA
        map_write = 1'b0;
        map_write_addr = index[INDEX_W-1:0];
        map_write_data = {next_miss, map_read[47:0]};
`endif

        case (state)
            RAW_START, RAW, RAW_DRAIN: dir_write = !dir_cleared;
            INSERT_DIR: dir_addr = insert_dir_addr;
            INSERT_MASK: mask_addr = insert_slot;
            INSERT_WRITE: begin
                dir_write = insert_new;
                dir_write_addr = insert_dir_addr;
                dir_write_data = insert_slot + 1'b1;
                mask_write = 1'b1;
                mask_write_data = (insert_new ? 64'b0 : mask_read) |
                    (64'b1 << {insert_q[42:41], insert_q[26:25], insert_q[10:9]});
            end
            SCAN_DIR: if (neighbor_in_grid) dir_addr = scan_tile_xy + scan_tile_z;
            SCAN_MASK: mask_addr = scan_mask_addr;
`ifndef VCC_DELTA
            SCAN_ACCUM: map_write = !scan_fresh && scan_done;
            COMPACT_POINT: begin
                map_write = map_read[49:48] != 3;
                map_write_addr = appended[INDEX_W-1:0];
                map_write_data = map_read;
            end
            COPY_POINT: begin
                map_write = 1'b1;
                map_write_addr = appended[INDEX_W-1:0];
                map_write_data = {2'b00, fresh_read};
            end
`endif
            default: ;
        endcase
    end

    // At 10,240 points the split maps 8,192 and 2,048 entries independently.
`ifdef VCC_DELTA
    // The existing filter holds the selected coordinates. Keep only a slot
    // index in PTS order. Publication and scans take two SRAM reads.
    logic [13:0] selected_slot, lookup_slot;
    logic [1:0] selected_age, prior_age, replay_age;
    logic age_valid, insert_done;
    logic [47:0] previous_q;
    wire resume_filter = state == REPACK_START || repacked;
    assign scratch_data = {fresh_read[42:32],fresh_read[26:16],fresh_read[10:0]};
    ram_sdp_split #(.DW(14), .AW(INDEX_W), .DEPTH(N_PT)) u_slot_index (
        .clk, .we(selected_valid && int'(env_wr_addr) < N_PT),
        .waddr(env_wr_addr[INDEX_W-1:0]), .wdata(selected_slot),
        .raddr(state == IDLE ? scratch_addr : index[INDEX_W-1:0]), .rdata(lookup_slot));

    // Read old ages in published order. Mark discarded points with 3, then
    // rewrite ages in the new order only after the last old point was read.
    wire age_update = state == SCAN_ACCUM && !scan_fresh && scan_done;
    wire age_sort = repacked && selected_valid;
    ram_sdp_split #(.DW(2), .AW(INDEX_W), .DEPTH(N_PT)) u_misses (
        .clk, .we(age_update || age_sort),
        .waddr(age_sort ? env_wr_addr[INDEX_W-1:0] : index[INDEX_W-1:0]),
        .wdata(age_sort ? selected_age : next_miss),
        .raddr(index[INDEX_W-1:0]), .rdata(prior_age));
    assign map_read = {(age_valid || repacked) ? prior_age : 2'b00, previous_q};
    // One bit per published cell. The history reader has advanced by the
    // time SCAN_ACCUM decides an age, so save the slot and end flag on receipt.
    // The first scan overwrites every live slot before any compact pass.
    logic [9:0] scan_slot;
    logic scan_last, any_retained, keep_cell;
    wire retain_here = next_miss != 2'd3;
    always_ff @(posedge clk) begin
        if (rst || state == IDLE) begin
            any_retained <= 0;
            scan_last <= 0;
            scan_slot <= 0;
        end else begin
            if (state == SCAN_LOAD && history_req && history_valid) begin
                scan_slot <= history_slot;
                scan_last <= history_last;
            end
            if (age_update) any_retained <= !scan_last && (any_retained || retain_here);
        end
    end
    ram_sdp #(.DW(1), .AW(10), .DEPTH(N_CELL), .RAM_STYLE("distributed")) u_keep_cell (
        .clk, .we(age_update && scan_last), .waddr(scan_slot),
        .wdata(any_retained || retain_here), .raddr(history_slot), .rdata(keep_cell));
    wire skip_cell = state == COMPACT_LOAD && !keep_cell && index < map_count;
    assign history_req = ((state == COMPACT_LOAD && keep_cell) || (state == SCAN_LOAD && !scan_fresh))
                         && index < map_count;
    always_ff @(posedge clk) begin
        if (rst || state == IDLE || state == DECIDE) begin
            history_slot <= 0;
            history_pos <= 0;
        end else if (skip_cell) begin
            history_slot <= history_slot + 1'b1;
            history_pos <= 0;
        end else if (history_req && history_valid) begin
            previous_q <= history_q;
            if (history_last) begin
                history_slot <= history_slot + 1'b1;
                history_pos <= 0;
            end else history_pos <= history_pos + 1'b1;
        end
        if (rst) age_valid <= 0;
        else if (state == COMMIT) age_valid <= repacked;
    end
`else
    ram_sdp_split #(.DW(48), .AW(INDEX_W), .DEPTH(N_PT)) u_fresh_points (
        .clk, .we(state == RAW && selected_valid && int'(fresh_count) < N_PT),
        .waddr(fresh_count[INDEX_W-1:0]), .wdata(selected_q),
        .raddr(index[INDEX_W-1:0]), .rdata(fresh_read));
    ram_sdp_split #(.DW(50), .AW(INDEX_W), .DEPTH(N_PT)) u_map_points (
        .clk, .we(map_write), .waddr(map_write_addr), .wdata(map_write_data),
        .raddr(index[INDEX_W-1:0]), .rdata(map_read));
`endif

    always_ff @(posedge clk) begin
        dir_read_0 <= dir_0[dir_addr];
        dir_read_1 <= dir_1[dir_addr];
        mask_read_0 <= masks_0[mask_addr];
        mask_read_1 <= masks_1[mask_addr];
        if (dir_write && map_bank) dir_0[dir_write_addr] <= dir_write_data;
        if (dir_write && !map_bank) dir_1[dir_write_addr] <= dir_write_data;
        if (mask_write && map_bank) masks_0[mask_write_addr] <= mask_write_data;
        if (mask_write && !map_bank) masks_1[mask_write_addr] <= mask_write_data;
    end

    build_engine_v0_selected #(.HASH_AW(13), .HASH_N(6144), .MAXPTS(N_PT), .BANK_MAX(5632),
                               .NPT(N_PT), .NCELL(N_CELL)) u_builder (
        .clk, .rst, .start(state == RAW_START || state == REPACK_START),
`ifdef VCC_DELTA
        .npoints(state == REPACK_START ? {16'd0, retained} : raw_count),
        .resume_filter, .insert_age(repacked ? replay_age : 2'b00), .insert_done,
        .selected_age, .selected_slot, .lookup_slot, .lookup_point(fresh_read),
`else
        .npoints(state == REPACK_START ? {16'd0, appended} : raw_count),
`endif
        .wbuf(bank_target),
        .w_valid(state == RAW && w_valid), .w_ready(be_w_ready), .w_data,
        .pt_valid(state == REPACK_SEND || (state == RAW && pt_valid)), .pt_ready(be_pt_ready),
        .pt_data(state == REPACK_SEND ? replay_point : pt_data),
        .pt2_valid(state == RAW && pt2_valid), .pt2_ready(be_pt2_ready), .pt2_data,
        .pt4_valid(1'b0), .pt4_ready(), .pt4_data(384'd0),
        .busy(), .done_pulse(be_done), .status(be_status), .kept(be_kept), .ncells(be_cells),
        .culled(be_culled), .probes(be_probes), .cycles(), .cyc_clear(be_clear), .cyc_filter(be_filter),
        .cyc_prefix(be_prefix), .cyc_scatter(be_scatter), .cyc_tail(be_tail),
        .selected_valid, .selected_q, .env_wr_en, .env_wr_buf, .env_wr_region, .env_wr_addr, .env_wr_data
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            done_pulse <= 1'b0;
            status <= '0;
            map_valid <= 1'b0;
            map_bank <= 1'b0;
            bank_target <= 1'b0;
            map_count <= '0;
            index <= '0;
            {kept, ncells, culled, probes, cycles, changed, union_count, rebuild, repacked} <= '0;
            {cyc_clear, cyc_filter, cyc_prefix, cyc_scatter, cyc_tail} <= '0;
        end else begin
            done_pulse <= 1'b0;
            if (busy) cycles <= cycles + 1;
            if ((state == RAW_START || state == RAW || state == RAW_DRAIN) && !dir_cleared) begin
                if (clear_dir == DIR_W'(TILES-1)) dir_cleared <= 1'b1;
                else clear_dir <= clear_dir + 1;
            end
            case (state)
                IDLE: if (new_sequence) begin
                    map_valid <= 1'b0;
                    map_count <= '0;
                end else if (start) begin
                    cycles <= '0;
                    status <= '0;
                    changed <= '0;
                    union_count <= '0;
                    rebuild <= 1'b0;
                    repacked <= 1'b0;
                    bank_target <= wbuf;
                    raw_count <= npoints;
                    clear_dir <= '0;
                    dir_cleared <= 1'b0;
                    used_slots <= '0;
                    fresh_count <= '0;
                    {far_count, unseen_count, exact_common, retained, appended, index} <= '0;
                    state <= RAW_START;
                end
                RAW_START: state <= RAW;
                RAW: begin
                    if (selected_valid) fresh_count <= fresh_count + 1;
                    if (be_done) begin
                        {kept, ncells, culled, probes} <= {be_kept, be_cells, be_culled, be_probes};
                        {cyc_clear, cyc_filter, cyc_prefix, cyc_scatter, cyc_tail} <=
                            {be_clear, be_filter, be_prefix, be_scatter, be_tail};
                        status <= be_status;
                        if (be_status != 0) begin
                            done_pulse <= 1'b1;
                            state <= IDLE;
                        end else state <= RAW_DRAIN;
                    end
                end
                RAW_DRAIN: if (dir_cleared) state <= ROW_LOAD;
                ROW_LOAD: if (index == fresh_count) begin
                    index <= '0;
                    scan_fresh <= 1'b0;
                    state <= map_valid ? SCAN_LOAD : DECIDE;
`ifdef VCC_DELTA
                end else state <= ROW_HASH;
                ROW_HASH: state <= ROW_POINT;
`else
                end else state <= ROW_POINT;
`endif
                ROW_POINT: begin
                    insert_q <= fresh_read;
                    insert_retained <= 1'b0;
                    state <= INSERT_TILE;
                end
                INSERT_TILE: begin
                    insert_tile_xy <= DIR_W'(int'(insert_q[15:11]) + int'(insert_q[31:27]) * GRID);
                    insert_tile_z <= DIR_W'(int'(insert_q[47:43]) * GRID * GRID);
                    state <= INSERT_DIR;
                end
                INSERT_DIR: state <= INSERT_LOOKUP;
                INSERT_LOOKUP: begin
                    if (dir_read == 0 && used_slots == SLOT_W'(N_CELL)) begin
                        status <= CAPACITY;
                        if (insert_retained) map_valid <= 1'b0;
                        done_pulse <= 1'b1;
                        state <= IDLE;
                    end else begin
                        insert_new <= dir_read == 0;
                        insert_slot <= dir_read == 0 ? used_slots : mask_addr;
                        state <= INSERT_MASK;
                    end
                end
                INSERT_MASK: state <= INSERT_WRITE;
                INSERT_WRITE: begin
                    if (insert_new) used_slots <= used_slots + 1'b1;
`ifdef VCC_DELTA
                    if (insert_retained) state <= REPACK_CENTER;
                    else begin
                        index <= index + 1;
                        state <= ROW_LOAD;
                    end
`else
                    index <= index + 1;
                    state <= insert_retained ? COMPACT_LOAD : ROW_LOAD;
`endif
                end
                SCAN_LOAD: if (index == (scan_fresh ? fresh_count : map_count)) begin
                    scan_fresh <= 1'b1;
                    index <= '0;
                    if (scan_fresh) state <= DECIDE;
                end else
`ifdef VCC_DELTA
                if (scan_fresh || history_valid)
`endif
                begin
                    tile_select <= '0;
                    center_check <= 1'b1;
`ifdef VCC_DELTA
                    state <= scan_fresh ? SCAN_HASH : SCAN_POINT;
`else
                    state <= SCAN_POINT;
`endif
                end
                SCAN_HASH: state <= SCAN_POINT;
                SCAN_POINT: begin
                    scan_voxel <= {scan_q[47:41], scan_q[31:25], scan_q[15:9]};
                    state <= SCAN_OFFSET;
                end
                SCAN_OFFSET: begin
                    neighbor_x <= anchor(scan_voxel[0], tile_select[0]);
                    neighbor_y <= anchor(scan_voxel[1], tile_select[1]);
                    neighbor_z <= anchor(scan_voxel[2], tile_select[2]);
                    for (int a = 0; a < 3; a++) begin
                        crossing[a] <= (scan_voxel[a][1:0] == 0 && scan_voxel[a] != 0) ||
                                       (scan_voxel[a][1:0] == 3 && scan_voxel[a] < 7'(G-1));
                        axis_bits[a] <= axis_mask(scan_voxel[a], tile_select[a]);
                    end
                    state <= SCAN_TILE;
                end
                SCAN_TILE: begin
                    for (int b = 0; b < 64; b++)
                        neighborhood[b] <= axis_bits[0][b%4] & axis_bits[1][(b/4)%4] & axis_bits[2][b/16];
                    scan_tile_xy <= DIR_W'(int'(neighbor_x[6:2]) + int'(neighbor_y[6:2]) * GRID);
                    scan_tile_z <= DIR_W'(int'(neighbor_z[6:2]) * GRID * GRID);
                    neighbor_in_grid <= neighbor_x >= 0 && neighbor_x < 8'(G) &&
                        neighbor_y >= 0 && neighbor_y < 8'(G) && neighbor_z >= 0 && neighbor_z < 8'(G);
                    checked_bit <= {neighbor_z[1:0], neighbor_y[1:0], neighbor_x[1:0]};
                    state <= SCAN_DIR;
                end
                SCAN_DIR: state <= SCAN_LOOKUP;
                SCAN_LOOKUP: begin
                    scan_mask_addr <= mask_addr;
                    neighbor_present <= neighbor_in_grid && dir_read != 0;
                    state <= SCAN_MASK;
                end
                SCAN_MASK: state <= SCAN_ACCUM;
                SCAN_ACCUM: begin
                    if (scan_done) begin
                        if (scan_fresh) begin
                            if (!has_neighbor) far_count <= far_count + 1;
                        end else begin
                            if (!has_neighbor) unseen_count <= unseen_count + 1;
                            if (has_exact) exact_common <= exact_common + 1;
                            if (next_miss != 3) retained <= retained + 1;
                        end
                        index <= index + 1;
                        state <= SCAN_LOAD;
                    end else begin
                        // Enumerate only subsets of crossing axes, center first.
                        tile_select <= (tile_select - crossing) & crossing;
                        center_check <= 1'b0;
                        state <= SCAN_OFFSET;
                    end
                end
                DECIDE: begin
                    logic [31:0] total, delta;
                    total = map_valid ? 32'(map_count) + 32'(fresh_count) - 32'(exact_common) : 32'(fresh_count);
                    delta = map_valid ? unseen_count + far_count : 32'(fresh_count);
                    changed <= delta;
                    union_count <= total;
                    rebuild <= !map_valid || (delta << 2) > total;
                    index <= '0;
                    if (!map_valid || (delta << 2) > total || retained == 0) begin
`ifdef VCC_DELTA
                        appended <= fresh_count;
                        state <= COMMIT;
`else
                        state <= COPY_LOAD;
`endif
                    end
                    else if (32'(retained) + 32'(fresh_count) > N_PT) begin
                        // The inactive buffer may contain a new frame but is never published on error.
                        // Scan has modified miss counters. Resynchronize from the next complete frame.
                        status <= CAPACITY;
                        map_valid <= 1'b0;
                        done_pulse <= 1'b1;
                        state <= IDLE;
                    end else begin
                        repacked <= 1'b1;
`ifdef VCC_DELTA
                        state <= REPACK_START;
`else
                        state <= COMPACT_LOAD;
`endif
                    end
                end
`ifdef VCC_DELTA
                // Resume the same filter. Replay only disjoint, retained
                // voxels. Stop after the last survivor, before scatter.
                REPACK_START: begin
                    appended <= fresh_count;
                    state <= COMPACT_LOAD;
                end
                COMPACT_LOAD: if (skip_cell) begin
                    // Advance the per-point age address by the entire old cell.
                    // Both its length and the keep bit have a one-cycle read.
                    index <= index + 16'(history_length);
                    state <= REPACK_LOAD;
                end else if (history_valid) state <= COMPACT_POINT;
                REPACK_LOAD: state <= COMPACT_LOAD;
                COMPACT_POINT: if (prior_age == 3) begin
                    index <= index + 1;
                    state <= COMPACT_LOAD;
                end else begin
                    replay_age <= prior_age;
                    insert_q <= previous_q;
                    insert_retained <= 1'b1;
                    state <= INSERT_TILE;
                end
`else
                COMPACT_LOAD: if (index == map_count) begin
                    index <= '0;
                    state <= COPY_LOAD;
                end else state <= COMPACT_POINT;
                COMPACT_POINT: if (map_read[49:48] == 3) begin
                    index <= index + 1;
                    state <= COMPACT_LOAD;
                end else begin
                    insert_q <= map_read[47:0];
                    insert_retained <= 1'b1;
                    appended <= appended + 1;
                    state <= INSERT_TILE;
                end
                COPY_LOAD: if (index == fresh_count) begin
                    index <= '0;
                    state <= repacked ? REPACK_START : COMMIT;
                end else state <= COPY_POINT;
                COPY_POINT: begin
                    appended <= appended + 1;
                    index <= index + 1;
                    state <= COPY_LOAD;
                end
                REPACK_START: state <= REPACK_LOAD;
                REPACK_LOAD: state <= REPACK_CENTER;
`endif
                REPACK_CENTER: begin
                    for (int axis = 0; axis < 3; axis++)
                        replay_centered[axis] <= center_q(map_read[axis*16 +: 16]);
                    state <= REPACK_MAG;
                end
                REPACK_MAG: begin
                    for (int axis = 0; axis < 3; axis++)
                        replay_signed_mag[axis] <= signed_magnitude(replay_centered[axis]);
                    state <= REPACK_FLOAT;
                end
                REPACK_FLOAT: begin
                    for (int axis = 0; axis < 3; axis++)
                        replay_point[axis*32 +: 32] <= magnitude_to_float(replay_signed_mag[axis]);
                    state <= REPACK_SEND;
                end
`ifdef VCC_DELTA
                REPACK_SEND: if (be_pt_ready) state <= WAIT_INSERT;
                WAIT_INSERT: if (insert_done) begin
                    index <= index + 1;
                    appended <= appended + 1;
                    state <= appended + 1 == fresh_count + retained ? REPACK_WAIT : COMPACT_LOAD;
                end
`else
                REPACK_SEND: if (be_pt_ready) begin
                    index <= index + 1;
                    state <= index + 1 == appended ? REPACK_WAIT : REPACK_LOAD;
                end
`endif
                REPACK_WAIT: if (be_done) begin
                    kept <= be_kept;
                    ncells <= be_cells;
                    probes <= probes + be_probes;
                    cyc_clear <= cyc_clear + be_clear;
                    cyc_filter <= cyc_filter + be_filter;
                    cyc_prefix <= cyc_prefix + be_prefix;
                    cyc_scatter <= cyc_scatter + be_scatter;
                    cyc_tail <= cyc_tail + be_tail;
                    status <= be_status;
                    if (be_status != 0) begin
                        map_valid <= 1'b0;
                        done_pulse <= 1'b1;
                        state <= IDLE;
                    end else state <= COMMIT;
                end
                COMMIT: begin
                    map_bank <= !map_bank;
                    map_valid <= 1'b1;
                    map_count <= appended;
                    done_pulse <= 1'b1;
                    state <= IDLE;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
