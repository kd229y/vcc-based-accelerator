`timescale 1ns/1ps

// One transient PTS staging copy. The two committed point arrays live in NOR.
// A miss transfers one CSE cell; the two parity banks can serve independent hits.
module nor_pts_store #(
    parameter int N_CU = 4,
    parameter int N_PT = 10240,
    parameter bit QUAD_READ = 1'b0,
    parameter logic [23:0] SLOT0 = 24'h800000,
    parameter logic [23:0] SLOT1 = 24'h840000
) (
    input logic clk, rst, begin_frame, commit, frame_buf,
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
    localparam int AW = $clog2(N_PT);
    localparam int CW = N_CU < 2 ? 1 : $clog2(N_CU);
    localparam int HIT_W = $clog2(N_CU+1);
    localparam logic [28:0] POLL_LIMIT = 29'd300000000; // four seconds at 75 MHz
    (* ram_style = "block" *) logic [32:0] staging [0:N_PT-1];
    // A CSE cell count is seven bits, so each cache line must hold up to 127 points.
    (* ram_style = "block" *) logic [32:0] cache_even [0:2047], cache_odd [0:2047];
    logic [31:0] valid_line;
    logic [16:0] tags [0:31];
    logic [N_CU-1:0] sample_valid, lookup_valid, lookup_hit;
    logic [N_CU-1:0][4:0] sample_line, lookup_line;
    logic [N_CU-1:0][6:0] sample_offset, lookup_offset;
    logic [N_CU-1:0][6:0] sample_count, lookup_count;
    logic [N_CU-1:0][16:0] sample_tag, lookup_tag;
    logic [N_CU-1:0][16:0] sample_word, lookup_word, issued_word;
    logic [1:0][N_CU-1:0] selected, scheduled, live_owner, response;
    logic [1:0][10:0] selected_addr, rd_addr;
    logic [1:0][CW-1:0] head, next_head;
    logic [32:0] even_data, odd_data, stage_word;
    logic miss, start_fill, clear_lookup, fill_event;
    logic [HIT_W-1:0] hit_increment;
    logic [CW-1:0] miss_cu;

    typedef enum logic [4:0] {
        IDLE, WREN, WAIT_WREN, WEL, WAIT_WEL, ERASE, WAIT_ERASE, PROGRAM,
        WAIT_PROGRAM, POLL, WAIT_POLL, VERIFY, WAIT_VERIFY, FILL, WAIT_FILL
    } state_t;
    state_t state;
    logic target, erase_pending, status_seen;
    logic [7:0] status_byte;
    logic [28:0] wait_cycles;
    logic [16:0] total_bytes, page_offset;
    logic [8:0] page_length;
    logic [AW-1:0] stage_index;
    logic [2:0] stage_phase, fill_phase;
    logic [31:0] expected_crc, read_crc, assembled;
    logic [16:0] fill_tag;
    logic [4:0] fill_line;
    logic [6:0] fill_count;
    logic [6:0] fill_offset;

    logic spi_start, address_en, use_quad, tx_ready, rx_valid, spi_done;
    logic [7:0] command, tx_byte, rx_byte;
    logic [23:0] address;
    logic [3:0] dummy;
    logic [8:0] tx_count;
    logic [9:0] rx_count;

    function automatic logic [4:0] line_of(input logic buffer_id, input logic [15:0] base);
        return base[4:0] ^ base[9:5] ^ base[14:10] ^ {buffer_id, 3'b000, base[15]};
    endfunction

    function automatic logic [31:0] crc_byte(input logic [31:0] crc, input logic [7:0] octet);
        logic [31:0] value;
        value = crc ^ {24'd0, octet};
        for (int bit_id = 0; bit_id < 8; bit_id++)
            value = (value >> 1) ^ (value[0] ? 32'hEDB88320 : 32'd0);
        return value;
    endfunction

    assign busy = state != IDLE;
    assign debug_fill_count = fill_count;
    assign debug_fill_offset = fill_offset;
    assign debug_state = state;
    assign page_length = total_bytes - page_offset >= 256 ? 9'd256 : 9'(total_bytes - page_offset);
    assign grant = live_owner[0] | live_owner[1];
    assign start_fill = state == IDLE && !commit && !begin_frame && miss &&
                       !(valid_line[lookup_line[miss_cu]] && tags[lookup_line[miss_cu]] == lookup_tag[miss_cu]);
    // A victim may still serve a request at the edge before it becomes invalid.
    // From the next edge on, only lookups made after the invalidation are eligible.
    assign clear_lookup = begin_frame || start_fill;
    for (genvar cu = 0; cu < N_CU; cu++) begin : g_lookup
        wire request_matches = req[cu] && issued_word[cu] == {req_buf[cu], req_addr[cu]};
        assign live_owner[0][cu] = scheduled[0][cu] && request_matches;
        assign live_owner[1][cu] = scheduled[1][cu] && request_matches;
        assign data[cu] = ({33{response[0][cu]}} & even_data) | ({33{response[1][cu]}} & odd_data);
    end

    always_comb begin
        selected = '0;
        selected_addr = '0;
        next_head = head;
        miss = 0;
        miss_cu = '0;
        for (int cu = 0; cu < N_CU; cu++) begin
            if (!miss && lookup_valid[cu] && !lookup_hit[cu]) begin
                miss = 1;
                miss_cu = CW'(cu);
            end
        end
        for (int bank = 0; bank < 2; bank++) begin
            logic issued;
            issued = 0;
            for (int offset = 0; offset < N_CU; offset++) begin
                int cu;
                cu = int'(head[bank]) + offset;
                if (cu >= N_CU) cu -= N_CU;
                if (lookup_valid[cu] && lookup_hit[cu] && lookup_offset[cu][0] == bank[0]) begin
                    if (!issued) begin
                        issued = 1;
                        selected_addr[bank] = {lookup_line[cu], lookup_offset[cu][6:1]};
                        next_head[bank] = (cu == N_CU-1) ? '0 : CW'(cu + 1);
                    end
                    if (selected_addr[bank] == {lookup_line[cu], lookup_offset[cu][6:1]}) selected[bank][cu] = 1;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            {sample_valid, lookup_valid, lookup_hit, scheduled, response, head, hit_increment, fill_event} <= '0;
            rd_addr <= '0;
        end else begin
            response <= live_owner;
            hit_increment <= HIT_W'($countones(response[0] | response[1]));
            fill_event <= start_fill;
            if (clear_lookup) begin
                {sample_valid, lookup_valid, scheduled} <= '0;
            end else begin
                for (int cu = 0; cu < N_CU; cu++) begin
                    sample_valid[cu] <= req[cu] && map_valid[req_buf[cu]];
                    sample_tag[cu] <= {req_buf[cu], req_base[cu]};
                    sample_word[cu] <= {req_buf[cu], req_addr[cu]};
                    sample_line[cu] <= line_of(req_buf[cu], req_base[cu]);
                    sample_offset[cu] <= req_addr[cu][6:0] - req_base[cu][6:0];
                    sample_count[cu] <= req_count[cu];
                    lookup_hit[cu] <= valid_line[sample_line[cu]] && tags[sample_line[cu]] == sample_tag[cu];
                end
                lookup_valid <= sample_valid;
                lookup_tag <= sample_tag;
                lookup_word <= sample_word;
                lookup_line <= sample_line;
                lookup_offset <= sample_offset;
                lookup_count <= sample_count;
                scheduled <= selected;
                rd_addr <= selected_addr;
                issued_word <= lookup_word;
                head <= next_head;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (stage_we && int'(stage_address) < N_PT) staging[stage_address[AW-1:0]] <= stage_data;
        stage_word <= staging[stage_index];
        even_data <= cache_even[rd_addr[0]];
        odd_data <= cache_odd[rd_addr[1]];
        if (state == WAIT_FILL && rx_valid && fill_phase == 4) begin
            if (fill_offset[0]) cache_odd[{fill_line, fill_offset[6:1]}] <= {rx_byte[0], assembled};
            else cache_even[{fill_line, fill_offset[6:1]}] <= {rx_byte[0], assembled};
        end
    end

    always_comb begin
        spi_start = 0;
        command = 0;
        address = 0;
        address_en = 0;
        use_quad = 0;
        dummy = 0;
        tx_count = 0;
        rx_count = 0;
        tx_byte = 8'({7'd0, stage_word} >> (8 * stage_phase));
        case (state)
            WREN: begin
                spi_start = 1;
                command = 8'h06;
            end
            WEL, POLL: begin
                spi_start = 1;
                command = 8'h05;
                rx_count = 1;
            end
            ERASE, PROGRAM: begin
                spi_start = 1;
                command = state == ERASE ? 8'hD8 : 8'h02;
                address_en = 1;
                address = (target ? SLOT1 : SLOT0) + (state == ERASE ? 24'd0 : 24'(page_offset));
                if (state == PROGRAM) tx_count = page_length;
            end
            FILL, VERIFY: begin
                spi_start = 1;
                command = QUAD_READ ? 8'h6B : 8'h0B;
                address_en = 1;
                use_quad = QUAD_READ;
                dummy = 8;
                if (state == FILL) begin
                    address = (fill_tag[16] ? SLOT1 : SLOT0) + 24'(5 * int'(fill_tag[15:0]));
                    rx_count = 10'(5 * int'(fill_count));
                end else begin
                    address = (target ? SLOT1 : SLOT0) + 24'(page_offset);
                    rx_count = page_length;
                end
            end
            default: ;
        endcase
    end

    nor_spi u_spi (
        .clk, .rst, .start(spi_start), .command, .address, .has_address(address_en), .quad_read(use_quad),
        .dummy_clocks(dummy), .tx_count, .rx_count, .tx_valid(state == WAIT_PROGRAM), .tx_byte, .tx_ready,
        .rx_valid, .rx_byte, .busy(), .done(spi_done), .cs_n, .sck, .dq_i, .dq_o, .dq_oe
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            {valid_line, map_valid, failed, flash_cycles, hits, fills} <= '0;
            stage_index <= '0;
        end else begin
            if (hit_increment != 0) hits <= hits + 32'(hit_increment);
            if (fill_event) fills <= fills + 1;
            if (state != IDLE && state != FILL && state != WAIT_FILL) flash_cycles <= flash_cycles + 1;
            if (begin_frame) begin
                map_valid[frame_buf] <= 0;
                for (int line = 0; line < 32; line++)
                    if (tags[line][16] == frame_buf) valid_line[line] <= 0;
                failed <= 0;
                flash_cycles <= 0;
            end
            case (state)
                IDLE: if (commit) begin
                    if (int'(kept) > N_PT || int'(kept)*5 > 65536) failed <= 1;
                    else if (kept == 0) map_valid[frame_buf] <= 1;
                    else begin
                        target <= frame_buf;
                        total_bytes <= 17'(5 * int'(kept));
                        page_offset <= 0;
                        stage_index <= 0;
                        stage_phase <= 0;
                        erase_pending <= 1;
                        state <= WREN;
                    end
                end else if (start_fill) begin
                    fill_tag <= lookup_tag[miss_cu];
                    fill_line <= lookup_line[miss_cu];
                    fill_count <= lookup_count[miss_cu];
                    fill_offset <= 0;
                    fill_phase <= 0;
                    valid_line[lookup_line[miss_cu]] <= 0;
                    state <= FILL;
                end
                WREN: state <= WAIT_WREN;
                WAIT_WREN: if (spi_done) state <= WEL;
                WEL: begin
                    status_seen <= 0;
                    state <= WAIT_WEL;
                end
                WAIT_WEL: begin
                    if (rx_valid) begin
                        status_byte <= rx_byte;
                        status_seen <= 1;
                    end
                    if (spi_done) begin
                        if (!status_seen || status_byte[1:0] != 2'b10) begin
                            failed <= 1;
                            state <= IDLE;
                        end else state <= erase_pending ? ERASE : PROGRAM;
                    end
                end
                ERASE: state <= WAIT_ERASE;
                WAIT_ERASE: if (spi_done) begin
                    wait_cycles <= 0;
                    state <= POLL;
                end
                PROGRAM: begin
                    expected_crc <= '1;
                    state <= WAIT_PROGRAM;
                end
                WAIT_PROGRAM: begin
                    if (tx_ready) begin
                        expected_crc <= crc_byte(expected_crc, tx_byte);
                        stage_phase <= stage_phase == 4 ? 0 : stage_phase + 1;
                        if (stage_phase == 4) stage_index <= stage_index + 1;
                    end
                    if (spi_done) begin
                        wait_cycles <= 0;
                        state <= POLL;
                    end
                end
                POLL: begin
                    status_seen <= 0;
                    wait_cycles <= wait_cycles + 1;
                    state <= WAIT_POLL;
                end
                WAIT_POLL: begin
                    wait_cycles <= wait_cycles + 1;
                    if (rx_valid) begin
                        status_byte <= rx_byte;
                        status_seen <= 1;
                    end
                    if (spi_done) begin
                        if (!status_seen || wait_cycles >= POLL_LIMIT) begin
                            failed <= 1;
                            state <= IDLE;
                        end else if (status_byte[0]) state <= POLL;
                        else if (erase_pending) begin
                            erase_pending <= 0;
                            state <= WREN;
                        end else state <= VERIFY;
                    end
                end
                VERIFY: begin
                    read_crc <= '1;
                    state <= WAIT_VERIFY;
                end
                WAIT_VERIFY: begin
                    if (rx_valid) read_crc <= crc_byte(read_crc, rx_byte);
                    if (spi_done) begin
                        if (read_crc != expected_crc) begin
                            failed <= 1;
                            state <= IDLE;
                        end else if (page_offset + 17'(page_length) == total_bytes) begin
                            map_valid[target] <= 1;
                            state <= IDLE;
                        end else begin
                            page_offset <= page_offset + 256;
                            state <= WREN;
                        end
                    end
                end
                FILL: state <= WAIT_FILL;
                WAIT_FILL: begin
                    if (rx_valid) begin
                        if (fill_phase < 4) assembled[8*fill_phase +: 8] <= rx_byte;
                        fill_phase <= fill_phase == 4 ? 0 : fill_phase + 1;
                        if (fill_phase == 4) fill_offset <= fill_offset + 1;
                    end
                    if (spi_done) begin
                        valid_line[fill_line] <= 1;
                        tags[fill_line] <= fill_tag;
                        state <= IDLE;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
