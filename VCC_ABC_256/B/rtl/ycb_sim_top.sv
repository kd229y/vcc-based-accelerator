`timescale 1ns/1ps

module ycb_sim_top #(
    parameter int DYNAMIC = 0,
    parameter int PLAN = 1
) (
    input logic clk, rst, start, wbuf,
    input logic [31:0] npoints,
    input logic pt2_valid,
    input logic [191:0] pt2_data,
    output logic pt2_ready, done_pulse,
    output logic [3:0] status,
    output logic [15:0] kept,
    output logic [12:0] ncells,
    output logic [31:0] cycles, changed, union_count,
    output logic rebuild, repacked,
    input logic [11:0] awaddr, araddr,
    input logic awvalid, wvalid, bready, arvalid, rready,
    input logic [31:0] wdata,
    output logic awready, wready, bvalid, arready, rvalid,
    output logic [31:0] rdata
`ifdef VCC_CAPTURE_MAP
    , output logic capture_valid,
    output logic [15:0] capture_index,
    output logic [47:0] capture_q
`endif
`ifdef VCC_DELTA
    , output logic [31:0] retained_lines, reused_lines, delta_points, compare_words, rebases, delta_cycles, history_words
    , output logic [31:0] skipped_cells, skipped_points
    , output logic [31:0] words_reused, bursts_avoided, update_bursts
`endif
`ifdef VCC_ASIC
    , output logic [31:0] programs, read_words, read_bursts, stage_fills, evictions, grants, direct_hits
`endif
`ifdef YCB_NOR
    , output logic flash_busy, flash_failed, flash_cs_n, flash_sck, flash_mosi,
    output logic [1:0] flash_valid,
    output logic [31:0] flash_cycles, flash_fills,
    output logic [6:0] flash_debug_fill_count, flash_debug_fill_offset,
    output logic [4:0] flash_debug_state,
    input logic flash_miso
`endif
);
    logic env_wr_en, env_wr_buf;
    logic [1:0] env_wr_region;
    logic [15:0] env_wr_addr;
    logic [127:0] env_wr_data;
`ifdef VCC_DELTA
    logic [13:0] scratch_addr;
    logic [32:0] scratch_data;
    logic history_req, history_valid, history_last;
    logic [9:0] history_slot;
    logic [5:0] history_pos;
    logic [6:0] history_length;
    logic [47:0] history_q;
`endif

    if (DYNAMIC != 0) begin : g_dynamic
`ifdef VCC_CAPTURE_MAP
        // Testbench tap only. The index is the final sorted scatter address.
        assign capture_valid = u_build.selected_valid;
        assign capture_index = env_wr_addr;
        assign capture_q = u_build.selected_q;
`endif
        vcc_dynamic_build u_build (
`ifdef VCC_DELTA
            .scratch_addr, .scratch_data,
            .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
`endif
            .clk, .rst, .start, .new_sequence(1'b0), .npoints, .wbuf(1'b0),
            .w_valid(1'b0), .w_ready(), .w_data('0), .pt_valid(1'b0), .pt_ready(), .pt_data('0),
            .pt2_valid, .pt2_ready, .pt2_data, .busy(), .done_pulse, .status, .kept, .ncells,
            .culled(), .probes(), .cycles, .cyc_clear(), .cyc_filter(), .cyc_prefix(), .cyc_scatter(),
            .cyc_tail(), .rebuild, .repacked, .map_valid(), .changed, .union_count,
            .env_wr_en, .env_wr_buf, .env_wr_region, .env_wr_addr, .env_wr_data);
`ifdef VCC_DELTA
        // Testbench-only counters. Count bypassed SRAM cells as well as NOR.
        always_ff @(posedge clk) begin
            if (rst || start) begin
                skipped_cells <= 0;
                skipped_points <= 0;
            end else if (u_build.skip_cell) begin
                if (history_pos != 0 || history_req || history_valid ||
                    history_length == 0 || history_length > 64 ||
                    u_build.index + 16'(history_length) > u_build.map_count)
                    $fatal(1, "Invalid compact skip at slot %0d", history_slot);
                skipped_cells <= skipped_cells + 1;
                skipped_points <= skipped_points + 32'(history_length);
            end
        end
`endif
    end else begin : g_baseline
        assign rebuild = 1'b1;
        assign repacked = 1'b0;
        assign changed = '0;
        assign union_count = '0;
        build_engine_v0 #(.HASH_AW(13), .HASH_N(6144), .MAXPTS(10240),
                          .BANK_MAX(5632), .NPT(10240), .NCELL(1024)) u_build (
            .clk, .rst, .start, .npoints, .wbuf(1'b0),
            .w_valid(1'b0), .w_ready(), .w_data('0), .pt_valid(1'b0), .pt_ready(), .pt_data('0),
            .pt2_valid, .pt2_ready, .pt2_data, .pt4_valid(1'b0), .pt4_ready(), .pt4_data('0),
            .busy(), .done_pulse, .status, .kept, .ncells, .culled(), .probes(), .cycles,
            .cyc_clear(), .cyc_filter(), .cyc_prefix(), .cyc_scatter(), .cyc_tail(),
            .env_wr_en, .env_wr_buf, .env_wr_region, .env_wr_addr, .env_wr_data);
    end

    if (PLAN != 0) begin : g_plan
`ifdef YCB_NOR
        logic [3:0] dq_o;
        assign flash_mosi = dq_o[0];
        ple_cse_top_nor #(.N_CU(4), .N_PT(10240), .N_CELL(1024), .PACK_VCC_CELL(1'b1)) u_pc (
`ifdef VCC_DELTA
            .scratch_addr, .scratch_data,
            .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
`endif
            .flash_begin(start), .flash_commit(done_pulse && status == 0), .flash_buf(1'b0),
`ifdef YCB_NOR_DYNAMIC
            .flash_sram(!rebuild),
`endif
            .flash_kept(kept), .flash_busy, .flash_failed, .flash_valid,
            .flash_cycles, .flash_hits(), .flash_fills, .flash_debug_fill_count,
            .flash_debug_fill_offset, .flash_debug_state, .flash_cs_n, .flash_sck,
            .flash_dq_i({2'b11, flash_miso, 1'b0}), .flash_dq_o(dq_o), .flash_dq_oe(),
`else
        ple_cse_top #(.N_CU(4), .N_PT(10240), .N_CELL(1024), .PACK_VCC_CELL(1'b1)) u_pc (
`endif
            .clk, .rst_n(!rst),
            .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
            .s_axil_wdata(wdata), .s_axil_wvalid(wvalid), .s_axil_wready(wready), .s_axil_wstrb(4'hf),
            .s_axil_bready(bready), .s_axil_bvalid(bvalid), .s_axil_bresp(),
            .s_axil_araddr(araddr), .s_axil_arvalid(arvalid), .s_axil_arready(arready),
            .s_axil_rready(rready), .s_axil_rvalid(rvalid), .s_axil_rdata(rdata), .s_axil_rresp(), .irq(),
            .env_wr_en, .env_wr_buf, .env_wr_region(ple_cse_pkg::env_region_e'(env_wr_region)),
            .env_wr_addr, .env_wr_data);
`ifdef VCC_ASIC
        assign programs = u_pc.u_flash.programs;
        assign read_words = u_pc.u_flash.read_words;
        assign read_bursts = u_pc.u_flash.read_bursts;
        assign stage_fills = u_pc.u_flash.stage_fills;
        assign evictions = u_pc.u_flash.evictions;
        assign grants = u_pc.u_flash.hits;
        assign direct_hits = u_pc.u_flash.direct_hits;
`ifdef VCC_DELTA
        assign retained_lines = u_pc.u_flash.retained_lines;
        assign reused_lines = u_pc.u_flash.reused_lines;
        assign delta_points = u_pc.u_flash.delta_points;
        assign compare_words = u_pc.u_flash.compare_words;
        assign history_words = u_pc.u_flash.history_words;
        assign rebases = u_pc.u_flash.rebases;
        assign delta_cycles = u_pc.u_flash.delta_cycles;
        always_ff @(posedge clk) begin
            if (rst || start) begin
                words_reused <= 0;
                bursts_avoided <= 0;
                update_bursts <= 0;
            end else begin
                if (u_pc.u_flash.compare_start) update_bursts <= update_bursts + 1;
                if (u_pc.u_flash.overlay.reuse_word) begin
                    words_reused <= words_reused + 1;
                    if (!u_pc.u_flash.compare_start) bursts_avoided <= bursts_avoided + 1;
                end
            end
        end
`endif
`endif
    end else begin : g_map_only
        assign {awready, wready, bvalid, arready, rvalid, rdata} = '0;
    end
`ifndef SYNTHESIS
    always @(posedge clk) if (!rst) begin
        if (start && wbuf) $fatal(1,"Single-map driver selected bank 1");
        if (flash_valid[1]) $fatal(1,"Map 1 unexpectedly published");
    end
`endif
endmodule
