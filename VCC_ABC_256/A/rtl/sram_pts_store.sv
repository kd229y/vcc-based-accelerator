// One copy of the current point map, with a single shared synchronous read port.
// The system serializes builds and planning. No old frame is readable during a build.
`timescale 1ns/1ps
module sram_pts_store #(
    parameter int N_CU = 4,
    parameter int N_PT = 10240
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
    output logic failed,
    output logic [1:0] map_valid,
    output logic [31:0] grants
);
    localparam int AW=$clog2(N_PT);
    logic [N_CU-1:0] eligible, response;
    logic [15:0] addr;
    logic [32:0] point;

    for (genvar i=0; i<N_CU; ++i) begin : g_port
        assign eligible[i] = req[i] && map_valid[req_buf[i]] && !begin_frame && !commit && !rst;
        // The CU registers its own grant and samples data one clock later.
        assign data[i] = point;
    end
    cse_mem_rr_arb #(.N_CU(N_CU),.AW(16)) u_arb (
        .clk, .rst_n(!rst && !begin_frame), .req(eligible), .req_addr,
        .grant, .mem_addr(addr), .rsp_valid(response)
    );
    ram_sdp_split #(.DW(33), .AW(AW), .DEPTH(N_PT)) points (
        .clk, .we(stage_we && stage_address < 16'(N_PT)), .waddr(stage_address[AW-1:0]),
        .wdata(stage_data), .raddr(addr[AW-1:0]), .rdata(point)
    );
    always_ff @(posedge clk) begin
        if (rst) grants <= '0;
        else if (|grant) grants <= grants + 1;
        if (rst || begin_frame) begin
            failed <= 0;
            map_valid <= 0;
        end else if ((stage_we && stage_address >= 16'(N_PT)) || (commit && kept > 16'(N_PT))) begin
            failed <= 1;
            map_valid <= 0;
        end else if (commit && !failed) begin
            map_valid <= frame_buf ? 2'b10 : 2'b01;
        end
    end

`ifndef SYNTHESIS
    // Simulation scoreboard, deliberately not a second hardware copy.
    logic [32:0] shadow [N_PT], expected;
    logic [15:0] published;
    always_ff @(posedge clk) begin
        if (stage_we && stage_address < 16'(N_PT)) shadow[stage_address[AW-1:0]] <= stage_data;
        if (commit) published <= kept;
        if (!rst) begin
            if (!$onehot0(grant) || !$onehot0(map_valid)) $fatal(1,"Bad ownership");
            if (|response && point !== expected) $fatal(1,"SRAM data mismatch");
            if (|grant) begin
                if (stage_we || addr >= published) $fatal(1,"SRAM address out of bounds");
                expected <= shadow[addr[AW-1:0]];
            end
            for (int i=0; i<N_CU; ++i) begin
                if (grant[i] && (req_addr[i] != addr || req_count[i] == 0 ||
                    req_count[i] > 64 || addr < req_base[i] ||
                    int'(addr) >= int'(req_base[i]) + int'(req_count[i]) ||
                    int'(req_base[i]) + int'(req_count[i]) > int'(published)))
                    $fatal(1,"Bad cell address or size");
            end
        end
    end
`endif
endmodule
