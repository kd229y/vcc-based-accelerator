// Single map, dual read ports. Table writes and planning are serialized.
// The PLE ABI retains two header pins, but bank 1 has no storage.
module cse_env_mem
  import ple_cse_pkg::*;
#(
    parameter int NRD        = 4,                             // read-port sets (one per CU)
    parameter int N_CELL     = ple_cse_pkg::CELL_DEPTH,       // CELL entries per buffer (format allows 4096)
    parameter int N_PT       = ple_cse_pkg::PT_DEPTH,         // points per buffer (format allows 65536)
    parameter bit PACK_VCC_CELL = 1'b0,                     // VCC builder writes outward-rounded AABBs
    parameter bit SPLIT_RD_BUF = 1'b0,                     // separate buffer select for each table
    parameter bit PTS_INTERLEAVED = 1'b0                  // ports 0/1 even, ports 2/3 odd
) (
    input  logic                          clk,
    // read ports: address at edge t, data after edge t+1 (ENV_RD_LAT = 1); out of range reads 0
    input  logic [NRD-1:0]                rd_buf,             // shared buffer select when SPLIT_RD_BUF=0
    input  logic [NRD-1:0]                dir_rd_buf,
    input  logic [NRD-1:0]                cell_rd_buf,
    input  logic [(PTS_INTERLEAVED ? 4 : NRD)-1:0]                pt_rd_buf,
    input  logic [NRD-1:0][DIR_AW-1:0]    dir_addr,
    output logic [NRD-1:0][15:0]          dir_data,
    input  logic [NRD-1:0][SLOT_W-1:0]    cell_addr,
    output logic [NRD-1:0][127:0]         cell_data,
    input  logic [(PTS_INTERLEAVED ? 4 : NRD)-1:0][PT_AW-1:0]     pt_addr,
    output logic [(PTS_INTERLEAVED ? 4 : NRD)-1:0][PT_DATA_W-1:0] pt_data,            // {z, y, x}
    // single header, unused ID 1 tied low (registers, no read latency)
    output logic [1:0]                    hdr_valid,
    output logic [1:0]                    hdr_err,
    output logic [1:0][PT_AW-1:0]         hdr_n_pts,
    output logic [1:0][SLOT_W:0]          hdr_n_cells,
    output logic [1:0][2:0][PT_W-1:0]     hdr_glo,            // [buf][axis]
    output logic [1:0][2:0][PT_W-1:0]     hdr_ghi,
    // build-engine write port (unused in v1 simulation: tie wr_en low)
    input  logic                          wr_en,
    input  logic                          wr_buf,
    input  env_region_e                   wr_region,
    input  logic [PT_AW-1:0]              wr_addr,            // HDR: word index; PTS: point index
    input  logic [127:0]                  wr_data             // PTS: 11-bit offsets {z, y, x} in [32:0]
);

  localparam int CA_W = $clog2(N_CELL);
  localparam int PA_W = $clog2(N_PT);
  localparam int HA_W = $clog2(HDR_WORDS);
  // Stored widths: only the format fields that carry information are kept (reads return the same words).
  //   DIR  {occ, slot >= N_CELL, slot[CA_W-1:0]}: an out-of-range slot reads back as 0xFFF (CELL read = 0, as
  //        before); rsvd bits [14:12] read as 0
  //   CELL bits [91:0] (AABB, count, base); rsvd [127:92] read as 0
  localparam int DIRM_W  = CA_W + 2;
  localparam int PT_PORTS = PTS_INTERLEAVED ? 4 : NRD;
  if (PTS_INTERLEAVED && (!SPLIT_RD_BUF || NRD % 2 != 0 || N_PT < 2)) begin : g_bad_pts_config
    initial $error("Interleaved PTS requires split read buffers, paired ports and at least two words");
  end
  // VCC CELL: 14-bit PTS base, 7-bit count, and six upper 8-bit AABB offsets.
  // Its three minima end in 000 and its three maxima end in 111.
  localparam int CELLM_W = PACK_VCC_CELL ? 69 : 92;
  function automatic logic [CELLM_W-1:0] cell_enc(input logic [127:0] w);
    logic [68:0] packed_cell;
    if (!PACK_VCC_CELL) return CELLM_W'(w);
    packed_cell[13:0] = w[13:0];
    packed_cell[20:14] = w[22:16];
    for (int axis_bound = 0; axis_bound < 6; ++axis_bound)
      packed_cell[21 + 8*axis_bound +: 8] = w[29 + 11*axis_bound +: 8];
    return CELLM_W'(packed_cell);
  endfunction

  function automatic logic [127:0] cell_dec(input logic [CELLM_W-1:0] m);
    logic [127:0] word;
    logic [68:0] packed_cell;
    if (!PACK_VCC_CELL) return 128'(m);
    packed_cell = 69'(m);
    word = '0;
    word[13:0] = packed_cell[13:0];
    word[22:16] = packed_cell[20:14];
    for (int axis_bound = 0; axis_bound < 6; ++axis_bound)
      word[26 + 11*axis_bound +: 11] =
          {packed_cell[21 + 8*axis_bound +: 8], axis_bound < 3 ? 3'b000 : 3'b111};
    return word;
  endfunction

  if (PACK_VCC_CELL && N_PT > 16384) begin : g_bad_pack_depth
    $error("cse_env_mem: packed VCC CELL requires N_PT <= 16384");
  end

`ifndef SYNTHESIS
  if (PACK_VCC_CELL) begin : g_check_cell_writes
    always @(posedge clk)
      if (wr_en && wr_region == ENV_CELL && int'(wr_addr) < N_CELL)
        assert (cell_dec(cell_enc(wr_data)) === wr_data)
          else $fatal(1, "CELL write does not match the packed VCC format: %h", wr_data);
  end
`endif
  function automatic logic [DIRM_W-1:0] dir_enc(input logic [15:0] w);
    return {w[15], (int'(w[SLOT_W-1:0]) >= N_CELL), w[CA_W-1:0]};
  endfunction
  function automatic logic [15:0] dir_dec(input logic [DIRM_W-1:0] m);
    return {m[DIRM_W-1], 3'd0, m[DIRM_W-2] ? {SLOT_W{1'b1}} : SLOT_W'(m[CA_W-1:0])};
  endfunction

  if (N_CELL < 1 || N_CELL > (1 << SLOT_W) || N_PT < 1 || N_PT > (1 << PT_AW)) begin : g_bad_depth
    $error("cse_env_mem: N_CELL must be 1..4096 and N_PT 1..65536 (format v0 address widths)");
  end


    logic [31:0] hdr [HDR_WORDS];
    assign hdr_valid[1] = 0;
    assign hdr_err[1] = 0;
    assign hdr_n_pts[1] = '0;
    assign hdr_n_cells[1] = '0;
    assign hdr_glo[1] = '0;
    assign hdr_ghi[1] = '0;
    assign pt_data = '0;
`ifndef SYNTHESIS
    always @(posedge clk) if (wr_en && wr_buf) $fatal(1, "Single-map write to bank 1");
`endif
    assign hdr_valid[0]   = hdr[0][0];
    assign hdr_err[0]     = hdr[0][1];
    assign hdr_n_pts[0]   = hdr[1][PT_AW-1:0];
    assign hdr_n_cells[0] = hdr[2][SLOT_W:0];
    for (genvar k = 0; k < 3; ++k) begin : g_axis
      assign hdr_glo[0][k] = hdr[3 + k][PT_W-1:0];
      assign hdr_ghi[0][k] = hdr[6 + k][PT_W-1:0];
    end

    // build-engine writes: header (registers)
    always_ff @(posedge clk)
      if (wr_en && wr_region == ENV_HDR && int'(wr_addr) < HDR_WORDS)
        hdr[wr_addr[HA_W-1:0]] <= wr_data[31:0];

    if (NRD == 2) begin : g_dual
      wire we_dir  = wr_en && wr_region == ENV_DIR  && int'(wr_addr) < ENV_NCELL;
      wire we_cell = wr_en && wr_region == ENV_CELL && int'(wr_addr) < N_CELL;
      for (genvar c = 0; c < NRD / 2; ++c) begin : g_copy
        localparam int PA = 2 * c, PB = 2 * c + 1;
        logic [DIRM_W-1:0]  dq_a, dq_b;
        logic [CELLM_W-1:0] cq_a, cq_b;
        logic [1:0]         dok, cok;
        env_tdp_ram #(.DW(DIRM_W), .DEPTH(ENV_NCELL)) u_dir (
            .clk, .we(we_dir), .waddr(wr_addr[DIR_AW-1:0]), .wdata(dir_enc(wr_data[15:0])),
            .re_a(1'b1), .raddr_a(dir_addr[PA]), .rdata_a(dq_a),
            .re_b(1'b1), .raddr_b(dir_addr[PB]), .rdata_b(dq_b));
        env_tdp_ram #(.DW(CELLM_W), .DEPTH(N_CELL)) u_cell (
            .clk, .we(we_cell), .waddr(wr_addr[CA_W-1:0]), .wdata(cell_enc(wr_data)),
            .re_a(1'b1), .raddr_a(cell_addr[PA][CA_W-1:0]), .rdata_a(cq_a),
            .re_b(1'b1), .raddr_b(cell_addr[PB][CA_W-1:0]), .rdata_b(cq_b));
        always_ff @(posedge clk) begin
          dok <= {int'(dir_addr[PB]) < ENV_NCELL, int'(dir_addr[PA]) < ENV_NCELL};
          cok <= {int'(cell_addr[PB]) < N_CELL, int'(cell_addr[PA]) < N_CELL};
        end
        assign dir_data[PA]  = dok[0] ? dir_dec(dq_a) : '0;  assign dir_data[PB]  = dok[1] ? dir_dec(dq_b) : '0;
        assign cell_data[PA] = cok[0] ? cell_dec(cq_a) : '0; assign cell_data[PB] = cok[1] ? cell_dec(cq_b) : '0;

      end
    end else begin : g_bad_ports
      $error("Expected two shared environment ports");
    end
endmodule

module env_tdp_ram #(
    parameter int DW    = 8,
    parameter int DEPTH = 1024,
    parameter int AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [DW-1:0] wdata,
    input  logic          re_a,
    input  logic [AW-1:0] raddr_a,
    output logic [DW-1:0] rdata_a,
    input  logic          re_b,
    input  logic [AW-1:0] raddr_b,
    output logic [DW-1:0] rdata_b
);
  (* ram_style = "block" *) logic [DW-1:0] mem [DEPTH];
  wire [AW-1:0] addr_a = we ? waddr : raddr_a;
  always_ff @(posedge clk) begin
    if (we) mem[addr_a] <= wdata;
    else if (re_a) rdata_a <= mem[addr_a];
  end
  always_ff @(posedge clk)
    if (re_b) rdata_b <= mem[raddr_b];
endmodule

