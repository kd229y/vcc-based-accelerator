// Environment memory, format v0, double buffered (INTERFACES.md I3).
// Reference model: plain arrays read by NRD port sets; the CSE owner may replace the inside with banked
// or replicated BRAM as long as the ports and ENV_RD_LAT stay the same.
// Simulation load: +env0=<trace prefix> / +env1=<prefix> reads <prefix>_{hdr,dir,cell,ptx,pty,ptz}.hex.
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
    // header of both buffers (registers, no read latency)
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

  logic [1:0][NRD-1:0][15:0]          dir_q;
  logic [1:0][NRD-1:0][127:0]         cell_q;
  logic [1:0][PT_PORTS-1:0][PT_DATA_W-1:0] pt_q;

  for (genvar b = 0; b < 2; ++b) begin : g_buf
    logic [31:0]          hdr  [HDR_WORDS];
    logic [DIRM_W-1:0]    dirm [ENV_NCELL];
    logic [CELLM_W-1:0]   cellm[N_CELL];
    logic [PT_DATA_W-1:0] ptm  [N_PT];
    bit                   loaded = 1'b0;     // simulation preload done (g_dual copies take the image)


    assign hdr_valid[b]   = hdr[0][0];
    assign hdr_err[b]     = hdr[0][1];
    assign hdr_n_pts[b]   = hdr[1][PT_AW-1:0];
    assign hdr_n_cells[b] = hdr[2][SLOT_W:0];
    for (genvar k = 0; k < 3; ++k) begin : g_axis
      assign hdr_glo[b][k] = hdr[3 + k][PT_W-1:0];
      assign hdr_ghi[b][k] = hdr[6 + k][PT_W-1:0];
    end

    // build-engine writes: header (registers)
    always_ff @(posedge clk)
      if (wr_en && wr_buf == b[0] && wr_region == ENV_HDR && int'(wr_addr) < HDR_WORDS)
        hdr[wr_addr[HA_W-1:0]] <= wr_data[31:0];

    if (NRD % 2 == 0) begin : g_dual
      // Two CUs share one copy: true dual-port BRAM; NRD/2 copies, every copy takes the build-engine writes.
      // Copy c: port A = build-engine write or CU 2c read, port B = CU 2c+1 read. The build engine only writes
      // the buffer no CU is reading (interface contract), so port A is never needed for both at once in the
      // same buffer. Out-of-range reads return 0 as before.
      wire we_dir  = wr_en && wr_buf == b[0] && wr_region == ENV_DIR  && int'(wr_addr) < ENV_NCELL;
      wire we_cell = wr_en && wr_buf == b[0] && wr_region == ENV_CELL && int'(wr_addr) < N_CELL;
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
        assign dir_q[b][PA]  = dok[0] ? dir_dec(dq_a) : '0;  assign dir_q[b][PB]  = dok[1] ? dir_dec(dq_b) : '0;
        assign cell_q[b][PA] = cok[0] ? cell_dec(cq_a) : '0; assign cell_q[b][PB] = cok[1] ? cell_dec(cq_b) : '0;
`ifndef SYNTHESIS
        initial begin                          // simulation preload (+env0 / +env1): copy the loaded image
          wait (loaded);
          for (int i = 0; i < ENV_NCELL; ++i) u_dir.mem[i] = dirm[i];
          for (int i = 0; i < N_CELL; ++i) u_cell.mem[i] = cellm[i];
        end
`endif
      end
    end else begin : g_multi
      // reads (both buffers are read; the port's rd_buf picks one, registered with the data)
      for (genvar p = 0; p < NRD; ++p) begin : g_rd
        always_ff @(posedge clk) begin
          dir_q[b][p]  <= (int'(dir_addr[p]) < ENV_NCELL) ? dir_dec(dirm[dir_addr[p]]) : '0;
          cell_q[b][p] <= (int'(cell_addr[p]) < N_CELL) ? cell_dec(cellm[cell_addr[p][CA_W-1:0]]) : '0;
          pt_q[b][p]   <= (int'(pt_addr[p]) < N_PT) ? ptm[pt_addr[p][PA_W-1:0]] : '0;
        end
      end
      always_ff @(posedge clk) begin
        if (wr_en && wr_buf == b[0]) begin
          unique case (wr_region)
            ENV_DIR:  if (int'(wr_addr) < ENV_NCELL) dirm[wr_addr[DIR_AW-1:0]] <= dir_enc(wr_data[15:0]);
            ENV_CELL: if (int'(wr_addr) < N_CELL) cellm[wr_addr[CA_W-1:0]] <= cell_enc(wr_data);
            ENV_PTS:  if (int'(wr_addr) < N_PT) ptm[wr_addr[PA_W-1:0]] <= wr_data[PT_DATA_W-1:0];
            default: ;
          endcase
        end
      end
    end

    // One store for each parity when interleaved; otherwise keep the
    // original mapping of a complete copy per pair of read ports.
    if (NRD % 2 == 0) begin : g_pts
      for (genvar bank = 0; bank < PT_PORTS / 2; ++bank) begin : g_bank
        localparam int PA = 2 * bank, PB = 2 * bank + 1;
        localparam int WORDS = PTS_INTERLEAVED ? ((N_PT + 1 - bank) / 2) : N_PT;
        // Split depths such as 5120 into 4096 + 1024 for BRAM inference.
        localparam int LOW = 1 << ($clog2(WORDS + 1) - 1);
        localparam int HIGH = WORDS - LOW;
        localparam int A0 = (LOW > 1) ? $clog2(LOW) : 1;
        localparam int A1 = (HIGH > 1) ? $clog2(HIGH) : 1;
        localparam int SHIFT = PTS_INTERLEAVED ? 1 : 0;
        wire we = wr_en && wr_buf == b[0] && wr_region == ENV_PTS && int'(wr_addr) < N_PT &&
                  (!PTS_INTERLEAVED || (wr_addr[0] == bank[0]));
        wire [PT_AW-1:0] wa = wr_addr >> SHIFT;
        wire [PT_AW-1:0] ra = pt_addr[PA] >> SHIFT;
        wire [PT_AW-1:0] rb = pt_addr[PB] >> SHIFT;
        logic [PT_DATA_W-1:0] low_a, low_b, high_a, high_b;
        logic [1:0] use_high, valid_addr;
        env_tdp_ram #(.DW(PT_DATA_W), .DEPTH(LOW)) u_low (
          .clk, .we(we && int'(wa) < LOW), .waddr(wa[A0-1:0]), .wdata(wr_data[PT_DATA_W-1:0]),
          .re_a(1'b1), .raddr_a(ra[A0-1:0]), .rdata_a(low_a),
          .re_b(1'b1), .raddr_b(rb[A0-1:0]), .rdata_b(low_b));
        if (HIGH > 0) begin : g_high
          // LOW is a power of two and HIGH < LOW, so the low address
          // bits already equal the offsets from LOW on this segment.
          env_tdp_ram #(.DW(PT_DATA_W), .DEPTH(HIGH)) u_high (
            .clk, .we(we && int'(wa) >= LOW), .waddr(wa[A1-1:0]), .wdata(wr_data[PT_DATA_W-1:0]),
            .re_a(1'b1), .raddr_a(ra[A1-1:0]), .rdata_a(high_a),
            .re_b(1'b1), .raddr_b(rb[A1-1:0]), .rdata_b(high_b));
`ifndef SYNTHESIS
          initial begin
            wait (loaded);
            for (int i = 0; i < HIGH; ++i)
              u_high.mem[i] = ptm[((LOW+i) << SHIFT) + (PTS_INTERLEAVED ? bank : 0)];
          end
`endif
        end else begin : g_no_high
          assign high_a = '0;
          assign high_b = '0;
        end
        always_ff @(posedge clk) begin
          use_high <= {int'(rb) >= LOW, int'(ra) >= LOW};
          valid_addr[0] <= (int'(pt_addr[PA]) < N_PT) &&
                           (!PTS_INTERLEAVED || (pt_addr[PA][0] == bank[0]));
          valid_addr[1] <= (int'(pt_addr[PB]) < N_PT) &&
                           (!PTS_INTERLEAVED || (pt_addr[PB][0] == bank[0]));
        end
        assign pt_q[b][PA] = valid_addr[0] ? (use_high[0] ? high_a : low_a) : '0;
        assign pt_q[b][PB] = valid_addr[1] ? (use_high[1] ? high_b : low_b) : '0;
`ifndef SYNTHESIS
        initial begin
          wait (loaded);
          for (int i = 0; i < LOW; ++i)
            u_low.mem[i] = ptm[(i << SHIFT) + (PTS_INTERLEAVED ? bank : 0)];
        end
`endif
      end
    end

`ifndef SYNTHESIS
    logic [PT_W-1:0] tx[N_PT], ty[N_PT], tz[N_PT];
    logic [15:0]     tdir[ENV_NCELL];
    logic [127:0]    tcell[N_CELL];
    initial begin
      string pre;
      for (int i = 0; i < HDR_WORDS; ++i) hdr[i] = '0;
      for (int i = 0; i < ENV_NCELL; ++i) dirm[i] = '0;
      for (int i = 0; i < ENV_NCELL; ++i) tdir[i] = '0;
      if ($value$plusargs(b == 0 ? "env0=%s" : "env1=%s", pre)) begin
        $readmemh({pre, "_hdr.hex"}, hdr);
        $readmemh({pre, "_dir.hex"}, tdir);
        for (int i = 0; i < ENV_NCELL; ++i) dirm[i] = dir_enc(tdir[i]);
        if (hdr[2] != 0) begin
          $readmemh({pre, "_cell.hex"}, tcell, 0, int'(hdr[2]) - 1);
          for (int i = 0; i < int'(hdr[2]); ++i) begin
            if (PACK_VCC_CELL && cell_dec(cell_enc(tcell[i])) !== tcell[i])
              $fatal(1, "CELL preload does not match the packed VCC format: %h", tcell[i]);
            cellm[i] = cell_enc(tcell[i]);
          end
        end
        if (hdr[1] != 0) begin
          $readmemh({pre, "_ptx.hex"}, tx, 0, int'(hdr[1]) - 1);
          $readmemh({pre, "_pty.hex"}, ty, 0, int'(hdr[1]) - 1);
          $readmemh({pre, "_ptz.hex"}, tz, 0, int'(hdr[1]) - 1);
          for (int i = 0; i < int'(hdr[1]); ++i) ptm[i] = {tz[i][AOFF_W-1:0], ty[i][AOFF_W-1:0], tx[i][AOFF_W-1:0]};
        end
        $display("[cse_env_mem] buf%0d <- %s: %0d points, %0d cells", b, pre, hdr[1], hdr[2]);
      end
      loaded = 1'b1;
    end
`endif
  end

  // Delay each table's buffer select by the synchronous RAM read latency.
  logic [NRD-1:0] dir_buf_q, cell_buf_q;
  logic [PT_PORTS-1:0] pt_buf_q;
  always_ff @(posedge clk) begin
    dir_buf_q  <= SPLIT_RD_BUF ? dir_rd_buf  : rd_buf;
    cell_buf_q <= SPLIT_RD_BUF ? cell_rd_buf : rd_buf;
    pt_buf_q   <= SPLIT_RD_BUF ? pt_rd_buf   : PT_PORTS'(rd_buf);
  end
  for (genvar p = 0; p < NRD; ++p) begin : g_out
    assign dir_data[p]  = dir_q[dir_buf_q[p]][p];
    assign cell_data[p] = cell_q[cell_buf_q[p]][p];
  end
  for (genvar p = 0; p < PT_PORTS; ++p) begin : g_pts_out
    assign pt_data[p] = pt_q[pt_buf_q[p]][p];
  end

endmodule

// True dual-port RAM in the shape Vivado maps reliably (and that ran correctly on the Nexys A7 in the hash49
// design): port A writes or reads (never both in one cycle), port B only reads; read data registered when
// the read enable is set.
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

