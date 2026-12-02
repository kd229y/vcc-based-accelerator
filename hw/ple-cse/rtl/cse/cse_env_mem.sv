// Environment memory, format v0, N_BUF buffers (INTERFACES.md I3). The ports always carry two buffers;
// with N_BUF = 1 buffer 1 does not exist: its header reads invalid, its data reads 0, writes to it are dropped.
// Each table is stored in ceil(NRD/2) true dual-port copies: two read-port sets share one copy.
// A table write uses port A of every copy for that cycle (port A writes or reads, never both: the form that ran
// on the board, hw/REPORT_v0_opt.md section 8), so no CU may read a buffer while it is written (build interlock).
// Stored widths (reads return the format words): DIR {occ, slot >= N_CELL, slot}, CELL bits [91:0],
// PTS 11-bit offsets {z, y, x} from the query-cell origin; PTS in two power-of-two banks (build_engine_v0 format).
// Simulation load: +env0=<trace prefix> / +env1=<prefix> reads <prefix>_{hdr,dir,cell,ptx,pty,ptz}.hex.
module cse_env_mem
  import ple_cse_pkg::*;
#(
    parameter int NRD        = 4,                             // read-port sets (one per CU)
    parameter int N_BUF      = 1,                             // buffers: 1 (single) or 2 (double buffered)
    parameter int N_CELL     = ple_cse_pkg::CELL_DEPTH,       // CELL entries per buffer (format allows 4096)
    parameter int N_PT       = ple_cse_pkg::PT_DEPTH          // points per buffer (format allows 65536)
) (
    input  logic                          clk,
    // read ports: address at edge t, data after edge t+1 (ENV_RD_LAT = 1); out of range reads 0
    input  logic [NRD-1:0][2:0]           rd_buf,             // buffer each port reads, per table {pt, cell, dir}
    input  logic [NRD-1:0][DIR_AW-1:0]    dir_addr,
    output logic [NRD-1:0][15:0]          dir_data,
    input  logic [NRD-1:0][SLOT_W-1:0]    cell_addr,
    output logic [NRD-1:0][127:0]         cell_data,
    input  logic [NRD-1:0][PT_AW-1:0]     pt_addr,
    output logic [NRD-1:0][PT_DATA_W-1:0] pt_data,            // {z, y, x}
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
  localparam int DIRM_W  = CA_W + 2;                     // {occ, slot out of range, slot}
  localparam int CELLM_W = 92;                           // AABB, count, base; [127:92] read as 0
  localparam int PB0 = 1 << ($clog2(N_PT + 1) - 1);      // PTS bank 0: largest power of two <= N_PT
  localparam int PB1 = N_PT - PB0;                       // PTS bank 1 (0: none)
  localparam int A0  = $clog2(PB0) > 0 ? $clog2(PB0) : 1;
  localparam int A1  = PB1 > 1 ? $clog2(PB1) : 1;

  /* verilator lint_off UNUSEDSIGNAL */                 // DIR bits [14:12] are reserved (0)
  function automatic logic [DIRM_W-1:0] dir_enc(input logic [15:0] w);
    return {w[15], (int'(w[SLOT_W-1:0]) >= N_CELL), w[CA_W-1:0]};
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */
  function automatic logic [15:0] dir_dec(input logic [DIRM_W-1:0] m);
    return {m[DIRM_W-1], 3'd0, m[DIRM_W-2] ? {SLOT_W{1'b1}} : SLOT_W'(m[CA_W-1:0])};
  endfunction
  logic unused;                                          // reserved format bits, bank-1 address high bits
  assign unused = ^wr_data[127:CELLM_W];

  if (N_BUF < 1 || N_BUF > 2) begin : g_bad_buf
    $error("cse_env_mem: N_BUF must be 1 or 2");
  end
  if (N_CELL < 1 || N_CELL > (1 << SLOT_W) || N_PT < 1 || N_PT > (1 << PT_AW)) begin : g_bad_depth
    $error("cse_env_mem: N_CELL must be 1..4096 and N_PT 1..65536 (format v0 address widths)");
  end

  localparam int NCP = (NRD + 1) / 2;                     // memory copies: one per two read ports

  logic [N_BUF-1:0][NRD-1:0][15:0]          dir_q;
  logic [N_BUF-1:0][NRD-1:0][127:0]         cell_q;
  logic [N_BUF-1:0][NRD-1:0][PT_DATA_W-1:0] pt_q;

  for (genvar b = 0; b < N_BUF; ++b) begin : g_buf
    logic [31:0] hdr[HDR_WORDS];

    assign hdr_valid[b]   = hdr[0][0];
    assign hdr_err[b]     = hdr[0][1];
    assign hdr_n_pts[b]   = hdr[1][PT_AW-1:0];
    assign hdr_n_cells[b] = hdr[2][SLOT_W:0];
    for (genvar k = 0; k < 3; ++k) begin : g_axis
      assign hdr_glo[b][k] = hdr[3 + k][PT_W-1:0];
      assign hdr_ghi[b][k] = hdr[6 + k][PT_W-1:0];
    end

    // build-engine writes: the header is registers, a table write goes to every copy
    logic wr_sel, we_dir, we_cell, we_pt;
    assign wr_sel  = wr_en && wr_buf == b[0];
    assign we_dir  = wr_sel && wr_region == ENV_DIR && int'(wr_addr) < ENV_NCELL;
    assign we_cell = wr_sel && wr_region == ENV_CELL && int'(wr_addr) < N_CELL;
    assign we_pt   = wr_sel && wr_region == ENV_PTS && int'(wr_addr) < N_PT;
    always_ff @(posedge clk)
      if (wr_sel && wr_region == ENV_HDR && int'(wr_addr) < HDR_WORDS) hdr[wr_addr[HA_W-1:0]] <= wr_data[31:0];

    // each copy: port A = write or read port 2c (never both in one cycle), port B = read port 2c+1
    logic                 wh;                            // PTS write goes to bank 1
    /* verilator lint_off UNUSEDSIGNAL */
    logic [PA_W-1:0]      wa1;                           // bank-1 address: high bits are 0 inside the depth
    /* verilator lint_on UNUSEDSIGNAL */
    assign wh  = int'(wr_addr) >= PB0;
    assign wa1 = wr_addr[PA_W-1:0] - PA_W'(PB0);
    for (genvar c = 0; c < NCP; ++c) begin : g_cp
      localparam int PA = 2 * c;
      localparam int PB = (2 * c + 1 < NRD) ? 2 * c + 1 : 2 * c;   // odd NRD: port B of the last copy unused
      logic [DIRM_W-1:0]    dq_a, dq_b;
      logic [CELLM_W-1:0]   cq_a, cq_b;
      logic [PT_DATA_W-1:0] p0a, p0b, p1a, p1b;

      logic                 ha, hb;
      /* verilator lint_off UNUSEDSIGNAL */
      logic [PA_W-1:0]      pa1, pb1;
      /* verilator lint_on UNUSEDSIGNAL */
      assign ha  = int'(pt_addr[PA]) >= PB0;
      assign hb  = int'(pt_addr[PB]) >= PB0;
      assign pa1 = pt_addr[PA][PA_W-1:0] - PA_W'(PB0);
      assign pb1 = pt_addr[PB][PA_W-1:0] - PA_W'(PB0);
      env_tdp_ram #(.DW(DIRM_W), .DEPTH(ENV_NCELL)) u_dir (
          .clk, .we(we_dir), .waddr(wr_addr[DIR_AW-1:0]), .wdata(dir_enc(wr_data[15:0])),
          .raddr_a(dir_addr[PA]), .rdata_a(dq_a), .raddr_b(dir_addr[PB]), .rdata_b(dq_b));
      env_tdp_ram #(.DW(CELLM_W), .DEPTH(N_CELL)) u_cell (
          .clk, .we(we_cell), .waddr(wr_addr[CA_W-1:0]), .wdata(wr_data[CELLM_W-1:0]),
          .raddr_a(cell_addr[PA][CA_W-1:0]), .rdata_a(cq_a), .raddr_b(cell_addr[PB][CA_W-1:0]), .rdata_b(cq_b));
      env_tdp_ram #(.DW(PT_DATA_W), .DEPTH(PB0)) u_pt0 (
          .clk, .we(we_pt && !wh), .waddr(wr_addr[A0-1:0]), .wdata(wr_data[PT_DATA_W-1:0]),
          .raddr_a(pt_addr[PA][A0-1:0]), .rdata_a(p0a), .raddr_b(pt_addr[PB][A0-1:0]), .rdata_b(p0b));
      if (PB1 > 0) begin : g_pt1
        env_tdp_ram #(.DW(PT_DATA_W), .DEPTH(PB1)) u_pt1 (
            .clk, .we(we_pt && wh), .waddr(wa1[A1-1:0]), .wdata(wr_data[PT_DATA_W-1:0]),
            .raddr_a(pa1[A1-1:0]), .rdata_a(p1a), .raddr_b(pb1[A1-1:0]), .rdata_b(p1b));
`ifndef SYNTHESIS
        initial begin                                    // simulation preload of bank 1 (bank 0: see below)
          string pre;
          logic [31:0]     h1[HDR_WORDS];
          logic [PT_W-1:0] x1[N_PT], y1[N_PT], z1[N_PT];
          if ($value$plusargs(b == 0 ? "env0=%s" : "env1=%s", pre)) begin
            $readmemh({pre, "_hdr.hex"}, h1);
            if (int'(h1[1]) > PB0) begin
              $readmemh({pre, "_ptx.hex"}, x1, 0, int'(h1[1]) - 1);
              $readmemh({pre, "_pty.hex"}, y1, 0, int'(h1[1]) - 1);
              $readmemh({pre, "_ptz.hex"}, z1, 0, int'(h1[1]) - 1);
              for (int i = PB0; i < int'(h1[1]); ++i)
                u_pt1.mem[i - PB0] = {z1[i][AOFF_W-1:0], y1[i][AOFF_W-1:0], x1[i][AOFF_W-1:0]};
            end
          end
        end
`endif
      end else begin : g_pt1_none
        assign p1a = '0;
        assign p1b = '0;
      end
      logic [1:0] dok, cok, pok, phi;                    // read address inside the depth, PTS bank, per port
      always_ff @(posedge clk) begin
        dok <= {int'(dir_addr[PB]) < ENV_NCELL, int'(dir_addr[PA]) < ENV_NCELL};
        cok <= {int'(cell_addr[PB]) < N_CELL, int'(cell_addr[PA]) < N_CELL};
        pok <= {int'(pt_addr[PB]) < N_PT, int'(pt_addr[PA]) < N_PT};
        phi <= {hb, ha};
      end
      assign dir_q[b][PA]  = dok[0] ? dir_dec(dq_a) : '0;
      assign cell_q[b][PA] = cok[0] ? 128'(cq_a) : '0;
      assign pt_q[b][PA]   = pok[0] ? (phi[0] ? p1a : p0a) : '0;
      if (2 * c + 1 < NRD) begin : g_pb
        assign dir_q[b][PB]  = dok[1] ? dir_dec(dq_b) : '0;
        assign cell_q[b][PB] = cok[1] ? 128'(cq_b) : '0;
        assign pt_q[b][PB]   = pok[1] ? (phi[1] ? p1b : p0b) : '0;
      end else begin : g_pb_none
        logic unused_b;                                  // odd NRD: port B of the last copy reads nothing
        assign unused_b = ^{dq_b, cq_b, p0b, p1b, dok[1], cok[1], pok[1], phi[1]};
      end

`ifndef SYNTHESIS
      // simulation preload (+env0 / +env1): format words, PTS as offsets from the query-cell origin
      logic [31:0]     th[HDR_WORDS];
      logic [15:0]     tdir[ENV_NCELL];
      logic [127:0]    tcell[N_CELL];
      logic [PT_W-1:0] tx[N_PT], ty[N_PT], tz[N_PT];
      initial begin
        string pre;
        for (int i = 0; i < HDR_WORDS; ++i) th[i] = '0;
        for (int i = 0; i < ENV_NCELL; ++i) u_dir.mem[i] = '0;
        if ($value$plusargs(b == 0 ? "env0=%s" : "env1=%s", pre)) begin
          $readmemh({pre, "_hdr.hex"}, th);
          $readmemh({pre, "_dir.hex"}, tdir);
          for (int i = 0; i < ENV_NCELL; ++i) u_dir.mem[i] = dir_enc(tdir[i]);
          if (th[2] != 0) begin
            $readmemh({pre, "_cell.hex"}, tcell, 0, int'(th[2]) - 1);
            for (int i = 0; i < int'(th[2]); ++i) u_cell.mem[i] = tcell[i][CELLM_W-1:0];
          end
          if (th[1] != 0) begin
            $readmemh({pre, "_ptx.hex"}, tx, 0, int'(th[1]) - 1);
            $readmemh({pre, "_pty.hex"}, ty, 0, int'(th[1]) - 1);
            $readmemh({pre, "_ptz.hex"}, tz, 0, int'(th[1]) - 1);
            for (int i = 0; i < int'(th[1]) && i < PB0; ++i)
              u_pt0.mem[i] = {tz[i][AOFF_W-1:0], ty[i][AOFF_W-1:0], tx[i][AOFF_W-1:0]};
          end
        end
      end
`endif
    end

`ifndef SYNTHESIS
    initial begin
      string pre;
      for (int i = 0; i < HDR_WORDS; ++i) hdr[i] = '0;
      if ($value$plusargs(b == 0 ? "env0=%s" : "env1=%s", pre)) begin
        $readmemh({pre, "_hdr.hex"}, hdr);
        $display("[cse_env_mem] buf%0d <- %s: %0d points, %0d cells", b, pre, hdr[1], hdr[2]);
      end
    end
`endif
  end

  // a buffer that does not exist: header invalid
  for (genvar b = N_BUF; b < 2; ++b) begin : g_nobuf
    assign hdr_valid[b]   = 1'b0;
    assign hdr_err[b]     = 1'b0;
    assign hdr_n_pts[b]   = '0;
    assign hdr_n_cells[b] = '0;
    assign hdr_glo[b]     = '0;
    assign hdr_ghi[b]     = '0;
  end

  // output select: rd_buf registered so the mux matches the data's cycle
  logic [NRD-1:0][2:0] buf_q;
  always_ff @(posedge clk) buf_q <= rd_buf;
  for (genvar p = 0; p < NRD; ++p) begin : g_out
    if (N_BUF == 2) begin : g_two
      assign dir_data[p]  = dir_q[buf_q[p][0]][p];
      assign cell_data[p] = cell_q[buf_q[p][1]][p];
      assign pt_data[p]   = pt_q[buf_q[p][2]][p];
    end else begin : g_one                               // buffer 1 does not exist: reads 0
      assign dir_data[p]  = buf_q[p][0] ? '0 : dir_q[0][p];
      assign cell_data[p] = buf_q[p][1] ? '0 : cell_q[0][p];
      assign pt_data[p]   = buf_q[p][2] ? '0 : pt_q[0][p];
    end
  end

endmodule
