"""Generate the NOR variant from the stable BRAM RTL without changing it."""

import argparse
from pathlib import Path
import re
import shutil


ROOT = Path(__file__).resolve().parent
BASE = ROOT.parents[2]
HW = BASE / "hw/rtl"
PC = BASE / "ext/PLE-CSE/accel/rtl"


def swap(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Baseline no longer has exactly one {old!r}")
    return text.replace(old, new, 1)


def source(path):
    return path.read_text(encoding="utf-8")


def add_ports(text, declarations):
    return swap(text, ") (\n", ") (\n" + declarations)


def generate(out):
    out.mkdir(parents=True, exist_ok=True)
    for name in ("ram_sdp.v", "ram_sdp_split.v", "stage_a_v0.v", "build_engine_v0.v", "uart_bridge.v"):
        shutil.copy2(HW / name, out)
    for folder in ("common", "ple", "cse"):
        for path in (PC / folder).iterdir():
            if path.suffix in (".sv", ".svh", ".vh") and path.name not in ("cse_top.sv", "cse_cu.sv"):
                shutil.copy2(path, out)
    for name in ("nor_spi.sv", "nor_pts_store.sv", "nor.xdc", "build.tcl"):
        shutil.copy2(ROOT / name, out)
    shutil.copy2(BASE / "hw/vivado/xdc/nexys_a7_100t.xdc", out)

    bank = source(HW / "filter_bank_v0.v")
    bank = swap(bank, "[L*RW-1:0]", "[L*(48 + 10 + HASH_AW + 12 + 6)-1:0]")
    bank = swap(bank, "[OW-1:0]      o_rdata", "[(64/NB)-1:0] o_rdata")
    (out / "filter_bank_v0.v").write_text(bank, encoding="utf-8")

    cu = source(PC / "cse/cse_cu.sv")
    cu = swap(cu, "module cse_cu\n", "module cse_cu_nor\n")
    cu = swap(cu, "    output logic [PT_AW-1:0]           mem_pt_addr,", """    output logic [PT_AW-1:0]           mem_pt_addr,
    output logic [PT_AW-1:0]           mem_pt_base,
    output logic [6:0]                 mem_pt_count,""")
    cu, n = re.subn(r"(?m)^( +)s3_issue_left  <= cell_payload.count;$",
                   r"\g<0>\n\1mem_pt_base    <= cell_payload.base;\n\1mem_pt_count   <= 7'(cell_payload.count);", cu)
    if n != 2:
        raise ValueError("Expected the two original cell-entry states")
    cu = swap(cu, "      s3_issue_left  <= '0;", "      s3_issue_left  <= '0;\n      {mem_pt_base, mem_pt_count} <= '0;")
    (out / "cse_cu_nor.sv").write_text(cu, encoding="utf-8")

    cse = source(PC / "cse/cse_top.sv")
    cse = swap(cse, "module cse_top\n", "module cse_top_nor\n")
    cse = add_ports(cse, """    output logic [N_CU-1:0]                      nor_req, nor_buf,
    output logic [N_CU-1:0][PT_AW-1:0]         nor_addr, nor_base,
    output logic [N_CU-1:0][6:0]               nor_count,
    input  logic [N_CU-1:0]                      nor_grant,
    input  logic [N_CU-1:0][PT_DATA_W-1:0]     nor_data,
""")
    cse = swap(cse, "  if (SHARED_ENV) begin : g_shared_env", """  assign nor_req = cu_pt_req;
  assign nor_buf = cu_pt_buf;
  assign nor_addr = cu_pt_addr;

  if (SHARED_ENV) begin : g_shared_env""")
    start = cse.index("    if (PTS_INTERLEAVED) begin : g_banked_pts")
    end = cse.index("      if (SHARED_ENV_PORTS == 1) begin : g_one", start)
    cse = cse[:start] + """    assign pt_memory_addr = '0;
    assign cu_pt_grant = nor_grant;
    assign cu_pt_data = nor_data;

    for (genvar i = 0; i < N_CU; ++i) begin : g_response
""" + cse[end:]
    cse = swap(cse, "    cse_cu #(", "    cse_cu_nor #(")
    cse = swap(cse, "        .mem_pt_req(cu_pt_req[i]), .mem_pt_grant(cu_pt_grant[i]),", """        .mem_pt_req(cu_pt_req[i]), .mem_pt_grant(cu_pt_grant[i]),
        .mem_pt_base(nor_base[i]), .mem_pt_count(nor_count[i]),""")
    (out / "cse_top_nor.sv").write_text(cse, encoding="utf-8")

    ple = source(PC / "ple_cse_top.sv")
    ple = swap(ple, "module ple_cse_top\n", "module ple_cse_top_nor\n")
    ple = swap(ple, "    parameter bit          PACK_VCC_CELL = 1'b0", "    parameter bit          QUAD_READ = 1'b0,\n    parameter bit          PACK_VCC_CELL = 1'b0")
    ple = add_ports(ple, """    input logic flash_begin, flash_commit, flash_buf,
    input logic [15:0] flash_kept,
    output logic flash_busy, flash_failed,
    output logic [1:0] flash_valid,
    output logic [31:0] flash_cycles, flash_hits, flash_fills,
    output logic [6:0] flash_debug_fill_count, flash_debug_fill_offset,
    output logic [4:0] flash_debug_state,
    output logic flash_cs_n, flash_sck,
    input logic [3:0] flash_dq_i,
    output logic [3:0] flash_dq_o, flash_dq_oe,
""")
    ple = swap(ple, "  cse_top #(", """  logic [N_CU-1:0] nor_req, nor_buf, nor_grant;
  logic [N_CU-1:0][PT_AW-1:0] nor_addr, nor_base;
  logic [N_CU-1:0][6:0] nor_count;
  logic [N_CU-1:0][PT_DATA_W-1:0] nor_data;

  nor_pts_store #(.N_CU(N_CU), .N_PT(N_PT), .QUAD_READ(QUAD_READ)) u_flash (
      .clk, .rst(!rst_n), .begin_frame(flash_begin), .commit(flash_commit), .frame_buf(flash_buf),
      .stage_we(env_wr_en && env_wr_region == ENV_PTS), .stage_address(env_wr_addr),
      .stage_data(env_wr_data[32:0]), .kept(flash_kept), .req(nor_req), .req_buf(nor_buf),
      .req_addr(nor_addr), .req_base(nor_base), .req_count(nor_count), .grant(nor_grant), .data(nor_data),
      .busy(flash_busy), .failed(flash_failed), .map_valid(flash_valid), .flash_cycles,
      .hits(flash_hits), .fills(flash_fills), .debug_fill_count(flash_debug_fill_count),
      .debug_fill_offset(flash_debug_fill_offset), .debug_state(flash_debug_state),
      .cs_n(flash_cs_n), .sck(flash_sck),
      .dq_i(flash_dq_i), .dq_o(flash_dq_o), .dq_oe(flash_dq_oe));

  cse_top_nor #(""")
    ple = swap(ple, ".INPUT_FIFO_DEPTH(2)) u_cse (", ".INPUT_FIFO_DEPTH(2)) u_cse (\n      .nor_req, .nor_buf, .nor_addr, .nor_base, .nor_count, .nor_grant, .nor_data,")
    ple = swap(ple, "      .wr_en(env_wr_en),", "      .wr_en(env_wr_en && env_wr_region != ENV_PTS),")
    (out / "ple_cse_top_nor.sv").write_text(ple, encoding="utf-8")

    top = source(HW / "vcc_v0_top.sv")
    top = swap(top, "module vcc_v0_uart_top #(", "module vcc_nor_uart_top #(\n  parameter bit QUAD_READ = 1'b0,")
    top = add_ports(top, "    inout wire [3:0] qspi_dq,\n    output wire qspi_cs_n,\n")
    top = swap(top, "  logic be_req, req_buf, plan_rej;\n", "")
    top = swap(top, "  // ---------------- build engine ----------------", "  logic be_req, req_buf, plan_rej;\n\n  // ---------------- build engine ----------------")
    top = swap(top, "  ple_cse_top #(", """  logic flash_busy, flash_failed, flash_cs_n, flash_sck, config_done;
  logic [1:0] flash_valid;
  logic [31:0] flash_cycles, flash_hits, flash_fills;
  logic [3:0] flash_dq_o, flash_dq_oe;
  assign qspi_cs_n = !config_done || flash_cs_n;
  for (genvar bit_id = 0; bit_id < 4; bit_id++) begin : g_flash_pins
    assign qspi_dq[bit_id] = config_done && flash_dq_oe[bit_id] ? flash_dq_o[bit_id] : 1'bz;
  end
`ifdef SIM_NO_MMCM
  assign config_done = 1'b1;
`else
  STARTUPE2 u_startup (
    .CFGCLK(), .CFGMCLK(), .EOS(config_done), .PREQ(), .CLK(1'b0), .GSR(1'b0), .GTS(1'b0),
    .KEYCLEARB(1'b1), .PACK(1'b0), .USRCCLKO(flash_sck), .USRCCLKTS(!config_done),
    .USRDONEO(1'b1), .USRDONETS(1'b1));
`endif
  ple_cse_top_nor #(.QUAD_READ(QUAD_READ), """)
    top = swap(top, ".PACK_VCC_CELL(N_PT <= 16384)) u_pc (", """.PACK_VCC_CELL(N_PT <= 16384)) u_pc (
    .flash_begin(be_start), .flash_commit(be_done && be_status == 0), .flash_buf(req_buf),
    .flash_kept(be_kept), .flash_busy, .flash_failed, .flash_valid, .flash_cycles, .flash_hits, .flash_fills,
    .flash_cs_n, .flash_sck, .flash_dq_i(qspi_dq), .flash_dq_o, .flash_dq_oe,""")
    top = swap(top, "  wire  be_owns    = be_req || be_start || be_busy;", "  wire flash_wait = flash_busy || (be_done && be_status == 0);\n  wire  be_owns    = be_req || be_start || be_busy || flash_wait;")
    top = swap(top, "!(plan_active && plan_buf == req_buf)", "!plan_active && !flash_wait && config_done")
    top = swap(top, "&& be_owns && req_buf == plan_buf", "&& (be_owns || !flash_valid[plan_buf])")
    top = swap(top, "{24'd0, be_status, 1'b0, be_req, plan_rej, be_owns}", "{24'd0, (flash_failed ? 4'd6 : be_status), 1'b0, be_req, plan_rej, be_owns}")
    top = swap(top, "            8'hFC: rd <= {8'h5C, 8'hB0, 8'(N_CU), 8'd75};   // tag, \"build v0\", N_CU, MHz", """            8'h40: rd <= flash_cycles;
            8'h44: rd <= flash_hits;
            8'h48: rd <= flash_fills;
            8'h4C: rd <= {28'd0, flash_failed, flash_busy, flash_valid};
            8'hFC: rd <= {8'h5C, 8'hF1, 8'(N_CU), 8'd75};""")
    (out / "vcc_nor_uart_top.sv").write_text(top, encoding="utf-8")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    generate(parser.parse_args().output)
