"""Generate the dynamic UART top and the selected-point tap from the baseline RTL."""

import argparse
from pathlib import Path


def replace(source, before, after):
    if source.count(before) != 1:
        raise ValueError(f"Baseline does not have exactly one {before!r}")
    return source.replace(before, after)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rtl = Path(__file__).resolve().parents[3] / "hw/rtl"
    out = args.output
    out.mkdir(parents=True, exist_ok=True)

    builder = (rtl / "build_engine_v0.v").read_text(encoding="utf-8")
    builder = replace(builder, "module build_engine_v0 #(", "module build_engine_v0_selected #(")
    builder = replace(builder, "  // cse_env_mem write port", "  output wire          selected_valid,\n  output wire [47:0]   selected_q,\n  // cse_env_mem write port")
    builder = replace(builder, "  wire [47:0] s5src", "  assign selected_valid = env_wr_en && env_wr_region == R_PTS;\n  assign selected_q = s5q;\n  wire [47:0] s5src")
    builder = replace(builder, """  reg  [63:0] o_merged;
  always @* for (idx = 0; idx < 64; idx = idx + 1) o_merged[idx] = o_rd[kbank(idx) * OW + kbit(idx)];""", """  wire [63:0] o_merged;
  for (genvar bit_index = 0; bit_index < 64; bit_index = bit_index + 1) begin : g_merge_query_bits
    localparam [5:0] KEY = bit_index;
    assign o_merged[bit_index] = o_rd[kbank(KEY) * OW + kbit(KEY)];
  end""")
    (out / "build_engine_v0_selected.v").write_text(builder, encoding="utf-8")

    bank = (rtl / "filter_bank_v0.v").read_text(encoding="utf-8")
    # xsim requires ANSI port widths to be declared before the port list.
    bank = replace(bank, "[L*RW-1:0]", "[L*(48 + 10 + HASH_AW + 12 + 6)-1:0]")
    bank = replace(bank, "[OW-1:0]      o_rdata", "[(64/NB)-1:0] o_rdata")
    (out / "filter_bank_v0.v").write_text(bank, encoding="utf-8")

    top = (rtl / "vcc_v0_top.sv").read_text(encoding="utf-8")
    top = replace(top, "module vcc_v0_uart_top #(", "module vcc_dynamic_uart_top #(")
    top = replace(top, "  logic be_req, req_buf, plan_rej;\n", "")
    top = replace(top, "  // ---------------- build engine ----------------", "  logic be_req, req_buf, plan_rej;\n\n  // ---------------- build engine ----------------")
    top = replace(top, "  build_engine_v0 #(.HASH_AW(13), .HASH_N(6144), .MAXPTS(N_PT), .BANK_MAX(5632), .NPT(N_PT), .NCELL(CELL_DEPTH)) u_be (", """  logic be_new_sequence;
  logic dyn_rebuild, dyn_repacked, dyn_map_valid;
  logic [31:0] dyn_changed, dyn_union;
  vcc_dynamic_build #(.N_PT(N_PT), .N_CELL(CELL_DEPTH)) u_be (
    .new_sequence(be_new_sequence), .rebuild(dyn_rebuild), .repacked(dyn_repacked),
    .map_valid(dyn_map_valid), .changed(dyn_changed), .union_count(dyn_union),""")
    top = replace(top, "    .pt2_valid(1'b0), .pt2_ready(), .pt2_data(192'd0),\n    .pt4_valid(1'b0), .pt4_ready(), .pt4_data(384'd0),", "    .pt2_valid(1'b0), .pt2_ready(), .pt2_data(192'd0),")
    top = replace(top, "  assign w_valid = pt_pend;", """  assign w_valid = pt_pend;
  assign be_new_sequence = bs == S_IDLE && req && we && (addr == 24'h010000) && wd[1] && !be_owns;""")
    top = replace(top, "if (wd[0] && !be_owns)", "if (wd[0] && !wd[1] && !be_owns)")
    top = replace(top, "            8'hFC: rd <= {8'h5C, 8'hB0, 8'(N_CU), 8'd75};   // tag, \"build v0\", N_CU, MHz", """            8'h40: rd <= {29'd0, dyn_map_valid, dyn_repacked, dyn_rebuild};
            8'h44: rd <= dyn_changed;
            8'h48: rd <= dyn_union;
            8'hFC: rd <= {8'h5C, 8'hD1, 8'(N_CU), 8'd75};""")
    (out / "vcc_dynamic_uart_top.sv").write_text(top, encoding="utf-8")


if __name__ == "__main__":
    main()
