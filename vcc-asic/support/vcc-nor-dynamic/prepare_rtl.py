"""Combine the independently maintained NOR and dynamic-update RTL."""

from pathlib import Path
import runpy
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parent
NOR = ROOT.parent / "vcc-nor-basemap"
DYNAMIC = ROOT.parent / "vcc-dynamic-update"


def replace(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Expected one occurrence of {old!r}")
    return text.replace(old, new)


def update_store(text):
    changes = [
        ("begin_frame, commit, frame_buf,", "begin_frame, commit, commit_sram, frame_buf,"),
        ("WAIT_VERIFY, FILL, WAIT_FILL", "WAIT_VERIFY, FILL, WAIT_FILL, SRAM_READ, SRAM_WRITE"),
        ("    logic target, erase_pending", """    logic sram_valid, sram_buf, fill_from_sram;
    logic cache_write;
    logic [32:0] cache_write_data;
    logic target, erase_pending"""),
        ("    assign clear_lookup = begin_frame || start_fill;", """    assign clear_lookup = begin_frame || start_fill;
    assign fill_from_sram = sram_valid && lookup_tag[miss_cu][16] == sram_buf;
    assign cache_write = state == SRAM_WRITE || (state == WAIT_FILL && rx_valid && fill_phase == 4);
    assign cache_write_data = state == SRAM_WRITE ? stage_word : {rx_byte[0], assembled};"""),
        ("fill_event <= start_fill;", "fill_event <= start_fill && !fill_from_sram;"),
        ("""if (state == WAIT_FILL && rx_valid && fill_phase == 4) begin
            if (fill_offset[0]) cache_odd[{fill_line, fill_offset[6:1]}] <= {rx_byte[0], assembled};
            else cache_even[{fill_line, fill_offset[6:1]}] <= {rx_byte[0], assembled};""",
         """if (cache_write) begin
            if (fill_offset[0]) cache_odd[{fill_line, fill_offset[6:1]}] <= cache_write_data;
            else cache_even[{fill_line, fill_offset[6:1]}] <= cache_write_data;"""),
        ("{valid_line, map_valid, failed, flash_cycles, hits, fills} <= '0;",
         "{valid_line, map_valid, failed, flash_cycles, hits, fills, sram_valid, sram_buf} <= '0;"),
        ("if (state != IDLE && state != FILL && state != WAIT_FILL) flash_cycles <= flash_cycles + 1;",
         """if (state != IDLE && state != FILL && state != WAIT_FILL &&
                state != SRAM_READ && state != SRAM_WRITE) flash_cycles <= flash_cycles + 1;"""),
        ("""                map_valid[frame_buf] <= 0;
                for (int line = 0; line < 32; line++)
                    if (tags[line][16] == frame_buf) valid_line[line] <= 0;""",
         """                map_valid[frame_buf] <= 0;
                // The next build reuses staging. Old SRAM points and cached copies expire together.
                if (sram_valid) map_valid[sram_buf] <= 0;
                sram_valid <= 0;
                for (int line = 0; line < 32; line++)
                    if (tags[line][16] == frame_buf || (sram_valid && tags[line][16] == sram_buf))
                        valid_line[line] <= 0;"""),
        ("else if (kept == 0) map_valid[frame_buf] <= 1;", """else if (commit_sram) begin
                        sram_valid <= 1;
                        sram_buf <= frame_buf;
                        map_valid[frame_buf] <= 1;
                    end else if (kept == 0) map_valid[frame_buf] <= 1;"""),
        ("                    state <= FILL;", """                    if (fill_from_sram) begin
                        stage_index <= lookup_tag[miss_cu][AW-1:0];
                        state <= SRAM_READ;
                    end else state <= FILL;"""),
        ("                FILL: state <= WAIT_FILL;", """                SRAM_READ: state <= SRAM_WRITE;
                SRAM_WRITE: begin
                    if (fill_offset + 7'd1 == fill_count) begin
                        valid_line[fill_line] <= 1;
                        tags[fill_line] <= fill_tag;
                        state <= IDLE;
                    end else begin
                        stage_index <= stage_index + 1'b1;
                        fill_offset <= fill_offset + 1'b1;
                        state <= SRAM_READ;
                    end
                end
                FILL: state <= WAIT_FILL;"""),
    ]
    for old, new in changes:
        text = replace(text, old, new)
    return text


def generate(out):
    runpy.run_path(str(NOR / "prepare_rtl.py"))["generate"](out)
    subprocess.run([sys.executable, str(DYNAMIC / "prepare_rtl.py"), str(out)], check=True)
    shutil.copy2(DYNAMIC / "vcc_dynamic_build.sv", out)

    store = out / "nor_pts_store.sv"
    store.write_text(update_store(store.read_text(encoding="utf-8")), encoding="utf-8")

    ple_path = out / "ple_cse_top_nor.sv"
    ple = ple_path.read_text(encoding="utf-8")
    ple = replace(ple, "flash_begin, flash_commit, flash_buf,", "flash_begin, flash_commit, flash_buf, flash_sram,")
    ple = replace(ple, ".commit(flash_commit), .frame_buf", ".commit(flash_commit), .commit_sram(flash_sram), .frame_buf")
    ple_path.write_text(ple, encoding="utf-8")

    top = (out / "vcc_nor_uart_top.sv").read_text(encoding="utf-8")
    dynamic_top = (out / "vcc_dynamic_uart_top.sv").read_text(encoding="utf-8")
    builder = dynamic_top[dynamic_top.index("  logic be_new_sequence;"):dynamic_top.index("  // ---------------- PLE + CSE")]
    builder = replace(builder, ".new_sequence(be_new_sequence)", ".new_sequence(be_new_sequence || reset_map_after_flash_error)")
    first = top.index("  build_engine_v0 #(")
    top = top[:first] + builder + top[top.index("  // ---------------- PLE + CSE"):]
    top = replace(top, "module vcc_nor_uart_top #(", "module vcc_nor_dynamic_uart_top #(")
    top = replace(top, "  logic be_new_sequence;", "  logic be_new_sequence, reset_map_after_flash_error;")
    top = replace(top, "  logic [1:0] flash_valid;", """  logic [1:0] flash_valid;
  logic flash_failed_d;
  always_ff @(posedge clk75) begin
    if (rst) flash_failed_d <= 1'b0;
    else flash_failed_d <= flash_failed;
  end
  assign reset_map_after_flash_error = flash_failed && !flash_failed_d;""")
    top = replace(top, ".flash_buf(req_buf),", ".flash_buf(req_buf), .flash_sram(!dyn_rebuild),")
    top = replace(top, "!plan_active && !flash_wait && config_done",
                  "!plan_active && !flash_wait && !reset_map_after_flash_error && config_done")
    top = replace(top, "  assign w_valid = pt_pend;", """  assign w_valid = pt_pend;
  assign be_new_sequence = bs == S_IDLE && req && we && addr == 24'h010000 && wd[1] && !be_owns;""")
    top = replace(top, "if (wd[0] && !be_owns)", "if (wd[0] && !wd[1] && !be_owns)")
    top = replace(top, "            8'hFC: rd <= {8'h5C, 8'hF1, 8'(N_CU), 8'd75};", """            8'h50: rd <= {29'd0, dyn_map_valid && flash_valid[req_buf], dyn_repacked, dyn_rebuild};
            8'h54: rd <= dyn_changed;
            8'h58: rd <= dyn_union;
            8'hFC: rd <= {8'h5C, 8'hF2, 8'(N_CU), 8'd75};""")
    (out / "vcc_nor_dynamic_uart_top.sv").write_text(top, encoding="utf-8")

    script = (NOR / "build.tcl").read_text(encoding="utf-8")
    script = script.replace("vcc_nor_uart_top", "vcc_nor_dynamic_uart_top")
    script = script.replace("build_engine_v0.v", "build_engine_v0_selected.v")
    script = script.replace("nor_pts_store.sv vcc_nor_dynamic", "nor_pts_store.sv vcc_dynamic_build.sv vcc_nor_dynamic")
    script = script.replace("phys_opt_design -directive Explore\nroute_design -directive Explore",
                            """phys_opt_design -directive AggressiveExplore
route_design -directive Explore
if {[get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] < 0} {
    phys_opt_design -directive AggressiveExplore
}""")
    (out / "build.tcl").write_text(script, encoding="utf-8")


def integration_test():
    tb = (DYNAMIC / "tb_dynamic_system.sv").read_text(encoding="utf-8")
    flash_tb = (NOR / "tb_nor_pts_store.sv").read_text(encoding="utf-8")
    model = flash_tb[flash_tb.index("    logic wel = 0;"):flash_tb.index("    nor_pts_store")]
    model += flash_tb[flash_tb.index("    task automatic receive"):flash_tb.index("    function automatic logic [32:0] point")]
    tb = replace(tb, "module tb_dynamic_system;", "module tb_nor_dynamic_system;")
    tb = replace(tb, "    ple_cse_top #(", """    logic flash_commit = 0, flash_busy, flash_failed, cs_n, sck, miso = 0;
    logic [3:0] dq_o, dq_oe;
    logic [1:0] flash_valid;
    logic [31:0] flash_cycles, flash_fills;
""" + model + """    ple_cse_top_nor #(""")
    tb = replace(tb, ".PACK_VCC_CELL(1'b1)) u_pc (", """.PACK_VCC_CELL(1'b1)) u_pc (
        .flash_begin(start), .flash_commit, .flash_buf(wbuf), .flash_sram(!rebuild), .flash_kept(kept),
        .flash_busy, .flash_failed, .flash_valid, .flash_cycles, .flash_hits(), .flash_fills,
        .flash_cs_n(cs_n), .flash_sck(sck), .flash_dq_i({2'b11,miso,1'b0}), .flash_dq_o(dq_o), .flash_dq_oe(dq_oe),""")
    tb = replace(tb, """        @(negedge clk);
        wbuf = !wbuf;""", """        int old_erases, old_programs;
        @(negedge clk);
        old_erases = erases;
        old_programs = programs;
        wbuf = !wbuf;""")
    tb = replace(tb, """                 rebuild, changed, union_count, kept, ncells, blocker_dir_written, build_cycles);
    endtask""", """                 rebuild, changed, union_count, kept, ncells, blocker_dir_written, build_cycles);
        bytes_in_frame = 5 * kept;
        flash_commit = 1;
        @(negedge clk);
        flash_commit = 0;
        wait (!flash_busy);
        @(negedge clk);
        if (flash_failed || !flash_valid[wbuf])
            $fatal(1, "Environment did not commit");
        if (want_rebuild && (erases != old_erases + 1 || programs != old_programs + 1))
            $fatal(1, "Full rebuild did not program NOR");
        if (!want_rebuild && (erases != old_erases || programs != old_programs || flash_cycles != 0))
            $fatal(1, "Small update wrote NOR");
    endtask""")
    tb = replace(tb, "        $display(\"PASS dynamic build with 4-CU CSE and the existing PLE\");", """        if (erases != 2 || programs != 2 || flash_fills != 0)
            $fatal(1, "Unexpected Flash activity during SRAM collision checks");
        $display("PASS NOR dynamic update, SRAM collision lookup, and NOR rebuild");""")
    return tb


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
