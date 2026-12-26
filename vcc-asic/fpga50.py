"""Build the 4-CU, 32 x 64-point LRU overlay prototype for Nexys A7-100T."""

import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

from run import DEFAULT_LINES, ROOT, prepare_sources


def board_top(work):
    prepare_sources(work, dynamic=True, lines=DEFAULT_LINES, overlay=True, fpga=True)
    source = (work / "vcc_nor_dynamic_uart_top.sv").read_text(encoding="utf-8")
    # This top has no external QSPI pins. Use the UART and board clock only.
    start = source.index("  logic [3:0] flash_dq_o")
    end = source.index("  ple_cse_top_nor #", start)
    source = source[:start] + """  assign config_done = 1'b1;
  logic [3:0] flash_dq_o, flash_dq_oe;
""" + source[end:]
    changes = [
        ("module vcc_nor_dynamic_uart_top", "module vcc_overlay_uart_top"),
        ("    inout wire [3:0] qspi_dq,\n    output wire qspi_cs_n,\n", ""),
        (".flash_dq_i(qspi_dq)", ".flash_dq_i(4'b0)"),
        ("CLKS_PER_BIT = 81", "CLKS_PER_BIT = 54"),
        ("CLKOUT0_DIVIDE_F(12.0)", "CLKOUT0_DIVIDE_F(18.0)"),
        ("8'hF2, 8'(N_CU), 8'd75", "8'hF3, 8'(N_CU), 8'd50"),
        ("  vcc_dynamic_build #(", """  logic [13:0] scratch_addr;
  logic [32:0] scratch_data;
  logic history_req, history_valid, history_last;
  logic [9:0] history_slot;
  logic [5:0] history_pos;
  logic [6:0] history_length;
  logic [47:0] history_q;
  vcc_dynamic_build #("""),
        ("    .new_sequence(", "    .scratch_addr, .scratch_data, .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,\n    .new_sequence("),
        ("    .flash_begin(", "    .scratch_addr, .scratch_data, .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,\n    .flash_begin("),
    ]
    for old, new in changes:
        if source.count(old) != 1:
            raise ValueError(f"Unexpected top-level interface: {old}")
        source = source.replace(old, new)
    source = source.replace("clk75", "clk50").replace("75 MHz", "50 MHz")
    (work / "vcc_overlay_uart_top.sv").write_text(source, encoding="utf-8")
    shutil.copyfile(ROOT / "fpga50.tcl", work / "fpga50.tcl")


def program_if_connected(vivado, work, out, serial_number):
    import serial
    from serial.tools.list_ports import comports

    # Match both the UART and JTAG ID from the project's Nexys A7. Never
    # select the first available target or write to configuration Flash.
    ports = [p.device for p in comports() if p.vid == 0x0403 and
             p.serial_number in (serial_number, serial_number + "B")]
    if len(ports) != 1:
        return "BOARD NOT DETECTED: no unique matching UART"
    shutil.copyfile(ROOT / "fpga_program.tcl", work / "fpga_program.tcl")
    with (out / "program.log").open("w") as log:
        subprocess.run([str(vivado), "-mode", "batch", "-source", "fpga_program.tcl",
                        "-tclargs", serial_number], cwd=work, stdout=log, stderr=subprocess.STDOUT,
                       check=True, timeout=180)
    with serial.Serial(ports[0], 921600, timeout=3, write_timeout=3) as uart:
        uart.reset_input_buffer()
        uart.write(b"R" + struct.pack("<I", 0x0100FC))
        reply = uart.read(4)
        if reply != struct.pack("<I", 0x5CF30432):
            raise RuntimeError(f"Unexpected UART ID: {reply.hex()}")
    return "PROGRAMMED, DONE AND UART ID VERIFIED"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--board", help="Program only the specified connected Digilent serial number")
    parser.add_argument("--vivado", type=Path, default=Path("C:/Xilinx/2025.1/Vivado/bin/vivado.bat"))
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    status = out / "status.txt"
    status.write_text("BUILDING\n")
    try:
        # Keep the Vivado working path ASCII. Preserve reports even on failure.
        with tempfile.TemporaryDirectory(prefix="vcc50-") as temp:
            work = Path(temp)
            board_top(work)
            try:
                with (out / "progress.log").open("w") as log:
                    subprocess.run([str(args.vivado), "-mode", "batch", "-source", "fpga50.tcl"],
                                   cwd=work, stdout=log, stderr=subprocess.STDOUT, check=True)
            finally:
                for path in [*work.glob("vivado.log"), *(work / "results").glob("*")]:
                    if path.is_file():
                        shutil.copy2(path, out)
            if not (out / "vcc_overlay_50mhz.bit").is_file():
                raise RuntimeError("Missing bitstream")
            status.write_text("TIMING PASSED, BITSTREAM READY\n")
            if args.board:
                try:
                    result = program_if_connected(args.vivado, work, out, args.board)
                except (OSError, ImportError, RuntimeError, subprocess.SubprocessError) as exc:
                    result = f"BOARD VERIFICATION FAILED: {exc}"
                with status.open("a") as stream:
                    stream.write(result + "\n")
    except Exception as exc:
        status.write_text(f"BUILD FAILED: {exc}\nSee progress.log\n")
        raise


if __name__ == "__main__":
    main()
