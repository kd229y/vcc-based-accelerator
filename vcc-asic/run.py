"""Run burst-array + SRAM timing simulations under WSL/Verilator."""

import os
import csv
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from stream_filter import prepare_filter

ROOT = Path(__file__).resolve().parent
SIM = ROOT / "support/vcc-dynamic-update"
DATA = Path(os.environ.get("VCC_DATA", ROOT.parent / "pointcloud-updating")).resolve()
CASES = DATA / "mbm_changing_200"
sys.path.insert(0, str(SIM))
from run_rtl import BUILDER, PACKAGES
from run_ycb_sim import planning_header, read_frame

DEFAULT_LINES = 32
LINE_POINTS = 64


def sram_bits(dynamic, lines, overlay=False, line_points=LINE_POINTS):
    # Logical bits for the major arrays at 4 CU, 10240 points, 1024 cells.
    # Count both RRT joint copies and both map buffers. Exclude register files,
    # small FIFOs and foundry macro rounding.
    tables = {
        "filter_banks": 2 * (6144*49 + 4000*11 + 512*64 + 512*32 + 96*64),
        "build_tables": 1024 * (10 + 13 + 23 + 48),
        "dir_cell": 2 * (8000*12 + 1024*69),
        "rrt_trees": 2 * 1024 * (2*112 + 10 + 32),
        "pts_staging": 10240 * 33,
        "pts_cache": lines * line_points * 33,
    }
    if dynamic:
        tables["fresh_and_map"] = 10240 * (48 + 50)
        tables["voxel_index"] = 2 * (8000*11 + 1024*64)
    if overlay:
        del tables["pts_staging"]
        del tables["fresh_and_map"]
        tables["slot_index"] = 10240 * 14
        tables["point_misses"] = 10240 * 2
        tables["keep_cells"] = 1024
        tables["filter_ages"] = 2 * 6144 * 2
        tables["published_cells"] = 1024 * 22
        tables["replacement_points"] = 2048 * 33
        tables["cell_translation"] = 1024 * (2*36 + 15)
        tables["line_identity"] = lines * (15 + 7 + 2)
    return tables


def prepare_sources(work, dynamic, lines, overlay, fpga=False, line_points=LINE_POINTS):
    prepare = ROOT / "support/vcc-nor-dynamic/prepare_rtl.py"
    subprocess.run([sys.executable, "-B", str(prepare), str(work)], check=True)
    # Only the temporary copy instantiates the selected memory controller.
    ple = work / "ple_cse_top_nor.sv"
    top = ple.read_text()
    marker = "nor_pts_store #("
    if top.count(marker) != 1:
        raise RuntimeError("Cannot locate the NOR store instance")
    defines = ["-DYCB_NOR", "-DVCC_ASIC"]
    extra_sources = []
    if overlay:
        if not dynamic:
            raise ValueError("The cell overlay requires the dynamic builder's filter banks")
        prepare_filter(work)
        defines.extend(["-DVCC_DELTA", "-DVCC_ENDPOINT_CHECK"])
        # A killed query may still have a NOR cache fill in flight. STATUS[8]
        # must cover that tail before software can safely publish another map.
        idle = ".k_tag, .cse_idle, .cse_err);"
        if top.count(idle) != 1:
            raise RuntimeError("Cannot locate the planner's idle input")
        top = top.replace(idle, ".k_tag, .cse_idle(cse_idle && !flash_busy), .cse_err);")
        extra_sources.append("cell_overlay.sv")
        shutil.copyfile(ROOT / "cell_overlay.sv", work / "cell_overlay.sv")
        top = top.replace("input logic flash_begin,", """output logic [13:0] scratch_addr,
    input logic [32:0] scratch_data,
    input logic history_req,
    input logic [9:0] history_slot,
    input logic [5:0] history_pos,
    output logic history_valid, history_last,
    output logic [6:0] history_length,
    output logic [47:0] history_q,
    input logic flash_begin,""")
        top = top.replace(".stage_we(env_wr_en", """.scratch_addr, .scratch_data,
      .history_req, .history_slot, .history_pos, .history_valid, .history_last, .history_length, .history_q,
      .dir_we(env_wr_en && env_wr_region == ENV_DIR),
      .cell_we(env_wr_en && env_wr_region == ENV_CELL),
      .stage_we(env_wr_en""")
    ple.write_text(top.replace(marker, f"{marker}.LINES({lines}), .LINE_POINTS({line_points}), "))
    array = "fpga_flash.sv" if fpga else "mem_array_model_burst.sv"
    if fpga:
        defines.append("-DVCC_FPGA")
    for source in [SIM / "ycb_sim_top.sv", SIM / "ycb_sim_main.cpp",
                   ROOT / "asic_pts_store.sv"]:
        shutil.copyfile(source, work / source.name)
    if fpga:
        shutil.copyfile(ROOT / array, work / array)
    else:
        model = os.environ.get("VCC_BURST_MODEL")
        if not model or not Path(model).is_file():
            raise FileNotFoundError("Set VCC_BURST_MODEL to the local burst model or run smoke.py")
        shutil.copyfile(model, work / array)
    return defines, extra_sources + [array]


def build(work, dynamic, lines, log_path, overlay=False, fpga=False, capture=False, line_points=LINE_POINTS):
    defines, extra_sources = prepare_sources(work, dynamic, lines, overlay, fpga, line_points)
    if capture:
        defines.append("-DVCC_CAPTURE_MAP")
    modules = sorted(p.name for pattern in ("ple_*.sv", "cse_*.sv") for p in work.glob(pattern)
                     if p.name not in PACKAGES)
    command = [
        "verilator", "--cc", "--exe", "--build", "--timing", "-j", "3", "-Wno-fatal",
        "--timescale", "1ns/1ps", "-I.", "--top-module", "ycb_sim_top",
        f"-GDYNAMIC={int(dynamic)}", *defines, "-DYCB_NOR_DYNAMIC",
        "-CFLAGS", " ".join(defines), *PACKAGES, *modules, *BUILDER, *extra_sources,
        "asic_pts_store.sv", "build_engine_v0.v",
        "vcc_dynamic_build.sv", "ycb_sim_top.sv", "ycb_sim_main.cpp"
    ]
    with log_path.open("w") as log:
        result = subprocess.run(command, cwd=work, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode:
        raise RuntimeError(f"Build failed, see {log_path}")
    return work / "obj_dir/Vycb_sim_top"


def replay(binary, scene, policy, count, out, *, folder=None, case_file=None):
    folder = CASES / scene if folder is None else folder
    config = json.loads((case_file or folder / "case.json").read_text())
    command = [str(binary), str(out), "+" + policy]
    with out.with_suffix(".log").open("w") as log:
        with subprocess.Popen(command, cwd=binary.parent, stdin=subprocess.PIPE,
                              stdout=log, stderr=subprocess.STDOUT) as sim:
            try:
                with sim.stdin as stream:
                    stream.write(planning_header(config))
                    for index in range(count):
                        size, payload = read_frame(folder / f"{index:06d}.npy")
                        stream.write(struct.pack("<II", index, size))
                        stream.write(payload)
            except BrokenPipeError:
                raise RuntimeError(f"Simulator stopped, see {log.name}") from None
            if sim.wait():
                raise RuntimeError(f"Replay failed, see {log.name}")
    with out.open() as report:
        rows = list(csv.DictReader(report))
    if [int(row["frame"]) for row in rows] != list(range(count)):
        raise RuntimeError(f"Incomplete replay: {out}")
    return rows


def metrics(scene, mode, policy, rows):
    for row in rows:
        if "delta_points" in row:
            if int(row["reused_lines"]) > int(row["retained_lines"]):
                raise RuntimeError("Invalid cross-frame cache statistics")
            if not int(row["rebuild"]) and not int(row["rebases"]) and int(row["program_bursts"]):
                raise RuntimeError("Unexpected Flash write on incremental publication")
        elif not int(row["rebuild"]) and (int(row["program_bursts"]) or int(row["nor_read_bytes"])):
            raise RuntimeError("Small update did not use staging")
    cycles = [int(row["frame_cycles"]) for row in rows]
    hits = sum(int(row["cache_hits"]) for row in rows)
    misses = sum(int(row["cache_misses"]) for row in rows)
    lookups = hits + misses
    query_bytes = sum(int(row["nor_read_bytes"]) for row in rows)
    compare_bytes = sum(int(row.get("compare_bytes", 0)) for row in rows)
    history_bytes = sum(int(row.get("history_bytes", 0)) for row in rows)
    # Verification reads back each programmed 256-bit word (7 points per word).
    verify_bytes = sum(32 * ((int(row["kept"]) + 6) // 7) for row in rows if int(row["program_bursts"]))
    return dict(scene=scene, mode=mode, policy=policy, frames=len(rows),
                avg_ms=round(sum(cycles) / len(rows) / 50000, 5), max_ms=max(cycles) / 50000,
                slowest_frame=cycles.index(max(cycles)), over_30ms=sum(c > 1500000 for c in cycles),
                failed_plans=sum(row["plan_status"] != "0" for row in rows),
                max_plan_ms=max(int(row["plan_cycles"]) for row in rows) / 50000,
                nor_read_bytes=query_bytes, verify_bytes=verify_bytes,
                history_bytes=history_bytes,
                total_nor_read_bytes=query_bytes + verify_bytes + compare_bytes + history_bytes,
                programs=sum(int(row["program_bursts"]) for row in rows),
                cache_hits=hits, cache_misses=misses,
                hit_pct=round(100 * hits / lookups, 5) if lookups else "",
                max_kept=max(int(row["kept"]) for row in rows),
                max_iters=max(int(row["iterations"]) for row in rows),
                replans=sum(row["action"] == "replan" for row in rows),
                blocked_replans=sum(row["action"] == "replan" and int(row["check_cycles"]) > 0
                                    for row in rows))
