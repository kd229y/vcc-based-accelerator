"""Generate reproducible stress inputs for the existing VCC Verilator harness."""

from array import array
import csv
import ctypes
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from run import ROOT, DATA, planning_header, read_frame
from run_rtl import BASE


# Two long RRT searches, two high-cycle plans, and the densest successful map
# in the original 100-case seed-0 Panda regression.
PANDA = (539, 350, 637, 651, 574)
EVENT = "table-repeated"


def panda_inputs(indices=PANDA):
    """Use the stress subset by default, or all recorded cases for indices=None."""
    ref = BASE / "ext/PLE-CSE/sw_rrtc"
    golden = BASE / "hw/golden_v0"
    with (ROOT / "support/reference/panda100.csv").open() as report:
        expected = {int(row["case"]): row for row in csv.DictReader(report)}
    with tempfile.TemporaryDirectory(prefix="panda-source-") as directory:
        lib_path = Path(directory) / "panda.so"
        flags = ["gcc", "-O2", "-std=gnu11", "-ffp-contract=off", "-fPIC",
                 "-I", str(ref / "fx"), "-I", str(ref / "src"), "-I", str(golden)]
        subprocess.run([*flags, "-include", "vcc_ref.h", "-Dpc_sample=vcc_pc_sample",
                        "-c", ref / "fx/fx_ref.c"], cwd=directory, check=True)
        subprocess.run([*flags, "-shared", "fx_ref.o", ref / "fx/fx_env.c", ref / "fx/fx_ref_stub.c",
                        ref / "src/env.c", ref / "gen/problems_panda.c", golden / "vcc_ref.c",
                        BASE / "hw/tb/sys_dpi.c", "-lm", "-o", lib_path], cwd=directory, check=True)
        lib = ctypes.CDLL(str(lib_path))
        lib.sys_word.restype = ctypes.c_uint32
        for index in expected if indices is None else indices:
            count = lib.sys_load(index)
            reference = expected[index]
            if count != int(reference["raw"]) or not lib.sys_golden_valid():
                raise ValueError(f"Panda {index}: invalid raw cloud")
            xyz = array("I", map(lib.sys_word, range(3 * count)))
            if lib.fx_ref_env_load(index, 0) != int(reference["kept"]):
                raise ValueError(f"Panda {index}: map differs from reference")
            stats = (ctypes.c_int * 8)()
            poses = (ctypes.c_short * 14)()
            shift = (ctypes.c_int * 7)()
            path = (ctypes.c_short * 448)()
            lib.fx_ref_solve(index, 0, 3000, 1 << 24, stats, poses, shift, path)
            config = dict(start=poses[:7], goal=poses[7:], shift=[s & 0xffffffff for s in shift],
                          camera_to_sim_base=[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]])
            data = planning_header(config) + struct.pack("<II", 0, count) + xyz.tobytes()
            yield f"panda-{index}", (data, reference)


def repeated_blockers():
    # Small changes block the original direct path. A second box on the other
    # side of the robot makes removal a large change, so the next cycle starts
    # from the clear map again without resetting the simulator.
    folder = DATA / "mbm_events_200/table_block"
    config = json.loads((folder / "case.json").read_text())
    _, clear = read_frame(folder / "000049.npy")
    _, blocked = read_frame(folder / "000050.npy")
    if not blocked.startswith(clear):
        raise ValueError("Expected the route blocker appended to a fixed scene")
    second_box = b"".join(struct.pack("<fff", -x, y, z)
                          for x, y, z in struct.iter_unpack("<fff", blocked[len(clear):]))
    frames = [clear] + [blocked, blocked + second_box, clear] * 4
    stream = bytearray(planning_header(config))
    for index, points in enumerate(frames):
        stream.extend(struct.pack("<II", index, len(points) // 12))
        stream.extend(points)
    return stream, len(frames)


def run_stress(binary, policy, scene, fixture, out):
    data, expected = fixture
    with out.with_suffix(".log").open("w") as log:
        subprocess.run([str(binary), str(out), "+" + policy], cwd=binary.parent,
                       input=data, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=600)
    with out.open() as report:
        rows = list(csv.DictReader(report))
    count = expected if scene == EVENT else 1
    if [int(row["frame"]) for row in rows] != list(range(count)):
        raise RuntimeError(f"Incomplete {scene} replay")
    if scene != EVENT:
        for key in ("kept", "cells", "iterations", "waypoints", "plan_status"):
            if rows[0][key] != expected[key]:
                raise RuntimeError(f"{scene} {key}={rows[0][key]}, expected {expected[key]}")
    return rows
