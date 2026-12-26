"""Short RTL regression for the planner's endpoint statuses (WSL)."""

import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from expanded_cache import DATA, read_csv
from run import build, planning_header, read_frame
from stress import panda_inputs, run_stress


def test_table(binary, out, name, frames, expected, **poses):
    folder = DATA / "mbm_continuous_200/table_pick"
    case = json.loads((folder / "case.json").read_text())
    config = {**case, **{key: case[value] for key, value in poses.items()}}
    data = bytearray(planning_header(config))
    for frame in frames:
        size, cloud = read_frame(folder / f"{frame:06d}.npy")
        data.extend(struct.pack("<II", frame, size))
        data.extend(cloud)
    path = out / f"{name}.csv"
    subprocess.run([binary, path, "+reuse-lru"], input=data, cwd=binary.parent,
                   check=True, timeout=120)
    for frame, row, status in zip(frames, read_csv(path), expected, strict=True):
        print(name, frame, row["plan_result"], row["iterations"], row["frame_ms"], flush=True)
        if (int(row["frame"]), int(row["plan_status"])) != (frame, status):
            raise ValueError(row)
        if status and (row["iterations"] != "0" or row["waypoints"] != "0"):
            raise ValueError(row)


def main(out):
    out.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as temp:
        binary = build(Path(temp), True, 32, out / "compile.log", overlay=True)
        test_table(binary, out, "table", [54, 55, 56, 57], [0, 6, 6, 6])
        test_table(binary, out, "last", [99], [6])
        test_table(binary, out, "reverse", [57], [5], start="goal", goal="start")
        test_table(binary, out, "both", [57], [5], start="goal")
        for name, fixture in panda_inputs((112,)):
            row, = run_stress(binary, "reuse-lru", name, fixture, out / f"{name}.csv")
            if row["plan_result"] != "SEARCH_FAILED" or row["iterations"] != "3000":
                raise ValueError(row)
            print(name, row["plan_result"], row["iterations"], row["frame_ms"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    main(parser.parse_args().out.resolve())
