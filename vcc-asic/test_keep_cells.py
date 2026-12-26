"""Focused cell-skip checks for the 32x64 endpoint-enabled overlay."""

import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from expanded_cache import (DATA, STREAMS, check_keep_rows, keep_comparison, published_rows,
                            read_csv, write_csv)
from run import ROOT, SIM, build, planning_header, replay
from test_rebase import dense, floats


def check_slots(binary, out):
    # Full 64-point cells followed by a one-point cell. Missing voxels have
    # observed neighbors so their old coordinates must be preserved. Toggle
    # which slots survive on consecutive frames, including the final point.
    points = dense()[:32*64+1]
    missing = [set(), {2048}, {0, 63, 64, 2047}, {63, 2048}, set(), {64}, set()]
    config = json.loads((ROOT / "support/table_pose.json").read_text())
    stream = bytearray(planning_header(config))
    for i, removed in enumerate(missing):
        cloud = [p for j,p in enumerate(points) if j not in removed]
        stream.extend(struct.pack("<II", i, len(cloud)))
        stream.extend(floats(cloud))
    path = out / "slots.csv"
    with path.with_suffix(".log").open("w") as log:
        subprocess.run([binary, path, "+reuse-lru"], input=stream, cwd=binary.parent,
                       stdout=log, stderr=subprocess.STDOUT, check=True, timeout=300)
    if path.with_suffix(".csv.points").read_bytes() != struct.pack("<2049Q", *points)*len(missing):
        raise ValueError("Wrong retained coordinates")
    # Flash returns seven 33-bit offsets per 256-bit word. Each cell reloads
    # its own first and last word even if adjacent cells overlap at a word.
    sizes = [64]*32 + [1]
    cost = [32*((64*s % 7 + length + 6)//7) for s,length in enumerate(sizes)]
    for i, (removed, row) in enumerate(zip(missing, read_csv(path), strict=True)):
        keep = {p//64 for p in removed}
        skip = set(range(max(keep, default=-1))) - keep
        expected = dict(frame=i, repacked=int(bool(keep)), plan_status=0,
                        skipped_cells=len(skip), skipped_points=sum(sizes[s] for s in skip),
                        history_bytes=(sum(cost) if i else 0) + sum(cost[s] for s in keep))
        for field, value in expected.items():
            if int(row[field]) != value:
                raise ValueError(f"slot frame {i}: {field}={row[field]}, expected {value}")
    print("Boundary slots and per-frame NOR bytes passed", flush=True)


def main(out, binary, reference):
    out.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as temp:
        if not binary:
            binary = build(Path(temp), True, 32, out/"compile.log", overlay=True,
                           capture=True, line_points=64)
        check_slots(binary, out)
        current, old, summary = [], [], []
        for name in ("changing-bookshelf", "changing-table", "moving-table", "ycb-pudding"):
            folder = DATA / STREAMS[name][0]
            case = SIM/"ycb_planning_case.json" if name == "ycb-pudding" else folder/"case.json"
            path = out / f"{name}.csv"
            rows = replay(binary, name, "reuse-lru", 10, path, folder=folder, case_file=case)
            baseline = published_rows()[name][:len(rows)]
            ref = (reference / "32x64" / path.name) if reference else ROOT/"build/replay/32x64"/path.name
            check_keep_rows(name, rows, baseline)
            size = 8*sum(int(r["kept"]) for r in rows)
            with ref.with_suffix(".csv.points").open("rb") as capture:
                if path.with_suffix(".csv.points").read_bytes() != capture.read(size):
                    raise ValueError(f"{name}: changed sorted coordinates")
            current.extend(rows)
            old.extend(baseline)
            summary.append(keep_comparison(name, rows, baseline))
            print(summary[-1], flush=True)
        summary.insert(0, keep_comparison("all", current, old))
        write_csv(out / "keep_comparison.csv", summary)
        if summary[0]["history_saved"] <= 0:
            raise ValueError("No reduction in history reads")
        print(summary[0])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--reference", type=Path, help="Full run with sorted coordinates (defaults to build/replay)")
    args = parser.parse_args()
    main(args.out.resolve(), args.binary.resolve() if args.binary else None, args.reference)
