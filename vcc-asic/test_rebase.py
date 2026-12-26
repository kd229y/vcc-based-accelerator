"""Rebase regression for the 50 MHz endpoint-checked RTL. Run under WSL."""

import argparse
from collections import defaultdict
import ctypes as ct
from itertools import product
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from expanded_cache import DATA, read_csv, write_csv
from diagnose_plans import compile_model
from run import ROOT, build, planning_header
from stress import panda_inputs

REFERENCE = ROOT / "build/replay/32x64"
PATCH = 2048
DEADLINE = 1_500_000


def captured(scene, frame):
    report = REFERENCE / f"{scene}.csv"
    counts = [int(row["kept"]) for row in read_csv(report)]
    with report.with_suffix(".csv.points").open("rb") as f:
        f.seek(sum(counts[:frame]) * 8)
        return struct.unpack(f"<{counts[frame]}Q", f.read(counts[frame] * 8))


def cells(points):
    # Group by coarse XYZ (q >> 11). Publishing one changed point consumes
    # the entire current cell, even for points in unchanged fine voxels.
    result = defaultdict(list)
    for p in points:
        result[p & 0xf800f800f800].append(p)
    return dict(result)


def patch_size(base, current):
    old = cells(base)
    return sum(len(group) for key, group in cells(current).items() if old.get(key) != group)


def adjust(base, points, target):
    # Pick a subset of complete cells, then move just one point in each by
    # one Q14 unit inside its original fine voxel. No change in occupancy.
    old = cells(base)
    possible = {0: ()}
    required = target - patch_size(base, points)
    for key, group in cells(points).items():
        if old.get(key) != group:
            continue
        for n, selected in list(possible.items()):
            if n + len(group) <= required:
                possible.setdefault(n + len(group), selected + (group[0],))
        if required in possible:
            break
    if required not in possible:
        raise ValueError(f"Cannot synthesize a {target}-point patch")
    selected = set(possible[required])
    return tuple(p ^ 1 if p in selected else p for p in points)


def morton(p):
    return sum(((p >> (16*a+9+i)) & 1) << (3*i+a)
               for a in range(3) for i in range(7))


def dense():
    # 160 full 4x4x4 cells below the arm, inside the radial cutoff.
    return tuple(sorted((x*512+256 | (y*512+256) << 16 | (z*512+256) << 32
                         for x in range(24, 56) for y in range(28, 48)
                         for z in range(12, 28)), key=morton))


def cases():
    clear = captured("table-repeated", 0)
    blocked = captured("table-repeated", 1)
    over = adjust(blocked, blocked, 2049)
    yield "boundary", [
        (blocked, 0), (adjust(blocked, blocked, 2047), 2047),
        (adjust(blocked, blocked, 2048), 2048), (over, 2049),
        (blocked, 2049), (over, 2049), (over, 0),
        (adjust(over, over, 2048), 2048), (over, 0)]
    # The new obstacle blocks a path previously validated on the clear map.
    new = adjust(clear, blocked, 2049)
    yield "block-replan", [(clear, 0), (new, 2049), (new, 0)]
    full = dense()
    # Adjacent voxels can count as observed, so the change ratio is <= 25%.
    yield "capacity", [(full[:7680], 0), (full, 2560),
                       (adjust(full, full, 2048), 2048),
                       (tuple(p ^ 1 for p in full), 10240), (full, 10240), (full, 0)]


def floats(points):
    return b"".join(struct.pack("<fff", *[(((p >> k) & 65535) - 19497) / 16384
                                          for k in (0, 16, 32)]) for p in points)


def panda_cases(work):
    # Force a fresh search on the exact original 80k-point input, in the
    # same frame that the last missing obstacle ages out and NOR is replaced.
    model = compile_model(work)
    poses = (ct.c_short * 14)()
    model.panda_pose(637, poses)
    centers = ((ct.c_int * 3) * 70)()
    target = captured("panda-637", 0)
    if model.load_cloud(struct.pack(f"<{len(target)}Q", *target), len(target), 1) != len(target):
        raise ValueError("Invalid Panda map")
    model.fx_fk_ws(poses, centers)
    def voxel(p):
        return tuple((p >> k) & 127 for k in (9, 25, 41))
    near = {(x+i, y+j, z+k) for x,y,z in map(voxel, target)
            for i,j,k in product((-1, 0, 1), repeat=3)}
    outer = set((ct.c_ubyte * 11).in_dll(model, "fx_outer"))
    blocker = next(x | y << 16 | z << 32 for s,(x,y,z) in enumerate(centers)
                   if s not in outer and (x >> 9,y >> 9,z >> 9) not in near
                   and sum((q-19497)**2 for q in (x,y,z)) < 19497**2)
    extras = [p for p in dense() if voxel(p) not in near and voxel(p) != voxel(blocker)]
    _, (data, _) = next(panda_inputs((637,)))
    size = struct.calcsize("<I14h7I12f")
    header, raw = data[:size], data[size+8:]
    for count in (1, len(target)//3):
        for mode in ("control", "rebase"):
            # Match voxel occupancy, point order, removals and final input.
            # Only the initial sub-voxel X offsets differ between the runs.
            prior = tuple(p ^ 1 for p in target) if mode == "rebase" else target
            old = tuple(sorted((*prior, blocker, *extras[:count-1]), key=morton))
            demand = patch_size(old, target)
            if (mode == "rebase" and demand != len(target)) or (mode == "control" and demand > PATCH):
                raise ValueError("Unexpected Panda patch size")
            frames = [(old, 0)] * 3 + [(target, demand)]
            yield f"panda637-{mode}-{count}", frames, header, {1:floats(prior), 2:floats(prior), 3:raw}


def replay(binary, out, scene, frames, header, inputs=None):
    path = out / f"{scene}.csv"
    payload = bytearray(header)
    for index, (points, _) in enumerate(frames):
        cloud = inputs[index] if inputs and index in inputs else floats(points)
        payload.extend(struct.pack("<II", index, len(cloud)//12))
        payload.extend(cloud)
    with path.with_suffix(".log").open("w") as log:
        subprocess.run([binary, path, "+reuse-lru"], input=payload, cwd=binary.parent,
                       stdout=log, stderr=subprocess.STDOUT, timeout=1200, check=True)
    rows = read_csv(path)
    results = []
    base = frames[0][0]
    with path.with_suffix(".csv.points").open("rb") as capture:
        for i, (row, (points, target)) in enumerate(zip(rows, frames, strict=True)):
            n = len(points)
            demand = patch_size(base, points)
            rebased = demand > PATCH
            write = not i or rebased
            blocked = scene.startswith("panda637-") and i < 3
            checks = dict(frame=i, status=0, kept=n, cells=len(cells(points)),
                          rebuild=int(i == 0), rebases=int(rebased),
                          delta_points=0 if write else demand, plan_status=5 if blocked else 0,
                          program_bursts=(n + 111)//112 if write else 0)
            if write:
                checks.update(retained_lines=0, reused_lines=0, staging_cell_fills=0)
            if scene.startswith("panda637-") and i == 3:
                checks.update(raw_points=80000, iterations=1013, waypoints=24,
                              changed=int(scene.split("-")[-1]))
            if demand != target:
                raise ValueError(f"{scene}/{i} fixture needs {demand} points, expected {target}")
            if capture.read(8*n) != struct.pack(f"<{n}Q", *points):
                raise ValueError(f"{scene}/{i}: published coordinates differ")
            for key, expected in checks.items():
                if int(row[key]) != expected:
                    raise ValueError(f"{scene}/{i} {key}={row[key]}, expected {expected}")
            if write != (int(row["flash_commit_cycles"]) > 0):
                raise ValueError(f"{scene}/{i}: unexpected flash timing")
            if scene == "block-replan" and i == 1 and row["action"] != "replan":
                raise ValueError("Blocker did not force a new search")
            if rebased and scene != "capacity" and not int(row["nor_cell_fills"]):
                raise ValueError(f"{scene}/{i}: missing cold refill after rebase")
            if write:
                base = points
            results.append(dict(scene=scene, patch_required=demand, **row))
        if capture.read(1):
            raise ValueError(f"{scene}: extra captured data")
    return results


def main(out, binary, suite):
    out.mkdir(parents=True, exist_ok=False)
    status = out / "status.txt"
    status.write_text("Building\n")
    try:
        with tempfile.TemporaryDirectory(prefix="vcc-rebase-") as temp:
            if not binary:
                binary = build(Path(temp), True, 32, out/"compile.log", overlay=True,
                               capture=True, line_points=64)
            config = json.loads((ROOT/"support/table_pose.json").read_text())
            rows = []
            def jobs():
                if suite != "panda":
                    for name, frames in cases():
                        yield name, frames, planning_header(config), None
                if suite != "basic":
                    yield from panda_cases(Path(temp))
            for name, frames, header, inputs in jobs():
                status.write_text(f"Running {name}\n")
                result = replay(binary, out, name, frames, header, inputs)
                rows.extend(result)
                write_csv(out/"frames.csv", rows)
                print(name, "data checks passed,", len(result), "frames,",
                      sum(int(r["frame_cycles"]) > DEADLINE for r in result), "late", flush=True)
            rebases = [r for r in rows if int(r["rebases"])]
            worst = max(rows, key=lambda r: int(r["frame_cycles"]))
            summary = dict(frames=len(rows), rebases=len(rebases), data_checks="PASS",
                           start_collisions=sum(r["plan_status"] == "5" for r in rows),
                           successful_plans=sum(r["plan_status"] == "0" for r in rows),
                           successful_within_30ms=sum(r["plan_status"] == "0" and
                                                      int(r["frame_cycles"]) <= DEADLINE for r in rows),
                           max_ms=int(worst["frame_cycles"])/50000,
                           worst_scene=worst["scene"], worst_frame=worst["frame"],
                           max_rebase_ms=max(int(r["frame_cycles"]) for r in rebases)/50000,
                           over_30ms=sum(int(r["frame_cycles"]) > DEADLINE for r in rows))
            (out/"summary.json").write_text(json.dumps(summary, indent=2))
            print(summary)
            if summary["over_30ms"]:
                status.write_text("DATA CHECKS PASSED, DEADLINE MISSED. See frames.csv\n")
                raise SystemExit(1)
            status.write_text("PASS\n")
    except Exception as exc:
        status.write_text(f"FAIL {exc}\n")
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path, help="Prebuilt endpoint RTL with map capture")
    parser.add_argument("--suite", choices=("all","basic","panda"), default="all")
    args = parser.parse_args()
    main(args.out.resolve(), args.binary.resolve() if args.binary else None, args.suite)
