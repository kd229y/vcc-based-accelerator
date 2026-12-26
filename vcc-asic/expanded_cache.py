"""Replay the same long sequences and independent Panda tasks on both LRU caches."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import filecmp
from functools import lru_cache
import hashlib
import json
from math import ceil
from pathlib import Path
import tempfile
import time

from run import DATA, ROOT, SIM, build, metrics, planning_header, replay, sram_bits
from stress import EVENT, panda_inputs, repeated_blockers, run_stress

GOLDEN = ROOT / "support/reference"
PUBLISHED = ROOT / "results/baseline"
LAYOUTS = ((16, 128), (32, 64))
STREAMS = {
    "changing-bookshelf": ("mbm_changing_200/bookshelf", 100),
    "changing-table": ("mbm_changing_200/table", 100),
    "moving-bookshelf": ("mbm_continuous_200/bookshelf_small", 100),
    "moving-table": ("mbm_continuous_200/table_pick", 100),
    "remove-bookshelf": ("mbm_events_200/bookshelf_remove", 100),
    "block-table": ("mbm_events_200/table_block", 100),
    "ycb-pudding": ("008_pudding_box", 1316),
}
FIELDS = ("frame", "raw_points", "kept", "cells", "changed", "union", "rebuild", "repacked",
          "status", "action", "plan_status", "iterations", "waypoints")


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


@lru_cache(maxsize=1)
def published_rows():
    scenes = {}
    for row in read_csv(PUBLISHED / "frames.csv"):
        scenes.setdefault(row["scene"], []).append(row)
    return scenes


def check_published(name, rows, path):
    check_keep_rows(name, rows, published_rows()[name])
    hashes = json.loads((ROOT / "results/regular/points_sha256.json").read_text())
    capture = path.with_suffix(".csv.points")
    if hashlib.sha256(capture.read_bytes()).hexdigest() != hashes[name]:
        raise ValueError(f"{name}: sorted map differs from the published capture")


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


def inputs():
    tasks = {}
    for name, (relative, count) in STREAMS.items():
        folder = DATA / relative
        case = SIM / "ycb_planning_case.json" if name == "ycb-pudding" else folder / "case.json"
        planning_header(json.loads(case.read_text()))
        for i in range(count):
            if not (folder / f"{i:06d}.npy").is_file():
                raise FileNotFoundError(f"{name} frame {i}")
        tasks[name] = (folder, case, count)
    tasks[EVENT] = repeated_blockers()
    tasks.update(panda_inputs(indices=None))
    if sum(name.startswith("panda-") for name in tasks) != 100:
        raise ValueError("Expected 100 independently initialized Panda cases")
    return tasks


def check_rows(name, actual, ref):
    for row, old in zip(actual, ref, strict=True):
        for field in FIELDS:
            if row[field] != old[field]:
                raise ValueError(f"{name} frame {row['frame']} {field}: {row[field]} vs {old[field]}")


def check_endpoints(name, rows, baseline, audit):
    # Compare against the saved pre-fix run and independent fixed-point audit.
    reference = read_csv(baseline)
    for row, old in zip(rows, reference, strict=True):
        pose = audit[name, old["frame"]]
        if pose["rtl_status"] != old["plan_status"]:
            raise ValueError(f"{name}: audit does not match reference")
        for side, status in (("start", "5"), ("goal", "6")):
            if pose[side + "_self_ok"] == "0" or pose[side + "_env_ok"] == "0":
                old.update(plan_status=status, iterations="0", waypoints="0")
                if row["action"] not in ("plan", "replan"):
                    raise ValueError(f"{name}: kept a path with a blocked endpoint")
                # An earlier rejection may have cleared the previous path.
                old["action"] = row["action"]
                break
    check_rows(name, rows, reference)


def check_keep_rows(name, rows, old_rows):
    # History transfers and the build time may shrink. Path, map and cache
    # behavior, including NOR writes and the initial scan, must be preserved.
    check_rows(name, rows, old_rows)
    for row, old in zip(rows, old_rows, strict=True):
        for field in ("plan_result", "check_cycles", "plan_cycles", "program_bursts",
                      "nor_read_bytes", "compare_bytes", "delta_points", "rebases",
                      "cache_hits", "cache_misses", "retained_lines", "reused_lines"):
            if row[field] != old[field]:
                raise ValueError(f"{name}/{row['frame']}: {field} changed")
        if int(row["history_bytes"]) > int(old["history_bytes"]):
            raise ValueError(f"{name}/{row['frame']}: extra history reads")
        if row["repacked"] == "0" and (int(row["skipped_cells"]) or
                                      row["history_bytes"] != old["history_bytes"]):
            raise ValueError(f"{name}/{row['frame']}: changed a non-repack frame")


def keep_comparison(name, rows, old_rows):
    before = metrics(name, "dynamic", "lru", old_rows)
    after = metrics(name, "dynamic", "lru", rows)
    return dict(scene=name, frames=len(rows), repacks=sum(int(r["repacked"]) for r in rows),
                skipped_cells=sum(int(r["skipped_cells"]) for r in rows),
                skipped_points=sum(int(r["skipped_points"]) for r in rows),
                history_before=before["history_bytes"], history_after=after["history_bytes"],
                history_saved=before["history_bytes"]-after["history_bytes"],
                total_nor_before=before["total_nor_read_bytes"],
                total_nor_after=after["total_nor_read_bytes"],
                avg_ms_before=before["avg_ms"], avg_ms_after=after["avg_ms"],
                max_ms_before=before["max_ms"], max_ms_after=after["max_ms"],
                over_30ms=after["over_30ms"])


def simulate(binary, directory, name, fixture, reference=None, audit=None):
    path = directory / f"{name}.csv"
    if name in STREAMS:
        folder, case, count = fixture
        rows = replay(binary, name, "reuse-lru", count, path, folder=folder, case_file=case)
    else:
        rows = run_stress(binary, "reuse-lru", name, fixture, path)
    if path.with_suffix(".csv.points").stat().st_size != 8 * sum(int(r["kept"]) for r in rows):
        raise ValueError(f"{name}: incomplete coordinate capture")
    result = metrics(name, "dynamic", "lru", rows)
    if name == EVENT and result["blocked_replans"] != 8:
        raise ValueError("Expected eight blocked replans")
    if name == "block-table" and rows[50]["action"] != "replan":
        raise ValueError("No replan when obstacle appeared")
    if name == "remove-bookshelf" and not (rows[49]["kept"] == rows[50]["kept"] == rows[51]["kept"]
                                            and int(rows[52]["kept"]) < int(rows[51]["kept"])):
        raise ValueError("Unexpected three-frame deletion behavior")
    if name == "ycb-pudding":
        ref = read_csv(GOLDEN / "ycb-rtl-dynamic-0-658-plan.csv")
        check_rows(name, rows[:len(ref)], ref)
    elif name.startswith("changing-"):
        scene = name.removeprefix("changing-")
        check_rows(name, rows, read_csv(GOLDEN / f"mbm-changing-200-{scene}-dynamic-parallel.csv"))
    if reference == PUBLISHED:
        check_published(name, rows, path)
    elif reference is not None:
        baseline = reference / directory.name / path.name
        if audit is None:
            check_keep_rows(name, rows, read_csv(baseline))
        else:
            check_endpoints(name, rows, baseline, audit)
        if not filecmp.cmp(str(path) + ".points", str(baseline) + ".points", shallow=False):
            raise ValueError(f"{name}: map changed from pre-fix run")
    elif directory.name == "32x64":
        baseline = directory.parent / "16x128" / path.name
        check_rows(name, rows, read_csv(baseline))
        if not filecmp.cmp(str(path) + ".points", str(baseline) + ".points", shallow=False):
            raise ValueError(f"{name}: sorted point coordinates differ")
    return rows


def summarize(layout, group, rows):
    # Keep totals by workload: many easy path checks can hide slow first plans.
    times = sorted(int(r["frame_cycles"]) for r in rows)
    result = metrics(group, "dynamic", "lru", rows)
    slow = max(rows, key=lambda r: int(r["frame_cycles"]))
    return dict(layout=layout, group=group, frames=len(rows),
                avg_ms=result["avg_ms"], p95_ms=times[ceil(.95*len(times))-1]/50000,
                p99_ms=times[ceil(.99*len(times))-1]/50000, max_ms=result["max_ms"],
                worst_scene=slow["scene"], worst_frame=slow["frame"],
                over_30ms=result["over_30ms"], no_path=result["failed_plans"],
                start_collision=sum(r["plan_status"] == "5" for r in rows),
                goal_collision=sum(r["plan_status"] == "6" for r in rows),
                search_failed=sum(r["plan_status"] == "1" for r in rows),
                capacity_exceeded=sum(r["plan_status"] == "2" for r in rows),
                success_within_30ms=sum(r["plan_status"] == "0" and int(r["frame_cycles"]) <= 1500000
                                        for r in rows),
                cache_misses=result["cache_misses"], hit_pct=result["hit_pct"],
                query_bytes=result["nor_read_bytes"], total_nor_bytes=result["total_nor_read_bytes"],
                blocked_replans=result["blocked_replans"], rebases=sum(int(r["rebases"]) for r in rows))


def main(out, reference=None, keep_reference=None):
    out.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    status = out / "status.txt"
    status.write_text("Preparing inputs\n")
    tasks = inputs()
    expected = sum(count for _, count in STREAMS.values()) + tasks[EVENT][1] + 100
    layouts = LAYOUTS
    audit = None
    if keep_reference is not None:
        layouts = ((32, 64),)
        reference = keep_reference
        frames = "frames.csv" if reference == PUBLISHED else "32x64/frames.csv"
        if len(read_csv(reference / frames)) != expected:
            raise ValueError("Incomplete pre-skip reference")
    elif reference is not None:
        layouts = ((32, 64),)
        audit = {(row["scene"], row["frame"]): row
                 for row in read_csv(reference / "endpoint_audit.csv")}
        if len(audit) != expected:
            raise ValueError("Incomplete endpoint audit")
    config = dict(clock_mhz=50, max_cycles=1500000, policy="reuse-lru", frames_per_layout=expected,
                  streams=STREAMS, repeated_blockers=tasks[EVENT][1],
                  panda_ids=[k for k in tasks if k.startswith("panda-")],
                  reference_no_path=[k for k in tasks if k.startswith("panda-")
                                     and tasks[k][1]["plan_status"] != "0"],
                  cache_data_bits={f"{n}x{p}": sram_bits(True, n, True, p)["pts_cache"]
                                   for n, p in layouts}, endpoint_check=True,
                  keep_cell_bits=1024, compare_keep=keep_reference is not None,
                  reference=str(reference) if reference else None)
    (out / "config.json").write_text(json.dumps(config, indent=2))
    totals, issues, exceptions = [], [], []
    for lines, points in layouts:
        layout = f"{lines}x{points}"
        directory = out / layout
        directory.mkdir()
        status.write_text(f"Building {layout}\n")
        results = {}
        with tempfile.TemporaryDirectory(prefix="vcc-expanded-") as work:
            binary = build(Path(work), True, lines, directory / "compile.log", overlay=True,
                           capture=True, line_points=points)
            with ThreadPoolExecutor(2) as pool:
                jobs = {pool.submit(simulate, binary, directory, name, task, reference, audit): name
                        for name, task in tasks.items()}
                for i, job in enumerate(as_completed(jobs), 1):
                    name = jobs[job]
                    try:
                        results[name] = [dict(scene=name, **row) for row in job.result()]
                    except Exception as exc:
                        issues.append(f"{layout} {name}: {exc}")
                        (out / "errors.txt").write_text("\n".join(issues) + "\n")
                    msg = f"{time.monotonic()-start:.0f}s {layout} {i}/{len(jobs)} {name} errors={len(issues)}"
                    status.write_text(msg + "\n")
                    print(msg, flush=True)
        rows = [r for name in tasks for r in results.get(name, [])]
        write_csv(directory / "frames.csv", rows)
        if len(rows) != expected:
            issues.append(f"{layout}: validated {len(rows)} of {expected} frames")
        elif keep_reference is not None:
            archived = keep_reference == PUBLISHED
            prior = PUBLISHED if archived else keep_reference / layout
            comparisons = [keep_comparison("all", rows, read_csv(prior / "frames.csv"))]
            for name in (*STREAMS, EVENT):
                old = published_rows()[name] if archived else read_csv(prior / f"{name}.csv")
                comparisons.append(keep_comparison(name, results[name], old))
            write_csv(out / "keep_comparison.csv", comparisons)
        if rows:
            totals.append(summarize(layout, "all" if len(rows) == expected else "partial", rows))
            panda = [r for r in rows if r["scene"].startswith("panda-")]
            if panda:
                totals.append(summarize(layout, "panda", panda))
            for name in (*STREAMS, EVENT):
                if name in results:
                    totals.append(summarize(layout, name, results[name]))
            exceptions.extend(dict(layout=layout, **r) for r in rows
                              if int(r["frame_cycles"]) > 1500000 or r["plan_status"] != "0")
            write_csv(out / "summary.csv", totals)
            write_csv(out / "late_or_no_path.csv", exceptions)
    if issues:
        (out / "errors.txt").write_text("\n".join(issues) + "\n")
        raise RuntimeError("Incomplete or mismatched replay, see errors.txt")
    status.write_text(f"Complete: {expected} frames per layout. Check summary.csv for deadlines and failures.\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    reference = parser.add_mutually_exclusive_group()
    reference.add_argument("--published", action="store_true",
                           help="Run 32x64 against the included baseline and coordinate digests")
    reference.add_argument("--endpoint-reference", type=Path,
                           help="Run 32x64 against a pre-fix report with endpoint_audit.csv")
    reference.add_argument("--keep-reference", type=Path,
                           help="Compare 32x64 against a completed pre-skip endpoint run")
    args = parser.parse_args()
    output = args.out.resolve()
    if output.exists():
        parser.error("Use a new output directory")
    try:
        main(output, args.endpoint_reference, PUBLISHED if args.published else args.keep_reference)
    except Exception as error:
        if output.is_dir():
            (output / "status.txt").write_text(f"Failed: {error}\n")
        raise
