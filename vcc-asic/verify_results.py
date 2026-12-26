"""Cross-check published summaries against the individual frames (standard library only)."""

import json

from expanded_cache import (EVENT, PUBLISHED, ROOT, STREAMS, check_keep_rows,
                            keep_comparison, read_csv, summarize)
from run import sram_bits


def require(ok, message):
    if not ok:
        raise ValueError(message)


def validate(label, expected, computed):
    for key, value in computed.items():
        require(str(value) == expected[key],
                f"{label}: {key} computed {value}, recorded {expected[key]}")


def select(rows, name):
    if name == "all":
        return rows
    if name == "panda":
        return [r for r in rows if r["scene"].startswith("panda-")]
    return [r for r in rows if r["scene"] == name]


def ids(rows):
    return [(r["scene"], int(r["frame"])) for r in rows]


def main():
    regular = ROOT / "results/regular"
    stress = ROOT / "results/stress"
    config = json.loads((regular / "config.json").read_text())
    expected = {name: n for name, (_, n) in STREAMS.items()}
    expected[EVENT] = config["repeated_blockers"]
    expected.update({name: 1 for name in config["panda_ids"]})
    keys = {(name, frame) for name, n in expected.items() for frame in range(n)}
    require(len(keys) == config["frames_per_layout"] == 2029, "Incorrect benchmark size")
    before = read_csv(PUBLISHED / "frames.csv")
    rows = read_csv(regular / "frames.csv")
    require(len(rows) == len(keys) and set(ids(rows)) == keys and ids(rows) == ids(before),
            "Missing, reordered or duplicated frame")
    check_keep_rows("benchmark", rows, before)
    for base, data in ((PUBLISHED, before), (regular, rows)):
        for record in read_csv(base / "summary.csv"):
            name = record["group"]
            validate(name, record, summarize("32x64", name, select(data, name)))
    for record in read_csv(regular / "keep_comparison.csv"):
        name = record["scene"]
        validate(name, record, keep_comparison(name, select(rows, name), select(before, name)))
    late = lambda r: int(r["frame_cycles"]) > config["max_cycles"]
    exceptions = [r for r in rows if late(r) or r["plan_status"] != "0"]
    require(ids(exceptions) == ids(read_csv(regular / "late_or_no_path.csv")), "Exception list")
    extra = read_csv(stress / "frames.csv")
    require(len(set(ids(extra))) == len(extra) == 34, "Stress frame count")
    worst = max(extra, key=lambda r: int(r["frame_cycles"]))
    counts = dict(frames=len(extra), rebases=sum(int(r["rebases"]) for r in extra),
                  start_collisions=sum(r["plan_status"] == "5" for r in extra),
                  successful_plans=sum(r["plan_status"] == "0" for r in extra),
                  successful_within_30ms=sum(r["plan_status"] == "0" and not late(r) for r in extra),
                  max_ms=int(worst["frame_cycles"])/50000,
                  worst_scene=worst["scene"], worst_frame=worst["frame"],
                  max_rebase_ms=max(int(r["frame_cycles"]) for r in extra if r["rebases"] == "1")/50000,
                  over_30ms=sum(map(late, extra)))
    summary = json.loads((stress / "summary.json").read_text())
    require(all(summary[k] == v for k,v in counts.items()), "Stress summary mismatch")
    for r in rows + extra:
        require(int(r["within_30ms"]) == int(not late(r)), "Wrong deadline flag")
    m = keep_comparison("all", rows, before)
    print(f"Regular: {len(rows)} frames, {sum(map(late, rows))} late, "
          f"{len(rows)-len(exceptions)} successful within 30 ms.")
    print(f"NOR reads: {m['total_nor_before']:,} -> {m['total_nor_after']:,} bytes. "
          f"Main logical arrays: {sum(sram_bits(True,32,True,64).values())/8192:.3f} KiB.")
    print(f"Stress: {len(extra)} frames, {counts['rebases']} rebases, "
          f"{counts['over_30ms']} late, max {counts['max_ms']} ms.")
    print("Published CSV and JSON summaries match the frame records.")


if __name__ == "__main__":
    main()
