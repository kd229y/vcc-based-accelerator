#!/usr/bin/env python3
# Phase II analysis (docs/PLAN_SCENE_RT_MEMORY.md 4.2 M1, 4.3 M2) of the logs written by scripts/scene_meas.sh.
#   python3 scripts/scene_meas.py <meas_dir> <out_dir>
# Writes <out_dir>/m1_scenes.csv (one row per problem), m2_memories.csv, and prints markdown tables (stdout).
# Cycles are 75 MHz cycles; 33.3 ms = 2,500,000 cycles.
import csv, math, os, re, sys, statistics as st

MEAS, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
F = 75e6
BUDGET = 2_500_000
SCENES = ["table_pick", "table_under_pick", "box", "bookshelf_small", "bookshelf_tall", "bookshelf_thin", "cage"]

def kv(line):
    return {k: (int(v) if re.fullmatch(r"-?\d+", v) else v) for k, v in re.findall(r"(\w+)=([^\s]+)", line)}

def load(tag, kind="SYS prob"):
    p = os.path.join(MEAS, tag + ".log")
    if not os.path.exists(p):
        return {}
    r = {}
    for l in open(p):
        if l.startswith(kind + "="):
            d = kv(l)
            r[d["prob"]] = d
    return r

def load_lines(tag, prefix):
    p = os.path.join(MEAS, tag + ".log")
    return [kv(l) for l in open(p) if l.startswith(prefix)] if os.path.exists(p) else []

def pct(v, q):
    v = sorted(v)
    if not v:
        return float("nan")
    i = (len(v) - 1) * q
    lo, hi = math.floor(i), math.ceil(i)
    return v[lo] + (v[hi] - v[lo]) * (i - lo)

def ms(c):
    return c / F * 1e3

def stat_row(name, v):
    if not v:
        return f"| {name} | 0 | | | | | | |"
    return (f"| {name} | {len(v)} | {ms(st.mean(v)):.2f} | {ms(pct(v, .5)):.2f} | {ms(pct(v, .95)):.2f} | "
            f"{ms(pct(v, .99)):.2f} | {ms(max(v)):.2f} | {sum(x > BUDGET for x in v)} |")

HDR = "| | n | mean ms | median | P95 | P99 | max | > 33.3 ms |\n|---|---:|---:|---:|---:|---:|---:|---:|"

def linfit(x, y):
    mx, my = st.mean(x), st.mean(y)
    sxx = sum((a - mx) ** 2 for a in x)
    b = sum((a - mx) * (c - my) for a, c in zip(x, y)) / sxx
    a = my - b * mx
    ss = sum((c - my) ** 2 for c in y)
    r2 = 1 - sum((c - a - b * xx) ** 2 for xx, c in zip(x, y)) / ss if ss else 1.0
    return a, b, r2

# ------------------------------------------------------------------ M1
A = load("A_mem_r97")             # sequential, 0.97 points / cycle (DDR rate), with plans and memory counters
D = load("D_seq_r200")            # sequential, 2 points / beat (engine limit)
B = load("B_build_r200")          # build only, 2 points / beat
C = load("C_build_r48")           # build only, 0.48 points / cycle (half the DDR rate)
H = load("H_build_r73")           # build only, 0.73 points / cycle (DDR rate, CPU takes 25%)
A2 = load("A_mem_r97", "SYS2 prob")
probs = sorted(A)

def build_ss(r):                  # steady-state build: CLEAR runs only after reset or a failed build
    return r["build"] - r["clear"]

print("## M1 consistency")
same_plan = sum(1 for p in probs if p in D and D[p]["plan"] == A[p]["plan"])
print(f"- problems with a plan run: A {len(A)}, D {len(D)}; plan cycles equal in A (rate 0.97) and D (rate 2): {same_plan}")
same_b = sum(1 for p in probs if p in B and B[p]["build"] - B[p]["clear"] == build_ss(D[p]))
print(f"- build cycles equal in B (build only) and D at rate 2: {same_b} of {len(B)}")
errs = sum(r["errors"] for r in A.values()) if A else -1
print(f"- golden mismatches in A (last errors field per chunk is cumulative): max errors = {max((r['errors'] for r in A.values()), default=-1)}")

rows = []
for p in probs:
    a = A[p]
    ovh = a["scene"] - a["build"] - a["plan"]         # host register writes, start latency
    plan_part = a["plan"] + ovh
    r = {"prob": p, "scene": SCENES[p // 100], "raw": a["raw"], "kept": a["kept"], "cells": a["cells"],
         "iterations": a["iterations"], "status": a["status"], "plan": a["plan"], "host_ovh": ovh,
         "build_r200": build_ss(D[p]) if p in D else "", "build_r97": build_ss(a), "build_r73": build_ss(H[p]) if p in H else "",
         "build_r48": build_ss(C[p]) if p in C else "",
         "filter_r200": D[p]["filter"] if p in D else "", "filter_r97": a["filter"], "filter_r48": C[p]["filter"] if p in C else "",
         "prefix": a["prefix"], "scatter": a["scatter"], "tail": a["tail"]}
    r["scene_r200"] = r["build_r200"] + plan_part if p in D else ""
    r["scene_r97"] = r["build_r97"] + plan_part
    r["scene_r73"] = r["build_r73"] + plan_part if p in H else ""
    r["scene_r48"] = r["build_r48"] + plan_part if p in C else ""
    if p in A2:
        r.update({k: A2[p][k] for k in ("nodes", "edges", "dd", "nn", "path")})
    rows.append(r)
with open(os.path.join(OUT, "m1_scenes.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader(); w.writerows(rows)

print("\n## M1 scene time (sequential: build, then plan), seed 0\n")
print(HDR)
for rate, k in (("2 pts/beat", "r200"), ("0.97 pts/cycle (DDR)", "r97"), ("0.73 pts/cycle (CPU 25%)", "r73"), ("0.48 pts/cycle (CPU 50%)", "r48")):
    v = [r["build_" + k] for r in rows if r["build_" + k] != ""]
    print(stat_row(f"build, {rate}", v))
print(stat_row("plan (+ host writes)", [r["plan"] + r["host_ovh"] for r in rows]))
for rate, k in (("2 pts/beat", "r200"), ("0.97 pts/cycle (DDR)", "r97"), ("0.73 pts/cycle (CPU 25%)", "r73"), ("0.48 pts/cycle (CPU 50%)", "r48")):
    v = [r["scene_" + k] for r in rows if r["scene_" + k] != ""]
    print(stat_row(f"scene, {rate}", v))

print("\n## M1 per scene type (rate 0.97, seed 0)\n")
print("| scene type | n | raw pts (mean) | kept (mean / max) | build mean / max ms | plan mean / max ms | scene mean / P95 / max ms | failed |\n|---|---:|---:|---:|---:|---:|---:|---:|")
for i, s in enumerate(SCENES):
    g = [r for r in rows if r["scene"] == s]
    if not g:
        continue
    b = [r["build_r97"] for r in g]; pl = [r["plan"] for r in g]; sc = [r["scene_r97"] for r in g]
    print(f"| {s} | {len(g)} | {st.mean(r['raw'] for r in g):,.0f} | {st.mean(r['kept'] for r in g):,.0f} / {max(r['kept'] for r in g):,} | "
          f"{ms(st.mean(b)):.2f} / {ms(max(b)):.2f} | {ms(st.mean(pl)):.2f} / {ms(max(pl)):.2f} | "
          f"{ms(st.mean(sc)):.2f} / {ms(pct(sc, .95)):.2f} / {ms(max(sc)):.2f} | {sum(r['status'] != 0 for r in g)} |")

# build phases
print("\n## M1 build phases (rate 0.97, seed 0, steady state)\n")
tot = {k: sum(r[k] for r in rows) for k in ("filter_r97", "prefix", "scatter", "tail")}
T = sum(tot.values())
print("| phase | mean cycles | share |\n|---|---:|---:|")
for k, v in tot.items():
    print(f"| {k.replace('_r97', '')} | {v / len(rows):,.0f} | {100 * v / T:.1f}% |")
a, b, r2 = linfit([r["raw"] for r in rows], [r["filter_r97"] for r in rows])
print(f"\n- filter cycles vs raw points at 0.97: {a:,.0f} + {b:.4f} x raw (R2 {r2:.4f})")
if D:
    a2, b2, r22 = linfit([r["raw"] for r in rows if r["filter_r200"] != ""], [r["filter_r200"] for r in rows if r["filter_r200"] != ""])
    print(f"- filter cycles vs raw points at 2/beat: {a2:,.0f} + {b2:.4f} x raw (R2 {r22:.4f})")
if C:
    a3, b3, r23 = linfit([r["raw"] for r in rows if r["filter_r48"] != ""], [r["filter_r48"] for r in rows if r["filter_r48"] != ""])
    print(f"- filter cycles vs raw points at 0.48: {a3:,.0f} + {b3:.4f} x raw (R2 {r23:.4f})")
ps = [r["prefix"] + r["scatter"] + r["tail"] for r in rows]
a4, b4, r24 = linfit([r["kept"] for r in rows], [r["scatter"] for r in rows])
print(f"- prefix + scatter + tail: mean {st.mean(ps):,.0f}, max {max(ps):,}; scatter = {a4:,.0f} + {b4:.3f} x kept (R2 {r24:.4f})")

# overlap
O = load_lines("F_ovl_r97", "SYS overlap")
if O:
    iv = [o["interval"] for o in O]
    print("\n## M1 overlap (double buffer: build n+1 while planning n), rate 0.97\n")
    print(HDR)
    print(stat_row("interval between plan completions", iv))
    seq = [r["scene_r97"] for r in rows]
    print(f"\n- sequential mean scene {ms(st.mean(seq)):.2f} ms vs overlapped mean interval {ms(st.mean(iv)):.2f} ms "
          f"(chunks of 50: the first scene of each chunk has no build in parallel)")

# seeds
print("\n## M1 seeds 0-4 (plan cycles; rate does not change plans)\n")
seeds = {0: {p: D[p] for p in D} if D else {p: A[p] for p in A}}
for s in (1, 2, 3, 4):
    E = load(f"E_seed{s}")
    if E:
        seeds[s] = E
allplan = [(s, p, r["plan"], r["iterations"], r["status"]) for s, d in seeds.items() for p, r in d.items()]
print(HDR)
for s in sorted(seeds):
    print(stat_row(f"plan, seed {s}", [r["plan"] for r in seeds[s].values()]))
print(stat_row("plan, seeds 0-4", [x[2] for x in allplan]))
fails = [x for x in allplan if x[4] != 0]
print(f"\n- runs: {len(allplan)}, failed (iteration cap 3000 or tree full): {len(fails)}")
worst = sorted(allplan, key=lambda x: -x[2])[:10]
print("- slowest plans (seed, problem, cycles, ms, iterations, status): " +
      "; ".join(f"s{s} p{p} {c:,} ({ms(c):.1f} ms) it={it} st={stt}" for s, p, c, it, stt in worst))
# worst-case scene over seeds: max build (rate 0.97) + max plan over seeds
sc_seed = []
for r in rows:
    p = r["prob"]
    pls = [seeds[s][p]["plan"] for s in seeds if p in seeds[s]]
    sc_seed.append({k: r["build_" + k] + r["host_ovh"] + max(pls) for k in ("r200", "r97", "r73", "r48") if r["build_" + k] != ""})
print("\n" + HDR)
for k, nm in (("r200", "2 pts/beat"), ("r97", "0.97"), ("r73", "0.73"), ("r48", "0.48")):
    print(stat_row(f"scene, slowest of 5 seeds per problem, rate {nm}", [x[k] for x in sc_seed if k in x]))
over = sorted(((x["r97"], rows[i]["prob"]) for i, x in enumerate(sc_seed)), reverse=True)[:8]
print("- slowest scenes (rate 0.97, slowest seed): " + ", ".join(f"p{p} {ms(c):.1f} ms" for c, p in over))

# iteration cap
print("\n## M1 iteration cap\n")
pts = [(x[3], x[2]) for x in allplan if x[3] > 0]
a5, b5, r25 = linfit([x[0] for x in pts], [x[1] for x in pts])
cpi = [c / it for it, c in pts if it >= 50]
print(f"- plan cycles = {a5:,.0f} + {b5:,.1f} x iterations (R2 {r25:.3f}, {len(pts)} runs)")
print(f"- cycles per iteration (runs with >= 50 iterations): mean {st.mean(cpi):,.0f}, P95 {pct(cpi, .95):,.0f}, max {max(cpi):,.0f}")
bmax = max(r["build_r97"] for r in rows)
ovh = max(r["host_ovh"] for r in rows)
for name, c in (("mean", st.mean(cpi)), ("P95", pct(cpi, .95)), ("max", max(cpi))):
    cap = (BUDGET - bmax - ovh) / c
    lost = sum(1 for x in allplan if x[4] == 0 and x[3] > cap)
    print(f"- cap so that slowest build ({bmax:,}) + plan fits 33.3 ms at {name} cycles/iteration: {cap:,.0f} iterations; "
          f"solved runs that need more: {lost} of {sum(1 for x in allplan if x[4] == 0)}")
for lo in (500, 1000, 2000):
    v = [x[2] / x[3] for x in allplan if x[3] >= lo]
    cap = (BUDGET - bmax - ovh) / max(v)
    lost = sum(1 for x in allplan if x[4] == 0 and x[3] > cap)
    print(f"- runs with >= {lo} iterations ({len(v)}): cycles per iteration mean {st.mean(v):,.0f}, max {max(v):,.0f} -> cap "
          f"{cap:,.0f} iterations keeps every run within 33.3 ms (estimate), solved runs lost: {lost}")
# a cycle budget instead of an iteration cap: stop the plan at T cycles
bsc = {r["prob"]: r["build_r97"] + r["host_ovh"] for r in rows}
for T in (2_000_000, 2_200_000, 2_500_000 - bmax - ovh):
    lost = sum(1 for x in allplan if x[4] == 0 and x[2] > T)
    over = sum(1 for x in allplan if bsc[x[1]] + min(x[2], T) > BUDGET)
    print(f"- plan cycle budget {T:,} ({ms(T):.1f} ms) instead of the iteration cap: solved runs lost {lost} of "
          f"{sum(1 for x in allplan if x[4] == 0)}, scenes over 33.3 ms (rate 0.97) {over}")
its = sorted(x[3] for x in allplan if x[4] == 0)
print(f"- iterations of solved runs: median {pct(its, .5):.0f}, P95 {pct(its, .95):.0f}, P99 {pct(its, .99):.0f}, max {its[-1]}")

# point-count sweep
print("\n## M1 point-count sensitivity (build only, 20 problems: every 35th)\n")
print("| points / primitive | rate | raw (mean) | kept (mean) | build mean / max ms | filter cycles per raw point | status != 0 |\n|---|---|---:|---:|---:|---:|---:|")
gfit = {}
for n in (10000, 30000, 50000):
    for rt in (200, 97):
        G = load(f"G_s{n}_r{rt}")
        if not G:
            continue
        v = list(G.values())
        ok = [g for g in v if g.get("build_status", 0) == 0]
        bb = [g["build"] - g["clear"] for g in v]
        fpp = st.mean(g["filter"] / g["raw"] for g in v)
        gfit.setdefault(rt, []).extend((g["raw"], g["build"] - g["clear"]) for g in v)
        print(f"| {n:,} | {'2/beat' if rt == 200 else '0.97'} | {st.mean(g['raw'] for g in v):,.0f} | {st.mean(g['kept'] for g in v):,.0f} | "
              f"{ms(st.mean(bb)):.2f} / {ms(max(bb)):.2f} | {fpp:.3f} | {len(v) - len(ok)} |")
for rt, xy in gfit.items():
    a6, b6, r26 = linfit([x for x, _ in xy], [y for _, y in xy])
    print(f"- build cycles vs raw points, rate {'2/beat' if rt == 200 else '0.97'}: {a6:,.0f} + {b6:.4f} x raw (R2 {r26:.4f}); "
          f"raw points that fill 33.3 ms with the build alone: {(BUDGET - a6) / b6:,.0f}")

# ------------------------------------------------------------------ M2
M = load_lines("A_mem_r97", "MEM prob")
if M:
    print("\n## M2 per-memory accesses per scene (rate 0.97, seed 0; mean / max over scenes)\n")
    PH = ["idle", "clear", "filter", "prefix", "scatter", "tail", "plan"]
    def gname(n):                 # both hash banks / both environment buffers as one memory
        return n[:-1] + "{0,1}" if re.fullmatch(r"(be\.(hash|tmap|mask|occ|hocc)|env\.(dir|cell|pts))[01]", n) else n
    merged = {}
    for m in M:
        k = (m["prob"], gname(m["name"]))
        if k not in merged:
            merged[k] = dict(m, name=k[1], nmerge=1)
            continue
        g = merged[k]
        for f in ("w", "rl", "rp"):
            g[f] = ",".join(str(int(a) + int(b)) for a, b in zip(g[f].split(","), m[f].split(",")))
        g["uniq"] = max(g["uniq"], m["uniq"])
        g["peak_build"] = max(g["peak_build"], m["peak_build"]); g["peak_plan"] = max(g["peak_plan"], m["peak_plan"])
        g["nmerge"] += 1
    by = {}
    for (p, n), m in merged.items():
        by.setdefault(n, []).append(m)
    out = []
    print("| memory | kind | copies x depth x width | writes / scene | logical reads / scene | physical reads / scene | write KB | read KB | used entries (max) | peak / us build | peak / us plan | main phases |")
    print("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    for name, L in by.items():
        d0 = L[0]
        wv = [sum(map(int, m["w"].split(","))) for m in L]
        rlv = [sum(map(int, m["rl"].split(","))) for m in L]
        rpv = [sum(map(int, m["rp"].split(","))) for m in L]
        ph_w = [sum(int(m["w"].split(",")[i]) for m in L) for i in range(7)]
        ph_r = [sum(int(m["rl"].split(",")[i]) for m in L) for i in range(7)]
        tot = sum(ph_w) + sum(ph_r)
        main = ", ".join(f"{PH[i]} {100 * (ph_w[i] + ph_r[i]) / tot:.0f}%" for i in range(7) if tot and (ph_w[i] + ph_r[i]) / tot >= 0.05)
        bw = d0["width"] / 8
        uq = max(m["uniq"] for m in L)
        row = {"memory": name, "kind": d0["kind"], "depth": d0["depth"], "width": d0["width"],
               "w_mean": st.mean(wv), "w_max": max(wv), "rl_mean": st.mean(rlv), "rl_max": max(rlv),
               "rp_mean": st.mean(rpv), "rp_max": max(rpv), "wKB_mean": st.mean(wv) * bw / 1024, "rKB_mean": st.mean(rlv) * bw / 1024,
               "uniq_max": uq, "peak_build": max(m["peak_build"] for m in L), "peak_plan": max(m["peak_plan"] for m in L),
               **{f"w_{PH[i]}": ph_w[i] / len(L) for i in range(7)}, **{f"rl_{PH[i]}": ph_r[i] / len(L) for i in range(7)}}
        out.append(row)
        print(f"| {name} | {d0['kind']} | {d0['nmerge']} x {d0['depth']} x {d0['width']} | {row['w_mean']:,.0f} / {row['w_max']:,} | "
              f"{row['rl_mean']:,.0f} / {row['rl_max']:,} | {row['rp_mean']:,.0f} / {row['rp_max']:,} | {row['wKB_mean']:,.1f} | {row['rKB_mean']:,.1f} | "
              f"{uq:,} | {row['peak_build']} | {row['peak_plan']} | {main} |")
    with open(os.path.join(OUT, "m2_memories.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader(); w.writerows(out)
    # anchors per scene
    sysA = A
    bad = []
    for p, r in sysA.items():
        mm = {m["name"]: m for m in M if m["prob"] == p}
        if not mm:
            continue
        def tw(n): return sum(map(int, mm[n]["w"].split(",")))
        def tr(n): return sum(map(int, mm[n]["rl"].split(",")))
        b = r["buf"]
        chk = [("PTS writes = kept", tw(f"env.pts{b}"), r["kept"]),
               ("CELL writes = cells", tw(f"env.cell{b}"), r["cells"]),
               ("DIR writes = 8000 + cells", tw(f"env.dir{b}"), 8000 + r["cells"]),
               ("JOINT writes = nodes (no tree written when solved at iteration 0)", tw("ple.joint_a"),
                (A2[p]["nodes"] if r["iterations"] > 0 else 0) if p in A2 else -1),
               ("hash zeroed in scatter = kept", int(mm["be.hash0"]["w"].split(",")[4]) + int(mm["be.hash1"]["w"].split(",")[4]), r["kept"])]
        for what, got, exp in chk:
            if got != exp:
                bad.append((p, what, got, exp))
    print(f"\n- M2 anchors over {len(sysA)} scenes: {len(bad)} mismatches" + ("" if not bad else ": " + str(bad[:10])))
    # CSE reads per chunk = the sum of cse_cu's own counters (printed at the end of each chunk simulation)
    cd = os.path.join(MEAS, "A_mem_r97")
    nchk = nbad = 0
    for fn in sorted(os.listdir(cd)):
        if not fn.endswith(".log"):
            continue
        L = open(os.path.join(cd, fn)).read().splitlines()
        cu = [kv(l) for l in L if l.startswith("CSE_CU_STATS")]
        mm = [kv(l) for l in L if l.startswith("MEM prob")]
        for tab, key in (("dir", "dir"), ("cell", "cell"), ("pts", "pts")):
            got = sum(sum(map(int, m["rl"].split(","))) for m in mm if m["name"] in (f"env.{tab}0", f"env.{tab}1"))
            exp = sum(c[key] for c in cu)
            nchk += 1; nbad += int(got != exp)
            if got != exp:
                print(f"- CSE read anchor mismatch {fn} {tab}: probe {got} cse_cu {exp}")
    print(f"- CSE read anchors (probe vs cse_cu counters, per chunk and table): {nchk} checked, {nbad} mismatches")

# ------------------------------------------------------------------ M3 inputs: DDR traffic of the raw cloud
SEQ = 870e6                                   # measured sequential DDR read, bytes / s
print("\n## M3 raw point cloud through DDR (12 bytes per point)\n")
rb = [r["raw"] * 12 for r in rows]
print(f"- bytes per scene: mean {st.mean(rb) / 1e6:.2f} MB, max {max(rb) / 1e6:.2f} MB; at 30 fps: mean {st.mean(rb) * 30 / 1e6:.0f} MB/s, "
      f"max {max(rb) * 30 / 1e6:.0f} MB/s ({100 * max(rb) * 30 / SEQ:.1f}% of {SEQ / 1e6:.0f} MB/s)")
print(f"- read time at {SEQ / 1e6:.0f} MB/s: mean {st.mean(rb) / SEQ * 1e3:.2f} ms, max {max(rb) / SEQ * 1e3:.2f} ms "
      f"(the filter phase at 0.97 points/cycle: mean {ms(st.mean(r['filter_r97'] for r in rows)):.2f} ms, max {ms(max(r['filter_r97'] for r in rows)):.2f} ms)")
env_b = [8000 * 2 + r["cells"] * 16 + r["kept"] * 8 for r in rows]
print(f"- one environment (DIR 2 B, CELL 16 B, PTS 8 B per entry): mean {st.mean(env_b) / 1024:.1f} KB, max {max(env_b) / 1024:.1f} KB; "
      f"one sequential copy at {SEQ / 1e6:.0f} MB/s: max {max(env_b) / SEQ * 1e3:.3f} ms")
print(f"- largest environment: kept {max(r['kept'] for r in rows):,} of 10,240 PTS entries, cells {max(r['cells'] for r in rows)} of 1,024 CELL entries")
