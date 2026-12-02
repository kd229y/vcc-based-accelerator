#!/usr/bin/env python3
# Tables for scripts/ncu4_wide.sh: dual4 (ple_cse_build_top CSE) vs ideal CSE per problem, 699 MBM problems, seed 0.
#   python3 scripts/ncu4_wide.py <out_dir>
import math, re, statistics as st, sys

D = sys.argv[1]
SCENES = ["table_pick", "table_under_pick", "box", "bookshelf_small", "bookshelf_tall", "bookshelf_thin", "cage"]
CSEB = ("B_QDFULL", "B_CSE", "B_TAG")

def kv(l):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", l)}

def load(n):
    runs, ld = {}, {}
    for l in open(f"{D}/{n}.perf"):
        d = kv(l)
        (runs if l.startswith("PERF ") else ld)[d["prob"]] = d
    for p, d in runs.items():
        d.update({"ld_" + k: v for k, v in ld.get(p, {}).items()})
    return runs

I, R = load("ideal_h"), load("dual4_h")
P = sorted(set(I) & set(R))

def corr(x, y):
    mx, my = st.mean(x), st.mean(y)
    sx = math.sqrt(sum((a - mx) ** 2 for a in x)); sy = math.sqrt(sum((b - my) ** 2 for b in y))
    return sum((a - mx) * (b - my) for a, b in zip(x, y)) / (sx * sy)

def pct(v, q):
    v = sorted(v); i = (len(v) - 1) * q; lo, hi = math.floor(i), math.ceil(i)
    return v[lo] + (v[hi] - v[lo]) * (i - lo)

rows = []
for p in P:
    i, r = I[p], R[p]
    q = max(r["queries"], 1)
    rows.append({"p": p, "scene": SCENES[p // 100], "ratio": r["cycles"] / i["cycles"], "ideal": i["cycles"], "dual4": r["cycles"],
                 "cse_share": sum(r[k] for k in CSEB) / r["cycles"], "busy_q": r["ld_cubusy"] / q, "dir_q": r["ld_dir"] / q,
                 "cell_q": r["ld_cell"] / q, "pts_q": r["ld_pts"] / q, "wait_q": r["ld_memwait"] / q,
                 "rho": r["ld_cubusy"] / (4 * i["cycles"]), "qrate": i["queries"] / i["cycles"],
                 "same": (i["iterations"], i["edges"], i["status"]) == (r["iterations"], r["edges"], r["status"])})
print(f"runs: ideal {len(I)}, dual4 {len(R)}, both {len(P)}; same iterations/edges/status in both: {sum(x['same'] for x in rows)}")
tot_i = sum(x["ideal"] for x in rows); tot_r = sum(x["dual4"] for x in rows)
print(f"total cycles: ideal {tot_i:,}, dual4 {tot_r:,}, ratio {tot_r / tot_i:.2f}")
v = [x["ratio"] for x in rows]
print(f"per-problem ratio dual4 / ideal: mean {st.mean(v):.2f}, median {pct(v, .5):.2f}, P10 {pct(v, .1):.2f}, P90 {pct(v, .9):.2f}, min {min(v):.2f}, max {max(v):.2f}")
for lo, hi in ((0, 1.1), (1.1, 1.5), (1.5, 2.0), (2.0, 2.5), (2.5, 99)):
    print(f"  ratio in [{lo}, {hi}): {sum(lo <= a < hi for a in v)}")
print(f"rho < 1 (CSE keeps up at the ideal PLE rate): {sum(x['rho'] < 1 for x in rows)}; rho >= 1: {sum(x['rho'] >= 1 for x in rows)}")
print("\n| scene type | n | ideal mean ms | dual4 mean ms | ratio (sum) | ratio median / max | busy/q | DIR/q | PTS/q | wait/q | rho median |")
print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
for s in SCENES:
    g = [x for x in rows if x["scene"] == s]
    print(f"| {s} | {len(g)} | {st.mean(x['ideal'] for x in g) / 75e3:.2f} | {st.mean(x['dual4'] for x in g) / 75e3:.2f} | "
          f"{sum(x['dual4'] for x in g) / sum(x['ideal'] for x in g):.2f} | {pct([x['ratio'] for x in g], .5):.2f} / {max(x['ratio'] for x in g):.2f} | "
          f"{st.mean(x['busy_q'] for x in g):.1f} | {st.mean(x['dir_q'] for x in g):.1f} | {st.mean(x['pts_q'] for x in g):.1f} | "
          f"{st.mean(x['wait_q'] for x in g):.2f} | {pct([x['rho'] for x in g], .5):.2f} |")
print("\ncorrelation over the problems:")
for a, b in (("ratio", "rho"), ("ratio", "busy_q"), ("ratio", "qrate"), ("busy_q", "dir_q"), ("busy_q", "pts_q"), ("ratio", "wait_q")):
    print(f"  {a} vs {b}: {corr([x[a] for x in rows], [x[b] for x in rows]):.2f}")
big = sorted(rows, key=lambda x: -x["dual4"])[:5]
print("slowest dual4 plans: " + ", ".join(f"p{x['p']} {x['dual4'] / 75e3:.1f} ms (ideal {x['ideal'] / 75e3:.1f}, x{x['ratio']:.2f})" for x in big))
print(f"cycle-weighted CSE-class share (QDFULL+CSE+TAG) in dual4: {sum(x['cse_share'] * x['dual4'] for x in rows) / tot_r:.1%}")
