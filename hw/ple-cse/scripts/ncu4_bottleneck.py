#!/usr/bin/env python3
# Parse tb_core PERF / PERFLD lines of every config log in <out_dir> (scripts/ncu4_bottleneck.sh); write runs.csv, print E1-E3 tables
import csv, glob, os, re, sys
D = sys.argv[1]
CSEB = ("B_QDFULL", "B_CSE", "B_TAG")
PLEB = ("B_CTRL", "B_SMP", "B_NN", "B_FK", "B_SCU")
BK = PLEB + CSEB + ("B_DRAIN",)
NCU = {"dual4": 4, "priv4": 4, "priv2": 2}

def kv(line):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line)}

cfg = {}
for f in sorted(glob.glob(os.path.join(D, "*.log"))):
    name = os.path.basename(f)[:-4]
    runs, ld, summ = [], {}, ""
    for line in open(f, errors="replace"):
        if line.startswith("PERF prob="):
            runs.append(kv(line))
        elif line.startswith("PERFLD"):
            d = kv(line); ld[(d["prob"], d["seed"])] = d
        elif "TB_CORE" in line:
            summ = line.strip()
    for r in runs:
        r.update({"ld_" + k: v for k, v in ld.get((r["prob"], r["seed"]), {}).items() if k not in ("prob", "seed")})
    cfg[name] = (runs, summ)

with open(os.path.join(D, "runs.csv"), "w", newline="") as fo:
    keys = sorted({k for rs, _ in cfg.values() for r in rs for k in r})
    w = csv.writer(fo); w.writerow(["config"] + keys)
    for n, (rs, _) in cfg.items():
        for r in rs: w.writerow([n] + [r.get(k, "") for k in keys])

def tot(rs, k): return sum(r.get(k, 0) for r in rs)
def share(rs, ks): c = tot(rs, "cycles"); return 100.0 * sum(tot(rs, k) for k in ks) / c if c else 0

print("== status")
for n, (rs, s) in cfg.items(): print(f"{n:10s} runs={len(rs):3d} {s}")

for sc in ("h", "f"):
    ide = cfg.get(f"ideal_{sc}", ([], ""))[0]
    ic = tot(ide, "cycles")
    print(f"\n== E1/E2 scene {sc}: cycles, x ideal, queries, bucket % (PLE {'+'.join(b[2:] for b in PLEB)} | CSE {'+'.join(b[2:] for b in CSEB)} | DRAIN)")
    for n in ("ideal", "dual4", "priv4", "priv2"):
        rs = cfg.get(f"{n}_{sc}", ([], ""))[0]
        if not rs: continue
        c = tot(rs, "cycles")
        bs = " ".join(f"{b[2:]}={100.0*tot(rs,b)/c:4.1f}" for b in BK)
        print(f"{n:6s} {c:>11,} x{c/ic:5.2f} q={tot(rs,'queries'):>9,} poses={tot(rs,'poses'):>7,} edges={tot(rs,'edges'):>6,}  PLE={share(rs,PLEB):4.1f}% CSE={share(rs,CSEB):4.1f}%  {bs}")
    print(f"-- delta vs ideal (cycles)")
    for n in ("dual4", "priv4", "priv2"):
        rs = cfg.get(f"{n}_{sc}", ([], ""))[0]
        if not rs: continue
        print(f"{n:6s} " + " ".join(f"{b[2:]}={tot(rs,b)-tot(ide,b):+,}" for b in BK))
    print(f"\n== E3a scene {sc}: BFM sweep")
    for n in [f"ii{i}" for i in (1, 2, 3, 4, 6, 8, 12, 16)] + [f"nu{i}" for i in (1, 2, 4, 8, 16)]:
        rs = cfg.get(f"{n}_{sc}" if n != "ii1" else f"ideal_{sc}", ([], ""))[0]
        if not rs: continue
        c = tot(rs, "cycles")
        print(f"{n:6s} {c:>11,} x{c/ic:5.2f}  PLE={share(rs,PLEB):4.1f}% CSE={share(rs,CSEB):4.1f}% FK={100*tot(rs,'B_FK')/c:4.1f} SCU={100*tot(rs,'B_SCU')/c:4.1f} QDFULL={100*tot(rs,'B_QDFULL')/c:4.1f}")

    print(f"\n== E3b scene {sc}: per run, real CSE vs ideal")
    idm = {(r["prob"], r["seed"]): r for r in ide}
    for n in ("dual4", "priv2"):
        rs = cfg.get(f"{n}_{sc}", ([], ""))[0]
        if not rs: continue
        print(f"-- {n}: prob seed  x_ideal  CSE%  busy/q  rd/q(dir,cell,pts)  wait/q  rho=busy/(NCU*ideal_cycles)")
        rows = []
        for r in rs:
            i = idm.get((r["prob"], r["seed"]))
            if not i or not r.get("queries"): continue
            q = r["queries"]
            rho = r.get("ld_cubusy", 0) / (NCU[n] * i["cycles"])
            rows.append((rho, r, i, q))
        for rho, r, i, q in sorted(rows, key=lambda t: t[0]):
            print(f"   {r['prob']:4d} {r['seed']}  x{r['cycles']/i['cycles']:5.2f}  {share([r],CSEB):4.1f}  {r.get('ld_cubusy',0)/q:6.1f}  "
                  f"{r.get('ld_dir',0)/q:5.1f},{r.get('ld_cell',0)/q:4.1f},{r.get('ld_pts',0)/q:5.1f}  {r.get('ld_memwait',0)/q:5.2f}  {rho:5.2f}")

    print(f"\n== E3b scene {sc}: correlations")
    for n in ("dual4", "priv2"):
        rs = cfg.get(f"{n}_{sc}", ([], ""))[0]
        pts = [(r, idm[(r["prob"], r["seed"])]) for r in rs if (r["prob"], r["seed"]) in idm and r.get("queries")]
        if len(pts) < 3: continue
        def corr(a, b):
            ma, mb = sum(a) / len(a), sum(b) / len(b)
            sa = sum((x - ma) ** 2 for x in a) ** .5; sb = sum((y - mb) ** 2 for y in b) ** .5
            return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / sa / sb
        x = [r["cycles"] / i["cycles"] for r, i in pts]
        rho = [r.get("ld_cubusy", 0) / (NCU[n] * i["cycles"]) for r, i in pts]
        cost = [r.get("ld_cubusy", 0) / r["queries"] for r, i in pts]
        dem = [i["queries"] / i["cycles"] for r, i in pts]
        dirq = [r.get("ld_dir", 0) / r["queries"] for r, i in pts]
        print(f"{n:6s} n={len(pts)} corr(x,rho)={corr(x,rho):.2f} corr(x,busy/q)={corr(x,cost):.2f} corr(x,demand)={corr(x,dem):.2f} "
              f"corr(busy/q,dir/q)={corr(cost,dirq):.2f} demand {min(dem):.3f}-{max(dem):.3f} q/cycle")
