#!/usr/bin/env python3
# M2 access patterns and M3 DDR model (docs/PLAN_SCENE_RT_MEMORY.md 4.3 step 5, 4.4) from the traces of
# tb/sys_mem_probe.sv (+trace=<prefix>): two little-endian 32-bit words per access, cycle from scene start and
# {id[7:0], write, port[2:0], addr[19:0]}.
#   python3 scripts/trace_ddr.py <sys_log> <trace_prefix> <prob> [<prob> ...]
# sys_log: the SYS lines of the same run (kept points, cells, plan cycles).
# DDR numbers (records/20261125-ddr-port.md, Nexys A7 board, 75 MHz): sequential read 870 MB/s (11.6 B/cycle),
# random read latency 26 cycles, one 16-byte beat per AXI beat; burst 1/4/16/64/256 beats 44/158/447/738/846 MB/s.
import array, collections, re, statistics as st, sys

SYSLOG, PFX, PROBS = sys.argv[1], sys.argv[2], [int(x) for x in sys.argv[3:]]
LAT = 26                  # random read latency, cycles
SEQ_B = 870e6 / 75e6      # bytes per cycle, sequential read
NAMES = {0: "be.hash0", 1: "be.hash1", 2: "be.tmap0", 3: "be.tmap1", 4: "be.mask0", 5: "be.mask1",
         16: "env.dir0", 17: "env.dir1", 18: "env.cell0", 19: "env.cell1", 20: "env.pts0", 21: "env.pts1",
         32: "ple.joint_a", 33: "ple.joint_b", 34: "ple.parent", 35: "ple.rad"}
# bytes per entry if the table lived in DDR (16-byte beats): DIR 12 bit -> 2 B, CELL 92 bit -> 16 B, PTS 33 bit -> 8 B
ENV_B = {"dir": 2, "cell": 16, "pts": 8}
CACHE_KB = [0, 1, 2, 4, 8, 16, 32, 64, 128]

def kv(line):
    return {k: (int(v) if re.fullmatch(r"-?\d+", v) else v) for k, v in re.findall(r"(\w+)=([^\s]+)", line)}

SYS = {}
for l in open(SYSLOG):
    if l.startswith("SYS prob="):
        d = kv(l); SYS[d["prob"]] = d

def ddr_burst_cycles(nbytes):
    """one read command of nbytes: latency + transfer at the sequential rate (fits the board burst table)"""
    return LAT + nbytes / SEQ_B

print("burst model check (MB/s, model vs board): " + ", ".join(
    f"{n}: {n * 16 / ddr_burst_cycles(n * 16) * 75:.0f} vs {b}" for n, b in ((1, 44), (4, 158), (16, 447), (64, 738), (256, 846))))

def lru_hits(keys, cap_lines):
    if cap_lines == 0:
        return 0
    od = collections.OrderedDict()
    hits = 0
    for k in keys:
        if k in od:
            hits += 1; od.move_to_end(k)
        else:
            od[k] = None
            if len(od) > cap_lines:
                od.popitem(last=False)
    return hits

summary = []
for p in PROBS:
    raw = array.array("I"); raw.frombytes(open(f"{PFX}_p{p}.bin", "rb").read())
    cyc, word = raw[0::2], raw[1::2]
    n = len(cyc)
    s = SYS[p]
    print(f"\n## problem {p} ({s.get('raw')} raw, {s.get('kept')} kept, {s.get('cells')} cells, build {s.get('build')}, plan {s.get('plan')}), {n:,} records")
    # ---------------- per stream: sequential fraction, reuse
    streams = collections.defaultdict(list)
    for c, w in zip(cyc, word):
        streams[(w >> 24, (w >> 23) & 1, (w >> 20) & 7)].append((c, w & 0xFFFFF))
    agg = collections.defaultdict(lambda: [0, 0, 0, set(), 0])   # (id, wr) -> [n, n_seq(+1), n_same, addrs, runs]
    for (i, wr, port), L in streams.items():
        a = agg[(i, wr)]
        prev = None
        for _, ad in L:
            a[0] += 1
            if prev is not None and ad == prev + 1: a[1] += 1
            elif prev is not None and ad == prev: a[2] += 1
            else: a[4] += 1
            a[3].add(ad); prev = ad
    print("| memory | R/W | accesses | next address (+1) | same address | mean sequential run | distinct addresses | accesses per address |")
    print("|---|---|---:|---:|---:|---:|---:|---:|")
    for (i, wr), (cnt, sq, sm, ads, runs) in sorted(agg.items()):
        print(f"| {NAMES.get(i, i)} | {'W' if wr else 'R'} | {cnt:,} | {100 * sq / cnt:.1f}% | {100 * sm / cnt:.1f}% | "
              f"{cnt / max(runs, 1):.2f} | {len(ads):,} | {cnt / len(ads):.1f} |")
    # ---------------- M3 (a): CSE environment reads from DDR through an on-chip cache
    env = [((w >> 24), w & 0xFFFFF, (w >> 20) & 7) for c, w in zip(cyc, word) if 16 <= (w >> 24) <= 21 and not (w >> 23) & 1]
    keys, cu_of, kind = [], [], []
    for i, ad, port in env:
        t = ("dir", "cell", "pts")[(i - 16) // 2]
        keys.append((t, ad * ENV_B[t] // 16)); cu_of.append(port); kind.append(t)
    plan = s.get("plan", 0)
    print(f"\nCSE environment reads: {len(keys):,} (DIR {kind.count('dir'):,}, CELL {kind.count('cell'):,}, PTS {kind.count('pts'):,}); "
          f"distinct 16-byte lines {len(set(keys)):,} ({len(set(keys)) * 16 / 1024:.1f} KB)")
    print("| cache KB | hit rate | misses | +cycles, misses per CU overlap (min) | +cycles, one DDR queue (max) | plan x (min .. max) | miss traffic MB/s over the plan |")
    print("|---:|---:|---:|---:|---:|---:|---:|")
    for kb in CACHE_KB:
        cap = kb * 1024 // 16
        if cap == 0:
            miss_idx = range(len(keys))
            misses = len(keys)
        else:
            od = collections.OrderedDict(); miss_list = []
            for j, k in enumerate(keys):
                if k in od: od.move_to_end(k)
                else:
                    od[k] = None; miss_list.append(j)
                    if len(od) > cap: od.popitem(last=False)
            miss_idx = miss_list; misses = len(miss_list)
        per_cu = collections.Counter(cu_of[j] for j in miss_idx)
        add_min = max(per_cu.values(), default=0) * (LAT - 1)      # each CU stalls LAT-1 per miss, CUs overlap
        add_max = misses * (LAT + 1)                                # one outstanding read at a time (board: 27.3 cycles/beat)
        mbps = misses * 16 / ((plan + add_min) / 75e6) / 1e6 if plan else 0
        print(f"| {kb} | {100 * (1 - misses / len(keys)):.1f}% | {misses:,} | {add_min:,} | {add_max:,} | "
              f"{(plan + add_min) / plan:.1f} .. {(plan + add_max) / plan:.1f} | {mbps:.0f} |")
    # ---------------- M3 (b): tree from DDR (NNU row scans as bursts, controller node reads random)
    nn = [(c, w & 0xFFFFF) for c, w in zip(cyc, word) if (w >> 24) == 33 and not (w >> 23) & 1]
    scans, cur = [], []
    for c, ad in nn:
        if cur and c != cur[-1][0] + 1:
            scans.append(cur); cur = []
        cur.append((c, ad))
    if cur: scans.append(cur)
    bram = sum(len(x) for x in scans)
    ddr = sum(ddr_burst_cycles(len(x) * 4 * 14) for x in scans)        # 4 nodes x 7 joints x 16 bit per row
    nrd = sum(1 for w in word if (w >> 24) == 32 and not (w >> 23) & 1)
    print(f"\nTree: {len(scans):,} NNU scans, {bram:,} row reads (BRAM {bram:,} cycles); from DDR as one burst per scan "
          f"{ddr:,.0f} cycles (+{ddr - bram:,.0f}); controller node reads {nrd:,} x {LAT} = +{nrd * (LAT - 1):,} cycles; "
          f"plan {plan:,} -> x{(plan + ddr - bram + nrd * (LAT - 1)) / plan:.2f} (upper bound: NNU scans are on the critical path)")
    # ---------------- M3 (c): build engine tables from DDR (dependent per-point reads)
    dep = sum(1 for w in word if (w >> 24) in (0, 1, 2, 3, 4, 5) and not (w >> 23) & 1)
    print(f"Build engine hash/tmap/mask logical reads: {dep:,}; each is needed before the next point of the bank can "
          f"go on: +{dep * (LAT - 1):,} cycles if they came from DDR (build {s.get('build'):,})")
    summary.append((p, len(keys), len(set(keys))))
