"""Board regression of the integrated design (vcc_v0_uart_top) over every MBM problem.

For each problem: stream the raw cloud (p<i>.bin, binary32 x,y,z = pc_sample), build into buffer n%2, check
status / kept points / cells against our reference (radial cull + fx_env_build), plan with the golden start,
goal and Halton shift (seed 0, 3000 iterations) and compare status, iterations, tree sizes, edges, DD
rejects, NN queries, path length and every waypoint with fx_ref_solve. One CSV row per problem; problems
already in the CSV are skipped, so an interrupted run resumes.

  python v0_board_all.py --port COM4 --pts <dir of p<i>.bin> --golden <dir with plan/ meta/> --out board.csv
         [--bit vcc_v0_uart_top.bit --hw-url localhost:3400] [--first 0 --last 699]
"""
import argparse
import csv
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vcc_host import Uart, LinkLost  # noqa: E402
from vcc_sys_host import (BE, BE_CTRL, BE_STATUS, BE_NPTS, BE_WBUF, BE_KEPT, BE_NCELLS, BE_PT, BE_ID,  # noqa: E402
                          P_CTRL, P_STATUS, P_IRQCLR, P_MODE, P_MAXIT, P_START, P_GOAL, P_SHIFT,
                          P_ITERS, P_SIZES, P_PLEN, P_CYC, P_EDGES, P_DD, P_NN, P_PATH, s16, pair)

BE_PHASES = [BE + 0x24, BE + 0x28, BE + 0x2C, BE + 0x30, BE + 0x34]   # clear, filter, prefix, scatter, tail
FIELDS = ['prob', 'buf', 'raw', 'build_status', 'kept', 'kept_exp', 'cells', 'cells_exp', 'build_ok',
          'result', 'iters', 'path_len', 'plan_ok', 'mismatch', 'plan_cycles',
          'cyc_clear', 'cyc_filter_uart', 'cyc_prefix', 'cyc_scatter', 'cyc_tail', 'seconds']


def run_one(t, prob, buf, ptsdir, golddir, iters):
    b = (Path(ptsdir) / f'p{prob}.bin').read_bytes()
    words = list(struct.unpack(f'<{len(b) // 4}I', b))
    n_raw, kept_exp, cells_exp = (int(x) for x in (Path(golddir) / 'meta' / f'p{prob}.txt').read_text().split())
    plan = [int(x) for x in (Path(golddir) / 'plan' / f'p{prob}.txt').read_text().split()]
    sg, sh, st, path = plan[:14], plan[14:21], plan[21:29], plan[29:]
    t0 = time.time()
    t.wr(BE_NPTS, len(words) // 3); t.wr(BE_WBUF, buf); t.wr(BE_CTRL, 1)
    t.stream(BE_PT, words)
    while t.rd(BE_STATUS) & 1:
        pass
    bstat = (t.rd(BE_STATUS) >> 4) & 15
    kept, cells = t.rd(BE_KEPT), t.rd(BE_NCELLS)
    phases = [t.rd(a) for a in BE_PHASES]
    build_ok = bstat == 0 and kept == kept_exp and cells == cells_exp and len(words) // 3 == n_raw
    for k in range(4):
        t.wr(P_START + 4 * k, pair(sg[2 * k], sg[2 * k + 1]) if k < 3 else s16(sg[6]))
        t.wr(P_GOAL + 4 * k, pair(sg[7 + 2 * k], sg[8 + 2 * k]) if k < 3 else s16(sg[13]))
    for j in range(7):
        t.wr(P_SHIFT + 4 * j, sh[j])
    t.wr(P_MAXIT, iters)
    t.wr(P_MODE, 0xC | buf)
    t.wr(P_CTRL, 0x5)
    t1 = time.time()
    while not (t.rd(P_STATUS) & 2):
        if time.time() - t1 > 120:
            raise TimeoutError('PLE did not finish')
    v = t.rd(P_STATUS)
    got = dict(result=(v >> 4) & 15, iters=t.rd(P_ITERS), sizes=t.rd(P_SIZES), path_len=t.rd(P_PLEN),
               edges=t.rd(P_EDGES), dd=t.rd(P_DD), nn=t.rd(P_NN))
    exp = dict(result=st[0], iters=st[1], sizes=(s16(st[3]) << 16) | s16(st[2]), path_len=st[7],
               edges=st[5], dd=st[4], nn=st[6])
    bad = [k for k in exp if got[k] != exp[k]]
    words_path = t.burst(P_PATH, 4 * got['path_len']) if got['path_len'] == st[7] and st[7] else []
    for i in range(st[7] if words_path else 0):
        w = path[7 * i:7 * i + 7]
        if words_path[4 * i:4 * i + 4] != [pair(w[0], w[1]), pair(w[2], w[3]), pair(w[4], w[5]), s16(w[6])]:
            bad.append(f'path[{i}]')
    pcyc = t.rd(P_CYC)
    t.wr(P_IRQCLR, 1)
    row = dict(prob=prob, buf=buf, raw=len(words) // 3, build_status=bstat, kept=kept, kept_exp=kept_exp,
               cells=cells, cells_exp=cells_exp, build_ok=int(build_ok), result=got['result'], iters=got['iters'],
               path_len=got['path_len'], plan_ok=int(not bad), mismatch=';'.join(bad[:6]), plan_cycles=pcyc,
               cyc_clear=phases[0], cyc_filter_uart=phases[1], cyc_prefix=phases[2], cyc_scatter=phases[3],
               cyc_tail=phases[4], seconds=round(time.time() - t0, 1))
    print(f'  p{prob:<3} buf{buf} build {"OK " if build_ok else "BAD"} kept={kept}/{kept_exp} cells={cells}/{cells_exp} | '
          f'plan result={got["result"]} iters={got["iters"]} path={got["path_len"]} cycles={pcyc} '
          f'{"MATCH" if not bad else "MISMATCH " + ",".join(bad[:4])} ({row["seconds"]}s)', flush=True)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--pts', required=True)
    ap.add_argument('--golden', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--bit')
    ap.add_argument('--hw-url')
    ap.add_argument('--vivado', default=r'C:\Xilinx\2025.1\Vivado\bin\vivado.bat')
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--last', type=int, default=699)
    ap.add_argument('--iters', type=int, default=3000)
    a = ap.parse_args()
    t = Uart(a.port, 921600, a.bit, a.vivado)
    t.id_addr = BE_ID
    t.hw_url = a.hw_url
    ident = t.rd(BE_ID)
    print(f'ID {ident:08x}: N_CU={ident >> 8 & 255}, {ident & 255} MHz', flush=True)
    done = set()
    if Path(a.out).exists():
        done = {int(r['prob']) for r in csv.DictReader(open(a.out))}
    f = open(a.out, 'a', newline='')
    w = csv.DictWriter(f, fieldnames=FIELDS)
    if not done:
        w.writeheader()
    for n, p in enumerate(range(a.first, a.last + 1)):
        if p in done:
            continue
        for _ in range(6):
            try:
                w.writerow(run_one(t, p, n % 2, a.pts, a.golden, a.iters)); f.flush()
                break
            except LinkLost as e:
                print(f'  !! {e} -- retrying p{p}', flush=True)
                t.recover()
    f.close()
    rows = list(csv.DictReader(open(a.out)))
    nb = sum(r['build_ok'] == '1' for r in rows); npl = sum(r['plan_ok'] == '1' for r in rows)
    print(f'BOARD_ALL problems={len(rows)} build_ok={nb} plan_ok={npl} solved={sum(r["result"] == "0" for r in rows)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
