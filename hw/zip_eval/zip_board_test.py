"""Board test of the external hash49 design (zip 1119) behind vcc_zip_top.

For each problem: stream the raw cloud (pc_sample, same as the zip's bench), build into buffer n%2, plan with
seed 0 / max 3000 iterations (Halton shift and start/goal from PLE-CSE's fx_ref_solve), read the result and the
path, and compare with
  (1) the zip's own Verilator result (results.csv: status, iterations, path length), and
  (2) PLE-CSE's golden fx_ref_solve (status, iterations, path length, every waypoint).

  python zip_board_test.py --port COM4 --csv <results.csv> [--bit vcc_zip_top.bit --hw-url localhost:3400]
"""
import argparse
import csv
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'host'))
from vcc_host import Uart, LinkLost, hexfile  # noqa: E402

VEC = HERE.parent / 'vectors_v0'
PROBS = [0, 31, 87, 300, 335, 482, 542, 614, 658]
BE = 0x010000
BE_CTRL, BE_STATUS, BE_NPTS, BE_WBUF, BE_PT, BE_ID = BE + 0x00, BE + 0x04, BE + 0x08, BE + 0x0C, BE + 0x3C, BE + 0xFC
P_CTRL, P_STATUS, P_IRQCLR, P_MODE, P_MAXIT = 0x000, 0x004, 0x008, 0x010, 0x028
P_START, P_GOAL, P_SHIFT, P_ITERS, P_PLEN, P_CYC, P_PATH = 0x040, 0x050, 0x060, 0x080, 0x088, 0x0C0, 0x400


def s16(v):
    return v & 0xffff


def pair(a, b):
    return (s16(b) << 16) | s16(a)


def load_problem(prob, ptsdir=None, golddir=None):
    if ptsdir:
        b = (Path(ptsdir) / f'p{prob}.bin').read_bytes()
        words = list(struct.unpack(f'<{len(b) // 4}I', b))
        plan = [int(x) for x in (Path(golddir) / f'p{prob}.txt').read_text().split()]
        return words, plan
    d = VEC / f'p{prob}'
    return hexfile(d / 'points_in.hex'), [int(x) for x in (d / 'plan_seed0.txt').read_text().split()]


def run_one(t, prob, buf, zip_row, words, plan):
    sg, sh, st, gpath = plan[:14], plan[14:21], plan[21:29], plan[29:]
    t0 = time.time()
    t.wr(BE_NPTS, len(words) // 3); t.wr(BE_WBUF, buf); t.wr(BE_CTRL, 1)
    t.stream(BE_PT, words)
    while t.rd(BE_STATUS) & 1:
        pass
    bstat = (t.rd(BE_STATUS) >> 4) & 15
    for k in range(4):
        t.wr(P_START + 4 * k, pair(sg[2 * k], sg[2 * k + 1]) if k < 3 else s16(sg[6]))
        t.wr(P_GOAL + 4 * k, pair(sg[7 + 2 * k], sg[8 + 2 * k]) if k < 3 else s16(sg[13]))
    for j in range(7):
        t.wr(P_SHIFT + 4 * j, sh[j])
    t.wr(P_MAXIT, 3000)
    t.wr(P_MODE, 0xC | buf)
    t.wr(P_CTRL, 0x5)
    t1 = time.time()
    while not (t.rd(P_STATUS) & 2):
        if time.time() - t1 > 120:
            raise TimeoutError('PLE did not finish')
    res = (t.rd(P_STATUS) >> 4) & 15
    iters, plen, pcyc = t.rd(P_ITERS), t.rd(P_PLEN), t.rd(P_CYC)
    words_path = t.burst(P_PATH, 4 * plen) if plen else []
    t.wr(P_IRQCLR, 1)
    board = (res, iters, plen)
    zipsim = (int(zip_row['status']), int(zip_row['iterations']), int(zip_row['path_len']))
    golden = (st[0], st[1], st[7])
    path_eq = None
    if plen == st[7]:
        path_eq = all(words_path[4 * i:4 * i + 4] == [pair(gpath[7 * i], gpath[7 * i + 1]), pair(gpath[7 * i + 2], gpath[7 * i + 3]),
                                                       pair(gpath[7 * i + 4], gpath[7 * i + 5]), s16(gpath[7 * i + 6])]
                      for i in range(plen))
    print(f'  p{prob:<3} buf{buf} build_status={bstat} | board (status,iters,len)={board} zip_sim={zipsim} golden={golden} '
          f'| board==zip_sim: {"YES" if board == zipsim else "NO"}  board==golden: '
          f'{"YES" if board == golden and path_eq else "NO"}  | plan {pcyc} cycles = {pcyc / 75e3:.2f} ms '
          f'({time.time() - t0:.0f}s)', flush=True)
    return (bstat == 0 and board == zipsim, board == golden and bool(path_eq),
            [prob, buf, bstat, *board, *zipsim, *golden, int(bool(path_eq)), pcyc, t.rd(BE + 0x1C)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--csv', required=True)
    ap.add_argument('--bit')
    ap.add_argument('--hw-url')
    ap.add_argument('--vivado', default=r'C:\Xilinx\2025.1\Vivado\bin\vivado.bat')
    ap.add_argument('--probs', type=int, nargs='*', default=PROBS)
    ap.add_argument('--all', action='store_true', help='every problem in --csv (699 valid)')
    ap.add_argument('--pts', help='dir of p<i>.bin raw clouds (with --golden)')
    ap.add_argument('--golden', help='dir of p<i>.txt fx_ref_solve seed-0 plans')
    ap.add_argument('--out', help='per-problem CSV (appended; problems already in it are skipped)')
    a = ap.parse_args()
    rows = {int(r['prob']): r for r in csv.DictReader(open(a.csv)) if r['result'] == 'executed'}   # 40 = invalid_fixture
    t = Uart(a.port, 921600, a.bit, a.vivado)
    t.id_addr = BE_ID
    t.hw_url = a.hw_url
    print(f'ID {t.rd(BE_ID):08x}')
    probs = sorted(rows) if a.all else a.probs
    done = {}
    if a.out and Path(a.out).exists():
        for r in csv.reader(open(a.out)):
            if r and r[0].isdigit():
                done[int(r[0])] = r
    out = open(a.out, 'a', newline='') if a.out else None
    w = csv.writer(out) if out else None
    if out and not done:
        w.writerow(['prob', 'buf', 'build_status', 'status', 'iters', 'path_len', 'zip_status', 'zip_iters', 'zip_len',
                    'gold_status', 'gold_iters', 'gold_len', 'path_eq_gold', 'plan_cycles', 'build_cycles'])
    n_zip = n_gold = n_run = 0
    for r in done.values():
        n_run += 1
        n_zip += r[2] == '0' and r[3:6] == r[6:9]
        n_gold += r[3:6] == r[9:12] and r[12] == '1'
    for n, p in enumerate(probs):
        if p in done:
            continue
        words, plan = load_problem(p, a.pts, a.golden)
        for _ in range(6):
            try:
                z, g, row = run_one(t, p, n % 2, rows[p], words, plan)
                n_zip += z; n_gold += g; n_run += 1
                if w:
                    w.writerow(row); out.flush()
                break
            except LinkLost as e:
                print(f'  !! {e} -- retrying p{p}', flush=True)
                t.recover()
    print(f'ZIPTEST board == zip simulation: {n_zip}/{n_run}   board == golden fx_ref_solve: {n_gold}/{n_run}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
