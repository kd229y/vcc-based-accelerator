"""Board debug probe: build one problem, plan it, dump PLE status / config / counters.
  python v0_probe.py --port COM4 --pts <dir> --golden <dir> --prob 1 [--buf 1]
"""
import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vcc_host import Uart  # noqa: E402
from vcc_sys_host import (BE_CTRL, BE_STATUS, BE_NPTS, BE_WBUF, BE_KEPT, BE_NCELLS, BE_PT, BE_ID,  # noqa: E402
                          P_CTRL, P_STATUS, P_IRQCLR, P_MODE, P_MAXIT, P_START, P_GOAL, P_SHIFT, s16, pair)

REGS = [('STATUS', 0x004), ('MODE', 0x010), ('range', 0x014), ('radius', 0x018), ('alpha', 0x01C),
        ('min_rad', 0x020), ('ratio', 0x024), ('max_iter', 0x028), ('W_MIN x', 0x030), ('iters', 0x080),
        ('sizes', 0x084), ('path_len', 0x088), ('cycles', 0x0C0), ('edges', 0x0C4), ('poses', 0x0C8),
        ('queries', 0x0CC), ('killed', 0x0D0), ('self_pairs', 0x0D4), ('dd_rejects', 0x0D8), ('nn', 0x0DC)]


def dump(t, title):
    print(title)
    for name, a in REGS:
        print(f'  {name:10s} {a:03x} = {t.rd(a):08x}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--pts', required=True)
    ap.add_argument('--golden', required=True)
    ap.add_argument('--prob', type=int, default=1)
    ap.add_argument('--buf', type=int, default=1)
    a = ap.parse_args()
    t = Uart(a.port, 921600, None, None)
    t.id_addr = BE_ID
    print(f'ID {t.rd(BE_ID):08x}')
    dump(t, 'before build')
    b = (Path(a.pts) / f'p{a.prob}.bin').read_bytes()
    words = list(struct.unpack(f'<{len(b) // 4}I', b))
    plan = [int(x) for x in (Path(a.golden) / 'plan' / f'p{a.prob}.txt').read_text().split()]
    sg, sh, st = plan[:14], plan[14:21], plan[21:29]
    t.wr(BE_NPTS, len(words) // 3); t.wr(BE_WBUF, a.buf); t.wr(BE_CTRL, 1)
    t.stream(BE_PT, words)
    while t.rd(BE_STATUS) & 1:
        pass
    print(f'build status {t.rd(BE_STATUS):08x} kept {t.rd(BE_KEPT)} cells {t.rd(BE_NCELLS)}')
    for k in range(4):
        t.wr(P_START + 4 * k, pair(sg[2 * k], sg[2 * k + 1]) if k < 3 else s16(sg[6]))
        t.wr(P_GOAL + 4 * k, pair(sg[7 + 2 * k], sg[8 + 2 * k]) if k < 3 else s16(sg[13]))
    for j in range(7):
        t.wr(P_SHIFT + 4 * j, sh[j])
    t.wr(P_MAXIT, 3000)
    t.wr(P_MODE, 0xC | a.buf)
    t.wr(P_CTRL, 0x5)
    while not (t.rd(P_STATUS) & 2):
        pass
    dump(t, 'after plan')
    print(f'golden: result {st[0]} iters {st[1]} sizes {st[2]}/{st[3]} dd {st[4]} edges {st[5]} nn {st[6]} path {st[7]}')
    t.wr(P_IRQCLR, 1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
