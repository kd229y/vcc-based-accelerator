#!/usr/bin/env python3
# Figure for docs/SCENE_RT_MEMORY_REPORT.md: share of the 699 problems whose scene (build + plan, seed 0)
# finishes within t ms, one curve per point-input rate, against the 33.3 ms frame time.
#   python3 scripts/scene_fig.py <m1_scenes.csv> <out.svg>
import csv, math, sys

rows = list(csv.DictReader(open(sys.argv[1])))
SER = [("scene_r200", "2 points/beat (engine limit)", "#2a78d6", ""),
       ("scene_r97", "0.97 points/cycle (DDR sequential)", "#eb6834", "6 3"),
       ("scene_r73", "0.73 (DDR, CPU takes 25%)", "#1baf7a", "2 3"),
       ("scene_r48", "0.48 (DDR, CPU takes 50%)", "#eda100", "8 3 2 3")]
W, H, L, R, T, B = 760, 510, 64, 24, 56, 148
X0, X1 = math.log10(0.5), math.log10(50)
def x(ms): return L + (math.log10(ms) - X0) / (X1 - X0) * (W - L - R)
def y(p): return T + (1 - p) * (H - T - B)
ink, ink2, grid = "#0b0b0b", "#52514e", "#e4e3df"
o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="system-ui, sans-serif" font-size="12">',
     f'<rect width="{W}" height="{H}" fill="#fcfcfb"/>',
     f'<text x="{L}" y="22" font-size="15" font-weight="600" fill="{ink}">Scene time (build + plan), 699 MBM problems, seed 0</text>',
     f'<text x="{L}" y="40" fill="{ink2}">Share of problems finished within t; sequential build then plan, single environment buffer</text>']
for ms in (0.5, 1, 2, 5, 10, 20, 50):
    o.append(f'<line x1="{x(ms):.1f}" x2="{x(ms):.1f}" y1="{T}" y2="{H - B}" stroke="{grid}"/>')
    o.append(f'<text x="{x(ms):.1f}" y="{H - B + 16}" text-anchor="middle" fill="{ink2}">{ms:g}</text>')
for p in (0, .25, .5, .75, .9, 1):
    o.append(f'<line x1="{L}" x2="{W - R}" y1="{y(p):.1f}" y2="{y(p):.1f}" stroke="{grid}"/>')
    o.append(f'<text x="{L - 6}" y="{y(p) + 4:.1f}" text-anchor="end" fill="{ink2}">{int(p * 100)}%</text>')
o.append(f'<text x="{(L + W - R) / 2}" y="{H - B + 34}" text-anchor="middle" fill="{ink2}">t, ms (log scale; 75 MHz)</text>')
xb = x(33.33)
o.append(f'<line x1="{xb:.1f}" x2="{xb:.1f}" y1="{T}" y2="{H - B}" stroke="{ink}" stroke-width="1.5" stroke-dasharray="4 3"/>')
o.append(f'<text x="{xb - 4:.1f}" y="{T + 12}" text-anchor="end" fill="{ink}">33.3 ms (30 fps)</text>')
for i, (k, name, col, dash) in enumerate(SER):
    v = sorted(float(r[k]) / 75e3 for r in rows if r[k] != "")
    n = len(v)
    pts = [(x(max(v[0], 0.5)), y(0))]
    for j, t in enumerate(v):
        pts += [(x(t), y(j / n)), (x(t), y((j + 1) / n))]
    d = "M" + " L".join(f"{a:.1f},{b:.1f}" for a, b in pts)
    o.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="2" stroke-dasharray="{dash}"><title>{name}: median {v[n // 2]:.2f} ms, max {v[-1]:.2f} ms</title></path>')
    # legend below the axis, 2 x 2, with the line style
    lx = L
    ly = H - B + 62 + 20 * i
    o.append(f'<line x1="{lx}" x2="{lx + 26}" y1="{ly - 4}" y2="{ly - 4}" stroke="{col}" stroke-width="2" stroke-dasharray="{dash}"/>')
    o.append(f'<text x="{lx + 32}" y="{ly}" fill="{ink}">{name}: median {v[n // 2]:.1f}, max {v[-1]:.1f} ms</text>')
o.append("</svg>")
open(sys.argv[2], "w").write("\n".join(o))
print("ok", sys.argv[2])
