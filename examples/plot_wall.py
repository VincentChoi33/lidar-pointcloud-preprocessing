"""Render one top-view cross-section per scan from the native demo's CSV."""
import csv
import math
import sys
from pathlib import Path

rows = list(csv.DictReader(sys.stdin))
if len(rows) != 101 or [int(r["time_ms"]) for r in rows] != list(range(-50, 51)):
    raise SystemExit("Expected every millisecond of the 100 ms sweep")

def series(field):
    values = [float(row[field]) for row in rows]
    if not all(math.isfinite(x) for x in values):
        raise SystemExit("Non-finite point residual")
    return values, math.sqrt(sum(x * x for x in values) / len(values))

raw, raw_rmse = series("raw_mm")
sync, sync_rmse = series("synced_mm")
lag, lag_rmse = series("late_mm")
if not (108 < raw_rmse < 110 and sync_rmse < 0.1 and 14 < lag_rmse < 15):
    raise SystemExit("Unexpected wall residuals")

svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1024 442" width="1024" height="442" role="img">',
       '<title>Deskewing a synthetic wall during an accelerating turn</title>',
       '<desc>Signed distance from a known wall over a single scan. Each panel has its own vertical scale. The synchronized trace stays close to zero.</desc>',
       '<rect width="1024" height="442" rx="12" fill="#10272e"/>',
       '<g font-family="Arial,sans-serif" fill="#f9f6ec">',
       '<text x="36" y="45" font-size="26" font-weight="bold">One wall, one 100 ms sweep</text>',
       '<text x="36" y="77" font-size="17" fill="#b9d6d5">Synthetic Livox input  ·  3,232 points  ·  Signed distance to the wall (mm)</text>']

def panel(x, title, values, error, limit, tick, color):
    top, bottom = 178, 352
    width = 254
    def y(v):
        return bottom - v * (bottom - top) / limit
    if min(values) < -0.1 or max(values) > limit:
        raise SystemExit("Chart bounds do not cover the measured trace")
    svg.append(f'<text x="{x}" y="117" font-size="17" fill="#b9d6d5">{title}</text>')
    svg.append(f'<text x="{x}" y="150" font-size="24" font-weight="bold" fill="{color}">{error} mm RMSE</text>')
    for value in range(0, limit + 1, tick):
        svg.append(f'<path d="M{x} {y(value):.1f}h{width}" stroke="#38555e"/>')
        svg.append(f'<text x="{x-9}" y="{y(value)+5:.1f}" font-size="14" text-anchor="end" fill="#b9d6d5">{value}</text>')
    for i in [0, 50, 100]:
        pos = x + i * width / 100
        svg.append(f'<text x="{pos}" y="377" font-size="15" text-anchor="middle">{i-50}</text>')
    pts = " ".join(f"{x+i*width/100:.1f},{y(v):.1f}" for i,v in enumerate(values))
    svg.append(f'<polyline points="{pts}" stroke="{color}" stroke-width="3.5" stroke-linejoin="round" fill="none"/>')

panel(63, "Raw scan", raw, f"{raw_rmse:.1f}", 400, 100, "#ffad73")
panel(391, "Synchronized IMU", sync, "&lt;0.1", 40, 10, "#72e5c8")
panel(718, "IMU timestamps +10 ms", lag, f"{lag_rmse:.1f}", 40, 10, "#ffbf72")
svg += ['<text x="36" y="417" font-size="16" fill="#b9d6d5">Time from the middle column (ms)  ·  The two corrected panels use a 10× finer vertical scale.</text>', '</g></svg>']
if len(sys.argv) != 2:
    raise SystemExit("Usage: python3 examples/plot_wall.py OUTPUT.svg < sweep.csv")
# Write only after validating the full scan.
with Path(sys.argv[1]).open("x", encoding="utf-8") as f:
    f.write("\n".join(svg) + "\n")
