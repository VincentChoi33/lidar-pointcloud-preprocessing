"""Check a native sweep against an analytic wall, then optionally draw the trace."""

import csv
import math
import sys
from pathlib import Path

SENSORS = ("Livox", "Velodyne", "Ouster")
FIELDS = ["sensor", "id", "raw_x_m", "x_m", "y_m", "z_m", "stamp_us"]


def measure(stream):
    reader = csv.DictReader(stream)
    if reader.fieldnames != FIELDS:
        raise ValueError("expected the native sweep_check CSV header")
    traces = {sensor: [] for sensor in SENSORS}
    for row in reader:
        sensor = row["sensor"]
        if sensor not in traces or None in row:
            raise ValueError("unknown sensor or extra fields")
        rows = traces[sensor]
        index = int(row["id"]) - 1
        if index != len(rows) or index >= 808:
            raise ValueError(f"{sensor} lost, reordered or repeated a return")
        ms, ring = divmod(index, 8)
        raw, x, y, z = (float(row[k]) for k in FIELDS[2:6])
        # The cart starts from rest. World x = 10 m, acceleration = 4 m/s^2.
        ideal_raw = 10 - 0.5 * 4 * (ms / 1000) ** 2
        target = 10 - 0.5 * 4 * 0.050**2
        if not (
            int(row["stamp_us"]) == 42_050_000
            and abs(raw - ideal_raw) < 1e-6
            and abs(x - target) < 1e-5
            and abs(y - (ring - 3.5) * 0.11) < 1e-6
            and abs(z - (ms - 50) * 0.003) < 1e-6
        ):
            raise ValueError(f"{sensor} return {index + 1} failed geometry or time")
        rows.append(((raw - target) * 1000, (x - target) * 1000))
    for sensor, rows in traces.items():
        if len(rows) != 808:
            raise ValueError(f"{sensor} expected 808 returns, got {len(rows)}")
    return traces


def rmse(values):
    return math.sqrt(math.fsum(v * v for v in values) / len(values))


def draw(traces):
    # Plot a column mean on a shared scale. All checks above use every point.
    raw, corrected = zip(*traces["Livox"])
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 940 332" role="img">',
        "<title>One translating scan in three time formats</title>",
        (
            "<desc>Over 100 ms, raw error falls from +5 to -15 mm. Deskew keeps "
            "the wall near zero across all 101 time columns.</desc>"
        ),
        '<rect width="940" height="332" rx="12" fill="#10272e"/>',
        '<g font-family="Arial,sans-serif" fill="#f9f6ec">',
        '<text x="30" y="41" font-size="25" font-weight="bold">A fixed wall, a moving sensor</text>',
        '<text x="30" y="71" font-size="17" fill="#bed8d7">Livox  ·  Signed error at the 50 ms reference pose (mm)</text>',
    ]
    for mm in (5, 0, -5, -10, -15):
        y = 110 + (5 - mm) * 7
        parts.extend(
            [
                f'<path d="M65 {y}h478" stroke="#41606a"/>',
                f'<text x="54" y="{y + 5}" font-size="15" text-anchor="end">{mm}</text>',
            ]
        )
    for ms in (0, 50, 100):
        x = 65 + ms * 4.78
        parts.extend(
            [
                f'<path d="M{x} 97v166" stroke="#41606a" stroke-dasharray="4 4"/>',
                f'<text x="{x}" y="281" font-size="15" text-anchor="middle">{ms} ms</text>',
            ]
        )
    for values, color in ((raw, "#ffad73"), (corrected, "#69dec8")):
        coords = " ".join(
            f"{65 + i * 4.78:.2f},{145 - 7 * math.fsum(values[8 * i : 8 * i + 8]) / 8:.1f}"
            for i in range(101)
        )
        parts.append(
            f'<polyline points="{coords}" stroke="{color}" stroke-width="3.5" fill="none"/>'
        )
    parts += [
        f'<text x="65" y="315" font-size="17" fill="#ffad73">Raw RMSE  {rmse(raw):.2f} mm</text>',
        '<text x="295" y="315" font-size="17" fill="#69dec8">Corrected RMSE  &lt;0.01 mm</text>',
        '<path d="M596 28V304" stroke="#41606a"/>',
        '<text x="628" y="45" font-size="19" font-weight="bold">Returns retained</text>',
        '<text x="628" y="73" font-size="16" fill="#bed8d7">IMU ends at the scan header.</text>',
    ]
    for i, (sensor, rows) in enumerate(traces.items()):
        y = 117 + i * 54
        parts.extend(
            [
                f'<text x="628" y="{y}" font-size="18">{sensor}</text>',
                f'<text x="905" y="{y}" text-anchor="end" font-size="19" fill="#69dec8">{len(rows)} / 808</text>',
                f'<path d="M628 {y + 15}h277" stroke="#41606a"/>',
            ]
        )
    parts += [
        '<text x="628" y="278" font-size="16">Synthetic  ·  101 columns × 8 rings</text>',
        '<text x="628" y="305" font-size="16" fill="#bed8d7">4 m/s² from rest  ·  200 Hz IMU</text>',
        "</g></svg>",
    ]
    return "\n".join(parts) + "\n"


def main():
    if len(sys.argv) > 2:
        raise ValueError("usage: check_sweep.py [new-output.svg] < sweep.csv")
    traces = measure(sys.stdin)
    print("100 ms synthetic wall | 200 Hz IMU | 50 ms reference at x = 9.995 m")
    for sensor, rows in traces.items():
        raw, fixed = zip(*rows)
        print(
            f"{sensor:9s} {len(rows)}/808 returns | RMSE {rmse(raw):.3f} -> {rmse(fixed):.5f} mm"
        )
    if len(sys.argv) == 2:
        with Path(sys.argv[1]).open("x", encoding="utf-8") as out:
            out.write(draw(traces))
        print(f"Saved {sys.argv[1]}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, TypeError, OSError, csv.Error) as error:
        sys.exit(f"Sweep check failed: {error}")
