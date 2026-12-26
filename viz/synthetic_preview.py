"""Render a deterministic synthetic PointCloud2 example without ROS or a bag."""
import argparse
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .extract_animated import read_points_from_msg


def synthetic_scan():
    """Build 16 padded rows of 64 XYZ slots. The first four rows have no returns."""
    angles = np.arange(64) * (2 * np.pi / 64)
    radii = np.linspace(2, 13, 12)[:, None]
    # A rectangular boundary clips the outer rings in the top-down view.
    x = np.clip(radii * np.cos(angles), -11, 9)
    y = np.clip(radii * np.sin(angles), -8, 11)
    xyz = np.zeros((16, 64, 3), dtype="<f4")
    xyz[4:, :, 0] = x
    xyz[4:, :, 1] = y
    fields = [SimpleNamespace(name=axis, offset=i * 4, datatype=7, count=1)
              for i, axis in enumerate("xyz")]
    return SimpleNamespace(
        width=64, height=16, point_step=12, row_step=64 * 12 + 8,
        fields=fields, is_bigendian=False,
        data=b"".join(row.tobytes() + bytes(8) for row in xyz),
    )


def panel(cx, points, label, color, radius):
    # Short strokes with round caps keep the SVG compact and fully vector.
    pixels = np.rint(points[:, :2] * [11, -11] + [cx, 223]).astype(int)
    dots = "".join(f"M{x},{y}h.01" for x, y in pixels)
    return f'''<g transform="translate({cx} 223)" stroke="#335261" fill="none">
  <circle r="55"/><circle r="110"/>
  <path d="M-160 0H160M0 -140V140"/>
</g>
<text x="{cx}" y="47" fill="{color}" font-size="24" font-weight="bold">{len(points)} {label}</text>
<path d="{dots}" stroke="{color}" stroke-width="{radius * 2}" stroke-linecap="round"/>
'''


def preview():
    scan = synthetic_scan()
    full = read_points_from_msg(scan)
    sample = read_points_from_msg(scan, max_points=128)
    if (len(full), len(sample)) != (768, 128):
        raise RuntimeError(f"Unexpected point counts: {len(full)} valid, {len(sample)} sampled")
    return f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 430" width="900" height="430">
<title>Synthetic PointCloud2 scan and repeatable sample</title>
<desc>Both views show the same synthetic scan from above. The first 256 slots are empty.</desc>
<rect width="900" height="430" fill="#10252f"/>
<path d="M450 34V362" stroke="#335261"/>
<g font-family="Arial, sans-serif" text-anchor="middle">
{panel(225, full, "valid points", "#70ded6", 2)}
{panel(675, sample, "sampled points", "#ffb45e", 3)}
<text x="450" y="400" fill="#d8e6ec" font-size="18">Synthetic scan · 1,024 slots · First 256 empty · Rings at 5 m and 10 m</text>
</g>
</svg>
'''


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Destination SVG path")
    args = parser.parse_args()
    args.output.write_text(preview(), encoding="utf-8")
    print(f"768 valid points, 128 sampled. Saved {args.output}")
