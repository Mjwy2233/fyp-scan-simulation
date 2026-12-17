#!/usr/bin/env python3
"""Measure mapped grade along a surveyed level corridor. Does not change the PCD."""

import argparse
import json
import math

import numpy as np

from map_route_editor import load_pcd_points


def measure_grade(points, start, end, floor_z, half_width=0.55, band=0.65):
    direction = np.subtract(end, start)
    length = np.linalg.norm(direction)
    if not math.isfinite(length) or length < 3.0 or half_width <= 0 or band <= 0:
        raise ValueError("Choose a level stretch at least 3 m long and positive search widths")
    dx, dy = direction / length
    x, y, z = points.T
    x, y = x - start[0], y - start[1]
    s = dx*x + dy*y
    mask = ((s >= 0) & (s <= length) & (np.abs(dx*y-dy*x) <= half_width)
            & (np.abs(z-floor_z) <= band))
    s, z = s[mask], z[mask]
    bins = math.ceil(length / 0.5)
    samples = []
    for i in range(bins):
        local = (s >= i*length/bins) & (s < (i+1)*length/bins)
        if local.sum() >= 8:
            # Reject isolated low returns and vertical clutter in each section.
            floor = np.percentile(z[local], 20)
            support = local & (np.abs(z-floor) <= 0.055)
            if support.sum() >= 6:
                samples.append((np.median(s[support]), np.median(z[support])))
    if len(samples) < 0.75*bins or samples[-1][0]-samples[0][0] < length*0.70:
        raise ValueError("Insufficient floor support. Check the corridor, floor height and search band")
    distance, heights = np.asarray(samples, dtype=float).T
    i, j = np.triu_indices(len(distance), 1)
    slope = float(np.median((heights[j]-heights[i]) / (distance[j]-distance[i])))
    residual = heights - slope*distance
    return dict(length_m=round(float(length), 3), supported_bins=len(samples), total_bins=bins,
                slope_deg=round(math.degrees(math.atan(slope)), 3),
                fitted_dz_m=round(slope*length, 3),
                residual_p90_m=round(float(np.percentile(np.abs(residual-np.median(residual)), 90)), 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True)
    parser.add_argument("--start", nargs=2, type=float, required=True)
    parser.add_argument("--end", nargs=2, type=float, required=True)
    parser.add_argument("--floor-z", type=float, required=True)
    parser.add_argument("--half-width", type=float, default=0.55)
    parser.add_argument("--band", type=float, default=0.65)
    parser.add_argument("--max-abs-deg", type=float, help="Exit 1 above your surveyed tolerance")
    args = parser.parse_args()
    try:
        result = measure_grade(load_pcd_points(args.pcd), args.start, args.end,
                               args.floor_z, args.half_width, args.band)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2))
    return int(args.max_abs_deg is not None and abs(result["slope_deg"]) > args.max_abs_deg)


if __name__ == "__main__":
    raise SystemExit(main())
