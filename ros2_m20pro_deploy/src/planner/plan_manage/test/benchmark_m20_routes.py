"""Repeatable CPU-only editor timings and inputs for sim_mode3_route.py --with-bridge."""

import argparse
import json
from pathlib import Path
from statistics import median
import sys
import time

import numpy as np
import yaml

DEPLOY = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(DEPLOY / "src/planner/plan_manage/scripts"))
import map_route_editor as editor  # noqa: E402


def benchmark():
    points = editor.load_pcd_points(DEPLOY / "data/maps/building_sc_2.pcd")
    sidecar = json.loads((DEPLOY / "data/routes/building_sc_2.stairwell_zones.json").read_text())
    zones = sidecar["stairwell_zones"]
    started = time.perf_counter()
    cache = editor.PlanningCache(points)
    print(f"{len(points)} points, index and bounds {(time.perf_counter()-started)*1000:.2f} ms")
    cases = {
        "flat": [dict(floor_id="floor_1", points=[[x, 0., -.5] for x in range(6)])],
        "cached stairs": [dict(floor_id="floor_1", points=[zones[0]["entry_lower"]]),
                          dict(floor_id="floor_3", points=[zones[-1]["entry_upper"]])],
    }
    for name, legs in cases.items():
        times = []
        for _ in range(6):
            started = time.perf_counter()
            res = editor.plan_multifloor_connected_route(
                points, legs, sidecar["floors"], zones, cache=cache)
            times.append(1000 * (time.perf_counter()-started))
        if not res["ok"]:
            raise ValueError(res["error"])
        veto = editor.execution_route_error(cache, res["waypoints"])
        print(f"{name} first {times[0]:.2f} ms, warm median {median(times[1:]):.2f} ms, "
              f"map check {veto or 'passed'}")


def write_fixtures(out):
    out.mkdir(parents=True, exist_ok=True)
    x, y = np.meshgrid(np.arange(-2, 9, .08), np.arange(-2, 7, .08))
    floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.5)]
    x, z = np.meshgrid(np.arange(-2, 9, .06), np.arange(-.5, 1.3, .06))
    walls = [np.c_[x.ravel(), np.full(x.size, a), z.ravel()] for a in (-1.7, 6.5)]
    points = np.vstack([floor, *walls]).astype("<f4")
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n")
    (out / "hall.pcd").write_bytes(header.encode() + points.tobytes())
    cases = {
        "hall": [(x, 0., -.5) for x in range(5)] + [(4., y, -.5) for y in range(1, 5)],
        "straight": [(x, -.48, -.5 - .016*x) for x in range(5)],
    }
    for name, pts in cases.items():
        params = dict(frame_id="world", waypoints=np.array(pts).ravel().tolist())
        payload = {"reference_path_publisher": {"ros__parameters": params}}
        (out / (name + ".yaml")).write_text(yaml.safe_dump(payload))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, help="Write two ROS sim fixtures to this directory")
    args = parser.parse_args()
    benchmark()
    if args.fixtures:
        write_fixtures(args.fixtures)
