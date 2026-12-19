"""Offline map/route preflight. Static PCD projections are not live LiDAR replays."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from map_route_editor import PlanningCache, execution_route_error
from m20_collision_guard import CollisionGuard
from m20_stair_terrain import build_flights, rotation_matrix
from sim_mode3_route import load_pcd_points, load_route_yaml, load_sidecar_zones


def probe(points, poses, zones):
    # Use only poses inside the surveyed stairwell, ascending over the
    # surrounding 1 second. No inference about what was actually visible.
    from scipy.spatial import cKDTree
    tree = cKDTree(points)
    samples = []
    speeds = [.15, .45, .70]
    for i in range(5, len(poses)-5):
        t, x, y, z, *q = poses[i]
        if not any(all(zone[dim+"_min"] <= v <= zone[dim+"_max"]
                       for dim, v in zip("xyz", (x, y, z))) for zone in zones):
            continue
        if poses[i+5, 3]-poses[i-5, 3] < .2:
            continue
        r = rotation_matrix(q)
        yaw = math.atan2(r[1, 0], r[0, 0])
        local = (points[tree.query_ball_point((x, y, z), 2.)] - (x, y, z)) @ r
        bx, by, bz = local.T
        body = (np.abs(bx) <= .46) & (np.abs(by) <= .30) & (bz >= -.38) & (bz <= .25)
        scan = local[~body & (np.sum(local**2, axis=1) >= .22**2)]
        if not len(scan):
            continue
        row = []
        for full_attitude in (False, True):
            g = CollisionGuard()
            g.update_pose((x, y, z), yaw, q if full_attitude else None, t)
            g.observe(scan, t, t, 0.)
            row.extend(g.check(t, (v, 0., 0.), (0., 0., 0.), True) == "obstacle" for v in speeds)
        samples.append(row)
    print("Static proxy only, no occlusion, no history, no terrain filtering")
    print("poses", len(samples), "vx", speeds)
    if samples:
        counts = np.sum(samples, axis=0)
        print("yaw-only", counts[:3].tolist(), "full attitude", counts[3:].tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True)
    parser.add_argument("--route", required=True)
    parser.add_argument("--zones")
    parser.add_argument("--body-height", type=float, default=.50)
    parser.add_argument("--check", action="store_true", help="Fail on prior veto or no supported ascent")
    parser.add_argument("--traj", help="Optional mapping CSV with t,x,y,z,qx,qy,qz,qw")
    args = parser.parse_args()
    points = load_pcd_points(args.pcd)
    route, frame = load_route_yaml(args.route)
    zones = load_sidecar_zones(args.pcd, str(Path(args.route).parent), args.zones)
    veto = execution_route_error(PlanningCache(points), route)
    if frame != "world":
        veto = f"expected world route, got {frame}"
    print("editor_corridor", veto or "PASS")
    flights = build_flights(points, route, zones, args.body_height)
    print(f"frame={frame} zones={len(zones)} supported_up_flights={len(flights)}")
    for f in flights:
        print(f"{f.zone_id} start={f.a.round(2).tolist()} run={f.length:.2f} grade={f.grade:.2f}")
    if args.traj:
        probe(points, np.loadtxt(args.traj, delimiter=",", skiprows=1), zones)
    if args.check and (veto or not flights):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
