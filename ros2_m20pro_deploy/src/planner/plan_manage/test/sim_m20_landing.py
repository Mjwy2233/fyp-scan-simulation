"""Offline switchback with two 3 m flights and a variable-depth landing."""
import argparse
import json
import math
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace

import numpy as np
import yaml

from sim_m20_passage import editor, joined, separation, splice_stats


def stair_scene(depth, width=1.4, steps=False, uneven=False):
    # Full height walls and solid divider, a 0.20 m well between flights.
    h = width / 2
    center = width + .20
    outer = center + h
    end = 4. + depth
    blocks = []

    def mesh(x0, x1, y0, y1):
        x, y = np.meshgrid(np.linspace(x0, x1, math.ceil((x1-x0)/.075)+1),
                           np.linspace(y0, y1, math.ceil((y1-y0)/.075)+1))
        return x.ravel(), y.ravel()

    def floor(x0, x1, y0, y1, z):
        x, y = mesh(x0, x1, y0, y1)
        blocks.append(np.c_[x, y, np.full_like(x, z)])

    for high in (False, True):
        floor(-2., 1., -h, outer, 3. if high else 0.)
        y0 = (center if high else 0.) - h
        if steps and not uneven:
            # Construct the faces explicitly. Rounding a sampled ramp at
            # half steps produces unintended 22.5 and 37.5 cm treads.
            for j in range(11):
                x0 = max(1., 1.+(j-.5)*.30)
                x1 = min(4., 1.+(j+.5)*.30)
                z = (3.-j*.15) if high else j*.15
                floor(x0, x1, y0, y0+width, z)
                if j:
                    y, dz = mesh(y0, y0+width, 0., .15)
                    blocks.append(np.c_[np.full_like(y, x0), y, z+dz if high else z-dz])
        else:
            x, y = mesh(1., 4., y0, y0+width)
            rise = .5*(x-1.)
            if uneven:
                rise = np.round(rise/.15)*.15
            blocks.append(np.c_[x, y, 3.-rise if high else rise])
    floor(4., end, -h, outer, 1.5)
    walls = [(-2., -h, end, -h), (-2., outer, end, outer), (end, -h, end, outer),
             (1., h, 4., center-h)]
    edges = walls[:3]+[(1., h, 4., h), (1., center-h, 4., center-h),
                       (4., h, 4., center-h), (1., h, 1., center-h)]
    for x0, y0, x1, y1 in edges:
        length = max(1., x1-x0, y1-y0)
        t, z = mesh(0., length, 0., 4.5)
        t /= length
        blocks.append(np.c_[x0+t*(x1-x0), y0+t*(y1-y0), z])
    zone = dict(id="landing", from_floor="floor_1", to_floor="floor_2",
                x_min=.8, x_max=end+.05, y_min=-h-.05, y_max=outer+.05,
                z_min=-.2, z_max=3.4, entry_lower=[1., 0., 0.], entry_upper=[1., center, 3.],
                voxel_size_m=.15, ref_height_m=.50, inflate_hard_m=.30, inflate_soft_m=.58)
    return np.vstack(blocks).astype("<f4"), walls, zone


def route_for(points, zone, down):
    floors = [dict(id=f"floor_{i+1}", z_floor=z, z_min=z-.3, z_max=z+1.6)
              for i, z in enumerate((0., 3.))]
    a, b = (-.6, 0., 0.), (-.6, zone["entry_upper"][1], 3.)
    if down:
        a, b = b, a
    cache = editor.PlanningCache(points)
    out = editor.plan_mode3_goal_route(points, a, b[:2], b[2]-.3, b[2]+1.6, flat_lock_goal_z=b[2],
                                       floors=floors, stairwell_zones=[zone], cache=cache)
    if not out["ok"]:
        return [], out["error"]
    path = out["waypoints"]
    if not out["validation"]["passed"]:
        return path, "; ".join(out["validation"]["errors"])
    return path, editor.execution_route_error(cache, path)


def contact_height(x, y, yaw, center, steps):
    """Mean tread elevation at four nominal contacts, independent of the route."""
    c, s = math.cos(yaw), math.sin(yaw)
    heights = []
    for fwd in (-.26, .26):
        for side in (-.19, .19):
            px, py = x+c*fwd-s*side, y+s*fwd+c*side
            ramp = .5 * min(3., max(0., px-1.))
            if steps:
                ramp = round(ramp/.15)*.15
            heights.append(3.-ramp if py > center/2 else ramp)
    return sum(heights)/4


def run(depth, width, steps, down, directory, contacts=False, uneven=False,
        up_vx=0., obstacle=None, height_bias=0., pitch=0., late=False):
    import sim_mode3_route as sim

    points, walls, zone = stair_scene(depth, width, steps, uneven)
    route, error = route_for(points, zone, down)
    result = dict(case="down" if down else "up", middle=depth, width=width, steps=steps, contacts=contacts,
                  uneven=uneven, route=route, up_vx=up_vx, obstacle=obstacle, height_bias=height_bias, pitch=pitch, late=late)
    if error:
        return dict(result, status="editor_veto", error=error)
    pcd, path, zones = directory/"stair.pcd", directory/"route.yaml", directory/"zones.json"
    n = len(points)
    pcd.write_bytes(("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                     f"WIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n").encode()+points.tobytes())
    path.write_text(yaml.safe_dump(dict(waypoints=np.array(route).ravel().tolist())))
    zones.write_text(json.dumps(dict(stairwell_zones=[zone])))
    args = SimpleNamespace(pcd=str(pcd), route=str(path), zones_json=str(zones), body_height=.5,
                           max_vx=.55, max_vy=.35, max_vyaw=.55, planning_horizon=2.4, z_up=.1,
                           max_time=95., with_bridge=True, clear_door_radius=0., stair_up_vx=up_vx)
    # Added only to the live scan. Do not alter the planning PCD, foot
    # elevation estimator or cached stair geometry.
    returns = None
    face = 2.90 if obstacle == "low" else 2.68
    if obstacle:
        half, tall = {"low": (.14, .12), "box": (.14, .18), "post": (.025, .58), "person": (.19, 1.65)}[obstacle]
        yy, zz = np.meshgrid(np.arange(-half, half+.001, .025), np.arange(.02, tall+.001, .02))
        returns = np.c_[np.full(yy.size, face), yy.ravel(), .90+zz.ravel()]
    def incline(x):
        # Nose up (negative ROS pitch), ramped over the first and last 45 cm.
        return math.radians(pitch)*(1 if down else -1)*max(0., min(1., (x-1.)/.45, (4.-x)/.45))

    poses = []
    ground = None
    if contacts:
        def ground(x, y, yaw):
            return contact_height(x, y, yaw, zone["entry_upper"][1], steps)

    summary, history, _, _, _ = sim.run_ros2_mode3_simulation(
        args, initial_yaw=0., observe_pose=lambda *p: poses.append(p), log_dir=directory,
        terrain_height=ground, height_bias=height_bias, terrain_pitch=incline,
        extra_returns=(lambda x: returns if not late or x >= 1.55 else None))
    gap = min(separation(x, y, angle, wall) for _, x, y, angle in poses for wall in walls)
    peak = max(p[1] for p in poses)
    crossing = [r for r in history if abs(r["y"]-zone["entry_upper"][1]/2) < .2]
    crossed = bool(crossing and all(r["x"] > 4. and abs(r["z"]-2.) < .18 for r in crossing))
    result.update(splice_stats(directory))
    speeds = [r["vx"] for r in history if 1. <= r["x"] < 4.]
    deck = [abs(r["vx"]) for r in history if r["x"] >= 4. and .20 < r["y"] < zone["entry_upper"][1]-.20]
    for key, upper in (("first", False), ("second", True)):
        leg = [r["vx"] for r in history if 1. <= r["x"] < 4.
               and (r["y"] > zone["entry_upper"][1]/2) == upper]
        result[key+"_vx"] = max(leg, default=0.)
        result[key+"_cruise"] = sum(v >= .69 for v in leg)
    result.update(peak_vx=max(speeds, default=0.), deck_vx=max(deck, default=0.),
                  cruise_samples=sum(v >= .69 for v in speeds))
    passed = summary["ok"] and gap > 0 and crossed and joined(result) and summary["stairwell_entries"] == 1
    if obstacle:
        panel = (face, -half, face, half)
        distance = min(separation(x, y, yaw, panel) for _, x, y, yaw in poses)
        result["obstacle_mm"] = round(distance*1000., 1)
        passed = (summary["planner_status"] in ("STALLED", "BLOCKED") and distance > 0 and gap > 0
                  and not crossed and peak < face)
    return dict(result, status=summary["done_reason"], planner=summary["planner_status"],
                ok=bool(passed),
                max_x=round(peak, 3), crossed=crossed, entries=summary["stairwell_entries"],
                guard_mm=round(gap*1000, 1), held=summary["execution_hold_ticks"],
                final_error=summary["final_goal_err_3d_m"], seconds=summary["elapsed_sec"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("depth", type=float)
    parser.add_argument("--width", type=float, default=1.4)
    parser.add_argument("--down", action="store_true")
    parser.add_argument("--steps", action="store_true")
    parser.add_argument("--uneven", action="store_true", help="Uneven sampled treads, for stress tests")
    parser.add_argument("--contacts", action="store_true", help="Independent four-contact height model")
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--up-vx", type=float, default=0., help="Straight ascent cruise request in m/s")
    parser.add_argument("--pitch", type=float, default=0., help="Body pitch magnitude on a flight (degrees)")
    parser.add_argument("--late", action="store_true", help="Obstacle becomes visible at x=1.55 m")
    parser.add_argument("--height-bias", type=float, default=0., help="Offset simulated body above terrain (m)")
    parser.add_argument("--obstacle", choices=("box", "post", "person", "low"), help="Live-only obstruction on first flight")
    args = parser.parse_args()
    if not 0. <= args.pitch <= 27. or (args.late and not args.obstacle):
        parser.error("Pitch must be 0..27 degrees, --late requires --obstacle")
    if args.obstacle and args.down:
        parser.error("Obstacle scene requires an ascent")
    if not ((args.up_vx == 0. or .15 <= args.up_vx <= .70) and abs(args.height_bias) <= .12):
        parser.error("Ascent speed must be 0 or 0.15..0.70 and body height offset within 12 cm")
    if args.uneven and (args.steps or args.contacts):
        parser.error("Use --uneven by itself, with the PCD height estimator")
    if not (0.8 <= args.depth <= 3. and 1. <= args.width <= 2.):
        parser.error("Expected depth 0.8..3 m, flight width 1..2 m")
    os.environ.update(ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    os.environ.setdefault("ROS_DOMAIN_ID", "181")
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE",
                "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    with tempfile.TemporaryDirectory() as root:
        result = run(args.depth, args.width, args.steps, args.down, Path(root), args.contacts, args.uneven,
                     args.up_vx, args.obstacle, args.height_bias, args.pitch, args.late)
    print("RESULT", json.dumps(result, ensure_ascii=False), flush=True)
    if args.check and not result.get("ok"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
