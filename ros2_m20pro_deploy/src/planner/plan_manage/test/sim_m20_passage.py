"""Synthetic clear-opening tests. Run on an offline PC after sourcing ROS 2.
The editor produces the route unless --arc-radius selects a diagnostic reference.
No map points are cleared for passage.
"""

import argparse
import json
import math
import os
import re
from pathlib import Path
import tempfile
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
import yaml

from benchmark_m20_routes import editor


TURNS = ("corner", "chicane", "hairpin")


def scene(kind, width, phase, approach=2., departure=2., middle=1.5):
    """Return PCD, solid wall rectangles, ground start, goal XY and initial yaw."""
    h = width / 2
    far = 13. if kind == "long" else (approach + 2. if kind == "corner" else 4.)
    top = departure + 1. if kind == "corner" else 3.
    if kind in ("chicane", "hairpin"):
        if middle <= width and kind == "hairpin":
            raise ValueError("The inside divider must have positive thickness")
        far = approach + departure + 1.
        top = middle + phase + 2.
    x, y = np.meshgrid(np.arange(-1., far+.01, .075), np.arange(-2., top+.01, .075))
    floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.5)]
    start, end, yaw = (0., phase, -.5), (far-1., phase), 0.
    walls = [(-1., -2., far, phase-h), (-1., phase+h, far, 3.)]
    if kind in ("door", "diagonal"):
        walls = [(1.4, -2., 1.6, phase-h), (1.4, phase+h, 1.6, 3.)]
        if kind == "diagonal":
            start, end = (0., phase-.40, -.5), (3., phase+.40)
            yaw = math.atan2(.8, 3.)
    elif kind == "corner":
        walls = [(-1., -2., far, phase-h), (approach+h, phase-h, far, top),
                 (-1., phase+h, approach-h, top)]
        end = (approach, departure+phase)
    elif kind in ("chicane", "hairpin"):
        # Middle is measured between intersections of the corridor axes.
        upper = phase + middle
        left, right = approach-h, approach+h
        walls = [(-1., -2., far, phase-h), (-1., upper+h, far, top)]
        if kind == "chicane":
            walls += [(-1., phase+h, left, upper+h), (right, phase-h, far, upper-h)]
            end = (approach+departure, upper)
        else:
            walls += [(-1., phase+h, left, upper-h), (right, phase-h, far, upper+h)]
            end = (approach-departure, upper)
    elif kind == "offset":
        start = (0., phase+.10, -.5)
    elif kind == "yaw":
        yaw = math.radians(15.)
    elif kind not in ("straight", "long", "unseen", "cleared", "persistent"):
        raise ValueError(kind)
    blocks = []
    for x0, y0, x1, y1 in walls:
        floor = floor[~((floor[:, 0] >= x0) & (floor[:, 0] <= x1)
                        & (floor[:, 1] >= y0) & (floor[:, 1] <= y1))]
        for a, b, c, d in [(x0, y0, x1, y0), (x0, y1, x1, y1),
                           (x0, y0, x0, y1), (x1, y0, x1, y1)]:
            if (a == c and a in (-1., far)) or (b == d and b in (-2., top)):
                continue
            t, z = np.meshgrid(np.linspace(0., 1., math.ceil(math.hypot(c-a, d-b)/.05)+1),
                               np.arange(-.5, .81, .05))
            blocks.append(np.c_[a+(c-a)*t.ravel(), b+(d-b)*t.ravel(), z.ravel()])
    return np.vstack([floor, *blocks]).astype("<f4"), walls, start, end, yaw


def oriented_scene(kind, width, phase, degrees, right=False, approach=2., departure=2., offset=0., middle=1.5):
    """Rotate the map and route. Wall rectangles stay in the test scene's local frame."""
    points, walls, start, end, yaw = scene(kind, width, phase, approach, departure, middle)
    if right:
        points[:, 1] = 2*phase-points[:, 1]
        end = (end[0], 2*phase-end[1])
        walls = [(a, 2*phase-d, c, 2*phase-b) for a, b, c, d in walls]
    start = (start[0], start[1]+offset, start[2])
    if not degrees:
        return points, walls, start, end, yaw
    if kind in ("unseen", "cleared", "persistent"):
        raise ValueError("The crossing beam masks use the original map axes")
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    rotate = np.array([[c, s], [-s, c]])
    points[:, :2] = points[:, :2] @ rotate
    return (points, walls, (*(start[:2] @ rotate), start[2]), tuple(end @ rotate), yaw+angle)


def plan(points, start, end):
    floors = [dict(id="floor_1", z_floor=-.5, z_min=-1., z_max=1.)]
    cache = editor.PlanningCache(points)
    out = editor.plan_mode3_goal_route(points, start, end, -1., 1., flat_lock_goal_z=-.5,
                                       floors=floors, cache=cache)
    if not out["ok"]:
        return [], out["error"]
    path = out["waypoints"]
    if not out["validation"]["passed"]:
        return [], "; ".join(out["validation"]["errors"])
    return path, editor.execution_route_error(cache, path)


def separation(x, y, yaw, wall, length=.49, width=.33):
    """Separating axis test. Positive is a lower bound on the box/wall gap."""
    x0, y0, x1, y1 = wall
    a, b = (x1-x0)/2, (y1-y0)/2
    dx, dy = x-(x0+x1)/2, y-(y0+y1)/2
    c, s = math.cos(yaw), math.sin(yaw)
    return max(abs(dx)-a-length*abs(c)-width*abs(s), abs(dy)-b-length*abs(s)-width*abs(c),
               abs(c*dx+s*dy)-length-a*abs(c)-b*abs(s), abs(c*dy-s*dx)-width-b*abs(c)-a*abs(s))


def crossing(crop, kind, phase):
    """A short transverse obstruction 0.85 m ahead, then either rays or a blind sector."""
    frames = []

    def inject(env, x, y, z, yaw, **kwargs):
        pts = crop(env, x, y, z, yaw, **kwargs)
        if x < .85 and not frames:
            return pts
        frames.append(x)
        c, s = math.cos(yaw), math.sin(yaw)
        # No through-returns in the forward sector, including after departure.
        pts = pts[(pts[:, 0] <= 0.) | (np.abs(pts[:, 1]) > .48*pts[:, 0])]
        if len(frames) <= 5 or kind == "persistent":
            dy, dz = np.meshgrid(np.arange(-.08, .081, .04), np.arange(-.10, .101, .05))
            dx = 1.75-x
        elif kind == "cleared" and len(frames) > 55:
            # A real, visible background plane returns after the occlusion.
            dy, dz = np.meshgrid(np.arange(-.47, .48, .05), np.arange(-.48, .81, .05))
            dx = 4.-x
        else:
            return pts
        dy = dy.ravel()+phase-y
        return np.vstack((pts, np.c_[c*dx+s*dy, -s*dx+c*dy, dz.ravel()-z].astype(np.float32)))

    return inject


def corner_reference(phase, radius):
    """Quarter-circle control for comparing against the default editor route."""
    return ([[0., phase, -.5], [(2.-radius)/2, phase, -.5]]
            + [[2.-radius+radius*math.sin(t), phase+radius-radius*math.cos(t), -.5]
               for t in np.linspace(0., math.pi/2, 8)]
            + [[2., 1.+phase+radius/2, -.5], [2., 2.+phase, -.5]])


def splice_stats(directory):
    log = (directory/"sim_mode3_controller.log").read_text(errors="replace")
    joins = [(float(dp), float(dv)) for dp, dv in re.findall(r"Splice dp=([0-9.]+) dv=([0-9.]+)", log)]
    return dict(joins=len(joins), max_dp=max((x for x, _ in joins), default=None),
                max_dv=max((v for _, v in joins), default=None))


def joined(result):
    """Observed splice bounds for nominal tests, not for emergency reanchoring."""
    return result["joins"] > 0 and result["max_dp"] <= .06 and result["max_dv"] <= .12


def run(kind, width, phase, directory, degrees=0., arc_radius=None, *, right=False,
        approach=2., departure=2., offset=0., heading=0., block_exit=False, middle=1.5, middle_barrier=None):
    import sim_mode3_route as sim

    points, walls, start, end, yaw = oriented_scene(kind, width, phase, degrees, right, approach, departure, offset, middle)
    yaw += math.radians(heading)
    if arc_radius is not None:
        route = corner_reference(phase, arc_radius)
        error = editor.execution_route_error(editor.PlanningCache(points), route)
    else:
        route, error = plan(points, start, end)
    result = dict(case=kind, width=width, phase=phase, degrees=degrees, route=route, arc_radius=arc_radius)
    if kind in TURNS:
        result.update(right=right, approach=approach, departure=departure, offset=offset, heading=heading)
    if kind in ("hairpin", "chicane"):
        result["middle"] = middle
    if error:
        return dict(result, status="editor_veto", error=error)
    n = len(points)
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n")
    pcd, path = directory/"walls.pcd", directory/"route.yaml"
    pcd.write_bytes(header.encode() + points.tobytes())
    path.write_text(yaml.safe_dump(dict(waypoints=np.array(route).ravel().tolist())))
    args = SimpleNamespace(pcd=str(pcd), route=str(path), zones_json="", body_height=.5,
                           max_vx=.55, max_vy=.35, max_vyaw=.55, planning_horizon=2.4,
                           z_up=.1, max_time=max(24., 12.+3.5*(approach+departure)) if kind == "corner" else 16.,
                           with_bridge=True, clear_door_radius=0.)
    if kind in ("chicane", "hairpin"):
        args.max_time = 22.+4.*(approach+middle+departure)
    poses = []
    crop = sim.PcdEnvironment.crop_base_link_lidar
    obstructed = kind in ("unseen", "cleared", "persistent")
    triggered = []
    if block_exit:
        # A barrier absent from the prior map appears once the turn starts.
        # Report clearance against the entire solid barrier, not just returns.
        wall_y = phase + (-1. if right else 1.)
        walls.append((approach-width/2, wall_y, approach+width/2, wall_y))
        normal_crop = crop

        def barrier(env, x, y, z, angle, **kwargs):
            pts = normal_crop(env, x, y, z, angle, **kwargs)
            if x < approach-.55 and not triggered:
                return pts
            if not triggered:
                triggered.append(x)
            dx = np.arange(-width/2, width/2+.001, .025)+approach-x
            dy = wall_y-y
            c, s = math.cos(angle), math.sin(angle)
            hits = np.c_[c*dx+s*dy, -s*dx+c*dy, np.full_like(dx, -z)]
            return np.vstack((pts, hits.astype(np.float32)))
        crop = barrier
    if middle_barrier:
        # A temporary or persistent panel across the connector. Block returns
        # from beyond it during its presence, then restore the original scan.
        normal_crop = crop
        wall_y = phase + middle/2
        panel = (approach-width/2, wall_y, approach+width/2, wall_y)
        present = []
        clear = []

        def connector_panel(env, x, y, z, angle, **kwargs):
            pts = normal_crop(env, x, y, z, angle, **kwargs)
            if y < wall_y-.90 and not present:
                return pts
            if middle_barrier == "clear" and len(present) >= 12:
                if not clear:
                    clear.append(len(poses))
                return pts
            present.append(len(poses))
            c, s = math.cos(angle), math.sin(angle)
            dy = wall_y-y
            dx, dz = np.meshgrid(np.arange(-width/2, width/2+.001, .025)+approach-x,
                                 np.array([-.12, 0., .12])-z)
            hits = np.c_[c*dx.ravel()+s*dy, -s*dx.ravel()+c*dy, dz.ravel()]
            return np.vstack((pts[s*pts[:, 0]+c*pts[:, 1] < dy], hits.astype(np.float32)))
        crop = connector_panel
    if kind == "long":
        args.max_time = 42.
    if obstructed:
        if width != 1.:
            raise ValueError("The crossing and background plane are calibrated to a 1 m opening")
        args.max_time = 22.
        crop = crossing(crop, kind, phase)
    with patch.object(sim.PcdEnvironment, "crop_base_link_lidar", crop):
        summary, _, _, _, _ = sim.run_ros2_mode3_simulation(
            args, initial_yaw=yaw, observe_pose=lambda *p: poses.append(p), log_dir=directory)
    if kind in TURNS:
        result.update(splice_stats(directory))
        events = (directory/"sim_mode3_planner.log").read_text(errors="replace")
        result["bend_splines"] = events.count("M20 reference bend")
        result["splines"] = events.count("final_plan_success=1")
    if obstructed:
        events = (directory/"sim_mode3_planner.log").read_text(errors="replace")
        result["recheck"] = " REOBSERVING" in events
        result["max_x"] = round(max(p[1] for p in poses), 3)
        waiting = [p[1] for p in poses if 4.5 < p[0] < 8.]
        result["waiting_x"] = round(max(waiting), 3) if waiting else None
    if degrees:
        angle = math.radians(degrees)
        c, s = math.cos(angle), math.sin(angle)
        poses = [(t, c*x+s*y, -s*x+c*y, theta-angle) for t, x, y, theta in poses]
    gap = min(separation(x, y, angle, w) for _, x, y, angle in poses for w in walls)
    body = min(separation(x, y, angle, w, .41, .253) for _, x, y, angle in poses for w in walls)
    reached = summary["ok"] and gap > 0.
    if kind in ("chicane", "hairpin") and not middle_barrier:
        reached = reached and joined(result)
    if middle_barrier:
        result["middle_barrier"] = middle_barrier
        during = poses[present[0]:clear[0] if clear else None] if present else []
        panel_gap = min((separation(x, y, a, panel) for _, x, y, a in during), default=-1.)
        result["panel_mm"] = round(1000*panel_gap, 1)
        result["recheck"] = " REOBSERVING" in events
        result["expected"] = bool(panel_gap > 0 and gap > 0 and result["recheck"] and
                                  (reached and clear if middle_barrier == "clear"
                                   else summary["planner_status"] == "STALLED"))
    if block_exit:
        result["block_exit"] = True
        result["trigger"] = triggered[0] if triggered else None
        result["expected"] = bool(triggered and gap > 0 and summary["planner_status"] == "STALLED")
    if obstructed:
        # Verify safe behavior separately from whether the robot reached the goal.
        if kind == "cleared":
            result["expected"] = bool(result["recheck"] and reached and waiting and max(waiting) + .49 < 1.75)
        else:
            result["expected"] = (result["recheck"] and summary["planner_status"] == "STALLED"
                                  and result["max_x"] + .49 < 1.75 and gap > 0.)
    return dict(result, status=summary["done_reason"], ok=reached,
                planner=summary["planner_status"], guard_mm=round(1000*gap, 1),
                body_mm=round(1000*body, 1), held=summary["execution_hold_ticks"],
                final_error=summary["final_goal_err_3d_m"], seconds=summary["elapsed_sec"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("straight", "long", "door", "diagonal", "offset", "yaw", "corner",
                                         "unseen", "cleared", "persistent", "chicane", "hairpin"))
    parser.add_argument("width", type=float, nargs="+")
    parser.add_argument("--arc-radius", type=float,
                        help="Diagnostic only. Replace the editor's corner route by a known arc (meters)")
    parser.add_argument("--degrees", type=float, default=0., help="Rotate map and route together")
    parser.add_argument("--phase", type=float, default=.017)
    parser.add_argument("--check", action="store_true",
                        help="Fail if no arrival, or unexpected behavior in an obstruction case")
    parser.add_argument("--sweep", action="store_true", help="editor only, 10 grid alignments per width")
    parser.add_argument("--block-exit", action="store_true", help="Inject an unmapped exit barrier mid-turn")
    parser.add_argument("--middle-barrier", choices=("clear", "stay"), help="Panel between turns")
    parser.add_argument("--right", action="store_true", help="Mirror the corner across the approach")
    parser.add_argument("--approach", type=float, default=2.)
    parser.add_argument("--departure", type=float, default=2.)
    parser.add_argument("--middle", type=float, default=1.5, help="Separation of the two bend vertices, m")
    parser.add_argument("--offset", type=float, default=0., help="Initial lateral error in meters")
    parser.add_argument("--heading", type=float, default=0., help="Initial yaw error in degrees")
    args = parser.parse_args()
    if args.block_exit and (args.kind != "corner" or args.arc_radius is not None or args.degrees
                            or args.sweep or args.departure < 1.6):
        parser.error("An exit barrier requires a nonrotated editor corner with departure >= 1.6 m")
    if args.middle_barrier and (args.kind not in ("chicane", "hairpin") or args.right or args.degrees
                                or args.sweep or args.middle < 2.5):
        parser.error("Use an unrotated double bend and --middle >= 2.5 for a panel")
    custom = args.right or args.approach != 2. or args.departure != 2. or args.offset or args.heading
    if custom and (args.kind not in TURNS or args.arc_radius is not None):
        parser.error("Use corner variations only on the editor's corner route")
    if not (1. <= args.approach <= 6. and 1. <= args.departure <= 6. and
            abs(args.offset) < .25 and abs(args.heading) <= 30.):
        parser.error("Check corner dimensions and initial errors")
    if args.arc_radius is not None and (args.kind != "corner" or args.sweep or args.degrees
                                        or not .2 <= args.arc_radius <= 1.5):
        parser.error("Use --arc-radius 0.2..1.5 only for the unrotated corner without --sweep")
    if not math.isfinite(args.degrees) or (args.degrees and args.kind in ("unseen", "cleared", "persistent")):
        parser.error("Rotation requires a finite angle and a static scene")
    os.environ.update(ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    os.environ.setdefault("ROS_DOMAIN_ID", "181")
    for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE",
                "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    for width in args.width:
        if not (.5 <= width <= 2. and 0 <= args.phase < .10):
            parser.error("Use widths 0.5..2 m and phase in [0, 0.1)")
        if args.kind in ("chicane", "hairpin") and not (
                .3 <= args.middle <= 6. and (args.kind != "hairpin" or args.departure <= args.approach) and
                (args.kind != "hairpin" or args.middle > width)):
            parser.error("Check middle length, arm lengths and divider thickness")
        if args.sweep:
            passed = 0
            for i in range(10):
                data, _, start, end, _ = oriented_scene(
                    args.kind, width, .002+i*.01, args.degrees, args.right, args.approach, args.departure, args.offset,
                    args.middle)
                path, error = plan(data, start, end)
                passed += bool(path) and not error
            print(f"{args.kind} {width:.2f} m: {passed}/10")
            if args.check and passed != 10:
                raise SystemExit(1)
        else:
            with tempfile.TemporaryDirectory() as root:
                result = run(args.kind, width, args.phase, Path(root), args.degrees, args.arc_radius,
                             right=args.right, approach=args.approach, departure=args.departure,
                             offset=args.offset, heading=args.heading, block_exit=args.block_exit, middle=args.middle,
                             middle_barrier=args.middle_barrier)
                print("RESULT", json.dumps(result, ensure_ascii=False), flush=True)
                if args.check and not result.get("expected", result.get("ok", False)):
                    raise SystemExit(1)


if __name__ == "__main__":
    main()
