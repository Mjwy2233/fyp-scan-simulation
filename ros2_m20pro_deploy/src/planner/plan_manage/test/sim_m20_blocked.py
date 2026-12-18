"""Inject an unseen obstacle or a cloud outage during a straight dry run."""

import argparse
import math
import re
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from rclpy.publisher import Publisher
from sensor_msgs.msg import PointCloud2

from benchmark_m20_routes import DEPLOY, write_fixtures
import sim_mode3_route as sim


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["wall", "early", "low", "outage", "pole", "cleared"])
    case = parser.parse_args().case
    crop = sim.PcdEnvironment.crop_base_link_lidar
    trigger = []
    bypass = case == "pole"
    wall_x = 3.10 if bypass else (2.32 if case == "early" else 1.80)

    publish = Publisher.publish

    def drop_cloud(pub, msg):
        if case == "outage" and trigger and isinstance(msg, PointCloud2):
            return
        return publish(pub, msg)

    def inject(env, x, y, z, yaw, **kwargs):
        points = crop(env, x, y, z, yaw, **kwargs)
        if trigger and case in ("early", "cleared"):
            return points  # one frame only, at roughly 1.5 s time to collision
        if not trigger and x >= 1.0:
            trigger.append(x)
        if not trigger:
            return points
        if case == "outage":
            return points[:0]
        # Fixed obstacle in map coordinates, absent from the prior. Low
        # returns are below the planner's center-height inflation band.
        ys = np.arange(-.12, .12, .035) if bypass else np.arange(-2., 2., .04)
        dx, dy = wall_x-x, ys-y
        c, s = math.cos(yaw), math.sin(yaw)
        hits = np.column_stack((c*dx+s*dy, -s*dx+c*dy,
                                np.full_like(ys, (-0.22 if case in ("low", "cleared") else 0.) - z)))
        return np.vstack((points, hits.astype(np.float32)))

    with tempfile.TemporaryDirectory() as directory:
        write_fixtures(Path(directory))
        pcd = Path(directory) / "hall.pcd" if bypass else DEPLOY / "data/maps/building_sc_2.pcd"
        args = SimpleNamespace(pcd=str(pcd),
                               route=str(Path(directory) / ("pole.yaml" if bypass else "straight.yaml")), zones_json="",
                               body_height=0.5, max_vx=0.55, max_vy=0.35, max_vyaw=0.55,
                               planning_horizon=2.4, z_up=0.1, max_time=26. if bypass or case == "cleared" else 9., with_bridge=True,
                               clear_door_radius=0.)
        with patch.object(sim.PcdEnvironment, "crop_base_link_lidar", inject), patch.object(Publisher, "publish", drop_cloud):
            summary, history, *_ = sim.run_ros2_mode3_simulation(args)
    if case == "cleared":
        if not trigger or not summary["ok"] or summary["execution_hold_ticks"] < 30:
            sys.exit(f"Expected protective hold followed by recovery: {summary}")
        print(f"cleared: resumed, reached goal, hold ticks {summary['execution_hold_ticks']}")
        return
    if bypass:
        if not trigger or not summary["ok"]:
            sys.exit(f"Failed to return to original goal: {summary}")
        margin = []
        for h in history:
            # Signed separation of the pole from the yawed guard box.
            c, s = math.cos(h["yaw"]), math.sin(h["yaw"])
            dx, dy = wall_x-h["x"], np.arange(-.12, .121, .01)-h["y"]
            margin.append(np.max([np.abs(c*dx+s*dy)-.49, np.abs(-s*dx+c*dy)-.33], axis=0).min())
        if min(margin) <= 0.:
            sys.exit("Recorded footprint overlap")
        print(f"pole reached, minimum sampled box separation {min(margin):.3f} m, "
              f"goal error {summary['final_goal_err_3d_m']:.3f} m, hold ticks {summary['execution_hold_ticks']}")
        return
    if not trigger or summary["done_reason"] != "timeout":
        sys.exit(f"Test did not reach the intended stop scenario: {summary}")
    if case == "early":
        log = Path("/tmp/sim_mode3_planner.log").read_text()
        ttc = re.search(r"COLLISION_REPLAN ttc=([0-9.]+)", log)
        if not ttc or not 1.0 < float(ttc.group(1)) <= 2.0:
            sys.exit("Missing proactive collision replan within the 2 s window")
    xmax = max(h["x"] for h in history)
    print(f"{case} trigger x={trigger[0]:.3f}, maximum recorded x={xmax:.3f}, "
          f"final vx={history[-1]['vx']:.3f}, hold ticks={summary['execution_hold_ticks']}")
    if xmax + 0.49 >= wall_x or any(abs(h["vx"]) > .01 for h in history[-5:]):
        sys.exit("Failed to stop with the required margin")
    if case in ("low", "outage") and summary["execution_hold_ticks"] == 0:
        sys.exit("Bridge did not report a hold")


if __name__ == "__main__":
    main()
