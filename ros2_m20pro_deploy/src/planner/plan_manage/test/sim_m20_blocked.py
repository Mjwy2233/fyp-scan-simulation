"""Inject an unseen obstacle or a cloud outage during a straight dry run."""

import argparse
import math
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
    parser.add_argument("case", choices=["wall", "low", "outage"])
    case = parser.parse_args().case
    crop = sim.PcdEnvironment.crop_base_link_lidar
    trigger = []
    wall_x = 1.80

    publish = Publisher.publish

    def drop_cloud(pub, msg):
        if case == "outage" and trigger and isinstance(msg, PointCloud2):
            return
        return publish(pub, msg)

    def inject(env, x, y, z, yaw, **kwargs):
        points = crop(env, x, y, z, yaw, **kwargs)
        if not trigger and x >= 1.0:
            trigger.append(x)
        if not trigger:
            return points
        if case == "outage":
            return points[:0]
        # Fixed obstacle in map coordinates, absent from the prior. Low
        # returns are below the planner's center-height inflation band.
        ys = np.arange(-2., 2., .04)
        dx, dy = wall_x-x, ys-y
        c, s = math.cos(yaw), math.sin(yaw)
        hits = np.column_stack((c*dx+s*dy, -s*dx+c*dy,
                                np.full_like(ys, (-0.22 if case == "low" else 0.) - z)))
        return np.vstack((points, hits.astype(np.float32)))

    with tempfile.TemporaryDirectory() as directory:
        write_fixtures(Path(directory))
        args = SimpleNamespace(pcd=str(DEPLOY / "data/maps/building_sc_2.pcd"),
                               route=str(Path(directory) / "straight.yaml"), zones_json="",
                               body_height=0.5, max_vx=0.55, max_vy=0.35, max_vyaw=0.55,
                               planning_horizon=2.4, z_up=0.1, max_time=9., with_bridge=True,
                               clear_door_radius=0.)
        with patch.object(sim.PcdEnvironment, "crop_base_link_lidar", inject), patch.object(Publisher, "publish", drop_cloud):
            summary, history, *_ = sim.run_ros2_mode3_simulation(args)
    if not trigger or summary["done_reason"] != "timeout":
        sys.exit(f"Test did not reach the intended stop scenario: {summary}")
    xmax = max(h["x"] for h in history)
    print(f"{case} trigger x={trigger[0]:.3f}, maximum recorded x={xmax:.3f}, "
          f"final vx={history[-1]['vx']:.3f}, hold ticks={summary['execution_hold_ticks']}")
    if xmax + 0.49 >= wall_x or any(abs(h["vx"]) > .01 for h in history[-5:]):
        sys.exit("Failed to stop with the required margin")
    if case != "wall" and summary["execution_hold_ticks"] == 0:
        sys.exit("Bridge did not report a hold")


if __name__ == "__main__":
    main()
