"""Check free, unobserved and re-observed voxels on the real M20 GridMap."""

import os
import signal
import struct
import subprocess
import tempfile
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


def main():
    exe = Path(get_package_prefix("scan_planner")) / "lib/scan_planner/scan_planner_node"
    config = Path(get_package_share_directory("scan_planner")) / "config"
    ns = f"/memory_test_{os.getpid()}"
    command = [str(exe), "--ros-args",
               "--params-file", str(config / "planner.yaml"),
               "--params-file", str(config / "planner_m20.yaml")]
    for topic in ["cloud", "sensor_pose", "body_pose", "initial_path", "planning/bspline",
                  "grid_map/occupancy", "planning/go2_execution_frozen"]:
        command += ["-r", f"{topic}:={ns}/{topic}"]
    rclpy.init()
    node = rclpy.create_node("memory_test", namespace=ns)
    pose = node.create_publisher(Odometry, "sensor_pose", 1)
    laser = node.create_publisher(PointCloud2, "cloud", 1)
    odom = Odometry()
    odom.pose.pose.position.x = odom.pose.pose.position.y = odom.pose.pose.position.z = 0.025
    odom.pose.pose.orientation.w = 1.
    msg = PointCloud2(height=1, width=1, point_step=12, row_step=12, is_dense=True)
    msg.header.frame_id = "base_link"
    msg.fields = [PointField(name=c, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, c in enumerate("xyz")]
    seen = []
    start = time.monotonic()

    def observe(grid):
        xy = [struct.unpack_from("<ff", grid.data, i * grid.point_step) for i in range(grid.width)]
        front = any(abs(x - 1.025) < .01 for x, _ in xy)
        side = any(abs(y - 1.025) < .01 for _, y in xy)
        rear = any(abs(x + .975) < .01 for x, _ in xy)
        seen.append((time.monotonic() - start, front, side, rear))

    sub = node.create_subscription(PointCloud2, "grid_map/occupancy", observe, qos_profile_sensor_data)
    with tempfile.TemporaryFile() as log:
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            end = time.monotonic() + 5.
            while not (laser.get_subscription_count() and pose.get_subscription_count() and sub.get_publisher_count()):
                if proc.poll() is not None or time.monotonic() > end:
                    raise RuntimeError("GridMap topic discovery failed")
                rclpy.spin_once(node, timeout_sec=.02)
            for _ in range(6):
                pose.publish(odom)
                time.sleep(.05)
            start = time.monotonic()
            seen.clear()
            for i in range(65):
                pose.publish(odom)
                msg.header.stamp = node.get_clock().now().to_msg()
                # Only the front has continuous free evidence. The side leaves the
                # FOV for 5.7 s. A second rear hit at 1.2 s refreshes its hold.
                points = [(1. if i == 0 else 2., 0., 0.),
                          (-1. if i in (0, 12) else -2., 0., 0.)]
                if i == 0 or i >= 57:
                    points.append((0., 1. if i == 0 else 2., 0.))
                msg.width = len(points)
                msg.row_step = msg.width * msg.point_step
                msg.data = b"".join(struct.pack("<fff", *pt) for pt in points)
                laser.publish(msg)
                while time.monotonic() < start + .1*(i+1):
                    rclpy.spin_once(node, timeout_sec=.01)
            last = []
            for index, name, earliest, latest in [(1, "front", 4., 4.6), (2, "blind side", 5.7, 6.3),
                                                  (3, "rear", 5.2, 5.9)]:
                positive = [frame[0] for frame in seen if frame[index]]
                if not positive or not earliest - .06 <= max(positive) < latest or seen[-1][index]:
                    raise RuntimeError(f"{name} unexpected occupied times {positive}")
                if any(not frame[index] and .3 < frame[0] < earliest - .01 for frame in seen):
                    raise RuntimeError(f"{name} disappeared before hold and clearing evidence")
                last.append(f"{name} {max(positive):.2f}s")
            print("GridMap last occupied, then cleared: " + ", ".join(last))
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
