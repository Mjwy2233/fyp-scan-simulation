#!/usr/bin/env python3
"""山猫 M20 Pro S1 上机数据面门禁自检脚本 (T1 Gate)。

S1 hardware data-plane gate checker for Lynx M20 Pro:
  - 核查 /LIDAR/POINTS 频率 (~10 Hz)、header.frame_id、PointCloud2 字段布局 (是否含 ring / timestamp)、
    逐点时间戳跨度、与本机时钟偏差以及落入 M20 base_link 机身包围盒内的自遮挡点数。
  - 核查 /IMU 频率 (~200 Hz)、重力加速度模长 (~9.81 m/s^2) 与时钟偏差。

运行方式 / Usage:
  ros2 run scan_planner m20_sensor_check.py --duration 5.0
"""

import argparse
import math
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, PointCloud2, PointField


DTYPE_MAP = {
    PointField.INT8: ("b", "INT8"),
    PointField.UINT8: ("B", "UINT8"),
    PointField.INT16: ("h", "INT16"),
    PointField.UINT16: ("H", "UINT16"),
    PointField.INT32: ("i", "INT32"),
    PointField.UINT32: ("I", "UINT32"),
    PointField.FLOAT32: ("f", "FLOAT32"),
    PointField.FLOAT64: ("d", "FLOAT64"),
}


class M20SensorCheckNode(Node):
    def __init__(self, lidar_topic, imu_topic, self_min, self_max):
        super().__init__("m20_sensor_check")
        self.lidar_topic = lidar_topic
        self.imu_topic = imu_topic
        self.self_min = self_min
        self.self_max = self_max

        self.lidar_count = 0
        self.imu_count = 0
        self.lidar_frame_id = None
        self.lidar_fields = None
        self.lidar_point_step = 0
        self.lidar_last_pts = 0
        self.lidar_self_pts = 0
        self.lidar_ts_span = None
        self.lidar_clock_diff = None
        self.imu_frame_id = None
        self.imu_clock_diff = None
        self.imu_acc_norms = []

        self.create_subscription(PointCloud2, lidar_topic, self._lidar_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, imu_topic, self._imu_cb, qos_profile_sensor_data)

    def _lidar_cb(self, msg):
        now_sec = time.time()
        msg_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.lidar_count += 1
        self.lidar_frame_id = msg.header.frame_id
        self.lidar_point_step = msg.point_step
        self.lidar_clock_diff = now_sec - msg_sec

        if self.lidar_fields is None:
            self.lidar_fields = [
                (f.name, f.offset, DTYPE_MAP.get(f.datatype, ("?", str(f.datatype)))[1], f.count)
                for f in msg.fields
            ]

        # 仅对第 1 帧和每 10 帧采样检查自遮挡点数与逐点时间戳跨度
        if self.lidar_count == 1 or self.lidar_count % 10 == 0:
            fields = {f.name: f for f in msg.fields}
            if all(k in fields for k in ("x", "y", "z")) and msg.point_step > 0:
                n = min(int(msg.width) * int(msg.height), len(msg.data) // msg.point_step)
                self.lidar_last_pts = n
                fx, fy, fz = fields["x"], fields["y"], fields["z"]
                fts = fields.get("timestamp") or fields.get("time") or fields.get("offset_time") or fields.get("t")
                cx = DTYPE_MAP.get(fx.datatype, (None, None))[0]
                cy = DTYPE_MAP.get(fy.datatype, (None, None))[0]
                cz = DTYPE_MAP.get(fz.datatype, (None, None))[0]
                ct = DTYPE_MAP.get(fts.datatype, (None, None))[0] if fts else None
                self_hits = 0
                min_t, max_t = math.inf, -math.inf
                for i in range(n):
                    base = i * msg.point_step
                    x = struct.unpack_from("<" + cx, msg.data, base + fx.offset)[0]
                    y = struct.unpack_from("<" + cy, msg.data, base + fy.offset)[0]
                    z = struct.unpack_from("<" + cz, msg.data, base + fz.offset)[0]
                    if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                        if (
                            self.self_min[0] <= x <= self.self_max[0]
                            and self.self_min[1] <= y <= self.self_max[1]
                            and self.self_min[2] <= z <= self.self_max[2]
                        ):
                            self_hits += 1
                    if fts and ct:
                        tv = struct.unpack_from("<" + ct, msg.data, base + fts.offset)[0]
                        if math.isfinite(tv) and tv != 0.0:
                            min_t = min(min_t, float(tv))
                            max_t = max(max_t, float(tv))
                self.lidar_self_pts = self_hits
                if math.isfinite(min_t) and math.isfinite(max_t):
                    self.lidar_ts_span = max_t - min_t

    def _imu_cb(self, msg):
        now_sec = time.time()
        msg_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.imu_count += 1
        self.imu_frame_id = msg.header.frame_id
        self.imu_clock_diff = now_sec - msg_sec
        a = msg.linear_acceleration
        norm = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        if math.isfinite(norm):
            self.imu_acc_norms.append(norm)


def main():
    parser = argparse.ArgumentParser(description="Lynx M20 Pro S1 sensor/data-plane gate checker.")
    parser.add_argument("--lidar", default="/LIDAR/POINTS")
    parser.add_argument("--imu", default="/IMU")
    parser.add_argument("--duration", type=float, default=5.0)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = M20SensorCheckNode(
        args.lidar, args.imu, self_min=(-0.46, -0.30, -0.38), self_max=(0.46, 0.30, 0.25)
    )
    t0 = time.monotonic()
    try:
        while rclpy.ok() and (time.monotonic() - t0) < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    elapsed = max(1e-3, time.monotonic() - t0)

    lidar_hz = node.lidar_count / elapsed
    imu_hz = node.imu_count / elapsed
    field_names = [f[0] for f in (node.lidar_fields or [])]
    has_ring = "ring" in field_names
    has_ts = any(k in field_names for k in ("timestamp", "time", "offset_time", "t"))

    print("========== Lynx M20 Pro S1 Sensor Gate Report ==========")
    print(f"Duration          : {elapsed:.2f} s")
    print(f"LiDAR topic       : {args.lidar}")
    print(f"  Rate            : {lidar_hz:.2f} Hz (expected ~10 Hz, frames={node.lidar_count})")
    print(f"  header.frame_id : {node.lidar_frame_id} (M20 points are in base_link; DO NOT apply TF!)")
    print(f"  point_step      : {node.lidar_point_step} B")
    print(f"  fields          : {node.lidar_fields}")
    print(f"  XYZIRT check    : ring={has_ring}, per-point ts={has_ts}, ts_span={node.lidar_ts_span}")
    print(f"  Self-box hits   : {node.lidar_self_pts} / {node.lidar_last_pts} pts inside M20 body box")
    print(f"  Clock offset    : {node.lidar_clock_diff if node.lidar_clock_diff is not None else 'N/A'} s")
    print(f"IMU topic         : {args.imu}")
    print(f"  Rate            : {imu_hz:.2f} Hz (expected ~200 Hz, frames={node.imu_count})")
    print(f"  header.frame_id : {node.imu_frame_id}")
    if node.imu_acc_norms:
        mean_g = sum(node.imu_acc_norms) / len(node.imu_acc_norms)
        print(f"  |acc| mean      : {mean_g:.4f} m/s^2 (expected ~9.81 when stationary)")
    print(f"  Clock offset    : {node.imu_clock_diff if node.imu_clock_diff is not None else 'N/A'} s")

    ok = (lidar_hz >= 5.0) and (imu_hz >= 100.0)
    print(f"Gate Status       : {'PASSED' if ok else 'FAILED (check multicast-relay.service / ROS_DOMAIN_ID=0 / FastDDS)'}")

    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
