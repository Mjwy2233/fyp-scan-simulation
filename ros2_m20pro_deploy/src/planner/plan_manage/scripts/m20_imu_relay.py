#!/usr/bin/env python3
"""山猫 M20 Pro 跨版本 DDS IMU 轻量转发节点 (/IMU -> /m20/imu)。

Lightweight FastDDS -> local RTPS IMU relay for DeepRobotics Lynx M20 Pro GOS.

为什么需要本节点 / Why this node exists (verified on M20 Pro v1.4 GOS):
  - GOS 宿主机原厂 `rslidar` (DrDDS / FastDDS 2.14) 发布的 `/LIDAR/POINTS`
    在 Humble 容器内需使用 `rmw_cyclonedds_cpp` 才能无损接收 (~10 Hz, 26B XYZIRT)。
  - AOS (10.21.31.103) 发布的 `/IMU` (200 Hz) 在 DDS 发现报文中附带了 GOS 不可达的
    `10.21.33.103` 地址，导致 CycloneDDS 无法直收 `/IMU`，但 Humble `rmw_fastrtps_cpp`
    可稳定以 200 Hz 接收。
  - 因此本脚本在 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 环境下作为极轻量进程运行
    (仅约 60 KB/s)，将 `/IMU` 原样零修改转发到本机 `/m20/imu`，使运行在
    `rmw_cyclonedds_cpp` 下的 `Super-LIO` 可同时无损接收 `/LIDAR/POINTS` 与 `/m20/imu`
    (实测 200.044 Hz，抖动 0.27 ms)。

运行方式 / Usage:
  env -u FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION=rmw_fastrtps_cpp \\
    ros2 run scan_planner m20_imu_relay.py --input /IMU --output /m20/imu
"""

import argparse
import os
import signal
import sys
import time


def normalize_reliability(value):
    """Normalize reliability string to 'best_effort' or 'reliable'."""
    text = str(value or "best_effort").strip().lower()
    if text in ("reliable", "rel"):
        return "reliable"
    if text in ("best_effort", "best-effort", "be", "sensor_data"):
        return "best_effort"
    raise ValueError(f"Unsupported reliability '{value}'; expected 'best_effort' or 'reliable'")


def clamp_queue_depth(depth):
    """Clamp DDS QoS queue depth to a safe positive range."""
    val = int(depth)
    if val < 1:
        raise ValueError(f"Queue depth must be >= 1 (got {depth})")
    return min(val, 2000)


def build_qos_profile(depth=200, reliability="best_effort"):
    """Build a ROS 2 QoSProfile for publishing relayed IMU messages."""
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    rel = normalize_reliability(reliability)
    qdepth = clamp_queue_depth(depth)
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=qdepth,
        reliability=(
            ReliabilityPolicy.RELIABLE if rel == "reliable" else ReliabilityPolicy.BEST_EFFORT
        ),
    )


def run_relay(args, ros_argv):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    class M20ImuRelayNode(Node):
        def __init__(self):
            super().__init__("m20_imu_relay")
            in_topic = str(self.declare_parameter("input_topic", args.input).value)
            out_topic = str(self.declare_parameter("output_topic", args.output).value)
            qdepth = clamp_queue_depth(self.declare_parameter("queue_depth", args.depth).value)
            rel_name = normalize_reliability(
                self.declare_parameter("reliability", args.reliability).value
            )
            stats_period = float(
                self.declare_parameter("stats_period_sec", args.stats_period).value
            )

            self._in_topic = in_topic
            self._out_topic = out_topic
            self._count = 0
            self._last_stats_count = 0
            self._last_stats_mono = time.monotonic()

            pub_qos = build_qos_profile(depth=qdepth, reliability=rel_name)
            self._pub = self.create_publisher(Imu, out_topic, pub_qos)
            self._sub = self.create_subscription(
                Imu, in_topic, self._imu_cb, qos_profile_sensor_data
            )
            if stats_period > 0.0:
                self._timer = self.create_timer(stats_period, self._log_stats)

            rmw = os.environ.get("RMW_IMPLEMENTATION", "<default>")
            self.get_logger().info(
                f"M20 IMU relay active (RMW={rmw}): '{in_topic}' -> '{out_topic}' "
                f"(depth={qdepth}, reliability={rel_name})"
            )

        def _imu_cb(self, msg):
            # Zero-mutation passthrough: preserve exact hardware PTP stamp & base_link frame.
            self._pub.publish(msg)
            self._count += 1

        def _log_stats(self):
            now = time.monotonic()
            dt = max(1e-3, now - self._last_stats_mono)
            delta = self._count - self._last_stats_count
            rate = delta / dt
            self._last_stats_mono = now
            self._last_stats_count = self._count
            if delta == 0:
                self.get_logger().warning(
                    f"No IMU messages received on '{self._in_topic}' in the last {dt:.1f}s"
                )
            else:
                self.get_logger().info(
                    f"Relayed {delta} msgs ({rate:.1f} Hz) '{self._in_topic}' -> '{self._out_topic}'"
                )

    rclpy.init(args=ros_argv)
    node = M20ImuRelayNode()

    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(
        description="Relay M20 /IMU (FastDDS from AOS) to local /m20/imu for CycloneDDS consumers."
    )
    parser.add_argument("--input", default="/IMU", help="Source IMU topic (default: /IMU)")
    parser.add_argument(
        "--output", default="/m20/imu", help="Relayed local IMU topic (default: /m20/imu)"
    )
    parser.add_argument("--depth", type=int, default=200, help="Publisher QoS depth (default: 200)")
    parser.add_argument(
        "--reliability",
        default="best_effort",
        choices=("best_effort", "reliable"),
        help="Publisher QoS reliability (default: best_effort)",
    )
    parser.add_argument(
        "--stats-period",
        type=float,
        default=30.0,
        help="Rate log interval in seconds (0 disables periodic logs; default: 30.0)",
    )

    try:
        from rclpy.utilities import remove_ros_args

        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]

    args = parser.parse_args(cli_args)
    run_relay(args, sys.argv)


if __name__ == "__main__":
    main()
