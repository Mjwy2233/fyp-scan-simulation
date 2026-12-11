#!/usr/bin/env python3
"""Mode 3 连续 3D 路线录制工具（山猫 M20 Pro 平地 + 楼梯统一方案）。

Interactive 3D reference-path recorder for SCAN-Planner Mode 3 (`reference_path_publisher.py`).

核心约定 (对应 §3.2 & C-16 ~ C-18):
  - 订阅 Super-LIO 定位里程计 (`/lio/odom` 或 `/lio/robo/odom`)；
  - 将机身位姿 `z` 统一减去 `--body-height`（仅减一次），换算为**地面/踏面高度**保存；
  - 规划器 `scan_planner_node` 收到 `/initial_path` 后会再统一加上同一个 `grid_map.body_height`；
  - 直接输出 `reference_path_publisher.py` 所需的 ROS 2 参数 YAML 格式
    (`frame_id`, `publish_delay_sec`, 扁平 `waypoints: [x0, y0, z0, ...]`)；
  - 支持平地锁高 (`f`) 确保平地段 z 严格恒定，支持 `--reverse-from` 一键生成反向路线 (2F->1F)。

运行方式 / Usage:
  # 交互式录制 1F -> 楼梯 -> 2F 路线:
  ros2 run scan_planner route_recorder.py \
    --odom /lio/odom --body-height 0.45 --frame-id world \
    --output /ws/data/routes/route_1f_2f.yaml

  # 一键生成反向路线 (2F -> 1F，供 S5 验收):
  ros2 run scan_planner route_recorder.py \
    --reverse-from /ws/data/routes/route_1f_2f.yaml \
    --output /ws/data/routes/route_2f_1f.yaml
"""

import argparse
import math
import os
import select
import signal
import sys
import termios
import tty
import yaml


def format_float(value):
    """格式化为始终含小数点的 YAML 浮点数，确保 ROS 2 按 DOUBLE_ARRAY 解析。"""
    val = float(value)
    if val == 0.0:
        return "0.0"
    text = f"{val:.4f}".rstrip("0")
    if text.endswith("."):
        text += "0"
    return "0.0" if text in ("", "-0.0") else text


def atomic_write(path, content):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(content)
    os.replace(tmp, path)


def body_pose_to_ground_point(x, y, z, body_height, flat_z=None):
    """将机身原点坐标 (x, y, z) 减去一次 body_height 换算为地面/踏面 3D 点。"""
    if not all(math.isfinite(float(v)) for v in (x, y, z, body_height)):
        return None
    gz = float(flat_z) if flat_z is not None else (float(z) - float(body_height))
    return (float(x), float(y), gz)


def build_reference_path_yaml(waypoints, frame_id="world", publish_delay_sec=0.5, body_height=0.45):
    """生成 reference_path_publisher.py 可直接加载的参数 YAML 文本。"""
    lines = [
        "# ==============================================================================",
        "# SCAN-Planner Mode 3 连续 3D 参考路径（地面/踏面高度）",
        f"# Recorded with body_height={format_float(body_height)} m (planner adds body_height once).",
        f"# Total waypoints: {len(waypoints)}",
        "# ==============================================================================",
        "",
        "reference_path_publisher:",
        "  ros__parameters:",
        f"    frame_id: {frame_id}",
        f"    publish_delay_sec: {format_float(publish_delay_sec)}",
        "    waypoints:",
    ]
    if not waypoints:
        lines.append("      []")
    else:
        for idx, (x, y, z) in enumerate(waypoints):
            prefix = "      [" if idx == 0 else "       "
            suffix = "]" if idx == len(waypoints) - 1 else ","
            lines.append(
                f"{prefix}{format_float(x)}, {format_float(y)}, {format_float(z)}{suffix}"
            )
    return "\n".join(lines) + "\n"


def reverse_route_file(src_path, dst_path):
    """读取已有 Mode 3 路线 YAML 并生成逆序路线文件（2F -> 1F）。"""
    with open(src_path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    params = data.get("reference_path_publisher", {}).get("ros__parameters", {})
    frame_id = str(params.get("frame_id", "world"))
    delay = float(params.get("publish_delay_sec", 0.5))
    raw = params.get("waypoints", [])
    if not raw or len(raw) < 6 or len(raw) % 3 != 0:
        raise ValueError(f"Invalid waypoints in {src_path}")
    pts = [
        (float(raw[i]), float(raw[i + 1]), float(raw[i + 2]))
        for i in range(0, len(raw), 3)
    ]
    pts.reverse()
    content = build_reference_path_yaml(pts, frame_id=frame_id, publish_delay_sec=delay)
    atomic_write(dst_path, content)
    return len(pts)


def run_interactive_recorder(args, ros_argv):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    class RouteRecorderNode(Node):
        def __init__(self):
            super().__init__("route_recorder")
            self.odom_topic = args.odom
            self.output_path = os.path.abspath(args.output)
            self.frame_id = args.frame_id
            self.body_height = float(args.body_height)
            self.publish_delay_sec = float(args.publish_delay_sec)
            self.auto_dist = float(args.auto_dist)
            self.latest_odom = None
            self.waypoints = []
            self.flat_z_lock = None
            self.create_subscription(
                Odometry, self.odom_topic, self._odom_cb, qos_profile_sensor_data
            )

        def _odom_cb(self, msg):
            self.latest_odom = msg
            if self.auto_dist > 0.0:
                pt = self._current_ground_point()
                if pt is None:
                    return
                if not self.waypoints:
                    self.waypoints.append(pt)
                    self.save(quiet=True)
                    self.get_logger().info(f"[AUTO] #1: {pt} (auto-saved)")
                else:
                    prev = self.waypoints[-1]
                    dist = math.dist(prev, pt)
                    if dist >= self.auto_dist:
                        self.waypoints.append(pt)
                        self.save(quiet=True)
                        self.get_logger().info(
                            f"[AUTO] #{len(self.waypoints)}: ({pt[0]:.3f}, {pt[1]:.3f}, {pt[2]:.3f}) "
                            f"[d={dist:.2f}m, dz={pt[2]-prev[2]:+.3f}m] (auto-saved)"
                        )

        def _current_ground_point(self):
            if self.latest_odom is None:
                return None
            p = self.latest_odom.pose.pose.position
            return body_pose_to_ground_point(
                p.x, p.y, p.z, self.body_height, flat_z=self.flat_z_lock
            )

        def add_point(self):
            pt = self._current_ground_point()
            if pt is None:
                self.get_logger().warning("No valid odometry received yet")
                return
            if self.waypoints:
                prev = self.waypoints[-1]
                d = math.dist(prev, pt)
                dz = pt[2] - prev[2]
                if d < 0.5:
                    self.get_logger().warning(
                        f"Point spacing {d:.2f}m < 0.50m (planner thins points < 0.5m, still keeping last)"
                    )
                self.get_logger().info(
                    f"Recorded #{len(self.waypoints)+1}: ({pt[0]:.3f}, {pt[1]:.3f}, {pt[2]:.3f}) "
                    f"[d={d:.2f}m, dz={dz:+.3f}m, flat_lock={self.flat_z_lock is not None}]"
                )
            else:
                self.get_logger().info(
                    f"Recorded #1 (start): ({pt[0]:.3f}, {pt[1]:.3f}, {pt[2]:.3f})"
                )
            self.waypoints.append(pt)
            # 每打一点立即原子落盘，彻底防止楼梯间 WiFi/SSH 闪断丢点
            self.save(quiet=True)

        def toggle_flat_lock(self):
            if self.flat_z_lock is not None:
                self.flat_z_lock = None
                self.get_logger().info("Flat-Z lock OFF (recording true stair/tread z)")
                return
            pt = self._current_ground_point()
            if pt is None:
                self.get_logger().warning("Cannot lock flat Z before receiving odometry")
                return
            self.flat_z_lock = pt[2]
            self.get_logger().info(f"Flat-Z lock ON at z={self.flat_z_lock:.3f} m")

        def list_points(self):
            if not self.waypoints:
                print("(no waypoints recorded yet)")
                return
            for i, pt in enumerate(self.waypoints):
                extra = ""
                if i > 0:
                    prev = self.waypoints[i - 1]
                    d = math.dist(prev, pt)
                    dz = pt[2] - prev[2]
                    dxy = math.hypot(pt[0] - prev[0], pt[1] - prev[1])
                    slope = math.degrees(math.atan2(abs(dz), max(1e-6, dxy)))
                    extra = f"  d={d:.2f}m dz={dz:+.3f}m slope={slope:.1f}deg"
                print(f"  {i+1:2d}: ({pt[0]:+.3f}, {pt[1]:+.3f}, {pt[2]:+.3f}){extra}")

        def save(self, quiet=False):
            content = build_reference_path_yaml(
                self.waypoints,
                frame_id=self.frame_id,
                publish_delay_sec=self.publish_delay_sec,
                body_height=self.body_height,
            )
            atomic_write(self.output_path, content)
            if not quiet:
                self.get_logger().info(f"Saved {len(self.waypoints)} point(s) to {self.output_path}")

        def run(self):
            # 收到 SIGHUP / SIGTERM（如楼梯间 SSH 断线）时确保最后状态落盘退出
            def _save_on_signal(_signum, _frame):
                raise KeyboardInterrupt()

            for sig_name in ("SIGHUP", "SIGTERM"):
                sig = getattr(signal, sig_name, None)
                if sig is not None:
                    signal.signal(sig, _save_on_signal)

            if not sys.stdin.isatty():
                if self.auto_dist > 0.0:
                    self.get_logger().info(
                        f"[Mode 3 Auto Route Recorder] headless auto_dist={self.auto_dist:.2f}m -> {self.output_path}"
                    )
                    try:
                        while rclpy.ok():
                            rclpy.spin_once(self, timeout_sec=0.1)
                    except KeyboardInterrupt:
                        pass
                    finally:
                        if self.waypoints:
                            self.save()
                    return
                raise RuntimeError("Interactive route recorder requires a TTY (or pass --auto-dist > 0)")

            print(
                f"[Mode 3 Route Recorder] odom={self.odom_topic} | body_height={self.body_height:.3f}m | "
                f"frame={self.frame_id} | auto_dist={self.auto_dist:.2f}m | out={self.output_path}"
            )
            print("Keys: Enter/Space/a=add (auto-saved), f=toggle flat-Z lock, u=undo, l=list, s=save, q=save+quit")
            settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            try:
                while rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.05)
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if not ready:
                        continue
                    key = sys.stdin.read(1).lower()
                    if key in ("\n", "\r", " ", "a"):
                        self.add_point()
                    elif key == "f":
                        self.toggle_flat_lock()
                    elif key == "u" and self.waypoints:
                        removed = self.waypoints.pop()
                        self.save(quiet=True)
                        self.get_logger().info(f"Undid point: {removed} (auto-saved)")
                    elif key == "l":
                        self.list_points()
                    elif key == "s":
                        self.save()
                    elif key in ("q", "\x03"):
                        self.save()
                        break
            except KeyboardInterrupt:
                if self.waypoints:
                    self.save()
            finally:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    rclpy.init(args=ros_argv)
    node = RouteRecorderNode()
    try:
        node.run()
    except (KeyboardInterrupt, RuntimeError) as err:
        node.get_logger().error(str(err))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(
        description="Record or reverse a continuous 3D ground-height route YAML for SCAN-Planner Mode 3."
    )
    parser.add_argument("--odom", default="/lio/odom", help="Odometry topic (default: /lio/odom)")
    parser.add_argument("--body-height", type=float, default=0.45,
                        help="M20 standing base_link height above ground (m), subtracted ONCE (default: 0.45)")
    parser.add_argument("--frame-id", default="world", help="Global frame ID (default: world)")
    parser.add_argument("--publish-delay-sec", type=float, default=0.5)
    parser.add_argument("--auto-dist", type=float, default=0.0,
                        help="Optional auto-record spacing in meters (0=manual keypress only)")
    parser.add_argument("--output", default=os.path.join(os.getcwd(), "route_1f_2f.yaml"),
                        help="Output Mode 3 route YAML path")
    parser.add_argument("--reverse-from", default="",
                        help="Generate a reversed (2F->1F) route YAML from an existing route file and exit")

    try:
        from rclpy.utilities import remove_ros_args
        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]

    args = parser.parse_args(cli_args)

    if args.reverse_from:
        count = reverse_route_file(args.reverse_from, args.output)
        print(f"[OK] Reversed {count} waypoints: {args.reverse_from} -> {args.output}")
        return

    run_interactive_recorder(args, sys.argv)


if __name__ == "__main__":
    main()
