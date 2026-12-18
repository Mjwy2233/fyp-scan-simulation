#!/usr/bin/env python3
"""山猫 M20 Pro 实地三阶段测试诊断脚本（底盘状态体检 + 规划/楼梯间自规划活检）。

Field-test diagnostic utility for DeepRobotics Lynx M20 Pro (Stages 1 / 2 / 3):
  1. `--mode chassis` (需在 rmw_fastrtps_cpp 下运行):
     核查 AOS `/MOTION_INFO` (频率、RL state=17、当前步态、实测机身高度 height)、
     `/HES_STATUS` (硬急停状态) 及 `/m20/bridge_status`（如桥接已启动）。
  2. `--mode plan` (在主栈 rmw_cyclonedds_cpp 下运行):
     核查 Step 1 实机空跑/闭环链路：`/lio/odom` 重定位稳定性与跳变、
     `/m20/lidar/points_filtered` (`base_link`) 频率与点数、`/planning/bspline` 实时重规划次数与 3D 跨度、
     `/cmd_vel` 与 `/cmd_vel_dryrun` 跨 RMW 输出，以及 `/m20/bridge_status` 楼梯间识别与限速状态。
"""

import argparse
import json
import math
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from twist_to_nav_cmd_bridge import (  # noqa: E402
    GAIT_NAMES,
    STATE_RL_CONTROL,
    _extract_motion_info_state_gait,
    _extract_motion_info_velocities,
)


def evaluate_chassis_gate(motion_info_count, motion_state, hard_estop, min_frames=3):
    """评估底盘控制前提门禁（纯函数，便于单元测试）。"""
    reasons = []
    if motion_info_count < min_frames:
        reasons.append(f"/MOTION_INFO 帧数不足 ({motion_info_count} < {min_frames})，检查 FastDDS 与 AOS 连接")
    if hard_estop:
        reasons.append("硬急停 /HES_STATUS 处于触发状态")
    if motion_state is None:
        reasons.append("未收到有效运动状态 (motion_state=None)")
    elif motion_state != STATE_RL_CONTROL:
        reasons.append(f"当前运动状态 state={motion_state} != RL(17)，请先用遥控器站立并切入导航模式+RL")
    return len(reasons) == 0, reasons


def evaluate_plan_gate(
    odom_count,
    max_odom_jump_m,
    cloud_count,
    cloud_frame,
    bspline_count,
    cmd_vel_count,
    require_bspline=False,
):
    """评估规划/重定位/感知链路健康度（纯函数，便于单元测试）。"""
    reasons = []
    if odom_count < 3:
        reasons.append(f"/lio/odom 未就绪 (frames={odom_count})，请确认 Super-LIO 已完成重定位收敛")
    if max_odom_jump_m is not None and max_odom_jump_m > 0.35:
        reasons.append(f"/lio/odom 出现单帧大跳变 ({max_odom_jump_m:.2f}m > 0.35m)")
    if cloud_count < 3:
        reasons.append(f"/m20/lidar/points_filtered 帧数不足 ({cloud_count})")
    elif cloud_frame != "base_link":
        reasons.append(f"过滤点云 frame_id='{cloud_frame}' != 'base_link'")
    if require_bspline and bspline_count < 1:
        reasons.append("未收到 /planning/bspline 规划轨迹（请确认已下发 /initial_path 且起点无碰）")
    if require_bspline and cmd_vel_count < 3:
        reasons.append(f"未收到控制器 /cmd_vel 输出 (frames={cmd_vel_count})")
    return len(reasons) == 0, reasons


def bridge_issues(status, age, dryrun_count):
    """Check the last bridge heartbeat seen from the planner's DDS domain."""
    if not isinstance(status, dict) or age > 1.25 or type(status.get("dryrun")) is not bool:
        return ["未收到有效且新鲜的 /m20/bridge_status，请检查跨 DDS 通信和桥接版本"]
    issues = []
    if status.get("guard_reason") != "":
        issues.append(f"速度保护未就绪 guard_reason={status.get('guard_reason', 'missing')}")
    if any(status.get(flag) for flag in ("hard_estop", "soft_estop", "editor_estop")):
        issues.append("急停仍处于激活状态")
    if status["dryrun"] and dryrun_count < 3:
        issues.append("空跑桥未收到足够的 /cmd_vel_dryrun 帧")
    if not status["dryrun"] and status.get("motion_state") != STATE_RL_CONTROL:
        issues.append("实车桥未确认 RL(17)")
    return issues


def _quat_to_yaw_deg(qx, qy, qz, qw):
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny, cosy))


def run_chassis_check(duration):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    try:
        from drdds.msg import MotionInfo, MotionState, StdMsgInt32
    except ImportError as exc:
        print(f"[ERROR] drdds package not available: {exc}", file=sys.stderr)
        return 2

    class ChassisProbe(Node):
        def __init__(self):
            super().__init__("m20_chassis_diag")
            self.motion_info_count = 0
            self.motion_state = None
            self.active_gait = None
            self.measured_vel = (0.0, 0.0, 0.0)
            self.measured_heights = []
            self.hes_count = 0
            self.hard_estop = None
            self.bridge_status = None

            self.create_subscription(MotionInfo, "/MOTION_INFO", self._on_info, qos_profile_sensor_data)
            self.create_subscription(MotionState, "/MOTION_STATE", self._on_state, qos_profile_sensor_data)
            self.create_subscription(StdMsgInt32, "/HES_STATUS", self._on_hes, qos_profile_sensor_data)
            self.create_subscription(String, "/m20/bridge_status", self._on_bridge, 10)

        def _on_info(self, msg):
            self.motion_info_count += 1
            st, gt = _extract_motion_info_state_gait(msg)
            if st is not None:
                self.motion_state = st
            if gt is not None and gt != 0:
                self.active_gait = gt
            vel = _extract_motion_info_velocities(msg)
            if vel is not None:
                self.measured_vel = vel
            data = getattr(msg, "data", None)
            h = getattr(data, "height", None) if data is not None else None
            if h is not None and math.isfinite(float(h)) and float(h) > 0.0:
                self.measured_heights.append(float(h))

        def _on_state(self, msg):
            data = getattr(msg, "data", None)
            if data is not None and hasattr(data, "state"):
                self.motion_state = int(data.state)

        def _on_hes(self, msg):
            self.hes_count += 1
            self.hard_estop = int(msg.data) != 0

        def _on_bridge(self, msg):
            try:
                self.bridge_status = json.loads(msg.data)
            except Exception:
                pass

    rclpy.init()
    node = ChassisProbe()
    t0 = time.monotonic()
    try:
        while rclpy.ok() and (time.monotonic() - t0) < duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    elapsed = max(1e-3, time.monotonic() - t0)

    info_hz = node.motion_info_count / elapsed
    mean_h = (
        sum(node.measured_heights) / len(node.measured_heights)
        if node.measured_heights
        else None
    )
    ok, reasons = evaluate_chassis_gate(
        node.motion_info_count, node.motion_state, node.hard_estop
    )

    if not node.hes_count:
        reasons.append("未收到 /HES_STATUS，硬急停状态未知，请现场核实")
        ok = False
    print("========== Lynx M20 Pro Chassis Pre-Flight Report (FastDDS) ==========")
    print(f"Duration          : {elapsed:.2f} s")
    print(f"/MOTION_INFO      : {info_hz:.2f} Hz (frames={node.motion_info_count}, expected ~20 Hz)")
    print(
        f"  motion_state    : {node.motion_state} "
        f"({'OK: RL_CONTROL(17)' if node.motion_state == STATE_RL_CONTROL else 'NOT RL(17)!'})"
    )
    print(
        f"  active_gait     : {GAIT_NAMES.get(node.active_gait, str(node.active_gait))}"
    )
    print(
        f"  measured_height : {f'{mean_h:.3f} m' if mean_h is not None else 'N/A'} "
        "(compare with body_height=0.50 m)"
    )
    print(
        f"  measured_vel    : vx={node.measured_vel[0]:+.3f}, vy={node.measured_vel[1]:+.3f}, "
        f"vyaw={node.measured_vel[2]:+.3f}"
    )
    print(
        f"/HES_STATUS       : frames={node.hes_count}, hard_estop={node.hard_estop}"
    )
    if node.bridge_status is not None:
        bs = node.bridge_status
        print(
            f"/m20/bridge_status: dryrun={bs.get('dryrun')}, gait_ok={bs.get('gait_confirmed')}, "
            f"in_stairwell={bs.get('in_stairwell')}, limits={bs.get('limits')}, cmd_out={bs.get('cmd_out')}"
        )
    if reasons:
        print("Issues:")
        for r in reasons:
            print(f"  [!] {r}")
    print(f"Chassis Gate      : {'PASSED (ready for navigation)' if ok else 'NOT READY'}")

    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


def _spline_publisher_visible(node):
    # Humble has graph discovery but no Subscription.get_publisher_count().
    # On either path the probe must still receive the actual spline to pass.
    reader_count = getattr(node.spline_sub, "get_publisher_count", None)
    if reader_count is not None:
        return reader_count() > 0
    return node.count_publishers("/planning/bspline") > 0


def run_plan_check(duration, require_bspline=False):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, String

    try:
        from scan_planner_msgs.msg import Bspline
    except ImportError:
        Bspline = None

    class PlanProbe(Node):
        def __init__(self):
            super().__init__("m20_plan_diag")
            self.odom_count = 0
            self.first_pose = None
            self.last_pose = None
            self.last_yaw_deg = 0.0
            self.max_jump_m = 0.0
            self.cloud_count = 0
            self.cloud_frame = ""
            self.cloud_pts = 0
            self.bspline_count = 0
            self.last_bspline_info = None
            self.cmd_count = 0
            self.last_cmd = (0.0, 0.0, 0.0)
            self.max_cmd = [0.0, 0.0, 0.0]
            self.dryrun_count = 0
            self.last_dryrun = (0.0, 0.0, 0.0)
            self.frozen = False
            self.frozen_hits = 0
            self.bridge_status = None
            self.bridge_received = 0.0

            self.create_subscription(Odometry, "/lio/odom", self._on_odom, qos_profile_sensor_data)
            self.create_subscription(PointCloud2, "/m20/lidar/points_filtered", self._on_cloud, 10)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
            self.create_subscription(Twist, "/cmd_vel_dryrun", self._on_dryrun, 20)
            self.create_subscription(Bool, "/planning/go2_execution_frozen", self._on_frozen, 10)
            self.create_subscription(String, "/m20/bridge_status", self._on_bridge, 10)
            self.spline_sub = None
            if Bspline is not None:
                self.spline_sub = self.create_subscription(Bspline, "/planning/bspline", self._on_bspline, 10)

        def _on_odom(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            cur = (float(p.x), float(p.y), float(p.z))
            if self.last_pose is not None:
                self.max_jump_m = max(self.max_jump_m, math.dist(self.last_pose, cur))
            else:
                self.first_pose = cur
            self.last_pose = cur
            self.last_yaw_deg = _quat_to_yaw_deg(q.x, q.y, q.z, q.w)
            self.odom_count += 1

        def _on_cloud(self, msg):
            self.cloud_count += 1
            self.cloud_frame = msg.header.frame_id
            self.cloud_pts = int(msg.width) * int(msg.height)

        def _on_bspline(self, msg):
            self.bspline_count += 1
            if msg.pos_pts:
                p0, p1 = msg.pos_pts[0], msg.pos_pts[-1]
                span_3d = math.dist((p0.x, p0.y, p0.z), (p1.x, p1.y, p1.z))
                dz = float(p1.z - p0.z)
                self.last_bspline_info = {
                    "traj_id": int(msg.traj_id),
                    "ctrl_pts": len(msg.pos_pts),
                    "span_3d_m": span_3d,
                    "dz_m": dz,
                    "end_xyz": (round(float(p1.x), 2), round(float(p1.y), 2), round(float(p1.z), 2)),
                }

        def _on_cmd(self, msg):
            self.cmd_count += 1
            v = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
            self.last_cmd = v
            for i in range(3):
                self.max_cmd[i] = max(self.max_cmd[i], abs(v[i]))

        def _on_dryrun(self, msg):
            self.dryrun_count += 1
            self.last_dryrun = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

        def _on_frozen(self, msg):
            self.frozen = bool(msg.data)
            if self.frozen:
                self.frozen_hits += 1

        def _on_bridge(self, msg):
            try:
                status = json.loads(msg.data)
                if isinstance(status, dict):
                    self.bridge_status = status
                    self.bridge_received = time.monotonic()
            except Exception:
                pass

    rclpy.init()
    node = PlanProbe()
    t0 = time.monotonic()
    announced = False
    matched_since = None
    try:
        while rclpy.ok() and (time.monotonic() - t0) < duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            # A one-shot spline may be lost if sent while DDS is discovering
            # the diagnostic reader. Announce the reader, never motion readiness.
            if require_bspline and not announced and node.spline_sub is not None:
                if not _spline_publisher_visible(node):
                    matched_since = None
                elif matched_since is None:
                    matched_since = time.monotonic()
                elif (time.monotonic() - matched_since >= .5 and node.odom_count
                      and node.cloud_count and node.cmd_count and node.bridge_status):
                    print("[SPLINE_LISTENER] 诊断节点已发现样条发布器，等待本次轨迹", flush=True)
                    announced = True
    except KeyboardInterrupt:
        pass
    elapsed = max(1e-3, time.monotonic() - t0)

    drift_m = (
        math.dist(node.first_pose, node.last_pose)
        if (node.first_pose is not None and node.last_pose is not None)
        else 0.0
    )
    ok, reasons = evaluate_plan_gate(
        odom_count=node.odom_count,
        max_odom_jump_m=node.max_jump_m,
        cloud_count=node.cloud_count,
        cloud_frame=node.cloud_frame,
        bspline_count=node.bspline_count,
        cmd_vel_count=node.cmd_count,
        require_bspline=require_bspline,
    )

    reasons.extend(bridge_issues(node.bridge_status, time.monotonic() - node.bridge_received,
                                 node.dryrun_count))
    if node.cloud_pts == 0:
        reasons.append("最近一帧过滤点云为空")
    ok = not reasons
    print("========== Lynx M20 Pro Live Planning & Stairwell Diag ==========")
    print(f"Duration             : {elapsed:.2f} s")
    print(
        f"/lio/odom            : {node.odom_count / elapsed:.2f} Hz (frames={node.odom_count}, "
        f"max_jump={node.max_jump_m:.3f}m, total_move={drift_m:.3f}m)"
    )
    if node.last_pose is not None:
        x, y, z = node.last_pose
        print(
            f"  latest body pose   : ({x:+.3f}, {y:+.3f}, {z:+.3f}) m  |  yaw={node.last_yaw_deg:+.1f} deg "
            f"(est ground z={z - 0.50:+.3f} m)"
        )
    print(
        f"/m20/lidar/points_filtered : {node.cloud_count / elapsed:.2f} Hz (frames={node.cloud_count}, "
        f"frame='{node.cloud_frame}', pts={node.cloud_pts})"
    )
    print(
        f"/planning/bspline    : {node.bspline_count / elapsed:.2f} Hz (replans={node.bspline_count}, "
        f"uturn_freeze_hits={node.frozen_hits})"
    )
    if node.last_bspline_info is not None:
        bi = node.last_bspline_info
        print(
            f"  latest traj        : id={bi['traj_id']}, ctrl_pts={bi['ctrl_pts']}, "
            f"span={bi['span_3d_m']:.2f}m, dz={bi['dz_m']:+.2f}m, local_end={bi['end_xyz']}"
        )
    print(
        f"/cmd_vel (controller): {node.cmd_count / elapsed:.1f} Hz | "
        f"last=({node.last_cmd[0]:+.2f}, {node.last_cmd[1]:+.2f}, {node.last_cmd[2]:+.2f}) | "
        f"max_abs=({node.max_cmd[0]:.2f}, {node.max_cmd[1]:.2f}, {node.max_cmd[2]:.2f})"
    )
    print(
        f"/cmd_vel_dryrun      : {node.dryrun_count / elapsed:.1f} Hz | "
        f"last=({node.last_dryrun[0]:+.2f}, {node.last_dryrun[1]:+.2f}, {node.last_dryrun[2]:+.2f})"
    )
    if node.bridge_status is not None:
        bs = node.bridge_status
        print(
            f"/m20/bridge_status   : dryrun={bs.get('dryrun')}, state={bs.get('motion_state')}, "
            f"gait={bs.get('active_gait_name')} (ok={bs.get('gait_confirmed')}), "
            f"in_stairwell={bs.get('in_stairwell')} ({bs.get('active_stairwell_zone_name') or '-'}), "
            f"zones={bs.get('stairwell_zone_count')}, limits={bs.get('limits')}, "
            f"guard={bs.get('guard_reason')!r}, cloud_age={bs.get('cloud_age_sec')}s, "
            f"odom_lag={bs.get('odom_stamp_lag_sec')}s, wait_new_path={bs.get('estop_wait_new_path')}"
        )
    else:
        print("/m20/bridge_status   : (not received over CycloneDDS yet; run check-chassis for FastDDS view)")
    if reasons:
        print("Issues:")
        for r in reasons:
            print(f"  [!] {r}")
    print(f"Planning Pipeline    : {'PASSED' if ok else 'NEEDS ATTENTION'}")

    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description="Lynx M20 Pro field-test diagnostic probe.")
    parser.add_argument("--mode", choices=("chassis", "plan"), required=True)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--require-bspline", action="store_true")
    try:
        from rclpy.utilities import remove_ros_args

        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]
    args = parser.parse_args(cli_args)

    if args.mode == "chassis":
        sys.exit(run_chassis_check(args.duration))
    sys.exit(run_plan_check(args.duration, require_bspline=args.require_bspline))


if __name__ == "__main__":
    main()
