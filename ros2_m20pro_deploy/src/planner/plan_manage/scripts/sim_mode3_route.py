#!/usr/bin/env python3
"""山猫 M20 Pro Mode 3 真实规划器 + 质点运动学闭环仿真验证与 GIF 录制脚本。

Runs the ACTUAL C++ SCAN-Planner Mode 3 (`scan_planner_node`, `navi_mode=3`,
`planner_m20.yaml`) and ACTUAL C++ `closed_loop_controller` against a real
3D PCD map using a 3D point-mass M20 kinematic simulator with live local
base_link LiDAR cropping, then prints tracking/replanning metrics and renders
an animated multi-view GIF (and summary PNG).

Usage (WSL / Ubuntu ROS 2 Humble):
  source /opt/ros/humble/setup.bash
  source /path/to/SCAN-Planner-Ros2/install/setup.bash
  python3 src/planner/plan_manage/scripts/sim_mode3_route.py \
    --pcd /path/to/stair_new2_204719.pcd \
    --route /path/to/route_1f_3f.yaml \
    --output-gif /path/to/mode3_1f_3f_sim.gif
"""

import argparse
import json
import math
import os
import signal
import struct
import subprocess
import sys
import time

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from map_route_editor import load_pcd_points  # noqa: E402
from stairwell_planner import detect_floors_and_heights, find_active_stairwell_zone  # noqa: E402


# ==============================================================================
# 1. Uniform B-Spline (Cox-de Boor) Evaluator for /planning/bspline Logging
# ==============================================================================
def eval_bspline_curve(pos_pts, knots, order=3, num_samples=40):
    """Evaluate a ROS scan_planner_msgs/Bspline curve in 3D via Cox-de Boor."""
    ctrl = np.asarray(pos_pts, dtype=np.float64)
    u = np.asarray(knots, dtype=np.float64)
    n = len(ctrl)
    p = int(order)
    if n < p + 1 or len(u) < n + p + 1:
        return ctrl.copy()
    t0 = float(u[p])
    t1 = float(u[n])
    if t1 <= t0 + 1e-6:
        return ctrl.copy()

    ts = np.linspace(t0, t1 - 1e-6, num_samples)
    out = np.zeros((num_samples, 3), dtype=np.float64)
    for idx, t in enumerate(ts):
        # Find knot span k with u[k] <= t < u[k+1]
        k = int(np.searchsorted(u, t, side="right") - 1)
        k = max(p, min(n - 1, k))
        d = ctrl[k - p : k + 1].copy()
        for r in range(1, p + 1):
            for j in range(p, r - 1, -1):
                denom = u[j + 1 + k - r] - u[j + k - p]
                alpha = 0.0 if abs(denom) < 1e-9 else (t - u[j + k - p]) / denom
                d[j] = (1.0 - alpha) * d[j - 1] + alpha * d[j]
        out[idx] = d[p]
    return out


# ==============================================================================
# 2. Fast Spatial PCD Terrain & Local LiDAR Sampler
# ==============================================================================
class PcdEnvironment:
    """Voxel-downsampled PCD environment for fast 10 Hz local LiDAR & ground Z queries."""

    def __init__(self, pcd_path, ref_waypoints, voxel_res=0.10, clear_door_radius=0.0):
        raw_pts = load_pcd_points(pcd_path)
        if len(raw_pts) == 0:
            raise RuntimeError(f"Empty PCD map: {pcd_path}")
        self.raw_count = int(len(raw_pts))

        # Voxel downsample once to 0.10 m for fast 10 Hz cropping while preserving all stairs/rails
        keys = np.floor(raw_pts / voxel_res).astype(np.int32)
        _, uniq_idx = np.unique(keys, axis=0, return_index=True)
        pts = raw_pts[uniq_idx].astype(np.float32)

        # Optional door-leaf clearance around reference path (only if explicitly requested for old closed-door maps)
        self.cleared_points = 0
        if clear_door_radius > 0.0 and len(ref_waypoints) >= 2:
            # Clear thin obstacle clutter strictly inside cylinder along flat-floor doorway transitions
            ref_arr = np.asarray(ref_waypoints, dtype=np.float32)
            keep = np.ones(len(pts), dtype=bool)
            for i in range(len(ref_arr) - 1):
                p0, p1 = ref_arr[i], ref_arr[i + 1]
                # Only clear points above ground (+0.22..+1.25 m) within clear_door_radius of path segment
                seg = p1 - p0
                seg_len = float(np.linalg.norm(seg))
                if seg_len < 1e-3:
                    continue
                samples = max(2, int(math.ceil(seg_len / 0.15)))
                for s in np.linspace(0.0, 1.0, samples):
                    c = p0 + s * seg
                    dxy2 = (pts[:, 0] - c[0]) ** 2 + (pts[:, 1] - c[1]) ** 2
                    dz = pts[:, 2] - c[2]
                    hit = (dxy2 < clear_door_radius ** 2) & (dz >= 0.22) & (dz <= 1.25)
                    keep &= ~hit
            self.cleared_points = int((~keep).sum())
            pts = pts[keep]

        self.pts = pts
        self.floors, self.stories, _ = detect_floors_and_heights(pts)

        # Build dense reference polyline (every 0.10 m) for progress / tracking error & stair Z fallback
        dense = []
        ref_arr = np.asarray(ref_waypoints, dtype=np.float64)
        for i in range(len(ref_arr) - 1):
            p0, p1 = ref_arr[i], ref_arr[i + 1]
            dist = float(np.linalg.norm(p1 - p0))
            steps = max(1, int(math.ceil(dist / 0.10)))
            for k in range(steps):
                dense.append(p0 + (k / float(steps)) * (p1 - p0))
        dense.append(ref_arr[-1])
        self.ref_dense = np.asarray(dense, dtype=np.float64)

        diffs = np.diff(self.ref_dense, axis=0)
        seg_lens = np.linalg.norm(diffs, axis=1)
        self.ref_s = np.concatenate([[0.0], np.cumsum(seg_lens)])
        self.total_ref_len = float(self.ref_s[-1])

    def query_ground_z(self, x, y, prev_ground_z, ref_hint_z):
        """Estimate physical floor/stair tread height directly beneath M20's feet."""
        # Use a tight foot-contact radius (0.22 m) and 55th percentile so on 30 deg stairs
        # we sample the actual tread beneath the robot instead of lower steps behind it.
        dxy2 = (self.pts[:, 0] - x) ** 2 + (self.pts[:, 1] - y) ** 2
        m = (
            (dxy2 <= 0.22 ** 2)
            & (self.pts[:, 2] >= prev_ground_z - 0.28)
            & (self.pts[:, 2] <= prev_ground_z + 0.45)
        )
        local_z = self.pts[m, 2]
        if len(local_z) >= 4:
            pcd_z = float(np.percentile(local_z, 55))
            # Never sink far below the local 3D reference tread elevation on stairs
            blended = 0.55 * pcd_z + 0.45 * ref_hint_z
            return max(blended, ref_hint_z - 0.10)
        return float(ref_hint_z)

    def crop_base_link_lidar(self, x, y, z, yaw, max_range=6.5, z_half=2.8, pitch=0., extra=None):
        """Crop local 3D LiDAR points in M20 base_link frame (mirrors /m20/lidar/points_filtered)."""
        dx = self.pts[:, 0] - x
        dy = self.pts[:, 1] - y
        dz = self.pts[:, 2] - z
        m = (
            (dx * dx + dy * dy <= max_range * max_range)
            & (np.abs(dz) <= z_half)
        )
        if not np.any(m):
            return np.zeros((0, 3), dtype=np.float32)

        lx = dx[m]
        ly = dy[m]
        lz = dz[m]
        c = math.cos(yaw)
        s = math.sin(yaw)
        # World -> base_link rotation R^T
        bx = c * lx + s * ly
        by = -s * lx + c * ly
        bz = lz

        if extra is not None:
            ex, ey, ez = (extra - (x, y, z)).T
            visible = (ex*ex+ey*ey <= max_range**2) & (np.abs(ez) <= z_half)
            bx = np.r_[bx, (c*ex+s*ey)[visible]]
            by = np.r_[by, (-s*ex+c*ey)[visible]]
            bz = np.r_[bz, ez[visible]]
        if pitch:
            cp, sp = math.cos(pitch), math.sin(pitch)
            bx, bz = cp*bx-sp*bz, sp*bx+cp*bz

        # Exact m20_cloud_filter.yaml self-body box & min_range crop
        r2 = bx * bx + by * by + bz * bz
        in_body = (
            (bx >= -0.46) & (bx <= 0.46)
            & (by >= -0.30) & (by <= 0.30)
            & (bz >= -0.38) & (bz <= 0.25)
        )
        keep = (r2 >= 0.22 ** 2) & (~in_body)
        if not np.any(keep):
            return np.zeros((0, 3), dtype=np.float32)
        return np.column_stack((bx[keep], by[keep], bz[keep])).astype(np.float32)

    def nearest_ref_point(self, x, y, z_ground, progress_idx):
        """Find nearest point along dense reference polyline within a local progress window."""
        lo = max(0, progress_idx - 40)
        hi = min(len(self.ref_dense), progress_idx + 120)
        window = self.ref_dense[lo:hi]
        d = np.linalg.norm(window - np.array([x, y, z_ground]), axis=1)
        rel = int(np.argmin(d))
        best_idx = lo + rel
        return best_idx, self.ref_dense[best_idx], float(d[rel])


# ==============================================================================
# 3. Route YAML & Stairwell Zones Loader
# ==============================================================================
def load_route_yaml(route_path):
    with open(route_path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    params = (data.get("reference_path_publisher") or {}).get("ros__parameters") or {}
    flat = params.get("waypoints") or data.get("waypoints") or []
    if len(flat) < 6 or len(flat) % 3 != 0:
        raise ValueError(f"Invalid waypoints in {route_path}: expected >=2 3D points")
    wps = [
        [float(flat[i]), float(flat[i + 1]), float(flat[i + 2])]
        for i in range(0, len(flat), 3)
    ]
    frame_id = str(params.get("frame_id", "world"))
    return wps, frame_id


def load_sidecar_zones(pcd_path, routes_dir=None, zones_json=None):
    stem = os.path.splitext(os.path.basename(pcd_path))[0]
    candidates = []
    if zones_json:
        candidates.append(zones_json)
    if routes_dir:
        candidates.append(os.path.join(routes_dir, f"{stem}.stairwell_zones.json"))
    pcd_dir = os.path.dirname(os.path.abspath(pcd_path))
    candidates.append(os.path.join(pcd_dir, f"{stem}.stairwell_zones.json"))
    candidates.append(os.path.join(os.path.abspath(os.path.join(pcd_dir, "..", "..", "routes")), f"{stem}.stairwell_zones.json"))
    for path in candidates:
        if path and os.path.isfile(path):
            try:
                with open(path, "r", encoding="utf-8") as handle:
                    return json.load(handle).get("stairwell_zones", [])
            except Exception:
                pass
    return []


# ==============================================================================
# 4. Real ROS 2 Mode 3 Simulation Runner
# ==============================================================================
def run_ros2_mode3_simulation(args, *, initial_yaw=None, observe_pose=None, log_dir="/tmp", terrain_height=None,
                              extra_returns=None, height_bias=0., terrain_pitch=None):
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from scan_planner_msgs.msg import Bspline
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool

    waypoints, frame_id = load_route_yaml(args.route)
    routes_dir = os.path.dirname(os.path.abspath(args.route))
    zones = load_sidecar_zones(args.pcd, routes_dir=routes_dir, zones_json=args.zones_json)
    env = PcdEnvironment(args.pcd, waypoints, voxel_res=0.10, clear_door_radius=args.clear_door_radius)

    body_height = float(args.body_height)
    up_vx = float(getattr(args, "stair_up_vx", 0.))
    max_vx = max(float(args.max_vx), up_vx)
    max_vy = float(args.max_vy)
    max_vyaw = float(args.max_vyaw)
    max_sim_time = float(args.max_time) if args.max_time > 0 else max(110.0, env.total_ref_len / 0.18 + 30.0)

    # Locate config files inside SCAN-Planner-Ros2 (works both with and without --symlink-install)
    config_dir = ""
    try:
        from ament_index_python.packages import get_package_share_directory

        cand = os.path.join(get_package_share_directory("scan_planner"), "config")
        if os.path.isfile(os.path.join(cand, "planner.yaml")):
            config_dir = cand
    except Exception:
        pass
    if not config_dir:
        config_dir = os.path.join(os.path.abspath(os.path.join(SCRIPT_DIR, "..")), "config")
    planner_yaml = os.path.join(config_dir, "planner.yaml")
    planner_m20_yaml = os.path.join(config_dir, "planner_m20.yaml")
    controllers_yaml = os.path.join(config_dir, "controllers.yaml")

    # Isolated topic prefix so simulation never interferes with any other ROS 2 stack
    # Spawn the binaries directly. Killing a ros2 run wrapper leaves its
    # child on the next test's topics and can fake successful tracking.
    from ament_index_python.packages import get_package_prefix
    bindir = os.path.join(get_package_prefix("scan_planner"), "lib", "scan_planner")
    ns = f"/sim_m20_{os.getpid()}"
    odom_topic = f"{ns}/odom"
    cloud_topic = f"{ns}/cloud_filtered"
    path_topic = f"{ns}/initial_path"
    bspline_topic = f"{ns}/planning/bspline"
    frozen_topic = f"{ns}/planning/go2_execution_frozen"
    cmd_topic = f"{ns}/cmd_vel"
    output_topic = f"{ns}/dryrun" if args.with_bridge else cmd_topic

    # Launch REAL C++ scan_planner_node (Mode 3, planner_m20.yaml)
    planner_cmd = [
        os.path.join(bindir, "scan_planner_node"),
        "--ros-args",
        "--params-file", planner_yaml,
        "--params-file", planner_m20_yaml,
        "-p", "use_sim_time:=false",
        "-p", "fsm.navi_mode:=3",
        "-p", f"fsm.bend_yaw_limit:={max_vyaw}",
        "-p", f"grid_map.frame_id:={frame_id}",
        "-p", f"grid_map.body_height:={body_height}",
        "-p", f"grid_map.obstacles_inflation_z_up:={float(args.z_up)}",
        "-p", "grid_map.cloud_is_world:=false",
        "-p", "grid_map.need_extrinsic:=false",
        "-p", f"fsm.planning_horizon:={float(args.planning_horizon)}",
        "-p", f"manager.planning_horizon:={float(args.planning_horizon)}",
        "-p", f"manager.max_vel:={float(args.max_vx)}",
        "-p", f"fsm.stair_up_vx:={up_vx}",
        "-p", f"optimization.max_vel:={float(args.max_vx)}",
        "-r", f"body_pose:={odom_topic}",
        "-r", f"sensor_pose:={odom_topic}",
        "-r", f"cloud:={cloud_topic}",
        "-r", f"/m20/climb_ready:={ns}/climb_ready",
        "-r", f"initial_path:={path_topic}",
        "-r", f"planning/route_status:={ns}/route_status",
        "-r", f"planning/bspline:={bspline_topic}",
        "-r", f"planning/go2_execution_frozen:={frozen_topic}",
    ]

    # Launch REAL C++ closed_loop_controller (M20 stair limits)
    controller_cmd = [
        os.path.join(bindir, "closed_loop_controller"),
        "--ros-args",
        "--params-file", controllers_yaml,
        "-p", "use_sim_time:=false",
        "-p", f"max_vx:={max_vx}",
        "-p", f"max_vy:={max_vy}",
        "-p", f"max_vyaw:={max_vyaw}",
        "-p", "finish_dist:=0.10",
        "-p", "max_tracking_lag:=0.14",
        "-p", "m20_tracking:=true",
        "-p", f"stair_up_vx:={up_vx}",
        "-p", "heading_error_threshold:=0.35",
        "-p", "allow_reverse:=false",
        "-r", f"/m20/execution_hold:={ns}/execution_hold",
        "-r", f"body_pose:={odom_topic}",
        "-r", f"planning/bspline:={bspline_topic}",
        "-r", f"planning/go2_execution_frozen:={frozen_topic}",
        "-r", f"cmd_vel:={cmd_topic}",
    ]

    print(f"[SIM] PCD: {args.pcd} ({env.raw_count} raw -> {len(env.pts)} voxel pts, cleared={env.cleared_points})")
    print(f"[SIM] Route: {args.route} ({len(waypoints)} wps, {env.total_ref_len:.2f} m, z: {waypoints[0][2]:+.2f} -> {waypoints[-1][2]:+.2f} m)")
    print(f"[SIM] Launching REAL C++ scan_planner_node (Mode 3) + closed_loop_controller (vx<={max_vx}, vy<={max_vy}, vyaw<={max_vyaw})...")

    planner_log = open(os.path.join(log_dir, "sim_mode3_planner.log"), "w", encoding="utf-8")
    ctrl_log = open(os.path.join(log_dir, "sim_mode3_controller.log"), "w", encoding="utf-8")
    planner_proc = subprocess.Popen(planner_cmd, stdout=planner_log, stderr=subprocess.STDOUT)
    ctrl_proc = subprocess.Popen(controller_cmd, stdout=ctrl_log, stderr=subprocess.STDOUT)

    processes = [ctrl_proc, planner_proc]
    if args.with_bridge:
        # Feed the simulated chassis only from the dry-run output. Isolate
        # all hardware, editor and planner topics from any running stack.
        bridge = [os.path.join(bindir, "twist_to_nav_cmd_bridge.py"),
                  "--ros-args", "--params-file", os.path.join(config_dir, "nav_cmd_bridge.yaml"),
                  "-r", f"/planning/bspline:={bspline_topic}",
                  "-p", "dryrun:=true", "-p", f"cmd_vel_topic:={cmd_topic}",
                  "-p", f"dryrun_topic:={output_topic}", "-p", f"odom_topic:={odom_topic}",
                  "-p", f"cloud_topic:={cloud_topic}", "-p", f"max_vx:={float(args.max_vx)}",
                  "-p", f"stair_map_file:={args.pcd}", "-p", f"stair_map_frame:={frame_id}",
                  "-p", f"stair_body_height:={body_height}", "-p", f"stair_up_vx:={up_vx}",
                  "-p", f"max_vy:={max_vy}", "-p", f"max_vyaw:={max_vyaw}"]
        for topic in ("/initial_path", "/m20/climb_ready", "/m20/execution_hold", "/m20/stairwell_zones",
                      "/m20/bridge_status", "/m20/editor_estop", "/MOTION_STATE", "/MOTION_INFO",
                      "/HES_STATUS", "/NAV_CMD", "/GAIT"):
            bridge.extend(["-r", f"{topic}:={ns}/{topic.split('/')[-1]}"])
        processes.append(subprocess.Popen(bridge, stdout=ctrl_log, stderr=subprocess.STDOUT))

    rclpy.init()

    class PointMassM20SimNode(Node):
        def __init__(self):
            super().__init__("m20_point_mass_sim")
            self.odom_pub = self.create_publisher(Odometry, odom_topic, qos_profile_sensor_data)
            self.cloud_pub = self.create_publisher(PointCloud2, cloud_topic, 2)
            path_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.path_pub = self.create_publisher(Path, path_topic, path_qos)

            self.cmd_sub = self.create_subscription(Twist, output_topic, self._on_cmd, 1)
            from std_msgs.msg import String
            self.route_status = ""
            self.route_sub = self.create_subscription(String, f"{ns}/route_status", self._on_result, 10)
            self.hold_ticks = 0
            if args.with_bridge:
                self.hold_sub = self.create_subscription(Bool, f"{ns}/execution_hold", self._on_hold, 1)
                self.zone_pub = self.create_publisher(String, f"{ns}/stairwell_zones", path_qos)
                self.zone_pub.publish(String(data=json.dumps({"zones": zones})))
            self.bspline_sub = self.create_subscription(Bspline, bspline_topic, self._on_bspline, 10)
            self.frozen_sub = self.create_subscription(Bool, frozen_topic, self._on_frozen, 10)

            # Initialize point-mass M20 at first waypoint
            w0 = waypoints[0]
            w1 = waypoints[1]
            self.x = float(w0[0])
            self.y = float(w0[1])
            self.ground_z = float(w0[2])
            self.z = self.ground_z + body_height + height_bias
            self.yaw = (math.atan2(w1[1] - w0[1], w1[0] - w0[0])
                        if initial_yaw is None else float(initial_yaw))
            self.pitch = 0.0
            self.vx = 0.0
            self.vy = 0.0
            self.vyaw = 0.0
            self.cmd_vx = 0.0
            self.cmd_vy = 0.0
            self.cmd_vyaw = 0.0
            self.last_cmd_wall = 0.0
            self.frozen = False
            self.freeze_transitions = 0
            self.prev_frozen = False

            self.progress_idx = 0
            self.path_published = False
            self.start_wall = time.monotonic()
            self.last_step_wall = self.start_wall
            self.done = False
            self.done_reason = "running"

            # Recording buffers
            self.bspline_count = 0
            self.latest_bspline_pts = np.zeros((0, 3), dtype=np.float64)
            self.history = []  # sampled at ~5 Hz for GIF & metrics
            self.last_log_wall = 0.0
            self.last_print_wall = 0.0
            self.traveled_len = 0.0
            self.stall_start_wall = None
            self.last_progress_pos = (self.x, self.y, self.z)
            self.stairwell_entered_count = 0
            self.in_stairwell_now = False

            self.sim_timer = self.create_timer(0.01, self._step_physics)   # 100 Hz
            self.cloud_timer = self.create_timer(0.10, self._pub_lidar)    # 10 Hz

        def _on_result(self, msg):
            self.route_status = msg.data.split()[-1]

        def _on_cmd(self, msg):
            self.cmd_vx = max(-max_vx, min(max_vx, float(msg.linear.x)))
            self.cmd_vy = max(-max_vy, min(max_vy, float(msg.linear.y)))
            self.cmd_vyaw = max(-max_vyaw, min(max_vyaw, float(msg.angular.z)))
            self.last_cmd_wall = time.monotonic()

        def _on_bspline(self, msg):
            self.bspline_count += 1
            pts = [[p.x, p.y, p.z] for p in msg.pos_pts]
            self.latest_bspline_pts = eval_bspline_curve(pts, list(msg.knots), order=msg.order, num_samples=35)

        def _on_frozen(self, msg):
            self.frozen = bool(msg.data)
            if self.frozen and not self.prev_frozen:
                self.freeze_transitions += 1
            self.prev_frozen = self.frozen

        def _on_hold(self, msg):
            self.hold_ticks += int(msg.data and self.path_published)

        def _publish_initial_path(self):
            msg = Path()
            now_msg = self.get_clock().now().to_msg()
            msg.header.stamp = now_msg
            msg.header.frame_id = frame_id
            for wp in waypoints:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x = float(wp[0])
                ps.pose.position.y = float(wp[1])
                ps.pose.position.z = float(wp[2])
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            self.path_pub.publish(msg)
            self.path_published = True
            print(f"[SIM] Published /initial_path ({len(waypoints)} ground waypoints, Mode 3 adds +{body_height:.2f}m)")

        def _pub_lidar(self):
            extra = extra_returns(self.x) if callable(extra_returns) else extra_returns
            pts_bl = env.crop_base_link_lidar(self.x, self.y, self.z, self.yaw, max_range=6.5,
                                              z_half=2.8, pitch=self.pitch, extra=extra)
            msg = PointCloud2()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.height = 1
            msg.width = int(len(pts_bl))
            msg.fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            msg.is_bigendian = False
            msg.point_step = 12
            msg.row_step = 12 * msg.width
            msg.is_dense = True
            msg.data = pts_bl.tobytes()
            self.cloud_pub.publish(msg)

        def _step_physics(self):
            now_wall = time.monotonic()
            dt = min(0.05, max(0.001, now_wall - self.last_step_wall))
            self.last_step_wall = now_wall
            elapsed = now_wall - self.start_wall

            # A path is a one-shot request. The planner can be ready before
            # the dryrun bridge has discovered the path and spline topics.
            # Wait for both, plus the controller and the simulation monitor.
            if not self.path_published and elapsed >= 1.2:
                peers = 2 if args.with_bridge else 1
                if (self.path_pub.get_subscription_count() >= peers
                        and self.count_subscribers(bspline_topic) >= peers + 1
                        and (not args.with_bridge or now_wall - self.last_cmd_wall < .35)):
                    self._publish_initial_path()
                elif elapsed >= 6.0:
                    self.done = True
                    self.done_reason = "startup_timeout"
                    return

            # Watchdog: zero commands if controller hasn't published in 0.35s
            if now_wall - self.last_cmd_wall > 0.35:
                tgt_vx, tgt_vy, tgt_vyaw = 0.0, 0.0, 0.0
            else:
                tgt_vx, tgt_vy, tgt_vyaw = self.cmd_vx, self.cmd_vy, self.cmd_vyaw

            # First-order M20 RL chassis velocity lag (tau = 0.08 s)
            alpha = min(1.0, dt / 0.08)
            self.vx += alpha * (tgt_vx - self.vx)
            self.vy += alpha * (tgt_vy - self.vy)
            self.vyaw += alpha * (tgt_vyaw - self.vyaw)

            # Integrate planar motion
            c = math.cos(self.yaw)
            s = math.sin(self.yaw)
            vx_w = c * self.vx - s * self.vy
            vy_w = s * self.vx + c * self.vy
            old_x, old_y, old_z = self.x, self.y, self.z
            self.x += vx_w * dt
            self.y += vy_w * dt
            self.yaw = math.atan2(math.sin(self.yaw + self.vyaw * dt), math.cos(self.yaw + self.vyaw * dt))

            if observe_pose is not None:
                observe_pose(elapsed, self.x, self.y, self.yaw)

            # Update 3D terrain elevation from real PCD anchored to local reference progress
            self.progress_idx, ref_pt, ref_err_3d = env.nearest_ref_point(
                self.x, self.y, self.ground_z, self.progress_idx
            )
            target_gz = (terrain_height(self.x, self.y, self.yaw) if terrain_height is not None else
                         env.query_ground_z(self.x, self.y, self.ground_z, ref_pt[2]))
            # Smooth vertical step climbing (M20 max vertical climb speed ~0.35 m/s)
            dz_lim = 0.45 * dt
            self.ground_z += max(-dz_lim, min(dz_lim, target_gz - self.ground_z))
            self.z = self.ground_z + body_height + height_bias

            step_dist = math.sqrt((self.x - old_x) ** 2 + (self.y - old_y) ** 2 + (self.z - old_z) ** 2)
            self.traveled_len += step_dist

            # Publish Odometry at 100 Hz
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = frame_id
            odom.child_frame_id = "base_link"
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.position.z = self.z
            if terrain_pitch is not None:
                self.pitch = terrain_pitch(self.x)
            cp, sp = math.cos(.5*self.pitch), math.sin(.5*self.pitch)
            cy, sy = math.cos(.5*self.yaw), math.sin(.5*self.yaw)
            odom.pose.pose.orientation.x = -sy*sp
            odom.pose.pose.orientation.y = cy*sp
            odom.pose.pose.orientation.z = sy*cp
            odom.pose.pose.orientation.w = cy*cp
            odom.twist.twist.linear.x = vx_w
            odom.twist.twist.linear.y = vy_w
            odom.twist.twist.linear.z = (self.z - old_z) / dt
            odom.twist.twist.angular.z = self.vyaw
            self.odom_pub.publish(odom)

            # Active stairwell zone check
            act_zone = find_active_stairwell_zone(self.x, self.y, self.z, zones)
            in_stair = act_zone is not None
            if in_stair and not self.in_stairwell_now:
                self.stairwell_entered_count += 1
            self.in_stairwell_now = in_stair

            # Goal distance
            goal = waypoints[-1]
            goal_dist_xy = math.hypot(self.x - goal[0], self.y - goal[1])
            goal_dist_3d = math.sqrt(goal_dist_xy ** 2 + (self.ground_z - goal[2]) ** 2)

            # Record telemetry at 5 Hz (0.20 s)
            if now_wall - self.last_log_wall >= 0.20:
                self.last_log_wall = now_wall
                err_xy = math.hypot(self.x - ref_pt[0], self.y - ref_pt[1])
                err_z = abs(self.ground_z - ref_pt[2])
                self.history.append({
                    "t": round(elapsed, 2),
                    "x": round(self.x, 4),
                    "y": round(self.y, 4),
                    "z": round(self.z, 4),
                    "ground_z": round(self.ground_z, 4),
                    "yaw": round(self.yaw, 4),
                    "vx": round(self.vx, 3),
                    "vy": round(self.vy, 3),
                    "vyaw": round(self.vyaw, 3),
                    "frozen": self.frozen,
                    "in_stairwell": in_stair,
                    "zone_name": act_zone.get("name", "") if act_zone else "",
                    "ref_s": round(float(env.ref_s[self.progress_idx]), 2),
                    "err_xy": round(err_xy, 4),
                    "err_z": round(err_z, 4),
                    "err_3d": round(math.sqrt(err_xy ** 2 + err_z ** 2), 4),
                    "goal_dist_3d": round(goal_dist_3d, 3),
                    "bspline_count": self.bspline_count,
                    "bspline_pts": self.latest_bspline_pts.tolist() if len(self.latest_bspline_pts) else [],
                })

            if now_wall - self.last_print_wall >= 5.0:
                self.last_print_wall = now_wall
                pct = 100.0 * env.ref_s[self.progress_idx] / max(0.1, env.total_ref_len)
                print(
                    f"[SIM t={elapsed:5.1f}s] pos=({self.x:+.2f},{self.y:+.2f},{self.z:+.2f}) "
                    f"prog={pct:5.1f}% goal_d={goal_dist_3d:4.2f}m replans={self.bspline_count} "
                    f"vx={self.vx:+.2f} vyaw={self.vyaw:+.2f} {'[STAIR]' if in_stair else '[FLAT]'} "
                    f"{'[EXEC-FROZEN]' if self.frozen else ''}"
                )

            # Termination checks
            if self.route_status == "REACHED":
                self.done = True
                self.done_reason = "goal_reached" if goal_dist_3d <= 0.25 else "false_arrival"
                return

            # Stall detection (> 14s without moving > 0.12m after path published)
            if self.path_published:
                moved = math.sqrt(
                    (self.x - self.last_progress_pos[0]) ** 2
                    + (self.y - self.last_progress_pos[1]) ** 2
                    + (self.z - self.last_progress_pos[2]) ** 2
                )
                if moved > 0.12 or abs(self.vyaw) > 0.15:
                    self.last_progress_pos = (self.x, self.y, self.z)
                    self.stall_start_wall = None
                else:
                    if self.stall_start_wall is None:
                        self.stall_start_wall = now_wall
                    elif now_wall - self.stall_start_wall >= 14.0:
                        self.done = True
                        self.done_reason = "stalled_or_blocked"
                        return

            if elapsed >= max_sim_time:
                self.done = True
                self.done_reason = "timeout"

    node = PointMassM20SimNode()
    try:
        while rclpy.ok() and not node.done:
            failed = next((proc for proc in processes if proc.poll() is not None), None)
            if failed is not None:
                node.done_reason = "node_exited:" + os.path.basename(failed.args[0])
                break
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        node.done_reason = "interrupted"
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        planner_log.close()
        ctrl_log.close()
        history = list(node.history)
        summary = _compute_summary(node, env, waypoints, history)
        summary["bridge_dryrun"] = args.with_bridge
        summary["execution_hold_ticks"] = node.hold_ticks
        node.destroy_node()
        rclpy.shutdown()

    return summary, history, env, waypoints, zones


def _compute_summary(node, env, waypoints, history):
    errs_3d = [h["err_3d"] for h in history] or [0.0]
    errs_xy = [h["err_xy"] for h in history] or [0.0]
    errs_z = [h["err_z"] for h in history] or [0.0]
    elapsed = history[-1]["t"] if history else 0.0
    final_goal_d = math.dist((node.x, node.y, node.ground_z), waypoints[-1])
    progress_pct = round(100.0 * float(env.ref_s[node.progress_idx]) / max(0.1, env.total_ref_len), 1)
    return {
        "ok": node.done_reason == "goal_reached",
        "planner_status": node.route_status,
        "done_reason": node.done_reason,
        "elapsed_sec": round(elapsed, 2),
        "ref_length_m": round(env.total_ref_len, 2),
        "traveled_length_m": round(node.traveled_len, 2),
        "progress_pct": progress_pct,
        "final_goal_err_3d_m": round(final_goal_d, 3),
        "total_bspline_replans": int(node.bspline_count),
        "replan_rate_hz": round(node.bspline_count / max(1.0, elapsed), 2),
        "execution_freeze_count": int(node.freeze_transitions),
        "stairwell_entries": int(node.stairwell_entered_count),
        "rmse_3d_m": round(float(np.sqrt(np.mean(np.square(errs_3d)))), 3),
        "rmse_xy_m": round(float(np.sqrt(np.mean(np.square(errs_xy)))), 3),
        "rmse_z_m": round(float(np.sqrt(np.mean(np.square(errs_z)))), 3),
        "max_dev_3d_m": round(float(np.max(errs_3d)), 3),
        "cleared_door_pts": int(env.cleared_points),
        "start_xyz": waypoints[0],
        "goal_xyz": waypoints[-1],
    }


# ==============================================================================
# 5. Multi-Panel Animated GIF & High-Res Summary PNG Renderer (matplotlib + PIL)
# ==============================================================================
def render_visuals(summary, history, env, waypoints, zones, gif_path=None, png_path=None, fps=10, max_frames=140):
    if not history:
        print("[RENDER] No telemetry frames recorded; skipping visuals.")
        return

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    plt.rcParams["axes.facecolor"] = "#0f172a"
    plt.rcParams["figure.facecolor"] = "#0b1120"
    plt.rcParams["text.color"] = "#e2e8f0"
    plt.rcParams["axes.edgecolor"] = "#334155"
    plt.rcParams["axes.labelcolor"] = "#94a3b8"
    plt.rcParams["xtick.color"] = "#94a3b8"
    plt.rcParams["ytick.color"] = "#94a3b8"

    ref = env.ref_dense
    body_h = history[0]["z"] - history[0]["ground_z"]

    # Crop background PCD tightly around the trajectory bounding box for crystal-clear 3D rendering
    rx_min, rx_max = float(ref[:, 0].min()) - 2.5, float(ref[:, 0].max()) + 2.5
    ry_min, ry_max = float(ref[:, 1].min()) - 2.5, float(ref[:, 1].max()) + 2.5
    rz_min, rz_max = float(ref[:, 2].min()) - 0.6, float(ref[:, 2].max()) + 2.2
    pts = env.pts
    crop_m = (
        (pts[:, 0] >= rx_min) & (pts[:, 0] <= rx_max)
        & (pts[:, 1] >= ry_min) & (pts[:, 1] <= ry_max)
        & (pts[:, 2] >= rz_min) & (pts[:, 2] <= rz_max)
    )
    bg_pts = pts[crop_m]
    if len(bg_pts) > 9000:
        stride = max(1, len(bg_pts) // 9000)
        bg_pts = bg_pts[::stride]

    # Sample frame indices cleanly
    n_hist = len(history)
    if n_hist > max_frames:
        idxs = np.linspace(0, n_hist - 1, max_frames).round().astype(int).tolist()
    else:
        idxs = list(range(n_hist))
    # Hold final frame for 1.5s at end of GIF
    if idxs[-1] != n_hist - 1:
        idxs.append(n_hist - 1)

    traj_x = np.array([h["x"] for h in history])
    traj_y = np.array([h["y"] for h in history])
    traj_z = np.array([h["z"] for h in history])
    traj_gz = np.array([h["ground_z"] for h in history])
    traj_s = np.array([h["ref_s"] for h in history])

    def _draw_frame(frame_i, azim_deg):
        h = history[frame_i]
        fig = plt.figure(figsize=(12.0, 6.4), dpi=100)
        gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], height_ratios=[1.25, 0.95], wspace=0.22, hspace=0.30)

        # ---- Panel 1: 3D Isometric Building + Reference + Live B-Spline + Robot ----
        ax3d = fig.add_subplot(gs[:, 0], projection="3d")
        ax3d.set_facecolor("#0f172a")
        ax3d.xaxis.pane.fill = False
        ax3d.yaxis.pane.fill = False
        ax3d.zaxis.pane.fill = False
        ax3d.scatter(
            bg_pts[:, 0], bg_pts[:, 1], bg_pts[:, 2],
            c=bg_pts[:, 2], cmap="viridis", s=1.0, alpha=0.26, linewidths=0,
        )
        # Mode 3 reference path (CoM level)
        ax3d.plot(
            ref[:, 0], ref[:, 1], ref[:, 2] + body_h,
            color="#f59e0b", linestyle="--", linewidth=1.6, alpha=0.85, label=f"Mode 3 Ref (+{body_h:.2f}m)",
        )
        # Traversed M20 point-mass trail
        ax3d.plot(
            traj_x[: frame_i + 1], traj_y[: frame_i + 1], traj_z[: frame_i + 1],
            color="#10b981", linewidth=2.6, label="M20 Point-Mass Trail",
        )
        # Active real-time replanned B-spline
        bsp = np.asarray(h["bspline_pts"], dtype=np.float64)
        if len(bsp) >= 2:
            ax3d.plot(bsp[:, 0], bsp[:, 1], bsp[:, 2], color="#38bdf8", linewidth=3.2, label="Live Replanned B-Spline")
        # Current M20 position
        ax3d.scatter([h["x"]], [h["y"]], [h["z"]], color="#22c55e", s=75, edgecolors="#ffffff", linewidths=1.2, zorder=10)
        ax3d.scatter([waypoints[0][0]], [waypoints[0][1]], [waypoints[0][2] + body_h], color="#34d399", s=45, marker="^")
        ax3d.scatter([waypoints[-1][0]], [waypoints[-1][1]], [waypoints[-1][2] + body_h], color="#ef4444", s=55, marker="*")

        ax3d.set_xlim(rx_min, rx_max)
        ax3d.set_ylim(ry_min, ry_max)
        ax3d.set_zlim(rz_min, rz_max)
        ax3d.view_init(elev=25, azim=azim_deg)
        ax3d.set_xlabel("X (m)", fontsize=8)
        ax3d.set_ylabel("Y (m)", fontsize=8)
        ax3d.set_zlabel("Z (m)", fontsize=8)
        status_tag = "STAIR CLIMB (0x3003)" if h["in_stairwell"] else "FLAT CRUISE"
        if h["frozen"]:
            status_tag += " · IN-PLACE U-TURN"
        ax3d.set_title(
            f"M20 Pro Mode 3 Closed-Loop 3D Simulation  |  t={h['t']:.1f}s  |  {status_tag}",
            fontsize=10, fontweight="bold", color="#f8fafc", pad=8,
        )
        ax3d.legend(loc="upper left", fontsize=7.5, facecolor="#1e293b", edgecolor="#334155")

        # ---- Panel 2: Top-Down Local Slice Around M20 (Follows Current Floor Z!) ----
        ax2d = fig.add_subplot(gs[0, 1])
        z_cur = h["ground_z"]
        sl_m = (pts[:, 2] >= z_cur + 0.22) & (pts[:, 2] <= z_cur + 1.30)
        sl_pts = pts[sl_m]
        win_m = (
            (np.abs(sl_pts[:, 0] - h["x"]) <= 5.5)
            & (np.abs(sl_pts[:, 1] - h["y"]) <= 5.5)
        )
        loc_obs = sl_pts[win_m]
        if len(loc_obs) > 0:
            ax2d.scatter(loc_obs[:, 0], loc_obs[:, 1], c="#22d3ee", s=2.2, alpha=0.65, linewidths=0)

        # Draw stairwell boxes
        for z in zones:
            rect_x = [z["x_min"], z["x_max"], z["x_max"], z["x_min"], z["x_min"]]
            rect_y = [z["y_min"], z["y_min"], z["y_max"], z["y_max"], z["y_min"]]
            ax2d.plot(rect_x, rect_y, color="#a855f7", linestyle="--", linewidth=1.2, alpha=0.7)

        # Local reference segment near current Z
        near_ref = ref[np.abs(ref[:, 2] - z_cur) <= 1.2]
        if len(near_ref) >= 2:
            ax2d.plot(near_ref[:, 0], near_ref[:, 1], color="#f59e0b", linestyle="--", linewidth=1.3, alpha=0.8)
        ax2d.plot(traj_x[: frame_i + 1], traj_y[: frame_i + 1], color="#10b981", linewidth=2.0)
        if len(bsp) >= 2:
            ax2d.plot(bsp[:, 0], bsp[:, 1], color="#38bdf8", linewidth=2.8)

        # Draw M20 chassis footprint (0.82m x 0.506m) oriented at yaw
        hl, hw = 0.41, 0.253
        corners = np.array([[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw], [hl, hw]])
        cy, sy = math.cos(h["yaw"]), math.sin(h["yaw"])
        rot = np.array([[cy, -sy], [sy, cy]])
        wc = corners @ rot.T + np.array([h["x"], h["y"]])
        ax2d.plot(wc[:, 0], wc[:, 1], color="#34d399", linewidth=2.0)
        ax2d.arrow(h["x"], h["y"], 0.55 * cy, 0.55 * sy, head_width=0.16, color="#ffffff", zorder=10)

        ax2d.set_xlim(h["x"] - 4.8, h["x"] + 4.8)
        ax2d.set_ylim(h["y"] - 4.0, h["y"] + 4.0)
        ax2d.set_aspect("equal", adjustable="box")
        ax2d.grid(color="#1e293b", linestyle="-", linewidth=0.6)
        ax2d.set_title(
            f"Local Slice (z={z_cur:+.2f}m) | Replans={h['bspline_count']} | vx={h['vx']:.2f} vyaw={h['vyaw']:+.2f}",
            fontsize=8.8, color="#e2e8f0",
        )

        # ---- Panel 3: S -> Z Elevation Profile + Tracking Error Telemetry ----
        axp = fig.add_subplot(gs[1, 1])
        axp.plot(env.ref_s, ref[:, 2], color="#f59e0b", linestyle="--", linewidth=1.5, label="Ref Ground Z")
        axp.plot(env.ref_s, ref[:, 2] + body_h, color="#a855f7", linestyle=":", linewidth=1.3, label=f"Ref CoM (+{body_h:.2f}m)")
        axp.plot(traj_s[: frame_i + 1], traj_gz[: frame_i + 1], color="#10b981", linewidth=2.2, label="M20 Ground Z")
        axp.scatter([h["ref_s"]], [h["ground_z"]], color="#22c55e", s=45, edgecolors="#ffffff", zorder=10)
        for fl in env.floors:
            axp.axhline(fl["z_floor"], color="#475569", linestyle=":", linewidth=0.8)
            axp.text(0.4, fl["z_floor"] + 0.15, f"{fl['floor_index']}F", fontsize=7.5, color="#94a3b8")
        axp.set_xlim(0.0, max(1.0, env.total_ref_len))
        axp.set_ylim(rz_min, rz_max - 0.5)
        axp.set_xlabel("Route Progress S (m)", fontsize=8)
        axp.set_ylabel("Elevation Z (m)", fontsize=8)
        axp.grid(color="#1e293b", linestyle="-", linewidth=0.6)
        axp.set_title(
            f"Elevation Profile | Err3D={h['err_3d']:.2f}m | GoalDist={h['goal_dist_3d']:.2f}m | {summary['done_reason']}",
            fontsize=8.5, color="#e2e8f0",
        )
        axp.legend(loc="upper left", fontsize=7, facecolor="#1e293b", edgecolor="#334155")

        fig.canvas.draw()
        rgba = np.asarray(fig.canvas.buffer_rgba())
        img = Image.fromarray(rgba[:, :, :3].copy())
        plt.close(fig)
        return img

    if png_path:
        os.makedirs(os.path.dirname(os.path.abspath(png_path)), exist_ok=True)
        final_img = _draw_frame(n_hist - 1, azim_deg=-52)
        final_img.save(png_path)
        print(f"[RENDER] Saved summary PNG: {png_path}")

    if gif_path:
        os.makedirs(os.path.dirname(os.path.abspath(gif_path)), exist_ok=True)
        frames = []
        n_f = len(idxs)
        for k, fi in enumerate(idxs):
            # Gentle camera orbit (-65 deg -> -35 deg) so all 3 floors & switchback flights stay crystal clear
            az = -68.0 + 36.0 * (k / max(1, n_f - 1))
            frames.append(_draw_frame(fi, azim_deg=az))
        # Hold final frame
        durations = [int(round(1000.0 / fps))] * len(frames)
        durations[-1] = 1800
        frames[0].save(
            gif_path,
            save_all=True,
            append_images=frames[1:],
            duration=durations,
            loop=0,
            optimize=True,
        )
        size_mb = os.path.getsize(gif_path) / (1024 * 1024)
        print(f"[RENDER] Saved animated GIF ({len(frames)} frames, {size_mb:.2f} MB): {gif_path}")


def main():
    parser = argparse.ArgumentParser(description="M20 Pro Mode 3 real C++ planner + point-mass simulation & GIF recorder")
    parser.add_argument("--with-bridge", action="store_true",
                        help="Run real dead zones, rate limits and collision guard in isolated dryrun")
    parser.add_argument("--pcd", required=True, help="Prior 3D PCD map path")
    parser.add_argument("--route", required=True, help="Mode 3 reference route YAML path")
    parser.add_argument("--zones-json", default="", help="Optional stairwell_zones.json sidecar path")
    parser.add_argument("--output-gif", default="", help="Output animated GIF path")
    parser.add_argument("--output-png", default="", help="Output summary PNG path")
    parser.add_argument("--output-json", default="", help="Optional JSON metrics report path")
    parser.add_argument("--body-height", type=float, default=0.50, help="M20 reference CoM height above ground (m)")
    parser.add_argument("--z-up", type=float, default=0.10, help="grid_map.obstacles_inflation_z_up (m)")
    parser.add_argument("--stair-up-vx", type=float, default=0., help="Verified ascent target with --with-bridge (m/s)")
    parser.add_argument("--max-vx", type=float, default=0.55, help="M20 flat max forward velocity (m/s)")
    parser.add_argument("--max-vy", type=float, default=0.35, help="M20 stair max lateral velocity (m/s)")
    parser.add_argument("--max-vyaw", type=float, default=0.55, help="M20 max yaw rate (rad/s)")
    parser.add_argument("--planning-horizon", type=float, default=2.4, help="Mode 3 local lookahead horizon (m)")
    parser.add_argument("--max-time", type=float, default=0.0, help="Max simulation time in seconds (0=auto)")
    parser.add_argument(
        "--clear-door-radius",
        type=float,
        default=0.0,
        help="Optional radius (m) to clear dynamically-closed fire-door scans along old PCD route (0=raw unmodified PCD)",
    )
    parser.add_argument("--fps", type=int, default=10, help="GIF frames per second")
    parser.add_argument("--max-frames", type=int, default=120, help="Max GIF frames")
    try:
        from rclpy.utilities import remove_ros_args

        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]
    args = parser.parse_args(cli_args)
    if args.stair_up_vx and (not args.with_bridge or not .15 <= args.stair_up_vx <= .70):
        parser.error("--stair-up-vx needs --with-bridge and a target of 0.15..0.70 m/s")

    summary, history, env, waypoints, zones = run_ros2_mode3_simulation(args)
    print("\n================ Mode 3 Point-Mass Simulation Summary ================")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print("======================================================================")

    if args.output_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.output_json)), exist_ok=True)
        with open(args.output_json, "w", encoding="utf-8") as handle:
            json.dump(summary, handle, ensure_ascii=False, indent=2)

    if args.output_gif or args.output_png:
        render_visuals(
            summary,
            history,
            env,
            waypoints,
            zones,
            gif_path=args.output_gif or None,
            png_path=args.output_png or None,
            fps=args.fps,
            max_frames=args.max_frames,
        )

    sys.exit(0 if summary["ok"] else 1)


if __name__ == "__main__":
    main()
