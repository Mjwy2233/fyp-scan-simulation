"""Unit tests for Lynx M20 Pro Mode 3 navigation pipeline utilities.

Covers:
  - twist_to_nav_cmd_bridge.py: gait deadzones, deadzone lifting/clamping, rate limit, MotionInfo parsing
  - route_recorder.py: float formatting, body_height subtraction, flat-Z lock, YAML generation & reversal
  - validate_route.py: valid routes, schema/frame/NaN/duplicate checks, slope & elevation reversal warnings
  - odom_to_tf.py: world -> base_link TF construction, quaternion normalization, invalid input rejection
  - save_map.py: step0_mapping.yaml validation threshold loading
"""

import importlib.util
import math
import json
import threading
from urllib import request, error

import numpy as np
import os
import types

import pytest
import yaml


PLAN_MANAGE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPTS_DIR = os.path.join(PLAN_MANAGE_DIR, "scripts")
CONFIG_DIR = os.path.join(PLAN_MANAGE_DIR, "config")


def _load_module(name, filename):
    path = os.path.join(SCRIPTS_DIR, filename)
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


BRIDGE = _load_module("twist_to_nav_cmd_bridge", "twist_to_nav_cmd_bridge.py")
RECORDER = _load_module("route_recorder", "route_recorder.py")
VALIDATOR = _load_module("validate_route", "validate_route.py")
ODOM_TF = _load_module("odom_to_tf", "odom_to_tf.py")
SAVE_MAP = _load_module("save_map", "save_map.py")
REF_PUB = _load_module("reference_path_publisher", "reference_path_publisher.py")
IMU_RELAY = _load_module("m20_imu_relay", "m20_imu_relay.py")
STAIR_PLANNER = _load_module("stairwell_planner", "stairwell_planner.py")
MAP_EDITOR = _load_module("map_route_editor", "map_route_editor.py")
FIELD_DIAG = _load_module("m20_field_diag", "m20_field_diag.py")


# ------------------------------------------------------------------------------
# twist_to_nav_cmd_bridge tests
# ------------------------------------------------------------------------------
def test_select_gait_deadzones_official_m20_values():
    assert BRIDGE.select_gait_deadzones(BRIDGE.GAIT_AGILE_FLAT) == (0.15, 0.25, 0.35)
    assert BRIDGE.select_gait_deadzones(BRIDGE.GAIT_AGILE_STAIR) == (0.15, 0.30, 0.40)
    assert BRIDGE.select_gait_deadzones(None, default_gait="flat") == (0.15, 0.25, 0.35)
    assert BRIDGE.select_gait_deadzones(None, default_gait="stair") == (0.15, 0.30, 0.40)


def test_apply_deadzone_lift_zero_clamp_and_nan():
    # Below stop_epsilon -> 0.0
    assert BRIDGE.apply_deadzone(0.02, 0.15, 0.03, 0.45, mode="lift") == 0.0
    assert BRIDGE.apply_deadzone(-0.02, 0.15, 0.03, 0.45, mode="lift") == 0.0
    # Inside deadzone -> lifted to deadzone with sign preserved
    assert BRIDGE.apply_deadzone(0.08, 0.15, 0.03, 0.45, mode="lift") == pytest.approx(0.15)
    assert BRIDGE.apply_deadzone(-0.08, 0.30, 0.03, 0.35, mode="lift") == pytest.approx(-0.30)
    # Zero mode suppresses sub-deadzone commands
    assert BRIDGE.apply_deadzone(0.08, 0.15, 0.03, 0.45, mode="zero") == 0.0
    # Clamping above max_abs
    assert BRIDGE.apply_deadzone(1.20, 0.15, 0.03, 0.45, mode="lift") == pytest.approx(0.45)
    assert BRIDGE.apply_deadzone(-1.20, 0.40, 0.05, 0.65, mode="lift") == pytest.approx(-0.65)
    # NaN / Inf safety
    assert BRIDGE.apply_deadzone(float("nan"), 0.15, 0.03, 0.45) == 0.0
    assert BRIDGE.apply_deadzone(float("inf"), 0.15, 0.03, 0.45) == 0.0


def test_apply_rate_limit():
    assert BRIDGE.apply_rate_limit(0.0, 0.45, 1.0, 0.1) == pytest.approx(0.10)
    assert BRIDGE.apply_rate_limit(0.40, 0.45, 1.0, 0.1) == pytest.approx(0.45)
    assert BRIDGE.apply_rate_limit(0.20, -0.30, 1.0, 0.1) == pytest.approx(0.10)
    assert BRIDGE.apply_rate_limit(0.20, float("nan"), 1.0, 0.1) == 0.0


def test_extract_motion_info_state_gait():
    msg = types.SimpleNamespace(
        data=types.SimpleNamespace(
            motion_state=types.SimpleNamespace(state=17),
            gait=types.SimpleNamespace(gait=0x3003),
        )
    )
    assert BRIDGE._extract_motion_info_state_gait(msg) == (17, 0x3003)

    flat_msg = types.SimpleNamespace(
        data=types.SimpleNamespace(state=2, gait=0x3002)
    )
    assert BRIDGE._extract_motion_info_state_gait(flat_msg) == (2, 0x3002)


# ------------------------------------------------------------------------------
# route_recorder tests
# ------------------------------------------------------------------------------
def test_route_recorder_body_height_and_float_yaml_roundtrip(tmp_path):
    # Integer values must still contain a decimal point so ROS 2 parses DOUBLE_ARRAY
    assert RECORDER.format_float(0.0) == "0.0"
    assert RECORDER.format_float(-0.0) == "0.0"
    assert RECORDER.format_float(3.0) == "3.0"
    assert RECORDER.format_float(1.25) == "1.25"

    p1 = RECORDER.body_pose_to_ground_point(0.0, 0.0, 0.45, body_height=0.45)
    p2 = RECORDER.body_pose_to_ground_point(2.0, 0.0, 0.47, body_height=0.45, flat_z=0.0)
    p3 = RECORDER.body_pose_to_ground_point(4.0, 0.0, 1.35, body_height=0.45)
    assert p1 == pytest.approx((0.0, 0.0, 0.0))
    assert p2 == pytest.approx((2.0, 0.0, 0.0))
    assert p3 == pytest.approx((4.0, 0.0, 0.90))
    assert RECORDER.body_pose_to_ground_point(float("nan"), 0.0, 0.45, 0.45) is None

    yaml_text = RECORDER.build_reference_path_yaml([p1, p2, p3], frame_id="world", body_height=0.45)
    parsed = yaml.safe_load(yaml_text)
    raw_wps = parsed["reference_path_publisher"]["ros__parameters"]["waypoints"]
    assert all(isinstance(v, float) for v in raw_wps)
    parsed_pts = REF_PUB.parse_waypoints(raw_wps)
    assert len(parsed_pts) == 3
    for got, exp in zip(parsed_pts, [p1, p2, p3]):
        assert got == pytest.approx(exp, abs=1e-4)

    fwd_path = tmp_path / "route_1f_2f.yaml"
    rev_path = tmp_path / "route_2f_1f.yaml"
    RECORDER.atomic_write(str(fwd_path), yaml_text)
    count = RECORDER.reverse_route_file(str(fwd_path), str(rev_path))
    assert count == 3

    rev_parsed = yaml.safe_load(rev_path.read_text(encoding="utf-8"))
    rev_wps = rev_parsed["reference_path_publisher"]["ros__parameters"]["waypoints"]
    assert all(isinstance(v, float) for v in rev_wps)
    rev_pts = REF_PUB.parse_waypoints(rev_wps)
    assert len(rev_pts) == 3
    for got, exp in zip(rev_pts, [p3, p2, p1]):
        assert got == pytest.approx(exp, abs=1e-4)


# ------------------------------------------------------------------------------
# validate_route tests
# ------------------------------------------------------------------------------
def test_validate_route_accepts_shipped_configs():
    for fname in ("reference_path.map.yaml", "route_1f_2f.example.yaml"):
        passed, errors, _warnings, stats = VALIDATOR.validate_route(
            os.path.join(CONFIG_DIR, fname), expected_frame="world"
        )
        assert passed, f"{fname} failed: {errors}"
        assert stats["num_points"] >= 2


def test_validate_route_detects_errors_and_warnings(tmp_path):
    bad_frame = tmp_path / "bad_frame.yaml"
    bad_frame.write_text(
        RECORDER.build_reference_path_yaml([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)], frame_id="map"),
        encoding="utf-8",
    )
    passed, errors, _, _ = VALIDATOR.validate_route(str(bad_frame), expected_frame="world")
    assert not passed
    assert any("frame_id" in e for e in errors)

    dup_route = tmp_path / "dup.yaml"
    dup_route.write_text(
        RECORDER.build_reference_path_yaml([(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]),
        encoding="utf-8",
    )
    passed, errors, _, _ = VALIDATOR.validate_route(str(dup_route), expected_frame="world")
    assert not passed
    assert any("Duplicate" in e for e in errors)

    steep_rev = tmp_path / "steep_rev.yaml"
    steep_rev.write_text(
        RECORDER.build_reference_path_yaml(
            [(0.0, 0.0, 0.0), (0.5, 0.0, 0.6), (1.5, 0.0, 0.4), (3.0, 0.0, 1.2)]
        ),
        encoding="utf-8",
    )
    passed, errors, warnings, stats = VALIDATOR.validate_route(str(steep_rev), expected_frame="world")
    assert passed and not errors
    assert stats["z_reversals"] == 1
    assert any("slope" in w for w in warnings)
    assert any("reverses elevation" in w for w in warnings)


# ------------------------------------------------------------------------------
# odom_to_tf tests
# ------------------------------------------------------------------------------
def test_build_tf_from_odom_normalizes_and_rejects_invalid():
    from nav_msgs.msg import Odometry

    odom = Odometry()
    odom.header.frame_id = "world"
    odom.pose.pose.position.x = 1.2
    odom.pose.pose.position.y = -0.4
    odom.pose.pose.position.z = 0.45
    odom.pose.pose.orientation.z = 0.0
    odom.pose.pose.orientation.w = 2.0  # unnormalized

    tf_msg = ODOM_TF.build_tf_from_odom(odom, "world", "base_link")
    assert tf_msg is not None
    assert tf_msg.header.frame_id == "world"
    assert tf_msg.child_frame_id == "base_link"
    assert tf_msg.transform.translation.x == pytest.approx(1.2)
    assert tf_msg.transform.translation.z == pytest.approx(0.45)
    assert tf_msg.transform.rotation.w == pytest.approx(1.0)

    # Zero quaternion rejected
    odom.pose.pose.orientation.w = 0.0
    assert ODOM_TF.build_tf_from_odom(odom, "world", "base_link") is None

    # NaN position rejected
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.position.x = math.nan
    assert ODOM_TF.build_tf_from_odom(odom, "world", "base_link") is None


# ------------------------------------------------------------------------------
# save_map config loading test
# ------------------------------------------------------------------------------
def test_save_map_loads_step0_yaml_thresholds():
    defaults = SAVE_MAP.load_step0_validation_defaults(
        os.path.join(CONFIG_DIR, "step0_mapping.yaml")
    )
    assert defaults["min_points"] == 5000
    assert defaults["min_z_span"] == pytest.approx(1.0)
    assert defaults["max_nan_ratio"] == pytest.approx(0.05)
    assert defaults["default_pcd"].endswith("building_1f_2f.pcd")


# ------------------------------------------------------------------------------
# GOS cross-version DDS relay & real-robot config tests
# ------------------------------------------------------------------------------
def test_m20_imu_relay_qos_helpers():
    from rclpy.qos import ReliabilityPolicy

    assert IMU_RELAY.normalize_reliability("best_effort") == "best_effort"
    assert IMU_RELAY.normalize_reliability("BE") == "best_effort"
    assert IMU_RELAY.normalize_reliability("reliable") == "reliable"
    with pytest.raises(ValueError):
        IMU_RELAY.normalize_reliability("unknown")

    assert IMU_RELAY.clamp_queue_depth(200) == 200
    assert IMU_RELAY.clamp_queue_depth(5000) == 2000
    with pytest.raises(ValueError):
        IMU_RELAY.clamp_queue_depth(0)

    qos_be = IMU_RELAY.build_qos_profile(depth=200, reliability="best_effort")
    assert qos_be.depth == 200
    assert qos_be.reliability == ReliabilityPolicy.BEST_EFFORT

    qos_rel = IMU_RELAY.build_qos_profile(depth=50, reliability="reliable")
    assert qos_rel.depth == 50
    assert qos_rel.reliability == ReliabilityPolicy.RELIABLE


def test_gos_onboard_dds_and_mapping_configs():
    import xml.etree.ElementTree as ET

    repo_root = os.path.abspath(os.path.join(PLAN_MANAGE_DIR, "..", "..", ".."))
    dds_xml = os.path.join(repo_root, "docker", "cyclonedds_m20.xml")
    assert os.path.isfile(dds_xml)
    tree = ET.parse(dds_xml)
    root = tree.getroot()
    assert root.tag.endswith("CycloneDDS")
    xml_text = open(dds_xml, "r", encoding="utf-8").read()
    assert "10.21.31.104" in xml_text
    assert "8MB" in xml_text

    gos_ctl = os.path.join(repo_root, "scripts", "m20_gos.sh")
    assert os.path.isfile(gos_ctl)

    m20_map_yaml = os.path.join(
        repo_root, "src", "localization", "super_lio", "config", "m20_mapping.yaml"
    )
    map_cfg = yaml.safe_load(open(m20_map_yaml, "r", encoding="utf-8"))
    assert map_cfg["/**"]["ros__parameters"]["lio.map.ds_size"] == pytest.approx(0.10)

    step0_cfg = yaml.safe_load(open(os.path.join(CONFIG_DIR, "step0_mapping.yaml"), "r", encoding="utf-8"))
    s0 = step0_cfg["step0_mapping"]
    assert s0["real_enable_imu_relay"] is True
    assert s0["real_topics"]["raw_imu"] == "/IMU"
    assert s0["real_topics"]["imu"] == "/m20/imu"
    assert s0["real_topics"]["slam_odom"] == "/lio/odom"
    assert s0["output"]["bag_mode"] == "lite"

    m20_reloc_yaml = os.path.join(
        repo_root, "src", "localization", "super_lio", "config", "m20_relocation.yaml"
    )
    reloc_cfg = yaml.safe_load(open(m20_reloc_yaml, "r", encoding="utf-8"))["/**"]["ros__parameters"]
    assert reloc_cfg["lio.ros.max_lidar_buffer"] == 2
    assert reloc_cfg["lio.hash_map.vox_resolution"] == pytest.approx(0.30)
    assert reloc_cfg["lio.output.map"] is False

    step1_cfg = yaml.safe_load(open(os.path.join(CONFIG_DIR, "step1_navigation.yaml"), "r", encoding="utf-8"))
    s1_real = step1_cfg["step1_navigation"]["real_robot"]
    assert s1_real["enable_imu_relay"] is True
    assert s1_real["bridge_rmw"] == "rmw_fastrtps_cpp"
    assert s1_real["topics"]["imu"] == "/m20/imu"
    assert s1_real["default_gait"] == "flat"
    assert s1_real["auto_set_gait"] is True
    assert s1_real["enable_map_editor"] is True
    assert s1_real["body_height"] == pytest.approx(0.50)
    assert s1_real["safety_limits"]["max_vx"] == pytest.approx(0.55)
    assert s1_real["safety_limits"]["max_vy"] == pytest.approx(0.35)
    assert s1_real["safety_limits"]["max_vyaw"] == pytest.approx(0.55)
    assert s1_real["safety_limits"]["heading_error_threshold"] == pytest.approx(0.35)
    assert s1_real["safety_limits"]["allow_reverse"] is False
    assert s1_real["safety_limits"]["max_vx_reverse"] == pytest.approx(0.50)

    bridge_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "nav_cmd_bridge.yaml"), "r", encoding="utf-8")
    )["twist_to_nav_cmd_bridge"]["ros__parameters"]
    assert bridge_cfg["default_gait"] == "flat"
    assert bridge_cfg["target_gait"] == "flat"
    assert bridge_cfg["auto_set_gait"] is True
    assert bridge_cfg["max_vx"] == pytest.approx(0.55)
    assert bridge_cfg["max_vy"] == pytest.approx(0.35)
    assert bridge_cfg["max_vyaw"] == pytest.approx(0.55)
    assert bridge_cfg["stair_max_vx"] == pytest.approx(0.15)
    assert bridge_cfg["stop_epsilon_y"] >= 0.22
    assert bridge_cfg["stop_epsilon_yaw"] >= 0.20
    assert bridge_cfg["odom_max_jump_m"] <= 0.50
    assert bridge_cfg["odom_max_stamp_lag_sec"] <= 1.0

    planner_m20_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "planner_m20.yaml"), "r", encoding="utf-8")
    )["scan_planner_node"]["ros__parameters"]
    assert planner_m20_cfg["manager.max_vel"] == pytest.approx(0.55)
    assert planner_m20_cfg["optimization.max_vel"] == pytest.approx(0.55)
    assert planner_m20_cfg["fsm.thresh_replan"] <= 0.50
    assert planner_m20_cfg["grid_map.sliding_map_size_x"] <= 6.5
    assert planner_m20_cfg["grid_map.p_hit"] >= 0.85
    assert planner_m20_cfg["grid_map.hit_memory_sec"] == bridge_cfg["side_memory_sec"] == 4.0
    assert planner_m20_cfg["grid_map.fading_time_sec"] == 4.0
    speed = math.hypot(bridge_cfg["max_vx"], bridge_cfg["max_vy"])
    reach = math.hypot(.49, .33) + speed * (
        bridge_cfg["reaction_sec"] + bridge_cfg["cloud_timeout_sec"]
        + max(speed / (2 * bridge_cfg["brake_decel"]), bridge_cfg["max_vyaw"] / 2))
    assert planner_m20_cfg["grid_map.fading_keep_radius"] >= reach
    assert planner_m20_cfg["fsm.collision_replan_sec"] == 2.0
    assert planner_m20_cfg["fsm.emergency_time"] == 1.0

    def logit(key):
        prob = planner_m20_cfg["grid_map.p_" + key]
        return math.log(prob / (1 - prob))
    hit = logit("min") + logit("hit")
    assert hit + logit("miss") > logit("occ") > hit + 2 * logit("miss")
    assert logit("max") + 2 * logit("miss") > logit("occ") > logit("max") + 3 * logit("miss")
    assert bridge_cfg["publish_rate_hz"] == 10.0
    assert planner_m20_cfg["grid_map.p_max"] <= 0.94

    cloud_filter_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "m20_cloud_filter.yaml"), "r", encoding="utf-8")
    )["base_link_cloud_filter"]["ros__parameters"]
    assert 0.0 < cloud_filter_cfg["voxel_leaf_size"] <= 0.08
    assert cloud_filter_cfg["far_ray_clamp_range"] > 5.0
    assert cloud_filter_cfg["pub_queue_depth"] <= 3

    import inspect
    occ_default = inspect.signature(MAP_EDITOR.Ros2EditorBridge.__init__).parameters["occ_inflate_topic"].default
    assert occ_default == "/grid_map/occupancy"


# ------------------------------------------------------------------------------
# Mode 3 stair gait auto-switching state machine tests
# ------------------------------------------------------------------------------
def test_gait_switch_state_machine_official_sequence():
    assert BRIDGE.parse_gait_code("stair") == BRIDGE.GAIT_AGILE_STAIR
    assert BRIDGE.parse_gait_code("0x3003") == BRIDGE.GAIT_AGILE_STAIR
    assert BRIDGE.parse_gait_code("flat") == BRIDGE.GAIT_AGILE_FLAT

    sm = BRIDGE.GaitSwitchStateMachine(
        target_gait="stair", enabled=True, reset_via_basic=True, retry_interval_sec=1.0
    )

    # 1. Dryrun never publishes /GAIT and passes through
    assert sm.step(0.0, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=True) == (None, True)

    # 2. Non-RL or moving robot cannot switch gait and holds zero
    assert sm.step(1.0, motion_state=1, active_gait=0x3002, is_stationary=True, dryrun=False) == (None, False)
    assert sm.step(1.1, motion_state=17, active_gait=0x3002, is_stationary=False, dryrun=False) == (None, False)

    # 3. RL + stationary from flat (0x3002) -> first resets to basic (0x1001)
    assert sm.step(2.0, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=False) == (
        BRIDGE.GAIT_STANDARD_BASIC,
        False,
    )
    # Within retry interval -> does not spam
    assert sm.step(2.4, motion_state=17, active_gait=0x3002, is_stationary=True, dryrun=False) == (None, False)

    # 4. Once /MOTION_INFO confirms 0x1001 -> immediately requests 0x3003 (agile-stair)
    assert sm.step(2.5, motion_state=17, active_gait=0x1001, is_stationary=True, dryrun=False) == (
        BRIDGE.GAIT_AGILE_STAIR,
        False,
    )

    # 5. Once /MOTION_INFO confirms 0x3003 -> ready for /NAV_CMD!
    assert sm.step(2.6, motion_state=17, active_gait=0x3003, is_stationary=True, dryrun=False) == (None, True)
    assert sm.confirmed is True

    # 6. If robot was already in 0x3003 on startup -> immediately ready with no switch
    sm2 = BRIDGE.GaitSwitchStateMachine(target_gait="stair", enabled=True, reset_via_basic=True)
    assert sm2.step(0.0, motion_state=17, active_gait=0x3003, is_stationary=True, dryrun=False) == (None, True)


def test_extract_motion_info_velocities():
    msg = types.SimpleNamespace(
        data=types.SimpleNamespace(vel_x=0.12, vel_y=-0.02, vel_yaw=0.05)
    )
    assert BRIDGE._extract_motion_info_velocities(msg) == pytest.approx((0.12, -0.02, 0.05))


# ------------------------------------------------------------------------------
# Web Map Route & Goal Editor (offline + online core) tests
# ------------------------------------------------------------------------------
def _build_synthetic_two_floor_cloud():
    import numpy as np

    pts = []
    # 1F floor at z = -0.45 m: x in [0, 8], y in [-3, 3]
    xs, ys = np.meshgrid(np.arange(0.0, 8.05, 0.15), np.arange(-3.0, 3.05, 0.15))
    z1 = np.full(xs.size, -0.45, dtype=np.float32)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), z1)))

    # Interior divider wall on 1F at x = 4.0, y in [-3.0, 1.0], z in [-0.1, 0.9] (doorway open at y in [1.0, 3.0])
    wy, wz = np.meshgrid(np.arange(-3.0, 1.05, 0.10), np.arange(-0.1, 0.95, 0.15))
    wx = np.full(wy.size, 4.0, dtype=np.float32)
    pts.append(np.column_stack((wx, wy.ravel(), wz.ravel())))

    # 2F floor at z = +2.55 m: x in [0, 8], y in [-3, 3]
    z2 = np.full(xs.size, 2.55, dtype=np.float32)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), z2)))

    return np.vstack(pts).astype(np.float32)


def test_map_editor_layers_ground_z_astar_and_cross_floor():
    cloud = _build_synthetic_two_floor_cloud()

    # 1. Auto-detect 1F (-0.45 m) and 2F (+2.55 m) layers
    layers = MAP_EDITOR.detect_z_layers(cloud)
    floor_layers = [l for l in layers if l["id"].startswith("floor_")]
    assert len(floor_layers) == 2
    assert floor_layers[0]["z_floor"] == pytest.approx(-0.45, abs=0.12)
    assert floor_layers[1]["z_floor"] == pytest.approx(2.55, abs=0.12)

    # 2. Ground Z and wall clearance probe on 1F
    open_probe = MAP_EDITOR.estimate_ground_z_and_clearance(cloud, 1.5, 0.0, z_min=-0.8, z_max=1.1)
    assert open_probe["z"] == pytest.approx(-0.45, abs=0.05)
    assert open_probe["clearance_m"] >= 0.8

    near_wall = MAP_EDITOR.estimate_ground_z_and_clearance(cloud, 3.85, -1.0, z_min=-0.8, z_max=1.1)
    assert near_wall["clearance_m"] < 0.35
    assert any("离墙" in w for w in near_wall["warnings"])

    # 3. Same-floor 2D A* routes around interior wall (x=4, y<=1) through open doorway (y>1)
    res_same = MAP_EDITOR.plan_mode3_goal_route(
        cloud,
        start_ground=(1.0, -1.0, -0.45),
        goal_xy=(7.0, -1.0),
        goal_z_min=-0.8,
        goal_z_max=1.1,
        use_astar=True,
    )
    assert res_same["ok"] is True
    assert res_same["route_kind"] == "same_floor_astar"
    wps = res_same["waypoints"]
    assert len(wps) >= 4
    # Must pass above y > 1.0 around x ~ 4.0 to clear the wall
    assert max(p[1] for p in wps) > 1.15
    assert res_same["validation"]["passed"] is True

    # 4. Cross-floor goal without stair skeleton fails cleanly with actionable error
    res_no_skel = MAP_EDITOR.plan_mode3_goal_route(
        cloud,
        start_ground=(1.0, 0.0, -0.45),
        goal_xy=(6.0, 0.0),
        goal_z_min=2.2,
        goal_z_max=4.0,
        stair_skeleton=[],
    )
    assert res_no_skel["ok"] is False
    assert "楼梯" in res_no_skel["error"]

    # 5. Cross-floor goal WITH stair skeleton stitches 1F -> stairs -> 2F (and reverses for 2F -> 1F)
    stair_skel = [
        (2.0, 2.0, -0.45),
        (3.5, 2.0, 0.55),
        (5.0, 2.0, 1.55),
        (6.5, 2.0, 2.55),
    ]
    res_up = MAP_EDITOR.plan_mode3_goal_route(
        cloud,
        start_ground=(1.0, 2.0, -0.45),
        goal_xy=(7.5, 0.0),
        goal_z_min=2.2,
        goal_z_max=4.0,
        stair_skeleton=stair_skel,
    )
    assert res_up["ok"] is True
    assert res_up["route_kind"] == "cross_floor_stair_astar"
    assert res_up["waypoints"][0][2] == pytest.approx(-0.45, abs=0.05)
    assert res_up["waypoints"][-1][2] == pytest.approx(2.55, abs=0.05)

    res_down = MAP_EDITOR.plan_mode3_goal_route(
        cloud,
        start_ground=(7.5, 0.0, 2.55),
        goal_xy=(1.0, 2.0),
        goal_z_min=-0.8,
        goal_z_max=1.1,
        stair_skeleton=stair_skel,
    )
    assert res_down["ok"] is True
    assert res_down["waypoints"][0][2] == pytest.approx(2.55, abs=0.05)
    assert res_down["waypoints"][-1][2] == pytest.approx(-0.45, abs=0.05)


def test_map_editor_offline_http_api_roundtrip(tmp_path):
    import json
    import threading
    import urllib.request

    # Write a tiny ASCII PCD for offline server test
    pcd_file = tmp_path / "mini.pcd"
    lines = [
        "# .PCD v0.7",
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
    ]
    pts = []
    for ix in range(0, 21):
        for iy in range(-10, 11):
            pts.append((ix * 0.2, iy * 0.2, -0.45))
    lines.extend([f"WIDTH {len(pts)}", "HEIGHT 1", f"POINTS {len(pts)}", "DATA ascii"])
    lines.extend(f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in pts)
    pcd_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

    routes_dir = tmp_path / "routes"
    app_state = MAP_EDITOR.EditorAppState(
        pcd_path=str(pcd_file),
        maps_dir=str(tmp_path),
        routes_dir=str(routes_dir),
        body_height=0.45,
        ros_bridge=None,
    )
    server = MAP_EDITOR.create_http_server(app_state, host="127.0.0.1", port=0)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}"
        html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        assert "Mode 3" in html

        st = json.loads(urllib.request.urlopen(f"{base}/api/state").read().decode("utf-8"))
        assert st["online"] is False
        assert st["num_points"] == len(pts)

        req_plan = urllib.request.Request(
            f"{base}/api/plan_goal",
            data=json.dumps(
                {"goal_x": 3.2, "goal_y": 0.4, "start_xyz": [0.4, 0.0, -0.45], "z_min": -0.8, "z_max": 1.0}
            ).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        plan_resp = json.loads(urllib.request.urlopen(req_plan).read().decode("utf-8"))
        assert plan_resp["ok"] is True
        assert len(plan_resp["waypoints"]) >= 3

        req_save = urllib.request.Request(
            f"{base}/api/save_route",
            data=json.dumps(
                {"filename": "offline_test.yaml", "waypoints": plan_resp["waypoints"], "also_reverse": True}
            ).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        save_resp = json.loads(urllib.request.urlopen(req_save).read().decode("utf-8"))
        assert save_resp["ok"] is True
        assert os.path.isfile(save_resp["path"])
        assert os.path.isfile(save_resp["rev_path"])
        passed, errs, _, _ = VALIDATOR.validate_route(save_resp["path"], expected_frame="world")
        assert passed, f"Saved route failed validation: {errs}"
    finally:
        server.shutdown()
        server.server_close()


# ------------------------------------------------------------------------------
# Multi-floor splitting, stairwell bounding zone & 3D voxelized-inflation A* tests
# ------------------------------------------------------------------------------
def _build_synthetic_stairwell_cloud():
    """Construct a clean 2-floor building with a U-turn concrete stairwell + walls + central divider."""
    import numpy as np

    pts = []
    # 1F floor at z = 0.0: x in [-2.0, 1.5], y in [-1.0, 2.6]
    xs, ys = np.meshgrid(np.arange(-2.0, 1.55, 0.12), np.arange(-1.0, 2.65, 0.12))
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.zeros(xs.size))))

    # 2F floor at z = 3.0: x in [-2.0, 1.5], y in [-1.0, 2.6]
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 3.0))))

    # 2F ceiling at z = 6.2 (must be rejected as ceiling by floor detector!)
    pts.append(np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 6.2))))

    # Lower stair flight: x in [1.0, 4.0], y in [-0.6, 0.7], z ramps 0.0 -> 1.5
    lx, ly = np.meshgrid(np.arange(1.0, 4.05, 0.10), np.arange(-0.6, 0.72, 0.10))
    lz = 1.5 * (lx - 1.0) / 3.0
    pts.append(np.column_stack((lx.ravel(), ly.ravel(), lz.ravel())))

    # Half landing at z = 1.5: x in [4.0, 5.6], y in [-0.6, 2.2]
    mx, my = np.meshgrid(np.arange(4.0, 5.65, 0.10), np.arange(-0.6, 2.25, 0.10))
    pts.append(np.column_stack((mx.ravel(), my.ravel(), np.full(mx.size, 1.5))))

    # Upper stair flight: x in [1.0, 4.0], y in [0.9, 2.2], z ramps 1.5 -> 3.0 as x goes 4.0 -> 1.0
    ux, uy = np.meshgrid(np.arange(1.0, 4.05, 0.10), np.arange(0.9, 2.25, 0.10))
    uz = 1.5 + 1.5 * (4.0 - ux) / 3.0
    pts.append(np.column_stack((ux.ravel(), uy.ravel(), uz.ravel())))

    # Outer stairwell walls at y = -0.65 and y = 2.25, x in [-2.0, 5.7], z in [0.0, 6.2]
    wx, wz = np.meshgrid(np.arange(-2.0, 5.75, 0.15), np.arange(0.0, 6.25, 0.15))
    pts.append(np.column_stack((wx.ravel(), np.full(wx.size, -0.65), wz.ravel())))
    pts.append(np.column_stack((wx.ravel(), np.full(wx.size, 2.25), wz.ravel())))

    # Far end wall at x = 5.65, y in [-0.65, 2.25], z in [0.0, 6.2]
    ey, ez = np.meshgrid(np.arange(-0.65, 2.25, 0.15), np.arange(0.0, 6.25, 0.15))
    pts.append(np.column_stack((np.full(ey.size, 5.65), ey.ravel(), ez.ravel())))

    # Central divider wall between flights: x in [1.0, 4.0], y = 0.80, z in [0.0, 4.5]
    dx, dz = np.meshgrid(np.arange(1.0, 4.05, 0.12), np.arange(0.0, 4.55, 0.12))
    pts.append(np.column_stack((dx.ravel(), np.full(dx.size, 0.80), dz.ravel())))

    return np.vstack(pts).astype(np.float32)


def test_stairwell_floor_detection_inflation_and_3d_voxel_astar():
    design = STAIR_PLANNER.build_inflation_design_summary(1.35)
    assert design["robot_length_m"] == pytest.approx(0.820)
    assert design["robot_width_max_m"] == pytest.approx(0.506)
    assert design["inflate_hard_m"] == pytest.approx(0.30)
    assert design["inflate_soft_m"] == pytest.approx(0.58)
    assert design["ref_height_m"] == pytest.approx(0.50)

    cloud = _build_synthetic_stairwell_cloud()
    floors, stories, _landings = STAIR_PLANNER.detect_floors_and_heights(cloud)
    assert len(floors) == 2
    assert floors[0]["z_floor"] == pytest.approx(0.0, abs=0.12)
    assert floors[1]["z_floor"] == pytest.approx(3.0, abs=0.12)
    assert len(stories) == 1
    assert stories[0]["delta_h_m"] == pytest.approx(3.0, abs=0.15)

    zone = {
        "id": "stair_1_2",
        "name": "楼梯间 1F→2F",
        "from_floor": "floor_1",
        "to_floor": "floor_2",
        "x_min": 0.8,
        "x_max": 5.7,
        "y_min": -0.7,
        "y_max": 2.3,
        "z_min": -0.2,
        "z_max": 3.3,
        "entry_lower": [1.0, 0.05, 0.0],
        "entry_upper": [1.0, 1.55, 3.0],
        "ref_height_m": 0.50,
        "voxel_size_m": 0.15,
        "inflate_hard_m": 0.30,
        "inflate_soft_m": 0.58,
    }

    res_up = STAIR_PLANNER.plan_stairwell_3d_voxel_astar(
        cloud,
        start_ground=zone["entry_lower"],
        goal_ground=zone["entry_upper"],
        zone_bounds=zone,
    )
    assert res_up["ok"] is True, res_up.get("error")
    assert res_up["metrics"]["z_reversals"] == 0
    assert res_up["metrics"]["interior_min_clearance_m"] >= 0.30
    # Must go around the central divider (x > 4.0 on the landing at z ~ 1.5)
    assert max(p[0] for p in res_up["ground_waypoints"]) > 4.1
    # CoM trajectory must be offset by ref_height = 0.50 m
    for g_pt, c_pt in zip(res_up["ground_waypoints"], res_up["com_waypoints"]):
        assert c_pt[2] - g_pt[2] == pytest.approx(0.50, abs=1e-3)

    # Full multi-floor Mode 3 route stitching: 1F point1 -> stair1 -> [3D A*] -> stair2 -> 2F point2
    res_full = MAP_EDITOR.plan_mode3_goal_route(
        cloud,
        start_ground=(-1.2, 0.05, 0.0),
        goal_xy=(-1.2, 1.55),
        goal_z_min=2.65,
        goal_z_max=4.55,
        floors=floors,
        stairwell_zones=[zone],
        flat_lock_goal_z=3.0,
    )
    assert res_full["ok"] is True, res_full.get("error")
    assert res_full["route_kind"] == "multifloor_auto_stairwell_astar"
    assert res_full["waypoints"][0][2] == pytest.approx(0.0, abs=0.05)
    assert res_full["waypoints"][-1][2] == pytest.approx(3.0, abs=0.05)

    # Multi-floor user floor paths stitching: 1F multi-point path + 2F multi-point path
    res_conn = MAP_EDITOR.plan_multifloor_connected_route(
        cloud,
        floor_paths=[
            {"floor_id": "floor_1", "points": [[-1.4, -0.2, 0.0], [-0.4, 0.05, 0.0]]},
            {"floor_id": "floor_2", "points": [[-0.2, 1.55, 3.0], [-1.4, 1.55, 3.0]]},
        ],
        floors=floors,
        stairwell_zones=[zone],
    )
    assert res_conn["ok"] is True, res_conn.get("error")
    assert res_conn["route_kind"] == "multifloor_connected_floor_paths"
    assert res_conn["waypoints"][0][2] == pytest.approx(0.0, abs=0.05)
    assert res_conn["waypoints"][-1][2] == pytest.approx(3.0, abs=0.05)
    assert len(res_conn["waypoints"]) >= 8


def test_bridge_stairwell_zone_adaptive_profile_and_gait_switch():
    zones = [
        {
            "id": "stair_1_2",
            "name": "楼梯间 1F→2F",
            "x_min": 0.5,
            "x_max": 6.5,
            "y_min": -0.8,
            "y_max": 2.4,
            "z_min": -0.6,
            "z_max": 4.2,
        }
    ]
    # Outside stairwell -> flat profile
    prof_flat = BRIDGE.evaluate_zone_motion_profile(
        robot_xyz=(-2.0, 0.0, 0.0),
        stairwell_zones=zones,
        flat_limits=(0.45, 0.40, 0.65),
        stair_limits=(0.38, 0.35, 0.55),
        flat_gait=BRIDGE.GAIT_AGILE_FLAT,
    )
    assert prof_flat["in_stairwell"] is False
    assert prof_flat["profile"] == "flat"
    assert prof_flat["target_gait"] == BRIDGE.GAIT_AGILE_FLAT
    assert prof_flat["limits"] == pytest.approx((0.45, 0.40, 0.65))

    # Inside stairwell (including 0.25m pre-entry margin at x=0.35) -> enforces 0x3003 & stair limits
    prof_stair = BRIDGE.evaluate_zone_motion_profile(
        robot_xyz=(0.35, 0.1, 0.0),
        stairwell_zones=zones,
        flat_limits=(0.45, 0.40, 0.65),
        stair_limits=(0.38, 0.35, 0.55),
        flat_gait=BRIDGE.GAIT_AGILE_FLAT,
    )
    assert prof_stair["in_stairwell"] is True
    assert prof_stair["profile"] == "stairwell"
    assert prof_stair["active_zone_id"] == "stair_1_2"
    assert prof_stair["target_gait"] == BRIDGE.GAIT_AGILE_STAIR
    assert prof_stair["limits"] == pytest.approx((0.38, 0.35, 0.55))

    # Dynamic gait switch state machine reacts when target_gait changes from flat -> stair
    sm = BRIDGE.GaitSwitchStateMachine(target_gait="flat", enabled=True, reset_via_basic=True)
    assert sm.step(0.0, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_FLAT, is_stationary=True) == (None, True)
    sm.set_target_gait(BRIDGE.GAIT_AGILE_STAIR)
    assert sm.confirmed is False
    assert sm.step(1.0, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_FLAT, is_stationary=True) == (
        BRIDGE.GAIT_STANDARD_BASIC,
        False,
    )
    assert sm.step(1.2, motion_state=17, active_gait=BRIDGE.GAIT_STANDARD_BASIC, is_stationary=True) == (
        BRIDGE.GAIT_AGILE_STAIR,
        False,
    )
    assert sm.step(1.4, motion_state=17, active_gait=BRIDGE.GAIT_AGILE_STAIR, is_stationary=True) == (None, True)


def test_bridge_load_stairwell_zones_file_and_field_diag_gates(tmp_path):
    import json

    zfile = tmp_path / "demo.stairwell_zones.json"
    zfile.write_text(
        json.dumps(
            {
                "stairwell_zones": [
                    {
                        "id": "stair_1_2",
                        "name": "楼梯间 1F→2F",
                        "x_min": 3.5,
                        "x_max": 7.5,
                        "y_min": -10.5,
                        "y_max": -2.8,
                        "z_min": -0.74,
                        "z_max": 4.98,
                    }
                ]
            }
        ),
        encoding="utf-8",
    )
    loaded = BRIDGE.load_stairwell_zones_file(str(zfile))
    assert len(loaded) == 1
    assert loaded[0]["id"] == "stair_1_2"
    assert BRIDGE.load_stairwell_zones_file(str(tmp_path / "missing.json")) == []

    # Chassis pre-flight gate checks
    ok, reasons = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=17, hard_estop=False)
    assert ok and not reasons
    ok_bad, reasons_bad = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=1, hard_estop=False)
    assert not ok_bad and any("RL(17)" in r for r in reasons_bad)
    ok_hes, reasons_hes = FIELD_DIAG.evaluate_chassis_gate(motion_info_count=10, motion_state=17, hard_estop=True)
    assert not ok_hes and any("急停" in r for r in reasons_hes)

    # Planning pipeline gate checks
    ok_p, reasons_p = FIELD_DIAG.evaluate_plan_gate(
        odom_count=50,
        max_odom_jump_m=0.05,
        cloud_count=20,
        cloud_frame="base_link",
        bspline_count=4,
        cmd_vel_count=50,
        require_bspline=True,
    )
    assert ok_p and not reasons_p
    ok_fail, reasons_fail = FIELD_DIAG.evaluate_plan_gate(
        odom_count=50,
        max_odom_jump_m=0.50,
        cloud_count=20,
        cloud_frame="lidar_link",
        bspline_count=0,
        cmd_vel_count=0,
        require_bspline=True,
    )
    assert not ok_fail
    assert len(reasons_fail) == 4


def test_reloc_ground_cluster_and_stationary_drift_interlock():
    import numpy as np

    # 1. Wide Voronoi band [6.69..12.44] containing lower-floor ceiling sliver at z~7.0m
    #    AND true sloped upper-floor corridor (floor z~10.2m + walls up to 12.2m)
    lower_ceiling = np.column_stack([
        np.random.default_rng(1).uniform(23.2, 23.7, 25),
        np.random.default_rng(2).uniform(-53.3, -52.8, 25),
        np.random.default_rng(3).uniform(6.75, 7.15, 25),
    ])
    upper_floor = np.column_stack([
        np.random.default_rng(4).uniform(23.2, 23.7, 45),
        np.random.default_rng(5).uniform(-53.3, -52.8, 45),
        np.random.default_rng(6).uniform(10.15, 10.30, 45),
    ])
    upper_walls = np.column_stack([
        np.random.default_rng(7).uniform(23.2, 23.7, 40),
        np.random.default_rng(8).uniform(-53.3, -52.8, 40),
        np.random.default_rng(9).uniform(10.40, 12.10, 40),
    ])
    pts = np.vstack([lower_ceiling, upper_floor, upper_walls]).astype(np.float32)

    probe = MAP_EDITOR.estimate_ground_z_and_clearance(
        pts, x=23.46, y=-53.05, z_min=6.69, z_max=12.44, z_hint=8.94, flat_lock_z=None
    )
    # Must pick true upper floor (~10.20m), NOT lower-floor ceiling (~6.99m)!
    assert probe["z"] == pytest.approx(10.20, abs=0.15)

    # 2. Stationary drift interlock blocks launch when cmd_out==0 but odom drifts
    drifting, msg = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.34,
            "odom_drift_1s_m": 0.05,
            "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]},
        }
    )
    assert drifting is True and "漂移" in msg

    # Moving robot with non-zero cmd_out must NOT false-trigger drift alarm
    moving, _ = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.65,
            "odom_drift_1s_m": 0.60,
            "bridge_status": {"cmd_out": [0.65, 0.0, 0.0]},
        }
    )
    assert moving is False

    # Calm stationary robot passes cleanly
    calm, _ = MAP_EDITOR._check_pose_drift(
        {
            "odom_alive": True,
            "odom_speed_mps": 0.02,
            "odom_drift_1s_m": 0.01,
            "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]},
        }
    )
    assert calm is False


def test_bridge_odom_safety_watchdog():
    # 1. Fresh live odom passes
    ok, reason = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok is True and reason == ""

    # 2. Stale /lio/odom (>0.60s) kills motion
    ok_stale, reason_stale = BRIDGE.evaluate_odom_safety(
        now_mono=10.9,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok_stale is False and "odom_timeout" in reason_stale

    # 3. Sudden odom jump fault always trips kill-switch
    ok_jump, reason_jump = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=True,
        require_live_odom=False,
        has_active_motion=False,
    )
    assert ok_jump is False and reason_jump == "odom_jump_fault"

    # 4. No odom yet: allowed while stationary idle, blocked once motion is commanded
    ok_idle, _ = BRIDGE.evaluate_odom_safety(
        now_mono=5.0,
        latest_odom_mono=0.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=False,
    )
    assert ok_idle is True
    ok_no_odom, reason_no_odom = BRIDGE.evaluate_odom_safety(
        now_mono=5.0,
        latest_odom_mono=0.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
    )
    assert ok_no_odom is False and reason_no_odom == "no_odom"

    # 5. Dryrun (require_live_odom=False) does not block on timeout
    ok_dry, _ = BRIDGE.evaluate_odom_safety(
        now_mono=20.0,
        latest_odom_mono=1.0,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=False,
        has_active_motion=True,
    )
    assert ok_dry is True

    # 6. Stale /lio/odom queue backlog (e.g. 4.2s timestamp lag) trips immediately!
    ok_lag, reason_lag = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
        stamp_lag_sec=4.2,
        max_stamp_lag_sec=0.80,
    )
    assert ok_lag is False and "odom_stamp_lag" in reason_lag

    # Unsynced wall clock (>60s offset) does not false-trip; small lag (<0.8s) passes
    ok_small_lag, _ = BRIDGE.evaluate_odom_safety(
        now_mono=10.2,
        latest_odom_mono=10.1,
        timeout_sec=0.60,
        jump_fault=False,
        require_live_odom=True,
        has_active_motion=True,
        stamp_lag_sec=0.18,
        max_stamp_lag_sec=0.80,
    )
    assert ok_small_lag is True

    # Editor preflight also blocks launch when /lio/odom queue lag > 0.80s
    lag_blk, lag_msg = MAP_EDITOR._check_pose_drift(
        {"odom_alive": True, "odom_stamp_lag_sec": 3.5, "bridge_status": {"cmd_out": [0.0, 0.0, 0.0]}}
    )
    assert lag_blk is True and "延迟" in lag_msg


def test_route_start_proximity_hard_block():
    rp = {"x": 25.0, "y": -58.4, "z": 11.16}  # ground_z = 10.66 with body_height = 0.50

    # 1. Start anchored near robot passes cleanly
    blk, msg, dist, dz = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.05, -58.42, 10.66], [23.0, -56.0, 10.66]], body_height=0.50
    )
    assert blk is False and msg == ""
    assert dist < 0.1 and dz == pytest.approx(0.0, abs=0.02)

    # 2. Wrong floor (start at 4F z=4.44 vs dog on 5F ground z=10.66) hard-blocks
    blk_z, msg_z, _, dz_z = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.0, -58.4, 4.44], [24.0, -57.0, 4.44]], body_height=0.50
    )
    assert blk_z is True and "跨错楼层" in msg_z
    assert dz_z > 6.0

    # 3. Same floor but stale route starting 4.8m away hard-blocks
    blk_d, msg_d, dist_d, _ = MAP_EDITOR._check_route_start_proximity(
        rp, [[25.0, -53.6, 10.66], [25.0, -51.0, 10.66]], body_height=0.50
    )
    assert blk_d is True and "忘记清空旧路线" in msg_d
    assert dist_d == pytest.approx(4.8, abs=0.05)

    # 4. Missing robot pose or waypoints safely returns no-op
    assert MAP_EDITOR._check_route_start_proximity(None, [[0.0, 0.0, 0.0]], 0.50) == (False, "", None, None)
    assert MAP_EDITOR._check_route_start_proximity(rp, [], 0.50) == (False, "", None, None)


def test_occ_inflate_slice_keeps_both_sides_of_robot():
    import numpy as np

    # Two corridor walls spanning x in [-2.0, +4.4] around robot at rx=1.2 (both behind and ahead)
    xs_grid = np.arange(-2.0, 4.41, 0.12, dtype=np.float32)
    ys_walls = np.concatenate([
        np.arange(-2.6, -2.0, 0.12, dtype=np.float32),
        np.arange(-0.6, 0.0, 0.12, dtype=np.float32),
    ])
    gx, gy = np.meshgrid(xs_grid, ys_walls)
    xs = gx.ravel()
    ys = gy.ravel()
    zs = np.full_like(xs, 0.50)

    # Even with an aggressive cap (e.g., 300 < len(xs)), linspace must span both behind & ahead of robot
    out_xy = MAP_EDITOR._extract_occ_xy_slice(xs, ys, zs, rx=1.2, ry=-1.3, rz=0.50, max_pts=300)
    out_x = np.asarray(out_xy[0::2], dtype=np.float32)
    assert len(out_x) == 300
    assert float(out_x.min()) < 0.0  # behind robot preserved
    assert float(out_x.max()) > 4.0  # ahead of robot preserved (no +X vertical truncation)
    assert int(np.sum(out_x > 1.2)) > 100

    # Default cap (1200) retains all ~540 corridor cells without dropping any
    out_full = MAP_EDITOR._extract_occ_xy_slice(xs, ys, zs, rx=1.2, ry=-1.3, rz=0.50)
    assert len(out_full) // 2 == len(xs)

GUARD = _load_module("m20_collision_guard", "m20_collision_guard.py")
ZERO = (0., 0., 0.)
FORWARD = (0.55, 0., 0.)


def test_guard_packed_cloud():
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="base_link"), width=2, height=1,
        point_step=16, is_bigendian=False,
        fields=[types.SimpleNamespace(name=n, offset=i*4, datatype=7) for i, n in enumerate("xyz")],
        data=np.arange(8, dtype="<f4").tobytes())
    assert GUARD.cloud_xyz(msg).tolist() == [[0, 1, 2], [4, 5, 6]]
    msg.header.frame_id = "world"
    with pytest.raises(ValueError):
        GUARD.cloud_xyz(msg)
    assert BRIDGE._extract_motion_info_velocities(types.SimpleNamespace(data=object())) is None


@pytest.mark.parametrize("point, cmd, feedback, expected", [
    ((0.80, 0., 0.), FORWARD, ZERO, "obstacle"),
    ((0.80, 0., 0.), (0.1, 0., 0.), FORWARD, "obstacle"),
    ((-0.80, 0., 0.), FORWARD, ZERO, ""),
    ((-0.80, 0., 0.), (-0.55, 0., 0.), ZERO, "obstacle"),
    ((0.36, 0.36, 0.), (0., 0., 0.55), ZERO, "obstacle"),
    ((0.36, 0.36, 0.), FORWARD, ZERO, ""),
    ((0.20, 0., -0.5), FORWARD, ZERO, ""),
])
def test_guard_sweep(point, cmd, feedback, expected):
    guard = GUARD.CollisionGuard()
    guard.update_pose(ZERO, 0.)
    guard.observe(np.array([point]), 1., 1., 0.)
    assert guard.check(1., cmd, feedback) == expected


def test_guard_blind_side_memory_and_timeout():
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([[0.68, 0.31, 0.]]), 1., 1., 0.)
    g.update_pose((0.25, 0., 0.), 0.)
    g.update_pose((0.50, 0., 0.), 0.)
    far = np.array([[3., 0., 0.]])
    g.observe(far, 2., 2., 0.)
    assert g.check(2., FORWARD, ZERO) == "obstacle"
    assert g.check(2.4, FORWARD, ZERO) == "cloud_timeout"
    g.observe(far, 3.2, 3.2, 0.)
    assert g.check(3.2, FORWARD, ZERO) == "obstacle"
    g.observe(far, 3., 3.3, 0.)
    assert g.health(3.3) == "cloud_not_advancing"
    g.observe(far, 3.4, 4., 0.60)
    assert g.health(4.) == "cloud_stamp"
    assert g.update_pose((0.50, 0., 0.), math.pi/2)
    assert g.health(4.) == "pose_jump" and not g.frames


@pytest.mark.parametrize("rate", [10, 20])
@pytest.mark.parametrize("hit", [(0.8, 0., 0.), (0.1, 0.31, 0.)])
def test_single_return_survives_four_seconds_at_different_cloud_rates(rate, hit):
    g = GUARD.CollisionGuard()
    g.update_pose(ZERO, 0.)
    g.observe(np.array([hit]), 1., 1., 0.)
    for i in range(1, 4*rate+1):
        t = 1. + i/rate
        g.observe(np.array([[3., 0., 0.]]), t, t, 0.)
    assert g.check(5., FORWARD, ZERO) == "obstacle"
    assert not g.check(5.01, FORWARD, ZERO)
    assert len(g.frames) <= 4*rate


def test_exact_distance_field_and_grid_cache():
    mask = np.random.default_rng(9).random((19, 31)) < 0.05
    y, x = np.indices(mask.shape)
    expected = np.minimum.reduce([np.hypot(y-i, x-j) for i, j in np.argwhere(mask)])
    actual = STAIR_PLANNER.compute_2d_distance_field(mask, 0.11, max_dist_m=0.63)
    np.testing.assert_allclose(actual, np.minimum(0.11 * expected, 0.63), atol=1e-6)
    cache = MAP_EDITOR.PlanningCache(np.column_stack((x.ravel(), y.ravel(), x.ravel()*0)))
    grid = cache.grid(0., 0.1, 0.35, None)
    assert grid is cache.grid(0., 0.1, 0.35, None)
    assert grid is not cache.grid(0., 0.1, 0.40, None)


def test_astar_checks_actual_endpoints_and_preserves_short_turns():
    mask = np.zeros((5, 5), dtype=bool)
    mask[0, 1] = True
    grid = dict(x_min=0., y_min=0., resolution=1., width=5, height=5,
                inflated=mask, near_wall=mask)
    assert not MAP_EDITOR._line_of_sight_free(grid, (0.9, 0.1), (1.8, 2.1))
    assert not MAP_EDITOR._line_of_sight_free(grid, (0.5, 0.5), (1.5, 1.5))
    path, err = MAP_EDITOR.plan_2d_astar_path(grid, (0.9, 0.1), (1.8, 2.1))
    assert not err and all(MAP_EDITOR._line_of_sight_free(grid, a, b) for a, b in zip(path, path[1:]))
    assert MAP_EDITOR.plan_2d_astar_path(grid, (0.5, 0.5), (1.5, 0.5))[1]
    turn = [ZERO, (0.20, 0., 0.), (0.20, 0.8, 0.)]
    assert MAP_EDITOR._deduplicate_3d_waypoints(turn) == turn
    assert MAP_EDITOR._smooth_flat_waypoints_z(turn + [(0.20, 1., 0.4)])[-1][-1] == 0.4


def test_http_no_bypass_for_imported_path(tmp_path):
    sent = []
    status = dict(guard_reason="", motion_state=17, dryrun=False)
    fake = types.SimpleNamespace(
        publish_path=lambda wps, **kw: sent.append(wps) or 1,
        publish_stairwell_zones=lambda zones, **kw: 1,
        get_live_state=lambda: dict(robot_pose=dict(x=0., y=0., z=0.5), odom_alive=True,
                                    bridge_alive=True, planner_subscribers=1, bridge_status=status))
    app = MAP_EDITOR.EditorAppState(maps_dir=str(tmp_path), routes_dir=str(tmp_path))
    app.ros_bridge = fake
    x, y = np.mgrid[-1:3:0.1, -1:1:0.1]
    app.points = np.column_stack((x.ravel(), y.ravel(), x.ravel()*0))
    app.planning_cache = MAP_EDITOR.PlanningCache(app.points)
    srv = MAP_EDITOR.create_http_server(app, host="127.0.0.1", port=0)
    def submit():
        url = f"http://127.0.0.1:{srv.server_port}/api/publish_path"
        data = json.dumps(dict(waypoints=[ZERO, [2., 0., 0.]], force=True)).encode()
        try:
            with request.urlopen(request.Request(url, data, {"Content-Type": "application/json"}), timeout=3) as r:
                return json.load(r)
        except error.HTTPError as exc:
            assert exc.code == 400
            return json.load(exc)
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        assert submit()["ok"]
        status["guard_reason"] = "cloud_timeout"
        assert not submit()["ok"]
        status["guard_reason"] = ""
        app.points = np.vstack([app.points, [1., 0., 0.50]])
        app.planning_cache = MAP_EDITOR.PlanningCache(app.points)
        assert not submit()["ok"]
        assert len(sent) == 1
    finally:
        srv.shutdown()
        srv.server_close()
        thread.join()


def test_bridge_requires_fresh_path_spline_and_command_after_stop():
    bridge = object.__new__(BRIDGE.TwistToNavCmdBridge)
    bridge.editor_estop_active = bridge.soft_estop_active = bridge.hard_estop_active = False
    bridge.path_stamp_ns = bridge.spline_stamp_ns = bridge._path_seq = 0
    bridge.awaiting_spline = bridge.estop_wait_new_path = bridge.has_cmd = True
    bridge.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=12*10**9))
    bridge.get_logger = lambda: types.SimpleNamespace(info=lambda text: None)
    def stamp(seconds):
        return types.SimpleNamespace(sec=seconds, nanosec=0)
    bridge.map_frame, bridge.stair_map, bridge.stairwell_zones = "world", None, []
    bridge.stair_body_height, bridge.stair_up_vx = .50, 0.
    bridge.guard = GUARD.CollisionGuard()
    ns = types.SimpleNamespace
    path = ns(header=ns(stamp=stamp(8), frame_id="world"),
              poses=[ns(pose=ns(position=ns(x=x, y=0., z=0.))) for x in (0., 1.)])
    bridge._initial_path_callback(path)
    assert bridge.estop_wait_new_path
    path.header.stamp = stamp(12)
    bridge._initial_path_callback(path)
    assert not bridge.estop_wait_new_path and bridge.awaiting_spline and not bridge.has_cmd
    spline = types.SimpleNamespace(start_time=stamp(11), pos_pts=[1], knots=[1], order=3)
    bridge._bspline_callback(spline)
    assert bridge.awaiting_spline
    bridge.has_cmd = True
    spline.start_time = stamp(12)
    bridge._bspline_callback(spline)
    assert not bridge.awaiting_spline and not bridge.has_cmd
    bridge.estop_wait_new_path = True
    bridge._initial_path_callback(path)
    assert bridge.estop_wait_new_path


def test_grid_rounding_is_checked_and_preserves_endpoints():
    blocked = np.zeros((60, 60), dtype=bool)
    grid = dict(width=60, height=60, x_min=0., y_min=0., resolution=.05, inflated=blocked)
    legs = [(.1, .525), (2.025, .525), (2.025, 2.525)]
    path = MAP_EDITOR._round_grid_turns(grid, legs)
    assert path[0] == legs[0] and path[-1] == legs[-1] and len(path) == 5
    assert sum(math.dist(a, b) for a, b in zip(path, path[1:])) < 3.925
    blocked[11:, :40] = True
    path = MAP_EDITOR._round_grid_turns(grid, legs)
    assert all(MAP_EDITOR._line_of_sight_free(grid, a, b) for a, b in zip(path, path[1:]))


def test_previous_route_status_cannot_complete_new_route():
    bridge = object.__new__(MAP_EDITOR.Ros2EditorBridge)
    bridge._lock = threading.Lock()
    bridge._route_stamp = "200"
    bridge._route_status = "PENDING"
    bridge._on_route_status(types.SimpleNamespace(data="100 REACHED"))
    assert bridge._route_status == "PENDING"
    bridge._on_route_status(types.SimpleNamespace(data="200 TRACKING"))
    assert bridge._route_status == "TRACKING"


def test_floor_transfer_needs_matching_box_and_bridge_ack():
    floors = [dict(id="a", z_floor=0.), dict(id="b", z_floor=3.)]
    zones = [dict(id="ab", from_floor="a", to_floor="b", x_min=0., x_max=7.,
                  y_min=-1., y_max=1., z_min=-.1, z_max=3.6,
                  entry_lower=[0.,0.,0.], entry_upper=[6.,0.,3.])]
    ack = dict(gait_zone_bounds=MAP_EDITOR.zone_bounds(zones))
    route = [(0.,0.,0.), (3.,0.,1.5), (6.,0.,3.)]
    for pts in (route, route[::-1]):
        assert not MAP_EDITOR.transfer_error(pts, floors, zones, .5, ack)
        assert MAP_EDITOR.transfer_error(pts, floors, zones, .5, {})
        assert MAP_EDITOR.transfer_error(pts, floors, [], .5, ack)
    zones[0]["x_max"] = 1.
    assert MAP_EDITOR.transfer_error(route, floors, zones, .5, ack)
    assert not MAP_EDITOR.transfer_error([(0.,0.,0.), (3.,0.,.4)], floors, [], .5, {})


def test_field_bridge_check_rejects_stale_blocked_and_missing_dryrun():
    data = dict(dryrun=True, guard_reason="")
    check = FIELD_DIAG.bridge_issues
    assert not check(data, .4, 5)
    assert check(data, 1.3, 5) and check(None, 0, 10)
    assert check(data, .4, 0) and check({}, 0, 10)
    assert check(dict(data, guard_reason="cloud_timeout"), .4, 5)
    assert check(dict(data, editor_estop=True), .4, 5)
    assert check(dict(data, dryrun=False), .4, 0)
    assert not check(dict(data, dryrun=False, motion_state=17), .4, 0)


def test_newer_peer_does_not_replace_field_data(tmp_path):
    field, peer = tmp_path / "field", tmp_path / "peer"
    field.mkdir()
    peer.mkdir()
    names = ["a.pcd", "a.stairwell_zones.json", "a.yaml"]
    for name in names:
        (field / name).write_text("field")
        os.utime(field / name, (1, 1))
        (peer / name).write_text("example")
    (peer / "b.pcd").write_text("new")
    app = MAP_EDITOR.EditorAppState.__new__(MAP_EDITOR.EditorAppState)
    app.maps_dir = app.routes_dir = str(field)
    app.map_search_dirs = app.route_search_dirs = [str(field), str(peer)]
    assert app.sync_maps_from_peers() == {"copied_maps": ["b.pcd"], "copied_routes": []}
    assert all((field / name).read_text() == "field" for name in names)
    assert (field / "b.pcd").read_text() == "new"


def test_narrow_floor_retry_preserves_wall_and_support_checks(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene

    def plan(data, start, goal):
        cache = MAP_EDITOR.PlanningCache(data)
        return MAP_EDITOR._plan_floor_xy(cache, start, goal, -.5, (-3.3, 3.3),
                                         .10, .35, 1., True, False, [], "test")

    for phase in (.002, .017, .032, .075):
        for kind in ("straight", "offset", "door"):
            cloud, _, start, goal, _ = scene(kind, 1., phase)
            path, error = plan(cloud, start, (*goal, -.5))
            assert not error and path[0] == pytest.approx(start[:2]) and path[-1] == pytest.approx(goal)
    for kind in ("straight", "door"):
        cloud, _, start, goal, _ = scene(kind, .66, .017)
        assert plan(cloud, start, (*goal, -.5))[1]
    cloud, _, start, goal, _ = scene("offset", 1., .017)
    # Removing floor support and closing the entire width must both veto.
    no_support = cloud[(cloud[:, 0] < 1.) | (cloud[:, 0] > 2.) | (cloud[:, 2] > -.4)]
    assert plan(no_support, start, (*goal, -.5))[1]
    wall = np.array([[1.5, y, 0.] for y in np.arange(-.5, .55, .04)])
    assert plan(np.vstack((cloud, wall)), start, (*goal, -.5))[1]


def test_rotation_sweeps_the_side_wall_before_a_quarter_turn(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import separation

    wall = (-2., .50, 2., 2.)
    assert separation(0., 0., math.radians(15.), wall) > .05
    assert separation(0., .10, 0., wall) > .06
    assert separation(0., .10, math.radians(10.), wall) < 0.
    assert separation(0., 0., math.radians(45.), wall) < 0.


def test_spline_probe_humble_and_reader_matching():
    probe = types.SimpleNamespace(spline_sub=object(),
                                  count_publishers=lambda topic: int(topic == "/planning/bspline"))
    assert FIELD_DIAG._spline_publisher_visible(probe)
    probe.count_publishers = lambda _: 0
    assert not FIELD_DIAG._spline_publisher_visible(probe)
    probe.spline_sub = types.SimpleNamespace(get_publisher_count=lambda: 1)
    assert FIELD_DIAG._spline_publisher_visible(probe)
    probe.count_publishers = lambda _: 1
    probe.spline_sub.get_publisher_count = lambda: 0
    assert not FIELD_DIAG._spline_publisher_visible(probe)


def test_elbow_clearance_and_endpoints_in_both_editor_workflows(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import oriented_scene, plan

    radii = []
    for width in (1., 1.15, 1.35):
        for right, degrees in ((False, 0), (True, 30), (False, 135), (True, 270)):
            points, _, a, b, _ = oriented_scene("corner", width, .017, degrees, right)
            route, error = plan(points, a, b)
            assert route and not error
            out = MAP_EDITOR.plan_multifloor_connected_route(
                points, [dict(floor_id="floor_1", points=[a, (*b, -.5)])],
                [dict(id="floor_1", z_floor=-.5, z_min=-1., z_max=1.)], [])
            assert out["ok"] and out["validation"]["passed"]
            np.testing.assert_allclose(route, out["waypoints"], atol=.0002)
            np.testing.assert_allclose(route[0], a, atol=.0001)
            np.testing.assert_allclose(route[-1][:2], b, atol=.0001)
            grid = MAP_EDITOR._local_floor_grid(MAP_EDITOR.PlanningCache(points), (-4., -4.),
                                                (4., 4.), -.5, (-3.3, 3.3), .35)
            assert MAP_EDITOR._metric_edges_clear(grid, route, .35)
            edges = np.diff(np.asarray(route)[:, :2], axis=0)
            angles = np.unwrap(np.arctan2(edges[:, 1], edges[:, 0]))
            assert np.max(np.abs(np.diff(angles))) < .25
            if degrees == 0:
                radii.append(2. - np.linalg.norm(edges[0]))
    assert radii[0] < radii[1] < radii[2]


def test_bend_does_not_override_required_points_or_close_a_blocked_leg(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene, plan

    points, _, a, b, _ = scene("corner", 1., .017)
    pin = (1., .017, -.5)
    result = MAP_EDITOR.plan_multifloor_connected_route(
        points, [dict(floor_id="floor_1", points=[a, pin, (*b, -.5)])],
        [dict(id="floor_1", z_floor=-.5, z_min=-1., z_max=1.)], [])
    assert result["ok"] and any(math.dist(w, pin) < 1e-5 for w in result["waypoints"])
    wall = np.array([[x, .85, 0.] for x in np.arange(1.5, 2.51, .025)])
    assert plan(np.vstack([points, wall]), a, b)[1]
    floor_hole = (points[:, 1] > .6) & (points[:, 1] < 1.5) & (points[:, 2] < -.4)
    assert plan(points[~floor_hole], a, b)[1]


def test_editor_follows_oblique_turns_in_both_directions(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import plan

    # Two 1 m strips meet on the angle bisector. Keep the same arm lengths
    # and wall offsets while changing only the turn angle and its sign.
    for angle in (55, 60, 70, 75, 85, 95, 105, 110, 120):
        for sign in (-1, 1):
            theta = math.radians(sign * angle)
            v = np.array([math.cos(theta), math.sin(theta)])
            normal = np.array([-v[1], v[0]])
            cloud = []
            for h in [-.5, *np.arange(-.475, .5, .05), .5]:
                wall = abs(h) == .5
                count = 100 if wall else 65
                joint = np.array([-h * math.tan(theta/2), h])
                xy = np.vstack([np.linspace([-3., h], joint, count),
                                np.linspace(joint, 3.*v + h*normal, count)])
                cloud.append(np.c_[xy, np.full(len(xy), 0. if wall else -.5)])
            path, error = plan(np.vstack(cloud).astype(np.float32), (-2., 0., -.5), tuple(2.*v))
            assert path and not error, (angle, sign, error)
            edges = np.diff(np.asarray(path)[:, :2], axis=0)
            headings = np.unwrap(np.arctan2(edges[:, 1], edges[:, 0]))
            assert abs(headings[0]) < .01 and abs(headings[-1] - theta) < .01
            assert np.max(np.abs(np.diff(headings))) < math.radians(16)


def test_coupled_turns_keep_endpoints_and_avoid_the_divider(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import oriented_scene, plan, separation

    for kind, span, degrees, right in (
            ("chicane", .5, 0, False), ("chicane", 1.05, 45, True), ("chicane", 2.5, 15, True),
            ("hairpin", 1.05, 5, False), ("hairpin", 1.4, 75, True), ("hairpin", 3., 0, True)):
        points, walls, start, end, yaw = oriented_scene(kind, 1., .017, degrees, right, middle=span)
        path, error = plan(points, start, end)
        assert path and not error
        np.testing.assert_allclose(path[0], start, atol=.0001)
        np.testing.assert_allclose(path[-1][:2], end, atol=.0001)
        c, s = math.cos(yaw), math.sin(yaw)
        xy = np.asarray(path)[:, :2] @ [[c, -s], [s, c]]
        edges = np.diff(xy, axis=0)
        headings = np.unwrap(np.arctan2(edges[:, 1], edges[:, 0]))
        assert np.max(np.abs(np.diff(headings))) < .27
        for a, b, theta in zip(xy, xy[1:], headings):
            assert min(separation(x, y, theta, wall) for x, y in np.linspace(a, b, 8)
                       for wall in walls) > 0.


def test_return_bend_cannot_bridge_a_wall_or_unsupported_floor(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_passage import scene, plan

    points, _, a, b, _ = scene("hairpin", 1., .017, middle=1.6)
    wall = np.array([[x, .82, .0] for x in np.arange(1.5, 2.51, .025)])
    assert plan(np.vstack((points, wall)), a, b)[1]
    hole = (points[:, 1] > .40) & (points[:, 1] < 1.22) & (points[:, 2] < -.4)
    assert plan(points[~hole], a, b)[1]


def test_landing_is_centered_and_grade_monotone_in_both_directions(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_landing import route_for, stair_scene

    for depth in (1.2, 1.6, 2.):
        points, _, zone = stair_scene(depth, steps=True)
        for down in (False, True):
            route, err = route_for(points, zone, down)
            assert route and not err
            x, y, z = np.asarray(route).T
            assert np.all(np.diff(z) * (-1 if down else 1) >= -1e-5)
            assert x.max() == pytest.approx(4.+depth/2, abs=.04)
            between = (y > .10) & (y < 1.50)
            assert between.any() and np.all(x[between] > 4.)
            assert np.allclose(z[between], 1.5, atol=.03)


def test_landing_cannot_bridge_a_wall_or_unsupported_floor(monkeypatch):
    monkeypatch.syspath_prepend(os.path.dirname(__file__))
    from sim_m20_landing import route_for, stair_scene

    points, _, zone = stair_scene(1.6, steps=True)
    wall = np.array([[x, .8, z] for x in np.arange(4., 5.61, .04) for z in np.arange(1.5, 2.9, .04)])
    hole = ((points[:, 1] > .32) & (points[:, 1] < 1.28) &
            (points[:, 0] >= 4.) & (points[:, 2] <= 1.6))
    for scene in (np.vstack((points, wall)), points[~hole]):
        for down in (False, True):
            path, error = route_for(scene, zone, down)
            assert error and not path


def test_stair_correction_never_invents_rotation_or_overrides_braking():
    guard = GUARD.CollisionGuard()
    guard.update_pose(ZERO, 0.)
    target = (.15, 0., .4)
    ramp = (.05, 0., .15)
    guard.observe(np.array([[.545, 0., 0.]]), 1., 1., 0.)
    assert guard.check(1., target, ZERO, True) == "obstacle"
    only = BRIDGE.stair_heading_only
    assert only(guard, 1., target, ramp, ZERO, ZERO) == (0., 0., .15)
    assert only(guard, 1., target, ramp, FORWARD, ZERO) is None
    assert only(guard, 1., target, ramp, ZERO, FORWARD) is None
    assert only(guard, 1., target, (.04, 0., -.15), ZERO, ZERO) is None
    assert only(guard, 1., (.15, 0., 0.), ramp, ZERO, ZERO) is None
    assert only(guard, 1., (.15, .3, .4), ramp, ZERO, ZERO) is None
    assert only(guard, 1.5, target, ramp, ZERO, ZERO) is None
    # A point outside the current footprint but inside a rotating corner.
    guard.observe(np.array([[.51, -.25, 0.]]), 2., 2., 0.)
    assert only(guard, 2., target, ramp, ZERO, ZERO) is None


@pytest.fixture
def tread_scene():
    from sim_m20_landing import stair_scene
    from m20_stair_terrain import build_flights
    points, _, zone = stair_scene(1.2, steps=True)
    route = [(1., 0., 0.), (4., 0., 1.5), (4., 1.6, 1.5), (1., 1.6, 3.)]
    g = GUARD.CollisionGuard()
    g.zone_id = zone["id"]
    g.flights = build_flights(points, route, [zone], .50)
    assert len(g.flights) == 2
    return g, points, zone, route


def test_stair_prior_requires_surveyed_width_and_continuity(tread_scene):
    from m20_stair_terrain import build_flights
    g, points, zone, route = tread_scene
    for cloud in (None, points[np.abs(points[:, 1]) < .10],
                  points[np.abs(points[:, 0]-2.) > .30], points + [0., 0., .30]):
        assert not build_flights(cloud, route, [zone], .50)
    assert not build_flights(points, route[::-1], [zone], .50)
    assert not build_flights(points, route, [zone, zone], .50)
    assert not build_flights(points, route, [], .50)


def stair_scan(g, points, t=1., lag=0., yaw=0., pitch=-.42, roll=.09):
    # Construct a scan as seen by a tilted chassis, including both wheel tracks.
    from scipy.spatial.transform import Rotation
    rot = Rotation.from_euler("xyz", (roll, pitch, yaw))
    pos = np.array([1.8, 0., .90])
    g.update_pose(tuple(pos), yaw, tuple(rot.as_quat()), t-lag)
    local = rot.inv().apply(points-pos)
    g.observe(local, t, t, 0.)


def test_stair_compensates_pitch_and_roll_and_requires_current_route(tread_scene):
    g, points, _, _ = tread_scene
    stair_scan(g, points)
    assert g.up_limit(1., .70, .15) == .70
    assert g.matches > 20 and not g.extra_hits and g.stays_centered()
    assert g.check(1., (.70, 0., 0.), ZERO, True) == ""
    assert g.check(1., (.70, 0., 0.), ZERO, False) == "obstacle"
    assert g.up_limit(1.2, .70, .15) == .15
    g.zone_id = "other"
    assert g.up_limit(1., .70, .15) == .15
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"
    g.flights = []
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"


@pytest.mark.parametrize("mode", ["missing", "late", "edge", "short", "turn", "biased"])
def test_stair_no_boost_on_weak_or_inconsistent_returns(tread_scene, mode):
    g, p, _, _ = tread_scene
    if mode == "missing":
        g.flights = []
    if mode == "edge":
        p = p[p[:, 1] > .05]
    if mode == "short":
        p = p[p[:, 0] < 2.58]
    if mode == "biased":
        p = p + [0., 0., .18]
    stair_scan(g, p, lag=.09 if mode == "late" else 0., yaw=.40 if mode == "turn" else 0.)
    assert g.up_limit(1., .70, .15) == .15


@pytest.mark.parametrize("hit", [(2.50, .01, .93), (2.60, .06, 1.30), (2.60, .02, .87)])
def test_stair_unmapped_objects_survive_matching_and_memory(tread_scene, hit):
    g, points, _, _ = tread_scene
    stair_scan(g, np.vstack([points, hit]))
    assert g.extra_hits == 1
    assert g.check(1., (.70, 0., 0.), ZERO, True) == "obstacle"
    stair_scan(g, points, 5.)
    assert g.check(5., (.15, 0., 0.), (.70, 0., 0.), True) == "obstacle"
    assert g.check(5.01, (.70, 0., 0.), ZERO, True) == ""
