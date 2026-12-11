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
    assert "/m20/imu" in s0["output"]["bag_topics"]

    step1_cfg = yaml.safe_load(open(os.path.join(CONFIG_DIR, "step1_navigation.yaml"), "r", encoding="utf-8"))
    s1_real = step1_cfg["step1_navigation"]["real_robot"]
    assert s1_real["enable_imu_relay"] is True
    assert s1_real["bridge_rmw"] == "rmw_fastrtps_cpp"
    assert s1_real["topics"]["imu"] == "/m20/imu"
    assert s1_real["default_gait"] == "stair"
    assert s1_real["auto_set_gait"] is True
    assert s1_real["enable_map_editor"] is True
    assert s1_real["safety_limits"]["max_vx"] == pytest.approx(0.45)
    assert s1_real["safety_limits"]["max_vy"] == pytest.approx(0.40)
    assert s1_real["safety_limits"]["max_vyaw"] == pytest.approx(0.65)

    bridge_cfg = yaml.safe_load(
        open(os.path.join(CONFIG_DIR, "nav_cmd_bridge.yaml"), "r", encoding="utf-8")
    )["twist_to_nav_cmd_bridge"]["ros__parameters"]
    assert bridge_cfg["default_gait"] == "stair"
    assert bridge_cfg["target_gait"] == "stair"
    assert bridge_cfg["auto_set_gait"] is True
    assert bridge_cfg["max_vx"] == pytest.approx(0.45)
    assert bridge_cfg["max_vy"] == pytest.approx(0.40)
    assert bridge_cfg["max_vyaw"] == pytest.approx(0.65)
    assert bridge_cfg["stop_epsilon_y"] >= 0.10
    assert bridge_cfg["stop_epsilon_yaw"] >= 0.10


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
