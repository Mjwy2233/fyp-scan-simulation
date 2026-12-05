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
