#!/usr/bin/env python3
"""Step 0 先验点云地图落盘拷贝与自动校验脚本（适配 Super-LIO 退出存图与仿真演练）。

Step 0 prior map persistence & validation tool:
  - **Super-LIO 真机模式（默认）**：Super-LIO 无 `/save_map` ROS 服务，需在 Step 0 建图期间
    保持 `lio.map.save_map=true`，遥控走完路线后按 `Ctrl+C` (SIGINT) 正常退出使其合并落盘
    至 `<save_map_dir>/<map_name>`；随后运行本脚本完成拷贝（如需要）并按 `step0_mapping.yaml`
    中的 `validation` 阈值执行完整性校验 (`validate_map.py`)。
  - **仿真/融合服务模式 (`--fusion-service`)**：仍支持调用 `/dual_lidar_fusion/save_pcd`
    触发仿真演练存盘并校验。

运行方式 / Usage:
  # 1. 真机 Super-LIO 退出落盘后直接校验（自动读取 step0_mapping.yaml 校验阈值）:
  ros2 run scan_planner save_map.py --pcd /ws/data/maps/building_1f_2f.pcd

  # 2. 从 Super-LIO 输出路径拷贝至持久化目标路径并校验:
  ros2 run scan_planner save_map.py \
    --source /ws/data/maps/building_1f_2f.pcd \
    --pcd /ws/data/maps/building_1f_2f_verified.pcd

  # 3. 仿真模式触发 dual_lidar_fusion 存盘并校验:
  ros2 run scan_planner save_map.py --call-fusion-service --pcd /tmp/scan_planner_maps/sim_demo.pcd
"""

import argparse
import os
import shutil
import sys
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from validate_map import validate_map  # noqa: E402


def load_step0_validation_defaults(config_path=""):
    """从 step0_mapping.yaml 读取默认校验阈值，避免配置与脚本脱节。"""
    candidates = []
    if config_path:
        candidates.append(config_path)
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(
            os.path.join(get_package_share_directory("scan_planner"), "config", "step0_mapping.yaml")
        )
    except Exception:
        pass
    candidates.append(os.path.abspath(os.path.join(SCRIPT_DIR, "..", "config", "step0_mapping.yaml")))

    for path in candidates:
        if path and os.path.isfile(path):
            with open(path, "r", encoding="utf-8") as handle:
                cfg = (yaml.safe_load(handle) or {}).get("step0_mapping", {})
            val = cfg.get("validation", {})
            out = cfg.get("output", {})
            default_pcd = os.path.join(
                out.get("map_dir", "/ws/data/maps"),
                f"{out.get('map_name', 'building_1f_2f')}.pcd",
            )
            return {
                "min_points": int(val.get("min_points", 5000)),
                "min_z_span": float(val.get("min_z_span_m", 1.0)),
                "max_nan_ratio": float(val.get("max_nan_ratio", 0.05)),
                "default_pcd": default_pcd,
            }
    return {
        "min_points": 5000,
        "min_z_span": 1.0,
        "max_nan_ratio": 0.05,
        "default_pcd": "/ws/data/maps/building_1f_2f.pcd",
    }


def trigger_fusion_save(service_name, timeout_sec, ros_argv):
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    rclpy.init(args=ros_argv)
    node = Node("step0_save_map_client")
    try:
        client = node.create_client(Trigger, service_name)
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return False, f"Service '{service_name}' not available within {timeout_sec:.1f}s"
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=max(5.0, timeout_sec * 3.0))
        if not future.done():
            return False, f"Service '{service_name}' call timed out"
        resp = future.result()
        if resp is None:
            return False, f"Service '{service_name}' returned empty response"
        return bool(resp.success), resp.message
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    defaults = load_step0_validation_defaults()

    parser = argparse.ArgumentParser(
        description="Step 0 Super-LIO map persistence copy & validation helper."
    )
    parser.add_argument("--config", default="", help="Optional step0_mapping.yaml path")
    parser.add_argument("--source", default="",
                        help="Optional source .pcd produced by Super-LIO to copy into --pcd")
    parser.add_argument("--pcd", default=defaults["default_pcd"],
                        help=f"Target .pcd file path to validate (default: {defaults['default_pcd']})")
    parser.add_argument("--call-fusion-service", action="store_true",
                        help="Trigger dual_lidar_fusion ~/save_pcd service (for sim verification)")
    parser.add_argument("--fusion-service", default="/dual_lidar_fusion/save_pcd")
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--min-points", type=int, default=None,
                        help=f"Validation min points (default from YAML: {defaults['min_points']})")
    parser.add_argument("--min-z-span", type=float, default=None,
                        help=f"Validation min Z span in meters (default from YAML: {defaults['min_z_span']})")
    parser.add_argument("--max-nan-ratio", type=float, default=None,
                        help=f"Validation max NaN ratio (default from YAML: {defaults['max_nan_ratio']})")
    parser.add_argument("--skip-validate", action="store_true")

    try:
        from rclpy.utilities import remove_ros_args
        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]
    args = parser.parse_args(cli_args)

    if args.config:
        defaults = load_step0_validation_defaults(args.config)

    min_points = defaults["min_points"] if args.min_points is None else args.min_points
    min_z_span = defaults["min_z_span"] if args.min_z_span is None else args.min_z_span
    max_nan_ratio = defaults["max_nan_ratio"] if args.max_nan_ratio is None else args.max_nan_ratio

    if args.call_fusion_service:
        ok, msg = trigger_fusion_save(args.fusion_service, args.timeout, sys.argv)
        if not ok:
            print(f"[ERROR] Fusion save failed: {msg}", file=sys.stderr)
            sys.exit(1)
        print(f"[INFO] Fusion save succeeded: {msg}")

    if args.source:
        src_abs = os.path.abspath(args.source)
        dst_abs = os.path.abspath(args.pcd)
        if not os.path.isfile(src_abs):
            print(f"[ERROR] Source PCD not found: {src_abs}", file=sys.stderr)
            sys.exit(1)
        if src_abs != dst_abs:
            os.makedirs(os.path.dirname(dst_abs), exist_ok=True)
            shutil.copy2(src_abs, dst_abs)
            print(f"[INFO] Copied Super-LIO map: {src_abs} -> {dst_abs}")

    if not os.path.isfile(args.pcd):
        print(
            f"[ERROR] Expected PCD file not found: {args.pcd}\n"
            "Note: Super-LIO saves the merged map on clean exit (Ctrl+C / SIGINT) when "
            "lio.map.save_map=true. Stop Step 0 mapping first, then run save_map.py.",
            file=sys.stderr,
        )
        sys.exit(1)

    if args.skip_validate:
        print(f"[OK] Map file present: {args.pcd} (validation skipped)")
        sys.exit(0)

    passed, _ = validate_map(
        args.pcd,
        min_points=min_points,
        min_z_span=min_z_span,
        max_nan_ratio=max_nan_ratio,
    )
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
