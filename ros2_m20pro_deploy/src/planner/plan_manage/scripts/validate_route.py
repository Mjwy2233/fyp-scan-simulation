#!/usr/bin/env python3
"""Mode 3 连续 3D 路线离线校验脚本（上机前必查）。

Offline validator for SCAN-Planner Mode 3 3D reference path YAML files (corresponding to §4 C-20).

校验项 / Checks:
  1. YAML 结构符合 `reference_path_publisher.ros__parameters` 格式，`frame_id` 与定位/先验图一致；
  2. `waypoints` 长度 >= 6 且为 3 的倍数，全部为有限浮点数（无 NaN/Inf）；
  3. 相邻点间距合理性（提示 < 0.5 m 会被规划器抽稀，告警 > max_spacing 可能导致跨段切角）；
  4. 坡度校验（M20 敏捷楼梯步态 0x3003 最大爬坡 30°），以及单调升降方向异常提示；
  5. 可选起点距离校验 (`--start-xyz x y z`) 与先验地图包围盒校验 (`--pcd map.pcd`)。

运行方式 / Usage:
  ros2 run scan_planner validate_route.py \
    --route /ws/data/routes/route_1f_2f.yaml \
    --expected-frame world \
    --pcd /ws/data/maps/building_1f_2f.pcd
"""

import argparse
import math
import os
import sys
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from validate_map import inspect_pcd  # noqa: E402


def validate_route(
    route_path,
    expected_frame="world",
    max_spacing_m=2.5,
    max_slope_deg=32.0,
    start_xyz=None,
    max_start_dist_m=1.0,
    pcd_path=None,
    check_corridor=False,
):
    """校验 Mode 3 路线 YAML，返回 (passed: bool, errors: list[str], warnings: list[str], stats: dict)。"""
    errors = []
    warnings = []

    if not os.path.isfile(route_path):
        return False, [f"Route file not found: {route_path}"], warnings, {}

    with open(route_path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}

    params = data.get("reference_path_publisher", {}).get("ros__parameters", {})
    if not isinstance(params, dict):
        return False, ["Missing 'reference_path_publisher.ros__parameters' mapping"], warnings, {}

    frame_id = str(params.get("frame_id", "")).strip()
    if not frame_id:
        errors.append("frame_id is empty")
    elif expected_frame and frame_id != expected_frame:
        errors.append(f"frame_id='{frame_id}' does not match expected_frame='{expected_frame}'")

    raw_wps = params.get("waypoints")
    if not isinstance(raw_wps, list) or len(raw_wps) < 6 or len(raw_wps) % 3 != 0:
        errors.append("waypoints must be a flat list of at least 2 (x, y, z) triples")
        return False, errors, warnings, {"frame_id": frame_id}

    pts = []
    for i in range(0, len(raw_wps), 3):
        try:
            pt = (float(raw_wps[i]), float(raw_wps[i + 1]), float(raw_wps[i + 2]))
        except (TypeError, ValueError):
            errors.append(f"Waypoint #{i // 3 + 1} contains non-numeric value")
            continue
        if not all(math.isfinite(v) for v in pt):
            errors.append(f"Waypoint #{i // 3 + 1} contains NaN/Inf: {pt}")
            continue
        pts.append(pt)

    if len(pts) < 2:
        errors.append("Fewer than 2 valid finite waypoints")
        return False, errors, warnings, {"frame_id": frame_id}

    total_len = 0.0
    z_values = [p[2] for p in pts]
    z_min, z_max = min(z_values), max(z_values)
    overall_dz = pts[-1][2] - pts[0][2]
    slope_max = 0.0
    reversals = 0

    for i in range(1, len(pts)):
        p0, p1 = pts[i - 1], pts[i]
        d = math.dist(p0, p1)
        dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dz = p1[2] - p0[2]
        total_len += d

        if d < 1e-3:
            errors.append(f"Duplicate consecutive waypoints #{i} and #{i+1}")
            continue
        if d < 0.5 and i < len(pts) - 1:
            warnings.append(
                f"Segment {i}->{i+1} length {d:.2f}m < 0.50m (planner will thin intermediate point)"
            )
        if d > max_spacing_m:
            warnings.append(
                f"Segment {i}->{i+1} length {d:.2f}m > {max_spacing_m:.2f}m (risk of corner-cutting)"
            )

        slope_deg = math.degrees(math.atan2(abs(dz), max(1e-6, dxy)))
        slope_max = max(slope_max, slope_deg)
        if abs(dz) > 0.05 and slope_deg > max_slope_deg:
            warnings.append(
                f"Segment {i}->{i+1} slope {slope_deg:.1f} deg > {max_slope_deg:.1f} deg "
                f"(M20 stair limit is 30 deg; dz={dz:+.2f}m, dxy={dxy:.2f}m)"
            )

        # 如果整体是单向上楼或下楼，检查是否存在超过 8 cm 的反向 Z 抖动
        if abs(overall_dz) > 0.5:
            if (overall_dz > 0.0 and dz < -0.08) or (overall_dz < 0.0 and dz > 0.08):
                reversals += 1
                warnings.append(
                    f"Segment {i}->{i+1} reverses elevation against overall trend (dz={dz:+.2f}m)"
                )

    if start_xyz is not None:
        start_dist = math.dist(pts[0], tuple(start_xyz))
        if start_dist > max_start_dist_m:
            warnings.append(
                f"First waypoint is {start_dist:.2f}m away from robot start pose (> {max_start_dist_m:.2f}m)"
            )

    if pcd_path:
        pcd_stats = inspect_pcd(pcd_path)
        bmin, bmax = pcd_stats.get("bbox_min"), pcd_stats.get("bbox_max")
        if bmin is not None and bmax is not None:
            for idx, pt in enumerate(pts, 1):
                if not (
                    bmin[0] - 0.5 <= pt[0] <= bmax[0] + 0.5
                    and bmin[1] - 0.5 <= pt[1] <= bmax[1] + 0.5
                    and bmin[2] - 0.5 <= pt[2] <= bmax[2] + 0.5
                ):
                    warnings.append(
                        f"Waypoint #{idx} {pt} lies outside prior PCD map bbox "
                        f"X[{bmin[0]:.1f},{bmax[0]:.1f}] Y[{bmin[1]:.1f},{bmax[1]:.1f}] Z[{bmin[2]:.1f},{bmax[2]:.1f}]"
                    )

    if check_corridor and not errors:
        if not pcd_path:
            errors.append("A prior PCD is required for --check-corridor")
        else:
            from map_route_editor import PlanningCache, execution_route_error, load_pcd_points
            problem = execution_route_error(PlanningCache(load_pcd_points(pcd_path)), pts)
            if problem:
                errors.append(problem)

    stats = {
        "frame_id": frame_id,
        "num_points": len(pts),
        "total_length_m": total_len,
        "z_min_m": z_min,
        "z_max_m": z_max,
        "overall_dz_m": overall_dz,
        "max_slope_deg": slope_max,
        "z_reversals": reversals,
    }
    return len(errors) == 0, errors, warnings, stats


def main():
    parser = argparse.ArgumentParser(description="Validate SCAN-Planner Mode 3 3D route YAML.")
    parser.add_argument("--route", required=True, help="Path to route YAML file")
    parser.add_argument("--expected-frame", default="world", help="Expected global frame ID")
    parser.add_argument("--max-spacing", type=float, default=2.5, help="Max recommended spacing (m)")
    parser.add_argument("--max-slope-deg", type=float, default=32.0, help="Slope warning threshold (deg)")
    parser.add_argument("--start-xyz", nargs=3, type=float, default=None,
                        help="Optional robot starting ground xyz to check proximity to waypoint #1")
    parser.add_argument("--pcd", default="", help="Optional prior map .pcd for bounding-box check")
    parser.add_argument("--check-corridor", action="store_true",
                        help="Check the full swept center band and terrain support as in the web editor")
    args = parser.parse_args()

    passed, errors, warnings, stats = validate_route(
        args.route,
        expected_frame=args.expected_frame,
        max_spacing_m=args.max_spacing,
        max_slope_deg=args.max_slope_deg,
        start_xyz=args.start_xyz,
        pcd_path=args.pcd or None,
        check_corridor=args.check_corridor,
    )

    print("========== Mode 3 Route Validation Report ==========")
    print(f"File       : {os.path.abspath(args.route)}")
    if stats:
        print(f"Frame      : {stats.get('frame_id')}")
        print(f"Waypoints  : {stats.get('num_points')} (total length: {stats.get('total_length_m', 0.0):.2f} m)")
        if "z_min_m" in stats:
            print(
                f"Z Range    : [{stats['z_min_m']:.2f}, {stats['z_max_m']:.2f}] m "
                f"(overall dz={stats['overall_dz_m']:+.2f} m, max slope={stats['max_slope_deg']:.1f} deg)"
            )
    if warnings:
        print(f"Warnings ({len(warnings)}):")
        for w in warnings:
            print(f"  [WARN] {w}")
    if errors:
        print(f"Errors ({len(errors)}):")
        for e in errors:
            print(f"  [ERROR] {e}")
        print("Status     : FAILED")
        sys.exit(1)

    print("Status     : PASSED")
    sys.exit(0)


if __name__ == "__main__":
    main()
