#!/usr/bin/env python3
"""山猫 M20 Pro 多楼层切分、层高测量、楼梯间 3D 体素化膨胀与自动寻路模块。

Multi-floor elevation detection, story-height measurement, stairwell bounding-zone
management, and 3D voxelized + M20 collision-volume inflated A* stairwell pathing.

设计依据（《山猫M20硬件参数》V1.0.4 第 2 页 & 第 9 页 §1.7）:
  - 机身总长 L_body = 0.820 m (半长 0.410 m)
  - 机身最大包络宽度 W_max = 0.506 m (半宽 R_lat = 0.253 m；正常站立内收 0.430 m)
  - 站立总高 H_stand = 0.570 m（质心/激光雷达参考高度 ref_height = 0.50 m）
  - 机身水平外接圆半径 R_circ = 0.5 * sqrt(0.820^2 + 0.506^2) = 0.482 m
  - 实测混凝土双跑楼梯单段净宽 W_stair ≈ 1.30 ~ 1.45 m

膨胀层尺寸推导（质心碰撞体积 -> 简化单点搜索的二层膨胀）:
  1. 硬膨胀半径 r_hard = 0.30 m（不可通行禁区）:
     覆盖机身最大横向半宽 0.253 m + 0.047 m 步态摆动/定位余量（与 planner_m20.yaml 中
     double_cylinder_radius = 0.30 m 严格对齐）。在 1.35 m 净宽楼梯段内保留约 0.75 m
     连续可通行走廊，避免直接使用外接圆 0.482 m 导致楼梯间“夹死”无解。
  2. 软膨胀居中/转弯半径 r_soft = 0.58 m（高代价梯度缓冲区）:
     覆盖机身 360° 原地转向外接圆半径 0.482 m + 0.10 m 安全裕度。在 [r_hard, r_soft]
     区间施加二次增长的贴墙代价，驱动路径在直跑段自动居中、在折返平台走出最大净空转弯弧。
  3. 垂直碰撞体（围绕质心 z_com = z_ground + ref_height, ref_height = 0.50 m）:
     检测 [z_ground + 0.40 m, z_ground + 1.05 m]（约 [z_com - 0.10 m, z_com + 0.55 m]），
     避开脚下 0.15~0.18 m 台阶踢面/踏面，同时完整覆盖两侧墙体、中间扶手栏杆（国标 0.90~1.05 m）
     与低矮障碍物。

纯 Python 3 + NumPy 实现，零 SciPy/Open3D 依赖，可在 GOS RK3588 ARM64 与 PC 离线直接运行。
"""

import heapq
import math
import time

import numpy as np

# ==============================================================================
# 山猫 M20 Pro 官方几何常量与默认 3D 体素膨胀参数
# ==============================================================================
M20_LENGTH_M = 0.820
M20_WIDTH_MAX_M = 0.506
M20_WIDTH_STAND_M = 0.430
M20_HEIGHT_M = 0.570
M20_R_LAT_M = 0.5 * M20_WIDTH_MAX_M  # 0.253 m
M20_R_CIRC_M = 0.5 * math.hypot(M20_LENGTH_M, M20_WIDTH_MAX_M)  # 0.482 m

DEFAULT_REF_HEIGHT_M = 0.50
DEFAULT_VOXEL_SIZE_M = 0.15
DEFAULT_INFLATE_HARD_M = 0.30
DEFAULT_INFLATE_SOFT_M = 0.58
DEFAULT_BODY_Z_LO_M = 0.40
DEFAULT_BODY_Z_HI_M = 1.05


def build_inflation_design_summary(stair_clear_width_m=1.35):
    """返回基于 M20 碰撞体积与楼梯净宽的膨胀层设计参数说明（供前端展示）。"""
    corridor_m = max(0.0, float(stair_clear_width_m) - 2.0 * DEFAULT_INFLATE_HARD_M)
    return {
        "robot_length_m": M20_LENGTH_M,
        "robot_width_max_m": M20_WIDTH_MAX_M,
        "robot_width_stand_m": M20_WIDTH_STAND_M,
        "robot_height_m": M20_HEIGHT_M,
        "r_lateral_m": round(M20_R_LAT_M, 3),
        "r_circumscribed_m": round(M20_R_CIRC_M, 3),
        "ref_height_m": DEFAULT_REF_HEIGHT_M,
        "voxel_size_m": DEFAULT_VOXEL_SIZE_M,
        "inflate_hard_m": DEFAULT_INFLATE_HARD_M,
        "inflate_soft_m": DEFAULT_INFLATE_SOFT_M,
        "body_z_band_m": [DEFAULT_BODY_Z_LO_M, DEFAULT_BODY_Z_HI_M],
        "typical_stair_width_m": round(float(stair_clear_width_m), 2),
        "hard_corridor_width_m": round(corridor_m, 2),
        "rationale": (
            f"M20 Pro 机身 {M20_LENGTH_M:.2f}×{M20_WIDTH_MAX_M:.3f}×{M20_HEIGHT_M:.2f} m"
            f"（半宽 {M20_R_LAT_M:.3f} m，外接圆 {M20_R_CIRC_M:.3f} m）；"
            f"硬膨胀 {DEFAULT_INFLATE_HARD_M:.2f} m 防碰撞且在 {stair_clear_width_m:.2f} m 楼梯留出 "
            f"{corridor_m:.2f} m 通行带；软膨胀 {DEFAULT_INFLATE_SOFT_M:.2f} m 驱动路径居中并保障折返平台转弯净空。"
        ),
    }


# ==============================================================================
# 1. 多楼层自动识别与层高测量（自动过滤室内天花板与半层折返平台）
# ==============================================================================
def detect_floors_and_heights(points, bin_size=0.10):
    """基于点云 Z 高程分布 + 站立净空 + 墙体/天花板包围度自动分楼层并测量层高 ΔH。

    Returns:
      (floors, story_heights, landings)
        - floors: list[dict] 主平层列表（1F, 2F, 3F, ...），按高程升序排列
        - story_heights: list[dict] 相邻楼层间层高 ΔH 与中间折返平台高程
        - landings: list[dict] 识别出的半层折返平台列表
    """
    if points is None or len(points) == 0:
        return [], [], []

    zs = points[:, 2]
    z_lo = float(np.floor(np.percentile(zs, 0.2) / bin_size) * bin_size)
    z_hi = float(np.ceil(np.percentile(zs, 99.8) / bin_size) * bin_size)
    edges = np.arange(z_lo, max(z_hi, z_lo + bin_size) + bin_size * 0.5, bin_size)
    hist, edges = np.histogram(zs, bins=edges)
    centers = 0.5 * (edges[:-1] + edges[1:])
    if len(hist) >= 3:
        smooth = np.convolve(hist.astype(np.float64), [0.25, 0.5, 0.25], mode="same")
    else:
        smooth = hist.astype(np.float64)

    gx = np.floor(points[:, 0] / 0.25).astype(np.int64)
    gy = np.floor(points[:, 1] / 0.25).astype(np.int64)
    cell_id = gx * 1000000 + gy

    bx = np.floor(points[:, 0] / 1.0).astype(np.int64)
    by = np.floor(points[:, 1] / 1.0).astype(np.int64)
    blk_id = bx * 1000000 + by

    min_bin_pts = max(25.0, float(smooth.max()) * 0.08)
    cands = []
    for i in range(len(centers)):
        if smooth[i] < min_bin_pts:
            continue
        left = smooth[i - 1] if i > 0 else -1.0
        right = smooth[i + 1] if i + 1 < len(smooth) else -1.0
        if not (smooth[i] >= left and smooth[i] >= right):
            continue
        zc = float(centers[i])
        m_surf = (zs >= zc - 0.14) & (zs <= zc + 0.14)
        surf_cells = np.unique(cell_id[m_surf])
        if len(surf_cells) < 12:
            continue

        # 1) 站立净空检查：[zc+0.35, zc+1.85] 内无顶板阻挡
        m_head = (zs >= zc + 0.35) & (zs <= zc + 1.85)
        head_cells = np.unique(cell_id[m_head])
        walk_cells = surf_cells[~np.isin(surf_cells, head_cells)]
        walk_ratio = len(walk_cells) / float(max(1, len(surf_cells)))

        # 2) 上方墙体包围度（3x3 的 1m 粗网格，[zc+0.45, zc+1.85]）
        s_coords = np.unique(np.column_stack((bx[m_surf], by[m_surf])), axis=0)
        m_wa = (zs >= zc + 0.45) & (zs <= zc + 1.85)
        wa_set = set(np.unique(blk_id[m_wa]).tolist())
        has_wall_ab = sum(
            1
            for cx, cy in s_coords
            if any(
                (int(cx + dx) * 1000000 + int(cy + dy)) in wa_set
                for dx in (-1, 0, 1)
                for dy in (-1, 0, 1)
            )
        )
        wall_ab_ratio = has_wall_ab / float(max(1, len(s_coords)))

        # 3) 房间天花板/上层楼板检查：[zc+2.05, zc+4.50]（真实室内地面上方 2~4.5m 有顶板，而天花板自身上方无顶板）
        m_ca = (zs >= zc + 2.05) & (zs <= zc + 4.50)
        ca_set = set(np.unique(blk_id[m_ca]).tolist())
        has_ceil_ab = sum(1 for cx, cy in s_coords if (int(cx) * 1000000 + int(cy)) in ca_set)
        ceil_ab_ratio = has_ceil_ab / float(max(1, len(s_coords)))

        # 4) 局部高程峰显著度
        lo_win = max(0, i - 5)
        hi_win = min(len(smooth), i + 6)
        bg_med = float(np.median(smooth[lo_win:hi_win]))
        prom = float(smooth[i]) / max(1.0, bg_med)

        z_exact = float(np.median(zs[m_surf]))
        cands.append(
            {
                "z": z_exact,
                "smooth": float(smooth[i]),
                "prom": prom,
                "area_m2": round(len(surf_cells) * 0.0625, 2),
                "walk_m2": round(len(walk_cells) * 0.0625, 2),
                "walk_ratio": walk_ratio,
                "wall_ab_ratio": wall_ab_ratio,
                "ceil_ab_ratio": ceil_ab_ratio,
                "score": float(smooth[i]) * (0.5 + prom) * (0.3 + walk_ratio),
                "is_landing": False,
            }
        )

    # 判断点云是否包含室内天花板（纯地面合成点云或露天场景自动回退不过滤天花板）
    has_ceilings = any(c["ceil_ab_ratio"] >= 0.55 for c in cands)
    filtered = []
    for c in cands:
        if has_ceilings:
            if c["wall_ab_ratio"] < 0.70 or c["ceil_ab_ratio"] < 0.60:
                continue
            if c["prom"] < 1.25 and c["walk_ratio"] < 0.25:
                continue
            if c["walk_ratio"] < 0.08:
                continue
        filtered.append(c)
    if not filtered:
        filtered = cands

    if not filtered:
        z_fb = round(float(np.percentile(zs, 10)), 3)
        return (
            [
                {
                    "id": "floor_1",
                    "floor_index": 1,
                    "name": f"1F (z={z_fb:+.2f}m)",
                    "z_floor": z_fb,
                    "z_min": round(z_fb - 0.35, 2),
                    "z_max": round(z_fb + 1.55, 2),
                    "area_m2": 0.0,
                    "walk_m2": 0.0,
                }
            ],
            [],
            [],
        )

    # 第一轮 NMS（1.4 m）：保留主平层与半层折返平台
    filtered.sort(key=lambda c: c["score"], reverse=True)
    merged = []
    for c in filtered:
        if all(abs(c["z"] - m["z"]) >= 1.4 for m in merged):
            merged.append(c)
    merged.sort(key=lambda c: c["z"])

    # 识别双跑楼梯中间半层折返平台（对称夹在两主层中间，半高 1.4~2.75 m，整层 <= 5.5 m）
    if len(merged) >= 3:
        idx = 1
        while idx < len(merged) - 1:
            dz_lo = merged[idx]["z"] - merged[idx - 1]["z"]
            dz_hi = merged[idx + 1]["z"] - merged[idx]["z"]
            if (
                1.4 <= dz_lo <= 2.75
                and 1.4 <= dz_hi <= 2.75
                and (dz_lo + dz_hi) <= 5.5
                and abs(dz_lo - dz_hi) <= 0.85
            ):
                merged[idx]["is_landing"] = True
                idx += 2
                continue
            idx += 1

    # 第二轮主平层 NMS（2.2 m）：剔除距上层主楼板 < 2.2 m 的下层天花板残留
    main_cands = [c for c in merged if not c["is_landing"]]
    main_cands.sort(key=lambda c: c["score"], reverse=True)
    main_floors = []
    for c in main_cands:
        if all(abs(c["z"] - m["z"]) >= 2.2 for m in main_floors):
            main_floors.append(c)
    main_floors.sort(key=lambda c: c["z"])
    if not main_floors:
        main_floors = merged[:1]

    floors = []
    for idx, c in enumerate(main_floors):
        zf = round(c["z"], 3)
        floors.append(
            {
                "id": f"floor_{idx + 1}",
                "floor_index": idx + 1,
                "name": f"{idx + 1}F (z={zf:+.2f}m)",
                "z_floor": zf,
                "z_min": round(zf - 0.35, 2),
                "z_max": round(zf + 1.55, 2),
                "area_m2": c["area_m2"],
                "walk_m2": c["walk_m2"],
            }
        )

    landings = [
        {"z": round(c["z"], 3), "area_m2": c["area_m2"], "walk_m2": c["walk_m2"]}
        for c in merged
        if c["is_landing"]
    ]

    story_heights = []
    for idx in range(len(floors) - 1):
        za = floors[idx]["z_floor"]
        zb = floors[idx + 1]["z_floor"]
        dh = round(zb - za, 3)
        mid_lands = [
            l["z"] for l in landings if za + 0.8 < l["z"] < zb - 0.8
        ]
        story_heights.append(
            {
                "id": f"stair_{idx + 1}_{idx + 2}",
                "from_floor": floors[idx]["id"],
                "to_floor": floors[idx + 1]["id"],
                "from_index": idx + 1,
                "to_index": idx + 2,
                "label": f"{idx + 1}F→{idx + 2}F",
                "delta_h_m": dh,
                "z_lower": za,
                "z_upper": zb,
                "landings_z": mid_lands,
            }
        )

    return floors, story_heights, landings


# ==============================================================================
# 2. 楼梯间坐标范围自动提议与区域判定
# ==============================================================================
def auto_propose_stairwell_zones(points, floors, story_heights):
    """根据相邻两层楼之间的斜坡/层间点云自动提议初始楼梯间坐标范围框（支持前端手动微调）。"""
    zones = []
    if points is None or len(points) == 0 or not story_heights:
        return zones

    zs = points[:, 2]
    for st in story_heights:
        za = float(st["z_lower"])
        zb = float(st["z_upper"])
        # 取两层楼的中间高程带（避开下层地面与上层楼板，聚焦楼梯跑道与折返平台）
        z_mid_lo = za + 0.45 * (zb - za) - 0.50
        z_mid_hi = za + 0.55 * (zb - za) + 0.50
        z_band_lo = max(za + 0.65, z_mid_lo)
        z_band_hi = min(zb - 0.65, z_mid_hi)
        if z_band_hi <= z_band_lo:
            z_band_lo, z_band_hi = za + 0.30, zb - 0.30

        # 进一步要求该 XY 位置在楼梯上下两段中都有中间高度点（剔除单层走廊的普通立墙）
        m_lo = (zs >= za + 0.55) & (zs <= za + 0.45 * (zb - za))
        m_hi = (zs >= za + 0.55 * (zb - za)) & (zs <= zb - 0.45)
        pts_lo = points[m_lo]
        pts_hi = points[m_hi]

        # 0.5 m 粗栅格交集定位同时包含上下跑段的楼梯井核心区
        cand_xy = None
        if len(pts_lo) > 30 and len(pts_hi) > 30:
            c_lo = set(
                (
                    np.floor(pts_lo[:, 0] / 0.5).astype(np.int64) * 100000
                    + np.floor(pts_lo[:, 1] / 0.5).astype(np.int64)
                ).tolist()
            )
            keys_hi = (
                np.floor(pts_hi[:, 0] / 0.5).astype(np.int64) * 100000
                + np.floor(pts_hi[:, 1] / 0.5).astype(np.int64)
            )
            in_both = np.isin(keys_hi, list(c_lo))
            if np.sum(in_both) > 40:
                cand_xy = pts_hi[in_both, :2]

        if cand_xy is None or len(cand_xy) < 40:
            m_mid = (zs >= z_band_lo) & (zs <= z_band_hi)
            sub_mid = points[m_mid]
            cand_xy = sub_mid[:, :2] if len(sub_mid) > 20 else points[:, :2]

        # 用 2D 密度峰值附近的分位数稳健框定楼梯井（避免远处走廊杂点拉大外框）
        if len(cand_xy) > 0:
            # 找 1.0m 粗块密度最高核心区域，取与其连通的主簇
            bx = np.floor(cand_xy[:, 0] / 1.0).astype(np.int32)
            by = np.floor(cand_xy[:, 1] / 1.0).astype(np.int32)
            uniq, counts = np.unique(np.column_stack((bx, by)), axis=0, return_counts=True)
            # 只保留密度 >= 峰值的 15% 的块，再取包含最密块的 8-连通分量
            thr = max(3, int(counts.max() * 0.15))
            dense_blocks = {
                (int(u[0]), int(u[1])) for u, c in zip(uniq, counts) if c >= thr
            }
            seed_idx = int(np.argmax(counts))
            seed = (int(uniq[seed_idx, 0]), int(uniq[seed_idx, 1]))
            cluster = set()
            stack = [seed]
            while stack:
                cur = stack.pop()
                if cur in cluster:
                    continue
                cluster.add(cur)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cur[0] + dx, cur[1] + dy)
                        if nb in dense_blocks and nb not in cluster:
                            stack.append(nb)
            xs_blk = [b[0] for b in cluster]
            ys_blk = [b[1] for b in cluster]
            x_min = round(float(min(xs_blk)) - 0.3, 2)
            x_max = round(float(max(xs_blk) + 1.0) + 0.3, 2)
            y_min = round(float(min(ys_blk)) - 0.3, 2)
            y_max = round(float(max(ys_blk) + 1.0) + 0.3, 2)
            # 防止异常过大（单栋常规楼梯井 <= 12m x 12m）
            if (x_max - x_min) > 14.0:
                xm = float(np.median(cand_xy[:, 0]))
                x_min, x_max = round(xm - 4.0, 2), round(xm + 4.0, 2)
            if (y_max - y_min) > 14.0:
                ym = float(np.median(cand_xy[:, 1]))
                y_min, y_max = round(ym - 4.0, 2), round(ym + 4.0, 2)
        else:
            x_min, x_max, y_min, y_max = -2.0, 6.0, -2.0, 3.0

        zones.append(
            {
                "id": st["id"],
                "name": f"楼梯间 {st['label']}",
                "from_floor": st["from_floor"],
                "to_floor": st["to_floor"],
                "label": st["label"],
                "x_min": x_min,
                "x_max": x_max,
                "y_min": y_min,
                "y_max": y_max,
                "z_min": round(za - 0.25, 2),
                "z_max": round(zb + 0.35, 2),
                "entry_lower": None,
                "entry_upper": None,
                "ref_height_m": DEFAULT_REF_HEIGHT_M,
                "voxel_size_m": DEFAULT_VOXEL_SIZE_M,
                "inflate_hard_m": DEFAULT_INFLATE_HARD_M,
                "inflate_soft_m": DEFAULT_INFLATE_SOFT_M,
                "auto_path": [],
                "auto_com_path": [],
                "auto_metrics": None,
            }
        )
    return zones


def normalize_stairwell_zone(raw_zone):
    """校验并规范化楼梯间坐标范围框字典。"""
    x0 = float(raw_zone.get("x_min", 0.0))
    x1 = float(raw_zone.get("x_max", 5.0))
    y0 = float(raw_zone.get("y_min", -1.0))
    y1 = float(raw_zone.get("y_max", 3.0))
    z0 = float(raw_zone.get("z_min", -0.6))
    z1 = float(raw_zone.get("z_max", 4.5))
    x_min, x_max = (min(x0, x1), max(x0, x1))
    y_min, y_max = (min(y0, y1), max(y0, y1))
    z_min, z_max = (min(z0, z1), max(z0, z1))

    def _opt_pt(val):
        if val is None or len(val) < 3:
            return None
        return [round(float(val[0]), 4), round(float(val[1]), 4), round(float(val[2]), 4)]

    zone = dict(raw_zone)
    zone["id"] = str(raw_zone.get("id") or "stair_1_2")
    zone["name"] = str(raw_zone.get("name") or zone["id"])
    zone["from_floor"] = str(raw_zone.get("from_floor") or "floor_1")
    zone["to_floor"] = str(raw_zone.get("to_floor") or "floor_2")
    zone["x_min"] = round(x_min, 3)
    zone["x_max"] = round(x_max, 3)
    zone["y_min"] = round(y_min, 3)
    zone["y_max"] = round(y_max, 3)
    zone["z_min"] = round(z_min, 3)
    zone["z_max"] = round(z_max, 3)
    zone["entry_lower"] = _opt_pt(raw_zone.get("entry_lower"))
    zone["entry_upper"] = _opt_pt(raw_zone.get("entry_upper"))
    zone["ref_height_m"] = round(max(0.20, min(1.00, float(raw_zone.get("ref_height_m", DEFAULT_REF_HEIGHT_M)))), 3)
    zone["voxel_size_m"] = round(max(0.08, min(0.30, float(raw_zone.get("voxel_size_m", DEFAULT_VOXEL_SIZE_M)))), 3)
    zone["inflate_hard_m"] = round(max(0.15, min(0.60, float(raw_zone.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M)))), 3)
    zone["inflate_soft_m"] = round(
        max(zone["inflate_hard_m"] + 0.05, min(1.20, float(raw_zone.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M)))),
        3,
    )
    if "auto_path" not in zone or not isinstance(zone["auto_path"], list):
        zone["auto_path"] = []
    if "auto_com_path" not in zone or not isinstance(zone["auto_com_path"], list):
        zone["auto_com_path"] = []
    return zone


def point_in_stairwell_zone(x, y, z, zone, margin_xy=0.0, margin_z=0.0):
    """判断 3D 坐标 (x, y, z) 是否位于指定楼梯间三维包围盒内（可选外扩预进入裕度）。"""
    if not zone:
        return False
    try:
        x_min = float(zone["x_min"]) - float(margin_xy)
        x_max = float(zone["x_max"]) + float(margin_xy)
        y_min = float(zone["y_min"]) - float(margin_xy)
        y_max = float(zone["y_max"]) + float(margin_xy)
        z_min = float(zone["z_min"]) - float(margin_z)
        z_max = float(zone["z_max"]) + float(margin_z)
    except (KeyError, TypeError, ValueError):
        return False
    return (x_min <= float(x) <= x_max) and (y_min <= float(y) <= y_max) and (z_min <= float(z) <= z_max)


def find_active_stairwell_zone(x, y, z, zones, margin_xy=0.25, margin_z=0.35):
    """返回包含当前机器人位姿 (x, y, z) 的首个楼梯间区域；不在楼梯间内时返回 None。"""
    for zone in zones or []:
        if point_in_stairwell_zone(x, y, z, zone, margin_xy=margin_xy, margin_z=margin_z):
            return zone
    return None


# ==============================================================================
# 3. 3D 体素化 + M20 碰撞体积膨胀层 + 3D A* 楼梯间自动寻路
# ==============================================================================
def compute_2d_distance_field(obstacle_mask, resolution, max_dist_m=1.1):
    """纯 NumPy 有界精确 2D 欧氏距离场（零 SciPy 依赖，60x60 网格耗时 < 1 ms）。"""
    h, w = obstacle_mask.shape
    if not np.any(obstacle_mask):
        return np.full((h, w), float(max_dist_m), dtype=np.float32)

    r_cells = max(1, int(math.ceil(max_dist_m / resolution)))
    max_r2 = (max_dist_m / resolution) ** 2
    d2 = np.full((h, w), max_r2, dtype=np.float32)
    d2[obstacle_mask] = 0.0

    obs = obstacle_mask
    for dy in range(-r_cells, r_cells + 1):
        for dx in range(-r_cells, r_cells + 1):
            dist2 = float(dx * dx + dy * dy)
            if dist2 == 0.0 or dist2 >= max_r2:
                continue
            y0_src = max(0, -dy)
            y1_src = min(h, h - dy)
            x0_src = max(0, -dx)
            x1_src = min(w, w - dx)
            y0_dst = max(0, dy)
            y1_dst = min(h, h + dy)
            x0_dst = max(0, dx)
            x1_dst = min(w, w + dx)
            sub_obs = obs[y0_src:y1_src, x0_src:x1_src]
            if np.any(sub_obs):
                view = d2[y0_dst:y1_dst, x0_dst:x1_dst]
                view[sub_obs] = np.minimum(view[sub_obs], dist2)

    return np.sqrt(d2) * float(resolution)


def _box_sum_3d(arr):
    """3x3x3 可分离三维滑动求和（纯 NumPy）。"""
    p = np.pad(arr, ((1, 1), (0, 0), (0, 0)), mode="constant")
    s = p[:-2] + p[1:-1] + p[2:]
    p = np.pad(s, ((0, 0), (1, 1), (0, 0)), mode="constant")
    s = p[:, :-2, :] + p[:, 1:-1, :] + p[:, 2:, :]
    p = np.pad(s, ((0, 0), (0, 0), (1, 1)), mode="constant")
    return p[:, :, :-2] + p[:, :, 1:-1] + p[:, :, 2:]


def _filter_linear_railings(mask_2d, res, min_len_m=0.90, min_aspect=2.0):
    """提取细长线状连通分量（楼梯扶手/栏杆），自动剔除建图时站在平台的紧凑人体鬼影团块。"""
    h, w = mask_2d.shape
    visited = np.zeros((h, w), dtype=bool)
    out = np.zeros((h, w), dtype=bool)
    ys, xs = np.nonzero(mask_2d)
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if visited[y0, x0]:
            continue
        comp = []
        stack = [(y0, x0)]
        visited[y0, x0] = True
        while stack:
            cy, cx = stack.pop()
            comp.append((cy, cx))
            for dy in (-1, 0, 1):
                ny = cy + dy
                if not (0 <= ny < h):
                    continue
                for dx in (-1, 0, 1):
                    nx = cx + dx
                    if 0 <= nx < w and not visited[ny, nx] and mask_2d[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        if len(comp) < 5:
            continue
        pts = np.asarray(comp, dtype=np.float64) * res
        pts_c = pts - pts.mean(axis=0)
        cov = (pts_c.T @ pts_c) / max(1, len(pts))
        evals = np.linalg.eigvalsh(cov)
        l_minor = math.sqrt(max(1e-6, float(evals[0]))) * 4.0 + res
        l_major = math.sqrt(max(1e-6, float(evals[1]))) * 4.0 + res
        if l_major >= min_len_m and (l_major / max(1e-3, l_minor)) >= min_aspect:
            for cy, cx in comp:
                out[cy, cx] = True
    return out


def plan_stairwell_3d_voxel_astar(
    points,
    start_ground,
    goal_ground,
    zone_bounds=None,
    voxel_size=DEFAULT_VOXEL_SIZE_M,
    ref_height=DEFAULT_REF_HEIGHT_M,
    inflate_hard_m=DEFAULT_INFLATE_HARD_M,
    inflate_soft_m=DEFAULT_INFLATE_SOFT_M,
    body_z_lo_offset=DEFAULT_BODY_Z_LO_M,
    body_z_hi_offset=DEFAULT_BODY_Z_HI_M,
    waypoint_spacing=0.75,
):
    """楼梯间 3D 体素化 -> 碰撞体积双层膨胀 -> 3D A* 自动生成无碰居中爬楼路径。

    工作流程:
      1. 按 `zone_bounds` 严格裁剪楼梯间 3D 区域并体素化（默认 0.15 m），避免远景走廊拖慢计算；
      2. 向量化 3x3x3 体素 PCA 法向估计：精确区分踏面/平台（|n_z| >= 0.30）与墙体/栏杆（|n_z| <= 0.30）；
      3. 建筑净空剔除：过滤位于真实踏面上方 0.60~1.85 m 的悬浮鬼影/低矮悬挑，确保始终贴合真实台阶；
      4. 围绕质心高度 `z_com = z_ground + ref_height`（默认 0.50 m）构建垂直碰撞体 `[+0.40, +1.05]` m，
         并施加 M20 碰撞体积双层膨胀（硬膨胀 r_hard=0.30 m 禁入 + 软膨胀 r_soft=0.58 m 二次居中代价）；
      5. 三级鲁棒搜索（严格全障碍 -> 结构墙+线状扶手 -> 踏面鬼影放宽），保证实测建图（含遥控操作员残影）
         与干净点云都能稳定求出贴合真实折返平台的无碰居中路径；
      6. 碰撞安全平滑 + 严格高程单调化 + 拐点保真重采样，同时返回地面航点（Mode 3 `/initial_path` 标准）
         与质心参考航点（`z_ground + ref_height`）及完整安全统计。
    """
    t0 = time.perf_counter()
    sx, sy, sz = float(start_ground[0]), float(start_ground[1]), float(start_ground[2])
    gx, gy, gz = float(goal_ground[0]), float(goal_ground[1]), float(goal_ground[2])
    ref_height = float(ref_height)
    inflate_hard_m = float(inflate_hard_m)
    inflate_soft_m = max(inflate_hard_m + 0.05, float(inflate_soft_m))

    if points is None or len(points) == 0:
        return {"ok": False, "error": "未加载先验点云地图，无法执行楼梯间 3D 体素寻路"}

    pad_xy = max(0.80, inflate_soft_m + 0.25)
    if zone_bounds is not None:
        x_lo = min(float(zone_bounds["x_min"]), sx, gx) - pad_xy
        x_hi = max(float(zone_bounds["x_max"]), sx, gx) + pad_xy
        y_lo = min(float(zone_bounds["y_min"]), sy, gy) - pad_xy
        y_hi = max(float(zone_bounds["y_max"]), sy, gy) + pad_xy
        z_lo = min(float(zone_bounds.get("z_min", min(sz, gz))), sz, gz) - 0.60
        z_hi = max(float(zone_bounds.get("z_max", max(sz, gz))), sz, gz) + 2.50
    else:
        x_lo, x_hi = min(sx, gx) - 3.5, max(sx, gx) + 3.5
        y_lo, y_hi = min(sy, gy) - 3.5, max(sy, gy) + 3.5
        z_lo, z_hi = min(sz, gz) - 0.60, max(sz, gz) + 2.50

    mask = (
        (points[:, 0] >= x_lo)
        & (points[:, 0] <= x_hi)
        & (points[:, 1] >= y_lo)
        & (points[:, 1] <= y_hi)
        & (points[:, 2] >= z_lo)
        & (points[:, 2] <= z_hi)
    )
    sub = points[mask]
    if len(sub) < 50:
        return {
            "ok": False,
            "error": f"楼梯间范围框内点云过少（仅 {len(sub)} 点），请扩大楼梯间坐标范围框",
        }

    res = float(voxel_size)
    nx = max(6, int(math.ceil((x_hi - x_lo) / res)))
    ny = max(6, int(math.ceil((y_hi - y_lo) / res)))
    nz = max(6, int(math.ceil((z_hi - z_lo) / res)))

    # 防止用户误框超大区域（如 40m×40m）导致内存膨胀：自动适度放大体素尺寸
    if nx * ny * nz > 450_000:
        scale = (nx * ny * nz / 350_000.0) ** (1.0 / 3.0)
        res = round(res * scale, 3)
        nx = max(6, int(math.ceil((x_hi - x_lo) / res)))
        ny = max(6, int(math.ceil((y_hi - y_lo) / res)))
        nz = max(6, int(math.ceil((z_hi - z_lo) / res)))

    ix = np.clip(((sub[:, 0] - x_lo) / res).astype(np.int32), 0, nx - 1)
    iy = np.clip(((sub[:, 1] - y_lo) / res).astype(np.int32), 0, ny - 1)
    iz = np.clip(((sub[:, 2] - z_lo) / res).astype(np.int32), 0, nz - 1)

    px = (sub[:, 0] - x_lo).astype(np.float64)
    py = (sub[:, 1] - y_lo).astype(np.float64)
    pz = (sub[:, 2] - z_lo).astype(np.float64)

    cnt = np.zeros((nz, ny, nx), dtype=np.int32)
    sx1 = np.zeros((nz, ny, nx), dtype=np.float64)
    sy1 = np.zeros((nz, ny, nx), dtype=np.float64)
    sz1 = np.zeros((nz, ny, nx), dtype=np.float64)
    sxx = np.zeros((nz, ny, nx), dtype=np.float64)
    sxy = np.zeros((nz, ny, nx), dtype=np.float64)
    sxz = np.zeros((nz, ny, nx), dtype=np.float64)
    syy = np.zeros((nz, ny, nx), dtype=np.float64)
    syz = np.zeros((nz, ny, nx), dtype=np.float64)
    szz = np.zeros((nz, ny, nx), dtype=np.float64)

    idx3 = (iz, iy, ix)
    np.add.at(cnt, idx3, 1)
    np.add.at(sx1, idx3, px)
    np.add.at(sy1, idx3, py)
    np.add.at(sz1, idx3, pz)
    np.add.at(sxx, idx3, px * px)
    np.add.at(sxy, idx3, px * py)
    np.add.at(sxz, idx3, px * pz)
    np.add.at(syy, idx3, py * py)
    np.add.at(syz, idx3, py * pz)
    np.add.at(szz, idx3, pz * pz)

    occ = cnt >= 1

    # 向量化 3x3x3 局部协方差 PCA 计算每个占据体素的精确表面法向 |n_z|
    n3 = _box_sum_3d(cnt.astype(np.float64))
    occ_idx = np.nonzero(occ & (n3 >= 6))
    normal_z = np.full((nz, ny, nx), -1.0, dtype=np.float32)

    if len(occ_idx[0]) > 0:
        n_v = n3[occ_idx]
        mx = _box_sum_3d(sx1)[occ_idx] / n_v
        my = _box_sum_3d(sy1)[occ_idx] / n_v
        mz = _box_sum_3d(sz1)[occ_idx] / n_v

        cov = np.empty((len(n_v), 3, 3), dtype=np.float64)
        cov[:, 0, 0] = _box_sum_3d(sxx)[occ_idx] / n_v - mx * mx
        cov[:, 0, 1] = cov[:, 1, 0] = _box_sum_3d(sxy)[occ_idx] / n_v - mx * my
        cov[:, 0, 2] = cov[:, 2, 0] = _box_sum_3d(sxz)[occ_idx] / n_v - mx * mz
        cov[:, 1, 1] = _box_sum_3d(syy)[occ_idx] / n_v - my * my
        cov[:, 1, 2] = cov[:, 2, 1] = _box_sum_3d(syz)[occ_idx] / n_v - my * mz
        cov[:, 2, 2] = _box_sum_3d(szz)[occ_idx] / n_v - mz * mz

        _evals, evecs = np.linalg.eigh(cov)
        normal_z[occ_idx] = np.abs(evecs[:, 2, 0]).astype(np.float32)

    is_floor_vox = occ & (normal_z >= 0.30)
    is_vert_vox = occ & (normal_z >= 0.0) & (normal_z <= 0.30)
    solid_tread = (cnt >= 2) & (normal_z >= 0.45)

    z_trip_min = min(sz, gz) - 0.35
    z_trip_max = max(sz, gz) + 0.35
    iz_trip_lo = max(0, int(math.floor((z_trip_min - z_lo) / res)))
    iz_trip_hi = min(nz - 1, int(math.ceil((z_trip_max - z_lo) / res)))

    dz_body_lo = max(2, int(round(body_z_lo_offset / res)))
    dz_body_hi = max(dz_body_lo + 2, int(round(body_z_hi_offset / res)))
    dz_wall_lo = max(dz_body_hi + 1, int(round(1.75 / res)))
    dz_wall_hi = max(dz_wall_lo + 2, int(round(2.35 / res)))
    # 净空过滤：剔除真实踏面上方 0.60~1.85 m 处的悬浮鬼影/头顶遮挡（0.60m 避开 0.25~0.45m 混凝土楼梯板厚）
    dz_veto_lo = max(4, int(round(0.60 / res)))
    dz_veto_hi = max(dz_veto_lo + 2, int(round(1.85 / res)))

    has_tall_walls = bool(np.sum(occ[min(nz - 1, iz_trip_lo + dz_wall_lo) :]) > 50)

    if zone_bounds is not None:
        xs_c = x_lo + (np.arange(nx) + 0.5) * res
        ys_c = y_lo + (np.arange(ny) + 0.5) * res
        in_x = (xs_c >= min(float(zone_bounds["x_min"]), sx, gx) - 0.35) & (
            xs_c <= max(float(zone_bounds["x_max"]), sx, gx) + 0.35
        )
        in_y = (ys_c >= min(float(zone_bounds["y_min"]), sy, gy) - 0.35) & (
            ys_c <= max(float(zone_bounds["y_max"]), sy, gy) + 0.35
        )
        in_zone_2d = np.outer(in_y, in_x)
    else:
        in_zone_2d = np.ones((ny, nx), dtype=bool)

    max_df_m = max(1.0, inflate_soft_m + 0.30)
    df_all = np.zeros((nz, ny, nx), dtype=np.float32)
    df_struct = np.zeros((nz, ny, nx), dtype=np.float32)
    trav_strict = np.zeros((nz, ny, nx), dtype=bool)
    trav_struct = np.zeros((nz, ny, nx), dtype=bool)

    # 缓存各层原始特征供 Pass 3（仅当 Pass 1 & Pass 2 均受直行操作员残影阻塞时按需启用）
    layer_cache = {}
    inflated_voxel_total = 0

    for k in range(iz_trip_lo, iz_trip_hi + 1):
        kb1, kb2 = min(nz, k + dz_body_lo), min(nz, k + dz_body_hi + 1)
        kw1, kw2 = min(nz, k + dz_wall_lo), min(nz, k + dz_wall_hi + 1)

        if kb1 < kb2:
            body_vox = np.sum(occ[kb1:kb2], axis=0)
            body_pts = np.sum(cnt[kb1:kb2], axis=0)
            vert_vox = np.sum(is_vert_vox[kb1:kb2], axis=0)
            obs_body = (body_vox >= 2) | (body_pts >= 4)
        else:
            body_vox = np.zeros((ny, nx), dtype=np.int32)
            body_pts = np.zeros((ny, nx), dtype=np.int32)
            vert_vox = np.zeros((ny, nx), dtype=np.int32)
            obs_body = np.zeros((ny, nx), dtype=bool)

        if has_tall_walls and kw1 < kw2:
            upper_wall = np.sum(occ[kw1:kw2], axis=0) >= 2
        else:
            upper_wall = np.zeros((ny, nx), dtype=bool)

        if has_tall_walls:
            full_wall = obs_body & upper_wall
            raw_railing = ((vert_vox >= 2) & (body_pts >= 8)) & (~full_wall)
            lin_railing = _filter_linear_railings(raw_railing, res, min_len_m=0.90, min_aspect=2.0)
            obs_struct = full_wall | lin_railing
        else:
            full_wall = obs_body
            obs_struct = obs_body

        d_a = compute_2d_distance_field(obs_body, res, max_dist_m=max_df_m)
        d_s = compute_2d_distance_field(obs_struct, res, max_dist_m=max_df_m)
        df_all[k] = d_a
        df_struct[k] = d_s

        kv1 = max(iz_trip_lo, k - dz_veto_hi)
        kv2 = max(iz_trip_lo, k - dz_veto_lo + 1)
        if kv1 < kv2:
            above_real_floor = np.any(solid_tread[kv1:kv2], axis=0)
        else:
            above_real_floor = np.zeros((ny, nx), dtype=bool)

        sup_k = is_floor_vox[k] & (~obs_struct) & (~above_real_floor)
        if np.any(sup_k):
            psup = np.pad(sup_k, 1, mode="constant")
            sup_bridged = (
                sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
            ) & (~is_vert_vox[k]) & (~obs_struct) & (~above_real_floor)
            trav_strict[k] = sup_bridged & in_zone_2d & (d_a >= inflate_hard_m)
            trav_struct[k] = sup_bridged & in_zone_2d & (d_s >= inflate_hard_m)
            inflated_voxel_total += int(np.sum(sup_bridged & in_zone_2d & (d_s < inflate_hard_m)))

        layer_cache[k] = (full_wall, vert_vox, body_pts, above_real_floor)

    def world_to_vox(wx, wy, wz):
        return (
            int(np.clip(math.floor((wx - x_lo) / res), 0, nx - 1)),
            int(np.clip(math.floor((wy - y_lo) / res), 0, ny - 1)),
            int(np.clip(math.floor((wz - z_lo) / res), 0, nz - 1)),
        )

    def vox_to_world(vx, vy, vz):
        return (
            x_lo + (vx + 0.5) * res,
            y_lo + (vy + 0.5) * res,
            z_lo + (vz + 0.5) * res,
        )

    going_up = 1 if gz >= sz else -1
    step_offsets = []
    for dx_s in (-1, 0, 1):
        for dy_s in (-1, 0, 1):
            if dx_s == 0 and dy_s == 0:
                continue
            dxy_m = math.hypot(dx_s, dy_s) * res
            for dz_s in (-1, 0, 1):
                dz_m = abs(dz_s) * res
                step_offsets.append((dx_s, dy_s, dz_s, math.sqrt(dxy_m * dxy_m + dz_m * dz_m)))

    def _run_astar(trav_grid, df_hard_check, df_soft_guide, mode_name):
        def snap(wx, wy, wz, max_r_xy=6, max_r_z=3):
            cx, cy, cz = world_to_vox(wx, wy, wz)
            best, best_sc = None, 1e18
            for dz_s in range(-max_r_z, max_r_z + 1):
                kz = cz + dz_s
                if not (iz_trip_lo <= kz <= iz_trip_hi):
                    continue
                for dy_s in range(-max_r_xy, max_r_xy + 1):
                    ky = cy + dy_s
                    if not (0 <= ky < ny):
                        continue
                    for dx_s in range(-max_r_xy, max_r_xy + 1):
                        kx = cx + dx_s
                        if 0 <= kx < nx and trav_grid[kz, ky, kx]:
                            sc = dx_s * dx_s + dy_s * dy_s + (dz_s * 2.0) ** 2
                            if sc < best_sc:
                                best_sc = sc
                                best = (kx, ky, kz)
            return best

        start_v = snap(sx, sy, sz)
        goal_v = snap(gx, gy, gz)
        if start_v is None or goal_v is None:
            return None, 0, f"{mode_name}: 起终点无邻近可通行体素"

        def heuristic(a, b):
            return math.sqrt(
                (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + ((a[2] - b[2]) * 1.1) ** 2
            ) * res

        soft_span = max(0.05, inflate_soft_m - inflate_hard_m)
        open_heap = [(heuristic(start_v, goal_v), 0.0, start_v)]
        g_score = {start_v: 0.0}
        came_from = {}
        closed = set()
        expansions = 0
        found = False
        while open_heap and expansions < 120000:
            _f, cur_g, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            if cur == goal_v:
                found = True
                break
            closed.add(cur)
            expansions += 1
            cx, cy, cz = cur
            for dx_s, dy_s, dz_s, step_dist in step_offsets:
                nx_i, ny_i, nz_i = cx + dx_s, cy + dy_s, cz + dz_s
                if not (0 <= nx_i < nx and 0 <= ny_i < ny and iz_trip_lo <= nz_i <= iz_trip_hi):
                    continue
                if not trav_grid[nz_i, ny_i, nx_i]:
                    continue
                nxt = (nx_i, ny_i, nz_i)
                if nxt in closed:
                    continue

                d_s = float(df_hard_check[nz_i, ny_i, nx_i])
                d_a = float(df_soft_guide[nz_i, ny_i, nx_i])
                wall_pen = (
                    1.60 * (((inflate_soft_m - d_s) / soft_span) ** 2) * step_dist
                    if d_s < inflate_soft_m
                    else 0.0
                )
                clutter_pen = (
                    0.15 * (((inflate_soft_m - d_a) / inflate_soft_m) ** 2) * step_dist
                    if d_a < inflate_soft_m
                    else 0.0
                )
                rev_pen = (
                    0.90 * abs(dz_s) * res
                    if (abs(gz - sz) > 0.5 and dz_s * going_up < 0)
                    else 0.0
                )
                cand_g = cur_g + step_dist + wall_pen + clutter_pen + rev_pen
                if cand_g < g_score.get(nxt, 1e18):
                    g_score[nxt] = cand_g
                    came_from[nxt] = cur
                    heapq.heappush(open_heap, (cand_g + heuristic(nxt, goal_v), cand_g, nxt))

        if not found:
            return None, expansions, f"{mode_name}: 未连通(探索 {expansions} 体素)"

        vox_path = [goal_v]
        cur = goal_v
        while cur in came_from:
            cur = came_from[cur]
            vox_path.append(cur)
        vox_path.reverse()
        return vox_path, expansions, None

    # 三级优先搜索策略：
    #   Pass 1: 严格全障碍（干净无残影地图优先）
    #   Pass 2: 结构墙 + 完整线状扶手（过滤折返平台静止操作员团块，严格保留中间扶手）
    #   Pass 3: 仅当 Pass 2 被跑道正中央直行操作员残影截断时，剔除平坦踏面正上方的操作员残影
    used_mode = "strict_all_obstacles"
    active_df = df_all
    active_trav = trav_strict
    vox_path, expansions, err1 = _run_astar(trav_strict, df_all, df_all, "strict")

    if vox_path is None:
        used_mode = "structural_full_railing"
        active_df = df_struct
        active_trav = trav_struct
        vox_path, expansions, err2 = _run_astar(trav_struct, df_struct, df_all, "structural")

        if vox_path is None and has_tall_walls:
            df_relaxed = np.zeros((nz, ny, nx), dtype=np.float32)
            trav_relaxed = np.zeros((nz, ny, nx), dtype=bool)
            for k in range(iz_trip_lo, iz_trip_hi + 1):
                full_wall, vert_vox, body_pts, above_real_floor = layer_cache[k]
                flat_floor_here = occ[k] & (normal_z[k] >= 0.55)
                raw_rail_3 = ((vert_vox >= 3) & (body_pts >= 12)) & (~full_wall) & (~flat_floor_here)
                lin_rail_3 = _filter_linear_railings(raw_rail_3, res, min_len_m=0.90, min_aspect=2.0)
                obs_r = full_wall | lin_rail_3
                d_r = compute_2d_distance_field(obs_r, res, max_dist_m=max_df_m)
                df_relaxed[k] = d_r
                sup_k = is_floor_vox[k] & (~obs_r) & (~above_real_floor)
                if np.any(sup_k):
                    psup = np.pad(sup_k, 1, mode="constant")
                    sup_bridged = (
                        sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
                    ) & (~is_vert_vox[k]) & (~obs_r) & (~above_real_floor)
                    trav_relaxed[k] = sup_bridged & in_zone_2d & (d_r >= inflate_hard_m)

            used_mode = "structural_ghost_relaxed"
            active_df = df_relaxed
            active_trav = trav_relaxed
            vox_path, expansions, err3 = _run_astar(trav_relaxed, df_relaxed, df_all, "ghost_relaxed")
            if vox_path is None:
                ms = (time.perf_counter() - t0) * 1000.0
                return {
                    "ok": False,
                    "error": (
                        f"3D 体素 A* 未找到无碰连通路径（{err1}; {err2}; {err3}，"
                        f"硬膨胀={inflate_hard_m:.2f}m，耗时 {ms:.0f} ms；"
                        "请检查楼梯间坐标范围框是否完整包住折返平台与起终点）"
                    ),
                }
        elif vox_path is None:
            ms = (time.perf_counter() - t0) * 1000.0
            return {
                "ok": False,
                "error": f"3D 体素 A* 未找到无碰连通路径（{err1}; {err2}，耗时 {ms:.0f} ms）",
            }

    # 路径还原 + 碰撞安全平滑 + 高程单调约束 + 保拐点重采样
    raw_pts = [vox_to_world(*v) for v in vox_path]
    raw_pts[0] = (sx, sy, sz)
    raw_pts[-1] = (gx, gy, gz)

    smoothed = [list(p) for p in raw_pts]
    for _ in range(8):
        nxt_pts = [list(p) for p in smoothed]
        for i in range(1, len(smoothed) - 1):
            px_s = 0.25 * smoothed[i - 1][0] + 0.50 * smoothed[i][0] + 0.25 * smoothed[i + 1][0]
            py_s = 0.25 * smoothed[i - 1][1] + 0.50 * smoothed[i][1] + 0.25 * smoothed[i + 1][1]
            pz_s = 0.25 * smoothed[i - 1][2] + 0.50 * smoothed[i][2] + 0.25 * smoothed[i + 1][2]
            vx, vy, vz = world_to_vox(px_s, py_s, pz_s)
            if active_df[vz, vy, vx] >= inflate_hard_m:
                nxt_pts[i] = [px_s, py_s, pz_s]
        smoothed = nxt_pts

    if abs(gz - sz) > 0.5:
        for i in range(1, len(smoothed) - 1):
            cand_z = min(gz, max(smoothed[i][2], smoothed[i - 1][2])) if going_up > 0 else max(gz, min(smoothed[i][2], smoothed[i - 1][2]))
            vx, vy, vz = world_to_vox(smoothed[i][0], smoothed[i][1], cand_z)
            if active_df[vz, vy, vx] >= inflate_hard_m:
                smoothed[i][2] = cand_z
            else:
                # 若微调 Z 触及相邻层膨胀边缘，仅保留不违背硬膨胀的最接近单调高程
                smoothed[i][2] = cand_z if abs(cand_z - smoothed[i][2]) < res * 0.5 else smoothed[i][2]

    sampled = [tuple(smoothed[0])]
    for i in range(1, len(smoothed) - 1):
        p_prev, p_cur = sampled[-1], tuple(smoothed[i])
        d = math.dist(p_prev, p_cur)
        keep_corner = False
        if d >= 0.45 and i + 1 < len(smoothed):
            v1x, v1y = p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]
            v2x, v2y = smoothed[i + 1][0] - p_cur[0], smoothed[i + 1][1] - p_cur[1]
            n1, n2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
            if n1 > 0.1 and n2 > 0.1:
                cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2)))
                if math.degrees(math.acos(cos_a)) > 28.0:
                    keep_corner = True
        if d >= waypoint_spacing or keep_corner:
            sampled.append(p_cur)
    if math.dist(sampled[-1], tuple(smoothed[-1])) < 0.35 and len(sampled) > 1:
        sampled[-1] = tuple(smoothed[-1])
    else:
        sampled.append(tuple(smoothed[-1]))

    clrs = []
    for px_p, py_p, pz_p in sampled:
        vx, vy, vz = world_to_vox(px_p, py_p, pz_p)
        clrs.append(round(float(active_df[vz, vy, vx]), 3))
    interior_clrs = clrs[1:-1] if len(clrs) > 2 else clrs

    max_slope = 0.0
    z_rev = 0
    total_len = 0.0
    for i in range(1, len(sampled)):
        p0, p1 = sampled[i - 1], sampled[i]
        total_len += math.dist(p0, p1)
        dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dz = p1[2] - p0[2]
        if dxy > 0.05:
            max_slope = max(max_slope, math.degrees(math.atan2(abs(dz), dxy)))
        if abs(gz - sz) > 0.5 and ((gz > sz and dz < -0.05) or (gz < sz and dz > 0.05)):
            z_rev += 1

    ground_wps = [[round(p[0], 4), round(p[1], 4), round(p[2], 4)] for p in sampled]
    com_wps = [[round(p[0], 4), round(p[1], 4), round(p[2] + ref_height, 4)] for p in sampled]
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    return {
        "ok": True,
        "mode": used_mode,
        "ground_waypoints": ground_wps,
        "com_waypoints": com_wps,
        "clearances": clrs,
        "metrics": {
            "runtime_ms": round(elapsed_ms, 1),
            "expansions": int(expansions),
            "num_points": len(ground_wps),
            "total_length_m": round(total_len, 2),
            "min_clearance_m": min(clrs) if clrs else None,
            "interior_min_clearance_m": min(interior_clrs) if interior_clrs else None,
            "mean_clearance_m": round(sum(clrs) / max(1, len(clrs)), 3),
            "max_slope_deg": round(max_slope, 1),
            "z_reversals": int(z_rev),
            "voxel_size_m": res,
            "grid_shape": [int(nx), int(ny), int(nz)],
            "traversable_voxels": int(np.sum(active_trav)),
            "inflated_blocked_voxels": int(inflated_voxel_total),
            "ref_height_m": ref_height,
            "inflate_hard_m": inflate_hard_m,
            "inflate_soft_m": inflate_soft_m,
            "solver_mode": used_mode,
        },
    }
