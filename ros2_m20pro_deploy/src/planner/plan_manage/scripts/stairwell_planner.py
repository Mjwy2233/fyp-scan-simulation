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


def zone_bounds(zones):
    """Compact, comparable snapshot of the exact boxes used by the gait bridge."""
    keys = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
    return [[z["id"], *(round(float(z[key]), 3) for key in keys)] for z in zones]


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

    # Squared Euclidean distance is separable. Each pass reads the unmodified
    # previous axis, so offsets cannot accumulate within the same pass.
    for axis in (0, 1):
        prev = np.swapaxes(d2, 0, axis).copy()
        out = np.swapaxes(d2, 0, axis)
        for delta in range(1, min(r_cells + 1, len(prev))):
            cost = delta * delta
            np.minimum(out[delta:], prev[:-delta] + cost, out=out[delta:])
            np.minimum(out[:-delta], prev[delta:] + cost, out=out[:-delta])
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


def _fit_switchback(path, sub, spacing, res, clearance, trav, hard, origin):
    """Center a two-flight return on a measured landing, with a voxel veto."""
    ref = np.asarray(path, dtype=float)
    a, b = ref[0], ref[-1]
    span = np.linalg.norm(b[:2] - a[:2])
    if not 1. <= span <= 3. or abs(b[2]-a[2]) < .8 or len(ref) < 6:
        return None
    n = (b[:2] - a[:2])/span
    u = np.array([n[1], -n[0]])
    if (ref[len(ref)//2, :2]-a[:2]) @ u < 0:
        u *= -1
    lateral = (ref[:, :2]-a[:2]) @ n
    forward = (ref[:, :2]-a[:2]) @ u
    mid = np.flatnonzero((lateral[:-1] <= span/2) & (lateral[1:] > span/2))
    if len(mid) != 1 or np.min(np.diff(lateral)) < -.20:
        return None
    i = mid[0]
    t = (span/2-lateral[i])/(lateral[i+1]-lateral[i])
    cross = forward[i] + t*(forward[i+1]-forward[i])
    level = ref[i, 2] + t*(ref[i+1, 2]-ref[i, 2])
    if cross < 1.5 or not .25 < (level-a[2])/(b[2]-a[2]) < .75:
        return None
    # Estimate the deck from the supported crossing and bracket it between
    # the end of the divider and the opposing wall in the body-height band.
    near = sub[np.abs((sub[:, :2]-a[:2]) @ n - span/2) <= .10]
    along = (near[:, :2]-a[:2]) @ u
    deck = near[(np.abs(along-cross) < .25) & (np.abs(near[:, 2]-level) < .10), 2]
    if len(deck) < 4 or np.ptp(deck) > .08:
        return None
    level = float(np.median(deck))
    wall = along[(near[:, 2] > level+.30) & (near[:, 2] < level+.85)]
    before, after = wall[wall < cross], wall[wall > cross]
    if not len(before) or not len(after):
        return None
    run, far = float(before.max()), float(after.min())
    depth = far-run
    if not 1. <= depth <= 3. or run < 1.5 or max(abs(level-a[2]), abs(b[2]-level)) > .72*run:
        return None
    if np.any((forward < run-.25) & (np.minimum(abs(lateral), abs(lateral-span)) > .4)):
        return None
    # Both tangencies must be on the landing. Keep the two inclined lines
    # on their respective sides of the well, including on descent.
    r = min(span/2, depth/2)
    center = run + depth/2
    angle = np.linspace(0., math.pi/2, 9)
    x = center - r + r*np.sin(angle)
    y = r*(1.-np.cos(angle))
    landing = [(xx, yy) for xx, yy in zip(x, y)]
    landing += [(xx, span-yy) for xx, yy in zip(x[::-1], y[::-1])]
    samples = max(2, math.ceil(run/max(.3, spacing)))
    start = np.array([*(a[:2]+run*u), level])
    end = np.array([*(b[:2]+run*u), level])
    out = list(np.linspace(a, start, samples+1))
    for xx, yy in landing:
        point = np.array([*(a[:2]+xx*u+yy*n), level])
        if np.linalg.norm(point-out[-1]) >= .05:
            out.append(point)
    if np.linalg.norm(out[-1]-end) < .05:
        out.pop()
    out.extend(np.linspace(end, b, samples+1))
    # Check edges too, including floor support and the original hard margin.
    probes = np.vstack([np.linspace(p, q, max(2, math.ceil(math.dist(p, q)/(.45*res))+1))
                        for p, q in zip(out, out[1:])])
    idx = np.floor((probes-np.asarray(origin))/res).astype(int)[:, ::-1]
    if np.any(idx < 0) or np.any(idx >= trav.shape):
        return None
    z, y, x = idx.T
    if np.any(clearance[z, y, x] < hard):
        return None
    supported = np.logical_or.reduce([trav[np.clip(z+k, 0, trav.shape[0]-1), y, x] for k in (-1, 0, 1)])
    if not supported.all():
        return None
    return list(map(tuple, out))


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
    # 实墙顶高下限设在 1.95 m（高于站立跟随操作员头顶 <=1.85 m），避免将半层平台操作员误判为实墙
    dz_wall_lo = max(dz_body_hi + 1, int(round(1.95 / res)))
    dz_wall_hi = max(dz_wall_lo + 2, int(round(2.55 / res)))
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

        kv1 = max(iz_trip_lo, k - dz_veto_hi)
        kv2 = max(iz_trip_lo, k - dz_veto_lo + 1)
        if kv1 < kv2:
            above_real_floor = np.any(solid_tread[kv1:kv2], axis=0)
        else:
            above_real_floor = np.zeros((ny, nx), dtype=bool)

        # 几何跌落/中隔栏检测：位于机身高度带的立面障碍，若下方附近无连续平层/踏面支撑，
        # 说明其处于双跑楼梯中隔栏或楼梯井悬空边缘（绝非平地上行走的操作员残影）
        k_fl0 = max(iz_trip_lo, k - 1)
        k_fl1 = min(nz, k + 2)
        raw_fl = np.any(is_floor_vox[k_fl0:k_fl1], axis=0) & (~above_real_floor)
        pfl = np.pad(raw_fl, 1, mode="constant")
        floor_near_k = raw_fl | pfl[:-2, 1:-1] | pfl[2:, 1:-1] | pfl[1:-1, :-2] | pfl[1:-1, 2:]
        dropoff_obs = (vert_vox >= 2) & (body_pts >= 8) & (~floor_near_k)

        if has_tall_walls:
            full_wall = obs_body & upper_wall
            raw_railing = ((vert_vox >= 2) & (body_pts >= 8)) & (~full_wall)
            lin_railing = _filter_linear_railings(raw_railing, res, min_len_m=0.90, min_aspect=2.0)
            obs_struct = full_wall | lin_railing | dropoff_obs
        else:
            full_wall = obs_body
            lin_railing = np.zeros((ny, nx), dtype=bool)
            obs_struct = obs_body

        d_a = compute_2d_distance_field(obs_body, res, max_dist_m=max_df_m)
        d_s = compute_2d_distance_field(obs_struct, res, max_dist_m=max_df_m)
        df_all[k] = d_a
        df_struct[k] = d_s

        sup_k = is_floor_vox[k] & (~obs_struct) & (~above_real_floor)
        if np.any(sup_k):
            psup = np.pad(sup_k, 1, mode="constant")
            sup_bridged = (
                sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
            ) & (~is_vert_vox[k]) & (~obs_struct) & (~above_real_floor)
            trav_strict[k] = sup_bridged & in_zone_2d & (d_a >= inflate_hard_m)
            trav_struct[k] = sup_bridged & in_zone_2d & (d_s >= inflate_hard_m)
            inflated_voxel_total += int(np.sum(sup_bridged & in_zone_2d & (d_s < inflate_hard_m)))

        layer_cache[k] = (full_wall, lin_railing, vert_vox, body_pts, above_real_floor, dropoff_obs)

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
                    4.00 * (((inflate_soft_m - d_s) / soft_span) ** 2) * step_dist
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

    def _bfs_reachable(trav_grid, seed_vox, max_nodes=45000):
        """从单一体素出发执行 3D 26-邻域 BFS，返回可达体素列表。"""
        if seed_vox is None:
            return []
        visited = {seed_vox}
        queue = [seed_vox]
        head = 0
        while head < len(queue) and len(queue) < max_nodes:
            cx, cy, cz = queue[head]
            head += 1
            for dx_s, dy_s, dz_s, _ in step_offsets:
                nx_i, ny_i, nz_i = cx + dx_s, cy + dy_s, cz + dz_s
                if not (0 <= nx_i < nx and 0 <= ny_i < ny and iz_trip_lo <= nz_i <= iz_trip_hi):
                    continue
                if not trav_grid[nz_i, ny_i, nx_i]:
                    continue
                nxt = (nx_i, ny_i, nz_i)
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append(nxt)
        return queue

    def _build_failure_diagnosis(trav_grid, df_grid, err_summary):
        """当 3D A* 未连通时，对起终点、包围盒裁切、门洞实墙与窄梯硬膨胀做结构化诊断。"""
        def _snap_on(grid, wx, wy, wz, max_r_xy=6, max_r_z=3):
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
                        if 0 <= kx < nx and grid[kz, ky, kx]:
                            sc = dx_s * dx_s + dy_s * dy_s + (dz_s * 2.0) ** 2
                            if sc < best_sc:
                                best_sc = sc
                                best = (kx, ky, kz)
            return best

        causes = []
        suggestions = []
        quick_actions = []
        clipped_edges = []
        error_code = "disconnected"
        bottleneck_xyz = None
        gap_dist_m = None
        start_z_range = None
        goal_z_range = None
        can_fix_hard_m = None

        # 1) 检查用户框定范围是否本身未包含起终点
        if zone_bounds is not None:
            bx0, bx1 = float(zone_bounds["x_min"]), float(zone_bounds["x_max"])
            by0, by1 = float(zone_bounds["y_min"]), float(zone_bounds["y_max"])
            bz0, bz1 = float(zone_bounds.get("z_min", min(sz, gz) - 0.3)), float(zone_bounds.get("z_max", max(sz, gz) + 0.3))
            if not (bx0 <= sx <= bx1 and by0 <= sy <= by1):
                causes.append(f"下层楼梯口 ({sx:.2f}, {sy:.2f}) 位于当前紫色楼梯间范围框 X[{bx0:.1f}..{bx1:.1f}] Y[{by0:.1f}..{by1:.1f}] 之外")
            if not (bx0 <= gx <= bx1 and by0 <= gy <= by1):
                causes.append(f"上层楼梯口 ({gx:.2f}, {gy:.2f}) 位于当前紫色楼梯间范围框 X[{bx0:.1f}..{bx1:.1f}] Y[{by0:.1f}..{by1:.1f}] 之外")
            if min(sz, gz) < bz0 - 0.15 or max(sz, gz) > bz1 + 0.15:
                causes.append(f"楼梯间 Z 范围 [{bz0:.2f}..{bz1:.2f}m] 未完整覆盖上下层地面高程 [{min(sz, gz):.2f}..{max(sz, gz):.2f}m]")

        # 2) 检查起终点是否可吸附到可通行体素
        sv = _snap_on(trav_grid, sx, sy, sz)
        gv = _snap_on(trav_grid, gx, gy, gz)
        if sv is None or gv is None:
            error_code = "portal_no_support"
            if sv is None:
                v0 = world_to_vox(sx, sy, sz)
                d0 = float(df_grid[v0[2], v0[1], v0[0]])
                bottleneck_xyz = [round(sx, 2), round(sy, 2), round(sz, 2)]
                causes.append(
                    f"下层楼梯口 ({sx:.2f}, {sy:.2f}, {sz:.2f}) 附近无满足硬膨胀 ({inflate_hard_m:.2f}m) 的踏面体素（该处离墙净空约 {d0:.2f}m）"
                )
                suggestions.append("将下层楼梯口重新标在楼梯间门洞内侧、远离墙体与扶手的平地上（建议离墙 > 0.35m）")
            if gv is None:
                v1 = world_to_vox(gx, gy, gz)
                d1 = float(df_grid[v1[2], v1[1], v1[0]])
                if bottleneck_xyz is None:
                    bottleneck_xyz = [round(gx, 2), round(gy, 2), round(gz, 2)]
                causes.append(
                    f"上层楼梯口 ({gx:.2f}, {gy:.2f}, {gz:.2f}) 附近无满足硬膨胀 ({inflate_hard_m:.2f}m) 的踏面体素（该处离墙净空约 {d1:.2f}m）"
                )
                suggestions.append("将上层楼梯口重新标在楼梯间门洞内侧、远离墙体与栏杆的平地上（建议离墙 > 0.35m）")
        else:
            # 3) 双向 3D BFS 精确定位最近断口位置
            reach_s = _bfs_reachable(trav_grid, sv)
            reach_g = _bfs_reachable(trav_grid, gv)
            if reach_s:
                s_arr = np.asarray(reach_s, dtype=np.float64)
                s_world = np.column_stack((
                    x_lo + (s_arr[:, 0] + 0.5) * res,
                    y_lo + (s_arr[:, 1] + 0.5) * res,
                    z_lo + (s_arr[:, 2] + 0.5) * res,
                ))
                start_z_range = [round(float(s_world[:, 2].min()), 2), round(float(s_world[:, 2].max()), 2)]
            else:
                s_world = np.zeros((0, 3))
            if reach_g:
                g_arr = np.asarray(reach_g, dtype=np.float64)
                g_world = np.column_stack((
                    x_lo + (g_arr[:, 0] + 0.5) * res,
                    y_lo + (g_arr[:, 1] + 0.5) * res,
                    z_lo + (g_arr[:, 2] + 0.5) * res,
                ))
                goal_z_range = [round(float(g_world[:, 2].min()), 2), round(float(g_world[:, 2].max()), 2)]
            else:
                g_world = np.zeros((0, 3))

            if len(s_world) > 0 and len(g_world) > 0:
                sw_sub = s_world[:: max(1, len(s_world) // 600)]
                gw_sub = g_world[:: max(1, len(g_world) // 600)]
                diff = sw_sub[:, None, :] - gw_sub[None, :, :]
                dmat = np.linalg.norm(diff, axis=2)
                flat_i = int(np.argmin(dmat))
                is_min, ig_min = divmod(flat_i, len(gw_sub))
                ps_min = sw_sub[is_min]
                pg_min = gw_sub[ig_min]
                gap_dist_m = round(float(dmat[is_min, ig_min]), 2)
                mid = 0.5 * (ps_min + pg_min)
                bottleneck_xyz = [round(float(mid[0]), 2), round(float(mid[1]), 2), round(float(mid[2]), 2)]

                # 3a) 检测是否因紫色包围盒太窄截断折返平台或台阶
                if zone_bounds is not None:
                    bx0, bx1 = float(zone_bounds["x_min"]), float(zone_bounds["x_max"])
                    by0, by1 = float(zone_bounds["y_min"]), float(zone_bounds["y_max"])
                    edge_tol = 0.55
                    # 检查两个端点或各自最大扩展边界是否撞到用户框边界且框外存在真实台阶点
                    check_pts = np.vstack((ps_min, pg_min))
                    if np.min(check_pts[:, 0]) <= bx0 + edge_tol:
                        outside = points[
                            (points[:, 0] >= bx0 - 2.0) & (points[:, 0] < bx0)
                            & (points[:, 1] >= by0 - 0.5) & (points[:, 1] <= by1 + 0.5)
                            & (points[:, 2] >= min(sz, gz) + 0.3) & (points[:, 2] <= max(sz, gz) - 0.3)
                        ]
                        if len(outside) >= 35:
                            clipped_edges.append("X 最小(西侧)")
                    if np.max(check_pts[:, 0]) >= bx1 - edge_tol:
                        outside = points[
                            (points[:, 0] > bx1) & (points[:, 0] <= bx1 + 2.0)
                            & (points[:, 1] >= by0 - 0.5) & (points[:, 1] <= by1 + 0.5)
                            & (points[:, 2] >= min(sz, gz) + 0.3) & (points[:, 2] <= max(sz, gz) - 0.3)
                        ]
                        if len(outside) >= 35:
                            clipped_edges.append("X 最大(东侧)")
                    if np.min(check_pts[:, 1]) <= by0 + edge_tol:
                        outside = points[
                            (points[:, 1] >= by0 - 2.0) & (points[:, 1] < by0)
                            & (points[:, 0] >= bx0 - 0.5) & (points[:, 0] <= bx1 + 0.5)
                            & (points[:, 2] >= min(sz, gz) + 0.3) & (points[:, 2] <= max(sz, gz) - 0.3)
                        ]
                        if len(outside) >= 35:
                            clipped_edges.append("Y 最小(南侧)")
                    if np.max(check_pts[:, 1]) >= by1 - edge_tol:
                        outside = points[
                            (points[:, 1] > by1) & (points[:, 1] <= by1 + 2.0)
                            & (points[:, 0] >= bx0 - 0.5) & (points[:, 0] <= bx1 + 0.5)
                            & (points[:, 2] >= min(sz, gz) + 0.3) & (points[:, 2] <= max(sz, gz) - 0.3)
                        ]
                        if len(outside) >= 35:
                            clipped_edges.append("Y 最大(北侧)")

                if clipped_edges:
                    error_code = "box_clipped"
                    edge_txt = "、".join(clipped_edges)
                    causes.append(
                        f"紫色楼梯间范围框的 {edge_txt} 边缘外检测到真实楼梯点云，当前范围框可能截断了半层折返平台或跑道（断口位于 {bottleneck_xyz}）"
                    )
                    suggestions.append(f"将范围框的 {edge_txt} 向外扩展 1.0~1.5 m，或直接点击下方「一键自动框定并标定」")

                # 3b) 检测是否卡在上下层防火门洞/隔墙处
                near_lo = abs(mid[2] - sz) <= 0.75
                near_hi = abs(mid[2] - gz) <= 0.75
                wall_between = False
                for t_s in np.linspace(0.15, 0.85, 9):
                    pt_m = ps_min * (1.0 - t_s) + pg_min * t_s
                    vx_m, vy_m, vz_m = world_to_vox(pt_m[0], pt_m[1], pt_m[2])
                    if vz_m in layer_cache:
                        fw_m = layer_cache[vz_m][0]
                        if fw_m[vy_m, vx_m]:
                            wall_between = True
                            break
                if (near_lo or near_hi) and (wall_between or len(reach_s) < 260 or len(reach_g) < 260):
                    if error_code == "disconnected":
                        error_code = "doorway_blocked"
                    which_side = "下层楼梯口" if (near_lo and (not near_hi or len(reach_s) <= len(reach_g))) else "上层楼梯口"
                    causes.append(
                        f"{which_side}疑似标在了楼梯间防火门外侧（走廊一侧）或门框墙后，门洞/墙体在 {bottleneck_xyz} 处阻断了 3D A*（断口间距 {gap_dist_m:.2f}m）"
                    )
                    suggestions.append(
                        f"切到对应楼层放大门洞，将{which_side}改标在防火门内侧、第一级台阶正前方的楼梯间入口小平台上（走廊穿门段由平层 2D A* 负责）"
                    )

                # 3c) 实测降低硬膨胀至 0.22m 是否可直接连通（基于已算好的距离场，耗时 <15ms）
                if inflate_hard_m > 0.23:
                    trav_022 = np.zeros_like(trav_grid)
                    for k_i in range(iz_trip_lo, iz_trip_hi + 1):
                        fw_k, _lr, _vv, _bp, arf_k, _do = layer_cache[k_i]
                        sup_k = is_floor_vox[k_i] & (~fw_k) & (~arf_k)
                        if np.any(sup_k):
                            psup = np.pad(sup_k, 1, mode="constant")
                            sup_b = (
                                sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
                            ) & (~is_vert_vox[k_i]) & (~fw_k) & (~arf_k)
                            trav_022[k_i] = sup_b & in_zone_2d & (df_grid[k_i] >= 0.22)
                    sv22 = _snap_on(trav_022, sx, sy, sz)
                    gv22 = _snap_on(trav_022, gx, gy, gz)
                    if sv22 is not None and gv22 is not None:
                        r22 = set(_bfs_reachable(trav_022, sv22, max_nodes=30000))
                        if gv22 in r22:
                            can_fix_hard_m = 0.22
                            if error_code == "disconnected":
                                error_code = "narrow_inflation"
                            causes.append(
                                f"楼梯局部通道偏窄（或扶手/杂物较密），当前硬膨胀 {inflate_hard_m:.2f}m 将通道夹断；实测降至 0.22m（略大于 M20 站立半宽 0.215m）即可连通"
                            )
                            suggestions.append("点击下方「硬膨胀降至 0.22m 重试」，或在右侧膨胀参数中把硬膨胀改为 0.22m 后保存")

                # 3d) 检测中段点云扫描稀疏/断层
                if not near_lo and not near_hi and gap_dist_m >= 0.35 and not clipped_edges and can_fix_hard_m is None:
                    d2_gap = (sub[:, 0] - mid[0]) ** 2 + (sub[:, 1] - mid[1]) ** 2 + (sub[:, 2] - mid[2]) ** 2
                    near_pts = int(np.sum(d2_gap <= 0.40 ** 2))
                    if near_pts < 12:
                        error_code = "pointcloud_gap"
                        causes.append(
                            f"楼梯中段 {bottleneck_xyz} 处点云极稀疏（0.40m 球内仅 {near_pts} 点，断口 {gap_dist_m:.2f}m），疑似建图扫描缺失"
                        )
                        suggestions.append("切到 3D 全图查看红色卡点处的台阶点云是否连续；可将体素尺寸调大至 0.20m 增强跨隙桥接能力")

        if not causes:
            causes.append(
                f"3D 寻路在 {bottleneck_xyz or '楼梯中段'} 受阻（起点可达高程 {start_z_range}，终点可达高程 {goal_z_range}，断口间距 {gap_dist_m}m）"
            )
            suggestions.append("建议使用「一键自动框定并标定」自动定位楼梯井并选取门内最优楼梯口，或切 3D 全图核查紫色包围盒与点云")

        # 汇总推荐快捷动作
        quick_actions.append({"id": "auto_calibrate", "label": "一键自动框定并标定", "primary": True})
        if clipped_edges:
            quick_actions.append({"id": "expand_box", "label": "自动外扩范围框 +1.2m 重试", "primary": False})
        if can_fix_hard_m is not None:
            quick_actions.append({"id": "reduce_hard_022", "label": "硬膨胀降至 0.22m 重试", "primary": False})
        if error_code == "pointcloud_gap":
            quick_actions.append({"id": "voxel_020", "label": "体素尺寸调至 0.20m 重试", "primary": False})
        if bottleneck_xyz is not None:
            quick_actions.append({"id": "view_3d_bottleneck", "label": "切 3D 全图查看红色卡点", "primary": False})

        summary_map = {
            "portal_no_support": "楼梯口标点离墙过近或落在无点云区域",
            "box_clipped": "紫色楼梯间范围框未完整包住楼梯/折返平台",
            "doorway_blocked": "楼梯口疑似标在防火门外侧，被门洞墙体阻断",
            "narrow_inflation": "楼梯局部较窄，当前硬膨胀 0.30m 将通道夹断",
            "pointcloud_gap": "楼梯中段存在点云稀疏或扫描断层",
            "disconnected": "3D 体素 A* 未能连通上下两层楼梯口",
        }

        return {
            "error_code": error_code,
            "summary": summary_map.get(error_code, "3D 楼梯寻路未连通"),
            "bottleneck_xyz": bottleneck_xyz,
            "start_reached_z_range": start_z_range,
            "goal_reached_z_range": goal_z_range,
            "gap_dist_m": gap_dist_m,
            "clipped_edges": clipped_edges,
            "can_fix_hard_m": can_fix_hard_m,
            "causes": causes,
            "suggestions": suggestions,
            "quick_actions": quick_actions,
            "detail": err_summary,
        }

    # 四级优先搜索策略：
    #   Pass 1: 严格全障碍（干净无残影地图优先）
    #   Pass 2: 结构墙 + 线状扶手 + 跌落中隔栏（完整阻止折返平台抄近道翻越中隔栏）
    #   Pass 3: 结构墙 + 完整线状扶手（兼容较稀疏扫描的中间楼层平台）
    #   Pass 4: 仅当 Pass 3 被跑道正中央直行操作员残影截断时，剔除平坦踏面正上方的操作员残影（仍保留跌落中隔栏）
    used_mode = "strict_all_obstacles"
    active_df = df_all
    active_trav = trav_strict
    vox_path, expansions, err1 = _run_astar(trav_strict, df_all, df_all, "strict")

    if vox_path is None:
        used_mode = "structural_dropoff"
        active_df = df_struct
        active_trav = trav_struct
        vox_path, expansions, err2 = _run_astar(trav_struct, df_struct, df_all, "structural_dropoff")

        if vox_path is None and has_tall_walls:
            df_rail = np.zeros((nz, ny, nx), dtype=np.float32)
            trav_rail = np.zeros((nz, ny, nx), dtype=bool)
            for k in range(iz_trip_lo, iz_trip_hi + 1):
                full_wall, lin_railing, _vert_vox, _body_pts, above_real_floor, _dropoff_obs = layer_cache[k]
                obs_rail = full_wall | lin_railing
                d_rail = compute_2d_distance_field(obs_rail, res, max_dist_m=max_df_m)
                df_rail[k] = d_rail
                sup_k = is_floor_vox[k] & (~obs_rail) & (~above_real_floor)
                if np.any(sup_k):
                    psup = np.pad(sup_k, 1, mode="constant")
                    sup_bridged = (
                        sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
                    ) & (~is_vert_vox[k]) & (~obs_rail) & (~above_real_floor)
                    trav_rail[k] = sup_bridged & in_zone_2d & (d_rail >= inflate_hard_m)

            used_mode = "structural_full_railing"
            active_df = df_rail
            active_trav = trav_rail
            vox_path, expansions, err2b = _run_astar(trav_rail, df_rail, df_all, "structural")
            err2 = f"{err2}; {err2b}"

        if vox_path is None and has_tall_walls:
            df_relaxed = np.zeros((nz, ny, nx), dtype=np.float32)
            trav_relaxed = np.zeros((nz, ny, nx), dtype=bool)
            for k in range(iz_trip_lo, iz_trip_hi + 1):
                full_wall, _lin_railing, vert_vox, body_pts, above_real_floor, dropoff_obs = layer_cache[k]
                flat_floor_here = occ[k] & (normal_z[k] >= 0.55)
                raw_rail_3 = ((vert_vox >= 3) & (body_pts >= 12)) & (~full_wall) & (~flat_floor_here)
                lin_rail_3 = _filter_linear_railings(raw_rail_3, res, min_len_m=0.90, min_aspect=2.0)
                obs_r = full_wall | lin_rail_3 | dropoff_obs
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
                err_txt = (
                    f"3D 体素 A* 未找到无碰连通路径（{err1}; {err2}; {err3}，"
                    f"硬膨胀={inflate_hard_m:.2f}m，耗时 {ms:.0f} ms；"
                    "请检查楼梯间坐标范围框是否完整包住折返平台与起终点）"
                )
                diag = _build_failure_diagnosis(trav_relaxed, df_relaxed, err_txt)
                return {"ok": False, "error": err_txt, "diagnosis": diag}
        elif vox_path is None:
            ms = (time.perf_counter() - t0) * 1000.0
            err_txt = f"3D 体素 A* 未找到无碰连通路径（{err1}; {err2}，耗时 {ms:.0f} ms）"
            diag = _build_failure_diagnosis(trav_struct, df_struct, err_txt)
            return {"ok": False, "error": err_txt, "diagnosis": diag}

    # 路径还原 + 碰撞与踏面支撑双安全平滑 + 踏面贴合 + 高程单调约束 + 保拐点重采样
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
            z0_i, z1_i = max(0, vz - 1), min(nz, vz + 2)
            # 必须同时满足硬膨胀净空与真实踏面支撑，杜绝平滑将折返弯角拉出平台悬空越栏
            if active_df[vz, vy, vx] >= inflate_hard_m and np.any(active_trav[z0_i:z1_i, vy, vx]):
                nxt_pts[i] = [px_s, py_s, pz_s]
        smoothed = nxt_pts

    # 温和贴合真实台阶踏面（取 0.25m 半径内的 P20 踏面高程），消除体素离散偏高导致的假陡坡
    for i in range(1, len(smoothed) - 1):
        px_i, py_i, pz_i = smoothed[i]
        dxy2 = (sub[:, 0] - px_i) ** 2 + (sub[:, 1] - py_i) ** 2
        lm = (dxy2 <= 0.25 ** 2) & (np.abs(sub[:, 2] - pz_i) <= 0.30)
        if np.sum(lm) >= 5:
            tread_z = float(np.percentile(sub[lm, 2], 20))
            vx, vy, vz = world_to_vox(px_i, py_i, tread_z)
            if active_df[vz, vy, vx] >= inflate_hard_m:
                smoothed[i][2] = 0.7 * tread_z + 0.3 * pz_i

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

    switchback = _fit_switchback(sampled, sub, waypoint_spacing, res, active_df, active_trav,
                                 inflate_hard_m, (x_lo, y_lo, z_lo))
    if switchback is not None:
        sampled = switchback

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
            "switchback_fitted": switchback is not None,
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


def _propose_stairwell_centers_3band(points, za, zb, max_candidates=4):
    """基于三层高程带（下跑/半层平台/上跑）可站立净空分布，返回最多 max_candidates 个楼梯井候选中心。"""
    dh = zb - za
    if points is None or len(points) < 60 or dh < 0.8:
        return []
    m_all = (points[:, 2] >= za + 0.15) & (points[:, 2] <= zb + 1.60)
    sub = points[m_all]
    if len(sub) < 40:
        return []

    res_xy = 0.50
    x0 = float(sub[:, 0].min())
    y0 = float(sub[:, 1].min())
    x1 = float(sub[:, 0].max())
    y1 = float(sub[:, 1].max())
    if (x1 - x0) > 250.0 or (y1 - y0) > 250.0:
        x0, x1 = float(np.percentile(sub[:, 0], 1)), float(np.percentile(sub[:, 0], 99))
        y0, y1 = float(np.percentile(sub[:, 1], 1)), float(np.percentile(sub[:, 1], 99))

    nx = max(4, int(math.ceil((x1 - x0) / res_xy)) + 2)
    ny = max(4, int(math.ceil((y1 - y0) / res_xy)) + 2)
    nz = max(8, int(math.ceil((zb + 1.60 - za) / 0.25)) + 2)

    ix = np.clip(((sub[:, 0] - x0) / res_xy).astype(np.int32), 0, nx - 1)
    iy = np.clip(((sub[:, 1] - y0) / res_xy).astype(np.int32), 0, ny - 1)
    iz = np.clip(((sub[:, 2] - za) / 0.25).astype(np.int32), 0, nz - 1)

    occ = np.zeros((nz, ny, nx), dtype=bool)
    occ[iz, iy, ix] = True

    walk_bands = []
    for f_lo, f_hi in ((0.14, 0.38), (0.38, 0.64), (0.64, 0.88)):
        k_a = max(1, int(round((f_lo * dh) / 0.25)))
        k_b = min(nz - 7, int(round((f_hi * dh) / 0.25)))
        b_mask = np.zeros((ny, nx), dtype=bool)
        for k in range(k_a, max(k_a + 1, k_b + 1)):
            head_occ = np.any(occ[k + 2 : min(nz, k + 7)], axis=0)
            b_mask |= occ[k] & (~head_occ)
        walk_bands.append(b_mask)

    def _box_sum_2d(m2d, r=6):
        p = np.pad(m2d.astype(np.int32), ((r, r), (r, r)), mode="constant")
        cs = np.pad(p, ((1, 0), (1, 0)), mode="constant").cumsum(axis=0).cumsum(axis=1)
        return cs[2 * r + 1 :, 2 * r + 1 :] - cs[: -2 * r - 1, 2 * r + 1 :] - cs[2 * r + 1 :, : -2 * r - 1] + cs[: -2 * r - 1, : -2 * r - 1]

    c0 = _box_sum_2d(walk_bands[0], r=6)
    c1 = _box_sum_2d(walk_bands[1], r=6)
    c2 = _box_sum_2d(walk_bands[2], r=6)
    score = np.minimum(np.minimum(c0, c1), c2).astype(np.float64) * ((c0 + c1 + c2).astype(np.float64) ** 0.35)

    out = []
    work = score.copy()
    suppress_r = 12  # 6.0m 非极大值抑制半径
    for _ in range(max_candidates):
        flat = int(np.argmax(work))
        val = float(work.ravel()[flat])
        if val <= 1.0:
            break
        by, bx = divmod(flat, nx)
        out.append((x0 + (bx + 0.5) * res_xy, y0 + (by + 0.5) * res_xy, val))
        y_a, y_b = max(0, by - suppress_r), min(ny, by + suppress_r + 1)
        x_a, x_b = max(0, bx - suppress_r), min(nx, bx + suppress_r + 1)
        work[y_a:y_b, x_a:x_b] = 0.0
    return out


def auto_calibrate_stairwell_zone(
    points,
    zone,
    floors=None,
    story_heights=None,
    existing_zones=None,
    voxel_size=DEFAULT_VOXEL_SIZE_M,
    ref_height=DEFAULT_REF_HEIGHT_M,
    inflate_hard_m=DEFAULT_INFLATE_HARD_M,
    inflate_soft_m=DEFAULT_INFLATE_SOFT_M,
):
    """一键自动框定楼梯间范围并自动标定上下层楼梯口（entry_lower / entry_upper）与 3D A* 路径。

    核心流程：
      1. 结合同栋其他已标定楼梯井（同井道竖向对齐）+ 三高程带净空极大值 + 传统层间密簇，
         生成 1~5 个候选楼梯井中心，依次执行 3D 物理连通验证（彻底免疫大堂吊顶/立柱/误拖框干扰）；
      2. 在候选搜索窗内构建 3D 体素可通行网格，自下层踏面高度带执行 3D 连通分量 BFS，
         找出真正贯通至上层踏面的楼梯井连通体；
      3. 在贯通楼梯井的上下两层入口平台中，综合离墙净空 + 高程贴合度 + 邻近平层走廊可达性，
         自动挑选最优的 entry_lower / entry_upper（天然落在防火门洞内侧，杜绝门洞封死）；
      4. 先提取 3D 连通路径拟合紧凑包围盒，再用 plan_stairwell_3d_voxel_astar 复验生成最终平滑无碰路径。
    """
    t0 = time.perf_counter()
    if points is None or len(points) < 100:
        return {"ok": False, "error": "当前未加载有效点云，无法自动框定楼梯间"}

    norm_in = normalize_stairwell_zone(zone or {})
    fl_by_id = {f["id"]: f for f in (floors or [])}
    fl_lo = fl_by_id.get(norm_in["from_floor"])
    fl_hi = fl_by_id.get(norm_in["to_floor"])

    if fl_lo is not None and fl_hi is not None:
        z_lower = float(fl_lo["z_floor"])
        z_upper = float(fl_hi["z_floor"])
    else:
        z_lower = float(norm_in["z_min"]) + 0.25
        z_upper = float(norm_in["z_max"]) - 0.35

    if z_upper <= z_lower + 0.8:
        return {"ok": False, "error": f"相邻楼层高差异常 ({z_lower:.2f}m → {z_upper:.2f}m)，请先核对楼层信息"}

    # 1) 汇总候选楼梯井中心：(a) 同栋其他层已标定成功的楼梯井中心（同井道优先）
    #    (b) auto_propose_stairwell_zones 中心  (c) 三高程带可站立净空 Top-4 极大值
    raw_centers = []
    for oz in existing_zones or []:
        if oz.get("id") != norm_in["id"] and len(oz.get("auto_path") or []) >= 2:
            raw_centers.append(
                (0.5 * (float(oz["x_min"]) + float(oz["x_max"])), 0.5 * (float(oz["y_min"]) + float(oz["y_max"])))
            )

    single_story = [
        {
            "id": norm_in["id"],
            "from_floor": norm_in["from_floor"],
            "to_floor": norm_in["to_floor"],
            "label": norm_in.get("label", ""),
            "z_lower": z_lower,
            "z_upper": z_upper,
        }
    ]
    proposed_list = auto_propose_stairwell_zones(points, floors or [], single_story)
    if proposed_list:
        p0 = proposed_list[0]
        raw_centers.append((0.5 * (float(p0["x_min"]) + float(p0["x_max"])), 0.5 * (float(p0["y_min"]) + float(p0["y_max"]))))

    for cx_3, cy_3, _sc in _propose_stairwell_centers_3band(points, z_lower, z_upper, max_candidates=4):
        raw_centers.append((cx_3, cy_3))

    # 若当前用户框尺寸合理 (2~14m)，也纳入候选以防多楼梯间建筑用户想标另一个楼梯
    cur_wx = float(norm_in["x_max"]) - float(norm_in["x_min"])
    cur_wy = float(norm_in["y_max"]) - float(norm_in["y_min"])
    if 2.0 <= cur_wx <= 14.0 and 2.0 <= cur_wy <= 14.0:
        raw_centers.append(
            (0.5 * (float(norm_in["x_min"]) + float(norm_in["x_max"])), 0.5 * (float(norm_in["y_min"]) + float(norm_in["y_max"])))
        )

    # 去重（彼此距离 < 3.5m 的中心合并）
    cand_centers = []
    for cx_c, cy_c in raw_centers:
        if all(math.hypot(cx_c - ex, cy_c - ey) >= 3.5 for ex, ey in cand_centers):
            cand_centers.append((cx_c, cy_c))

    if not cand_centers:
        return {"ok": False, "error": "两层之间未检测到有效楼梯间候选区域"}

    fl_lo_pts = points[np.abs(points[:, 2] - z_lower) <= 0.25, :2]
    fl_hi_pts = points[np.abs(points[:, 2] - z_upper) <= 0.25, :2]
    fl_lo_sub = fl_lo_pts[:: max(1, len(fl_lo_pts) // 2500)] if len(fl_lo_pts) else np.zeros((0, 2))
    fl_hi_sub = fl_hi_pts[:: max(1, len(fl_hi_pts) // 2500)] if len(fl_hi_pts) else np.zeros((0, 2))

    step_26 = [
        (dx_s, dy_s, dz_s)
        for dx_s in (-1, 0, 1)
        for dy_s in (-1, 0, 1)
        for dz_s in (-1, 0, 1)
        if not (dx_s == 0 and dy_s == 0)
    ]

    def _try_candidate_center(cx_c, cy_c, half_x=6.2, half_y=6.2):
        x_lo, x_hi = cx_c - half_x, cx_c + half_x
        y_lo, y_hi = cy_c - half_y, cy_c + half_y
        z_lo = z_lower - 0.60
        z_hi = z_upper + 2.50

        mask = (
            (points[:, 0] >= x_lo) & (points[:, 0] <= x_hi)
            & (points[:, 1] >= y_lo) & (points[:, 1] <= y_hi)
            & (points[:, 2] >= z_lo) & (points[:, 2] <= z_hi)
        )
        sub = points[mask]
        if len(sub) < 120:
            return None

        res = float(voxel_size)
        nx = max(6, int(math.ceil((x_hi - x_lo) / res)))
        ny = max(6, int(math.ceil((y_hi - y_lo) / res)))
        nz = max(6, int(math.ceil((z_hi - z_lo) / res)))
        if nx * ny * nz > 480_000:
            scale = (nx * ny * nz / 380_000.0) ** (1.0 / 3.0)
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
            _ev, evec = np.linalg.eigh(cov)
            normal_z[occ_idx] = np.abs(evec[:, 2, 0]).astype(np.float32)

        is_floor_vox = occ & (normal_z >= 0.30)
        is_vert_vox = occ & (normal_z >= 0.0) & (normal_z <= 0.30)
        solid_tread = (cnt >= 2) & (normal_z >= 0.45)

        iz_lo = max(0, int(math.floor((z_lower - 0.35 - z_lo) / res)))
        iz_hi = min(nz - 1, int(math.ceil((z_upper + 0.35 - z_lo) / res)))
        dz_body_lo = max(2, int(round(DEFAULT_BODY_Z_LO_M / res)))
        dz_body_hi = max(dz_body_lo + 2, int(round(DEFAULT_BODY_Z_HI_M / res)))
        dz_wall_lo = max(dz_body_hi + 1, int(round(1.95 / res)))
        dz_wall_hi = max(dz_wall_lo + 2, int(round(2.55 / res)))
        dz_veto_lo = max(4, int(round(0.60 / res)))
        dz_veto_hi = max(dz_veto_lo + 2, int(round(1.85 / res)))
        has_tall_walls = bool(np.sum(occ[min(nz - 1, iz_lo + dz_wall_lo) :]) > 50)
        max_df_m = max(1.0, float(inflate_soft_m) + 0.30)

        df_grid = np.zeros((nz, ny, nx), dtype=np.float32)
        sup_grid = np.zeros((nz, ny, nx), dtype=bool)
        for k in range(iz_lo, iz_hi + 1):
            kb1, kb2 = min(nz, k + dz_body_lo), min(nz, k + dz_body_hi + 1)
            kw1, kw2 = min(nz, k + dz_wall_lo), min(nz, k + dz_wall_hi + 1)
            if kb1 < kb2:
                body_vox = np.sum(occ[kb1:kb2], axis=0)
                body_pts = np.sum(cnt[kb1:kb2], axis=0)
                vert_vox = np.sum(is_vert_vox[kb1:kb2], axis=0)
                obs_body = (body_vox >= 2) | (body_pts >= 4)
            else:
                body_pts = np.zeros((ny, nx), dtype=np.int32)
                vert_vox = np.zeros((ny, nx), dtype=np.int32)
                obs_body = np.zeros((ny, nx), dtype=bool)
            upper_wall = (np.sum(occ[kw1:kw2], axis=0) >= 2) if (has_tall_walls and kw1 < kw2) else np.zeros((ny, nx), dtype=bool)
            kv1 = max(iz_lo, k - dz_veto_hi)
            kv2 = max(iz_lo, k - dz_veto_lo + 1)
            above_real_floor = np.any(solid_tread[kv1:kv2], axis=0) if kv1 < kv2 else np.zeros((ny, nx), dtype=bool)

            k_fl0, k_fl1 = max(iz_lo, k - 1), min(nz, k + 2)
            raw_fl = np.any(is_floor_vox[k_fl0:k_fl1], axis=0) & (~above_real_floor)
            pfl = np.pad(raw_fl, 1, mode="constant")
            floor_near_k = raw_fl | pfl[:-2, 1:-1] | pfl[2:, 1:-1] | pfl[1:-1, :-2] | pfl[1:-1, 2:]
            dropoff_obs = (vert_vox >= 2) & (body_pts >= 8) & (~floor_near_k)

            if has_tall_walls:
                full_wall = obs_body & upper_wall
                flat_here = occ[k] & (normal_z[k] >= 0.55)
                raw_rail = ((vert_vox >= 3) & (body_pts >= 12)) & (~full_wall) & (~flat_here)
                lin_rail = _filter_linear_railings(raw_rail, res, min_len_m=0.90, min_aspect=2.0)
                obs_k = full_wall | lin_rail | dropoff_obs
            else:
                obs_k = obs_body

            d_k = compute_2d_distance_field(obs_k, res, max_dist_m=max_df_m)
            df_grid[k] = d_k
            sup_k = is_floor_vox[k] & (~obs_k) & (~above_real_floor)
            if np.any(sup_k):
                psup = np.pad(sup_k, 1, mode="constant")
                sup_grid[k] = (
                    sup_k | psup[:-2, 1:-1] | psup[2:, 1:-1] | psup[1:-1, :-2] | psup[1:-1, 2:]
                ) & (~is_vert_vox[k]) & (~obs_k) & (~above_real_floor)

        k_lo_min = max(iz_lo, int(math.floor((z_lower - 0.35 - z_lo) / res)))
        k_lo_max = min(iz_hi, int(math.ceil((z_lower + 0.35 - z_lo) / res)))
        k_hi_min = max(iz_lo, int(math.floor((z_upper - 0.35 - z_lo) / res)))
        k_hi_max = min(iz_hi, int(math.ceil((z_upper + 0.35 - z_lo) / res)))

        hard_trials = [float(inflate_hard_m)]
        if float(inflate_hard_m) > 0.23:
            hard_trials.append(0.22)

        best_comp = None
        used_hard_m = float(inflate_hard_m)
        for r_try in hard_trials:
            trav = sup_grid & (df_grid >= r_try)
            visited = np.zeros((nz, ny, nx), dtype=bool)
            lo_zs, lo_ys, lo_xs = np.nonzero(trav[k_lo_min : k_lo_max + 1])
            lo_zs = lo_zs + k_lo_min
            for z0_i, y0_i, x0_i in zip(lo_zs.tolist(), lo_ys.tolist(), lo_xs.tolist()):
                if visited[z0_i, y0_i, x0_i]:
                    continue
                comp = []
                lo_nodes = []
                hi_nodes = []
                q = [(x0_i, y0_i, z0_i)]
                visited[z0_i, y0_i, x0_i] = True
                head = 0
                while head < len(q):
                    vx_i, vy_i, vz_i = q[head]
                    head += 1
                    comp.append((vx_i, vy_i, vz_i))
                    if k_lo_min <= vz_i <= k_lo_max:
                        lo_nodes.append((vx_i, vy_i, vz_i))
                    if k_hi_min <= vz_i <= k_hi_max:
                        hi_nodes.append((vx_i, vy_i, vz_i))
                    for dx_s, dy_s, dz_s in step_26:
                        nx_i, ny_i, nz_i = vx_i + dx_s, vy_i + dy_s, vz_i + dz_s
                        if 0 <= nx_i < nx and 0 <= ny_i < ny and iz_lo <= nz_i <= iz_hi:
                            if trav[nz_i, ny_i, nx_i] and not visited[nz_i, ny_i, nx_i]:
                                visited[nz_i, ny_i, nx_i] = True
                                q.append((nx_i, ny_i, nz_i))
                if lo_nodes and hi_nodes:
                    if best_comp is None or len(comp) > len(best_comp[0]):
                        best_comp = (comp, lo_nodes, hi_nodes, trav)
                        used_hard_m = r_try
            if best_comp is not None:
                break

        if best_comp is None:
            return None

        comp, lo_nodes, hi_nodes, trav_ok = best_comp
        mid_nodes = [v for v in comp if (z_lower + 0.8) <= (z_lo + (v[2] + 0.5) * res) <= (z_upper - 0.8)]
        if mid_nodes:
            mid_arr = np.asarray(mid_nodes, dtype=np.float64)
            stair_cx = float(x_lo + (mid_arr[:, 0].mean() + 0.5) * res)
            stair_cy = float(y_lo + (mid_arr[:, 1].mean() + 0.5) * res)
            mid_xmin = float(x_lo + mid_arr[:, 0].min() * res)
            mid_xmax = float(x_lo + (mid_arr[:, 0].max() + 1.0) * res)
            mid_ymin = float(y_lo + mid_arr[:, 1].min() * res)
            mid_ymax = float(y_lo + (mid_arr[:, 1].max() + 1.0) * res)
        else:
            stair_cx, stair_cy = cx_c, cy_c
            mid_xmin, mid_xmax, mid_ymin, mid_ymax = x_lo + 1.0, x_hi - 1.0, y_lo + 1.0, y_hi - 1.0

        def _pick_portal(nodes, z_target, floor_xy_sample):
            best_pt = None
            best_sc = -1e18
            for vx_i, vy_i, vz_i in nodes:
                wx = x_lo + (vx_i + 0.5) * res
                wy = y_lo + (vy_i + 0.5) * res
                wz = z_lo + (vz_i + 0.5) * res
                clr = float(df_grid[vz_i, vy_i, vx_i])
                dz_err = abs(wz - z_target)
                dist_stair = math.hypot(wx - stair_cx, wy - stair_cy)
                hall_bonus = 0.0
                if len(floor_xy_sample) > 20:
                    d2 = (floor_xy_sample[:, 0] - wx) ** 2 + (floor_xy_sample[:, 1] - wy) ** 2
                    hall_cnt = int(np.sum((d2 >= 1.2 ** 2) & (d2 <= 4.5 ** 2)))
                    hall_bonus = min(0.35, hall_cnt / 450.0)
                far_pen = max(0.0, dist_stair - 3.6) * 0.28
                sc = clr * 2.2 - dz_err * 2.2 + hall_bonus - far_pen
                if sc > best_sc:
                    best_sc = sc
                    best_pt = [round(wx, 3), round(wy, 3), round(z_target, 3)]
            return best_pt

        ent_lo = _pick_portal(lo_nodes, z_lower, fl_lo_sub)
        ent_hi = _pick_portal(hi_nodes, z_upper, fl_hi_sub)
        if not ent_lo or not ent_hi:
            return None

        # 用中段楼梯 + 起终点构建紧凑验证框（避免 11m 大框叠加 pad_xy 引发体素变粗偏移）
        cand_box = normalize_stairwell_zone(
            {
                **norm_in,
                "x_min": round(min(mid_xmin, ent_lo[0], ent_hi[0]) - 1.0, 2),
                "x_max": round(max(mid_xmax, ent_lo[0], ent_hi[0]) + 1.0, 2),
                "y_min": round(min(mid_ymin, ent_lo[1], ent_hi[1]) - 1.0, 2),
                "y_max": round(max(mid_ymax, ent_lo[1], ent_hi[1]) + 1.0, 2),
                "z_min": round(z_lower - 0.25, 2),
                "z_max": round(z_upper + 0.45, 2),
                "entry_lower": ent_lo,
                "entry_upper": ent_hi,
                "voxel_size_m": float(voxel_size),
                "ref_height_m": float(ref_height),
                "inflate_hard_m": used_hard_m,
                "inflate_soft_m": max(used_hard_m + 0.15, float(inflate_soft_m)),
            }
        )

        # 验证 3D A*（优先原始硬膨胀，若临界体素对齐差一点则试 0.22m）
        verify_trials = [used_hard_m] + ([0.22] if used_hard_m > 0.23 else [])
        for r_ver in verify_trials:
            cand_box["inflate_hard_m"] = r_ver
            cand_box["inflate_soft_m"] = max(r_ver + 0.15, float(inflate_soft_m))
            res_v = plan_stairwell_3d_voxel_astar(
                points,
                start_ground=ent_lo,
                goal_ground=ent_hi,
                zone_bounds=cand_box,
                voxel_size=float(voxel_size),
                ref_height=float(ref_height),
                inflate_hard_m=r_ver,
                inflate_soft_m=cand_box["inflate_soft_m"],
            )
            if res_v.get("ok"):
                wps = res_v["ground_waypoints"]
                wxs = [p[0] for p in wps] + [ent_lo[0], ent_hi[0]]
                wys = [p[1] for p in wps] + [ent_lo[1], ent_hi[1]]
                tight_box = normalize_stairwell_zone(
                    {
                        **cand_box,
                        "x_min": round(min(wxs) - 0.95, 2),
                        "x_max": round(max(wxs) + 0.95, 2),
                        "y_min": round(min(wys) - 0.95, 2),
                        "y_max": round(max(wys) + 0.95, 2),
                    }
                )
                res_t = plan_stairwell_3d_voxel_astar(
                    points,
                    start_ground=ent_lo,
                    goal_ground=ent_hi,
                    zone_bounds=tight_box,
                    voxel_size=float(voxel_size),
                    ref_height=float(ref_height),
                    inflate_hard_m=r_ver,
                    inflate_soft_m=tight_box["inflate_soft_m"],
                )
                use_res = res_t if res_t.get("ok") else res_v
                final_zone = tight_box if res_t.get("ok") else cand_box
                final_zone["auto_path"] = use_res["ground_waypoints"]
                final_zone["auto_com_path"] = use_res["com_waypoints"]
                final_zone["auto_metrics"] = use_res["metrics"]
                return final_zone, use_res, r_ver
        return None

    prop_half_x = 6.2
    prop_half_y = 6.2
    if proposed_list:
        p0 = proposed_list[0]
        prop_half_x = min(7.8, max(6.2, 0.5 * (float(p0["x_max"]) - float(p0["x_min"])) + 1.2))
        prop_half_y = min(7.8, max(6.2, 0.5 * (float(p0["y_max"]) - float(p0["y_min"])) + 1.2))

    for cx_c, cy_c in cand_centers:
        solved = _try_candidate_center(cx_c, cy_c, half_x=prop_half_x, half_y=prop_half_y)
        if solved is not None:
            final_zone, use_res, used_hard_m = solved
            elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 1)
            return {
                "ok": True,
                "zone": final_zone,
                "ground_waypoints": use_res["ground_waypoints"],
                "com_waypoints": use_res["com_waypoints"],
                "metrics": use_res["metrics"],
                "auto_calibrate_ms": elapsed_ms,
                "used_relaxed_hard_m": used_hard_m if used_hard_m < float(inflate_hard_m) - 1e-3 else None,
            }

    return {
        "ok": False,
        "error": (
            f"自动框定已扫描 {len(cand_centers)} 处候选区域，仍未能在 {z_lower:+.2f}m→{z_upper:+.2f}m 之间找到连续贯通的 3D 楼梯踏面"
            "（请切到 3D 全图核查该层间点云是否存在扫描断层或楼层高程识别偏差）"
        ),
    }
