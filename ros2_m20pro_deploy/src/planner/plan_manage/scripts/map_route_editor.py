#!/usr/bin/env python3
"""山猫 M20 Pro Web 俯视地图选点编辑器（离线 + 机载在线双模式，适配 SCAN-Planner Mode 3）。

Interactive top-down PCD map point & route editor for SCAN-Planner Mode 3.

双模式运行 / Dual-Mode Operation:
  1. 离线模式（Windows / Linux / macOS 任意电脑，无需 ROS 2，需要 Python 3、NumPy 和 PyYAML）:
       python map_route_editor.py --pcd path/to/map.pcd --offline
     在浏览器打开 http://127.0.0.1:8088，即可分层浏览先验点云地图、鼠标点击或手输 (x, y)
     选点（自动反算地面高度 z 与离墙距离）、测试单点 2D A* / 跨层楼梯骨架路径规划、
     导入/导出与反向 Mode 3 标准 YAML 路线文件。
  2. 机载在线模式（GOS 10.21.31.104 ROS 2 Humble 容器内，零额外 pip 依赖）:
       ros2 run scan_planner map_route_editor.py --pcd /ws/data/maps/hall_stair_1f_2f.pcd
     电脑连上机器狗 WiFi 后浏览器打开 http://10.21.31.104:8088，除离线全部功能外，
     还可实时查看 /lio/odom 机器狗位姿、/planning/bspline 规划轨迹、/m20/bridge_status
     （RL 状态与 0x3003 楼梯步态确认），一键向 /initial_path 下发目标路径、
     下发 3D /initialpose 重定位初值，或发送网页软件急停请求。紧急情况优先使用实体急停。
"""

import argparse
import heapq
import json
import math
import os
import shutil
import struct
import sys
import threading
import time
import urllib.parse
import webbrowser
from collections import OrderedDict, deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from route_recorder import atomic_write, build_reference_path_yaml  # noqa: E402
from stairwell_planner import (  # noqa: E402
    DEFAULT_INFLATE_HARD_M,
    DEFAULT_INFLATE_SOFT_M,
    DEFAULT_REF_HEIGHT_M,
    DEFAULT_VOXEL_SIZE_M,
    auto_calibrate_stairwell_zone,
    auto_propose_stairwell_zones,
    build_inflation_design_summary,
    detect_floors_and_heights,
    find_active_stairwell_zone,
    normalize_stairwell_zone,
    zone_bounds,
    plan_stairwell_3d_voxel_astar,
)
from validate_map import _dtype_char, parse_pcd_header  # noqa: E402

# 大平面模式：默认 True，关闭地面支撑/踏面/楼梯/陡升降/多楼层等额外拦截，只保留 2D A* 避墙与实车实时 3D 避障；
# 后续调试楼梯间时改为 False 即可一键恢复完整多楼层与楼梯校验。
FLAT_ONLY_MODE = True


# ==============================================================================
# 1. PCD 点云加载与楼层高程分层检测（纯 Python + NumPy，离线可用）
# ==============================================================================
def load_pcd_points(pcd_path):
    """加载 ASCII / Binary PCD 文件，返回有限点数组 shape=(N, 3) float32。"""
    if not pcd_path or not os.path.isfile(pcd_path):
        raise FileNotFoundError(f"PCD file not found: {pcd_path}")

    with open(pcd_path, "rb") as handle:
        header, data_offset = parse_pcd_header(handle)
        fields = header.get("FIELDS", [])
        sizes = [int(v) for v in header.get("SIZE", [])]
        types = header.get("TYPE", [])
        counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
        declared = int(header.get("POINTS", ["0"])[0])
        data_mode = header.get("DATA", ["unknown"])[0].lower()

        if declared <= 0:
            return np.zeros((0, 3), dtype=np.float32)
        if not all(axis in fields for axis in ("x", "y", "z")):
            raise ValueError(f"PCD missing x/y/z fields: {fields}")
        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")

        if data_mode == "ascii":
            rows = []
            for raw_line in handle:
                cols = raw_line.decode("ascii", errors="replace").split()
                if len(cols) <= max(ix, iy, iz):
                    continue
                try:
                    pt = (float(cols[ix]), float(cols[iy]), float(cols[iz]))
                except ValueError:
                    continue
                if all(math.isfinite(v) for v in pt):
                    rows.append(pt)
            if not rows:
                return np.zeros((0, 3), dtype=np.float32)
            return np.asarray(rows, dtype=np.float32)

        if data_mode == "binary":
            offsets = []
            cursor = 0
            for size, count in zip(sizes, counts):
                offsets.append(cursor)
                cursor += size * count
            point_step = cursor
            fmt_x = _dtype_char(types[ix], sizes[ix])
            fmt_y = _dtype_char(types[iy], sizes[iy])
            fmt_z = _dtype_char(types[iz], sizes[iz])
            if not (fmt_x and fmt_y and fmt_z):
                raise ValueError("Unsupported binary PCD x/y/z field type")

            handle.seek(data_offset)
            payload = handle.read(point_step * declared)
            actual = len(payload) // point_step
            if actual <= 0:
                return np.zeros((0, 3), dtype=np.float32)

            np_dtype = np.dtype(
                {
                    "names": ["x", "y", "z"],
                    "formats": [f"<{fmt_x}", f"<{fmt_y}", f"<{fmt_z}"],
                    "offsets": [offsets[ix], offsets[iy], offsets[iz]],
                    "itemsize": point_step,
                }
            )
            arr = np.frombuffer(payload[: actual * point_step], dtype=np_dtype)
            pts = np.column_stack(
                (
                    arr["x"].astype(np.float32),
                    arr["y"].astype(np.float32),
                    arr["z"].astype(np.float32),
                )
            )
            mask = np.isfinite(pts).all(axis=1)
            return pts[mask]

        raise ValueError(f"Unsupported PCD DATA mode: '{data_mode}' (only ascii/binary supported)")


class PlanningCache:
    """Immutable map snapshot. Spatial tiles and up to six floor grids are shared by HTTP workers."""

    def __init__(self, points):
        self.points = points
        self.bounds = (points.min(axis=0), points.max(axis=0)) if len(points) else None
        self._grids = OrderedDict()
        self._lock = threading.Lock()
        # 2 m tiles. Keep a compact contiguous copy so probes never scan the full PCD.
        xy = np.floor(points[:, :2] / 2.0).astype(np.int64)
        keys = (xy[:, 0] << 32) | (xy[:, 1] & 0xffffffff)
        order = np.argsort(keys, kind="stable")
        keys = keys[order]
        self._sorted = points[order]
        starts = np.flatnonzero(np.r_[True, keys[1:] != keys[:-1]]) if len(keys) else []
        self._tiles = {int(keys[i]): self._sorted[i:j]
                       for i, j in zip(starts, np.r_[starts[1:], len(keys)])}

    def nearby(self, x, y, radius):
        tiles = []
        for i in range(math.floor((x - radius) / 2), math.floor((x + radius) / 2) + 1):
            for j in range(math.floor((y - radius) / 2), math.floor((y + radius) / 2) + 1):
                tile = self._tiles.get((i << 32) | (j & 0xffffffff))
                if tile is not None:
                    tiles.append(tile)
        return np.concatenate(tiles) if tiles else self.points[:0]

    def grid(self, z, resolution, radius, band, structural=False, obs_z_lo=0.30, obs_z_hi=0.90):
        lo, hi = band or (None, None)
        oz_lo = round(float(obs_z_lo), 3)
        oz_hi = round(float(obs_z_hi), 3)
        key = (z, resolution, radius, lo, hi, structural, oz_lo, oz_hi)
        with self._lock:
            if key not in self._grids:
                self._grids[key] = build_2d_occupancy_grid(
                    self.points, z, resolution, radius,
                    obs_z_lo=oz_lo, obs_z_hi=oz_hi,
                    structural_only=structural,
                    z_band_lo=lo, z_band_hi=hi)
                if len(self._grids) > 8:
                    self._grids.popitem(last=False)
            self._grids.move_to_end(key)
            return self._grids[key]


def _build_layers_from_floors(points, floors, story_heights):
    """根据已识别/用户调整的主楼层与层高列表生成前端切片列表（兼容旧版 floor_*/stair_*/all 格式）。"""
    layers = []
    sorted_zs = sorted(float(f["z_floor"]) for f in floors) if floors else []
    for i, fl in enumerate(floors):
        zf = round(float(fl["z_floor"]), 3)
        z_prev = sorted_zs[i - 1] if i > 0 and i < len(sorted_zs) else None
        z_next = sorted_zs[i + 1] if (i + 1) < len(sorted_zs) else None
        # 普适相邻层感知切片带：兼容大尺度长走廊点云高程缓坡/漂移，同时严防切入上下相邻楼层
        auto_zmin = max(zf - 1.25, z_prev + 1.90) if z_prev is not None else (zf - 1.25)
        auto_zmax = min(zf + 2.15, z_next - 0.85) if z_next is not None else (zf + 2.65)
        zmin = round(float(min(fl.get("z_min", auto_zmin), auto_zmin)), 2)
        zmax = round(float(max(fl.get("z_max", auto_zmax), auto_zmax)), 2)
        if z_prev is not None:
            zmin = round(max(zmin, z_prev + 1.85), 2)
        if z_next is not None:
            zmax = round(min(zmax, z_next - 0.80), 2)
        layers.append(
            {
                "id": fl.get("id") or f"floor_{i + 1}",
                "floor_index": i + 1,
                "name": fl.get("name") or f"{i + 1}F (z={zf:+.2f}m)",
                "z_min": zmin,
                "z_max": zmax,
                "z_floor": zf,
                "area_m2": fl.get("area_m2", 0.0),
                "walk_m2": fl.get("walk_m2", 0.0),
                "kind": "floor",
            }
        )

    for st in story_heights:
        za = float(st["z_lower"])
        zb = float(st["z_upper"])
        layers.append(
            {
                "id": st["id"],
                "name": f"楼梯间 {st['label']} (ΔH={st['delta_h_m']:.2f}m)",
                "z_min": round(za - 0.30, 2),
                "z_max": round(zb + 0.80, 2),
                "z_floor": round(za, 3),
                "delta_h_m": st["delta_h_m"],
                "kind": "stair",
            }
        )

    if points is not None and len(points) > 0:
        z_min_all = float(points[:, 2].min())
        z_max_all = float(points[:, 2].max())
    else:
        z_min_all, z_max_all = -1.0, 5.0
    layers.append(
        {
            "id": "all",
            "name": f"全图 ({z_min_all:+.1f}~{z_max_all:+.1f}m)",
            "z_min": round(z_min_all - 0.1, 2),
            "z_max": round(z_max_all + 0.1, 2),
            "z_floor": layers[0]["z_floor"] if layers else -0.45,
            "kind": "all",
        }
    )
    return layers


def detect_z_layers(points, bin_size=0.10, min_sep_m=1.2):
    """基于点云高程分布与建筑净空自动识别多楼层平层切片、层高与楼梯过渡段（自动滤除天花板）。"""
    if points is None or len(points) == 0:
        return [
            {
                "id": "all",
                "name": "全图 (空)",
                "z_min": -1.0,
                "z_max": 5.0,
                "z_floor": -0.45,
                "kind": "all",
            }
        ]
    floors, story_heights, _landings = detect_floors_and_heights(points, bin_size=bin_size)
    return _build_layers_from_floors(points, floors, story_heights)


# ==============================================================================
# 2. 单点 (x, y) 地面高程反算、离墙安全距离与 2D 占据栅格 A* 规划
# ==============================================================================
def _pick_floor_cluster_z(local_z, z_min, z_ref=None):
    """在宽楼层切片内剔除下层天花板探入残片，稳健提取当前楼层真实地面高程（普适平层与缓坡）。"""
    if local_z is None or len(local_z) == 0:
        return None
    zs = np.sort(np.asarray(local_z, dtype=np.float64))
    if len(zs) < 6 or (float(zs[-1]) - float(zs[0])) <= 1.1:
        return float(np.percentile(zs, 15))

    # 按 >0.65m 垂直空隙切分为独立结构簇（可清晰分离“下层天花板薄片”与“本层走廊地面+墙体”）
    gaps = np.where(np.diff(zs) > 0.65)[0]
    if len(gaps) == 0:
        return float(np.percentile(zs, 15))

    edges = [0] + [int(g) + 1 for g in gaps] + [len(zs)]
    clusters = [zs[edges[i] : edges[i + 1]] for i in range(len(edges) - 1)]
    min_pts = max(3, int(0.06 * len(zs)))
    major = [c for c in clusters if len(c) >= min_pts]
    if not major:
        major = clusters
    if len(major) == 1:
        return float(np.percentile(major[0], 15))

    # 若存在多个簇，剔除贴着 z_min 下界截断且高度跨度很小 (<0.85m) 的下层天花板残片
    non_sliver = []
    for c in major:
        is_bottom_sliver = (float(c[0]) - float(z_min)) < 0.35 and (float(c[-1]) - float(c[0])) < 0.85
        if not is_bottom_sliver:
            non_sliver.append(c)
    cands = non_sliver if non_sliver else major

    if z_ref is not None and math.isfinite(float(z_ref)):
        ref = float(z_ref)
        best = min(cands, key=lambda c: abs(float(np.percentile(c, 15)) - ref))
    else:
        best = max(cands, key=lambda c: len(c))
    return float(np.percentile(best, 15))


def estimate_ground_z_and_clearance(
    points,
    x,
    y,
    z_min,
    z_max,
    z_hint=None,
    search_radius=0.40,
    obs_radius=1.20,
    min_clearance=0.35,
    flat_lock_z=None,
    cache=None,
):
    """根据 (x, y) 与当前楼层高程切片 [z_min, z_max] 自动估算地面/踏面 z 与离墙距离。"""
    x = float(x)
    y = float(y)
    z_min = float(z_min)
    z_max = float(z_max)
    warnings = []

    if points is None or len(points) == 0:
        gz = float(flat_lock_z if flat_lock_z is not None else (z_hint if z_hint is not None else z_min + 0.35))
        return {
            "x": x,
            "y": y,
            "z": round(gz, 4),
            "clearance_m": None,
            "point_count": 0,
            "warnings": ["当前未加载先验点云地图，使用默认高程"],
        }

    # 先按高度带过滤（扩大一点上方范围以便检查障碍物）
    if cache is not None:
        points = cache.nearby(x, y, max(obs_radius, 2 * search_radius))
    band_mask = (points[:, 2] >= z_min - 0.25) & (points[:, 2] <= z_max + 0.35)
    band_pts = points[band_mask]
    if len(band_pts) == 0:
        band_pts = points

    dx = band_pts[:, 0] - x
    dy = band_pts[:, 1] - y
    d2 = dx * dx + dy * dy

    # 1) 地面/踏面高程估算
    local_mask = (d2 <= search_radius * search_radius) & (band_pts[:, 2] >= z_min) & (band_pts[:, 2] <= z_max)
    local_z = band_pts[local_mask, 2]
    point_count = int(len(local_z))

    if point_count == 0:
        wider_r = search_radius * 2.0
        wider_mask = (d2 <= wider_r * wider_r) & (band_pts[:, 2] >= z_min) & (band_pts[:, 2] <= z_max)
        local_z = band_pts[wider_mask, 2]
        point_count = int(len(local_z))
        if point_count > 0:
            warnings.append(f"该坐标 {search_radius:.2f}m 内无点云，已放宽至 {wider_r:.2f}m 估算高程")
        else:
            warnings.append("该坐标附近在当前楼层切片内无点云支撑（可能超出地图范围）")

    if flat_lock_z is not None:
        if point_count > 0:
            local_p15 = _pick_floor_cluster_z(local_z, z_min=z_min, z_ref=flat_lock_z)
            # 普适缓坡/长走廊自适应：若局部真实地面高程偏离全层中位超过 0.25 m，采用真实局部地面，防止航点埋入楼板之下
            z_ground = local_p15 if abs(local_p15 - float(flat_lock_z)) > 0.25 else float(flat_lock_z)
        else:
            z_ground = float(flat_lock_z)
    elif point_count > 0:
        # 优先按当前楼层参考高度选主结构簇的 P15，彻底避免下层天花板探入把重定位 Z 拉低 2~3m
        z_ground = _pick_floor_cluster_z(local_z, z_min=z_min, z_ref=z_hint)
    elif z_hint is not None:
        z_ground = float(z_hint)
    else:
        z_ground = z_min + 0.35

    # 2) 墙体/障碍物最小水平距离（机身高度带 [z_ground + 0.25, z_ground + 1.35]）
    obs_mask = (
        (d2 <= obs_radius * obs_radius)
        & (band_pts[:, 2] >= z_ground + 0.25)
        & (band_pts[:, 2] <= z_ground + 1.35)
    )
    if np.any(obs_mask):
        clearance = float(math.sqrt(float(d2[obs_mask].min())))
    else:
        clearance = float(obs_radius)

    if clearance < min_clearance:
        warnings.append(f"离墙/障碍物仅 {clearance:.2f}m < 安全阈值 {min_clearance:.2f}m")

    return {
        "x": round(x, 4),
        "y": round(y, 4),
        "z": round(z_ground, 4),
        "clearance_m": round(clearance, 3),
        "point_count": point_count,
        "warnings": warnings,
    }


def _dilate_binary_grid(grid, radius_cells):
    """纯 NumPy 圆形障碍膨胀（零 SciPy 依赖），返回 bool 矩阵。"""
    if radius_cells <= 0 or not np.any(grid):
        return grid.copy()
    h, w = grid.shape
    out = np.zeros_like(grid, dtype=bool)
    r2 = radius_cells * radius_cells
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy > r2:
                continue
            y0_src = max(0, -dy)
            y1_src = min(h, h - dy)
            x0_src = max(0, -dx)
            x1_src = min(w, w - dx)
            y0_dst = max(0, dy)
            y1_dst = min(h, h + dy)
            x0_dst = max(0, dx)
            x1_dst = min(w, w + dx)
            if y1_src > y0_src and x1_src > x0_src:
                out[y0_dst:y1_dst, x0_dst:x1_dst] |= grid[y0_src:y1_src, x0_src:x1_src]
    return out


def _floor_voronoi_band(floors, floor_idx, z_fallback):
    """按任意建筑的真实楼层高程分布计算第 floor_idx 层的普适 Voronoi 高程带 (z_lo, z_hi)。"""
    if not floors:
        zf = float(z_fallback)
        return zf - 2.5, zf + 3.5
    sorted_zs = sorted(float(f["z_floor"]) for f in floors)
    idx = max(0, min(int(floor_idx), len(sorted_zs) - 1))
    zf = sorted_zs[idx]
    z_lo = (zf - 2.8) if idx == 0 else (0.5 * (sorted_zs[idx - 1] + zf) + 0.10)
    z_hi = (zf + 3.8) if idx == len(sorted_zs) - 1 else (0.5 * (zf + sorted_zs[idx + 1]) - 0.10)
    return float(z_lo), float(z_hi)


def _estimate_local_surface_z(points, x, y, z_lo, z_hi, z_fallback, radius=0.65, cache=None):
    """在当前楼层 Voronoi 高程带 [z_lo, z_hi] 内查询 (x, y) 处的真实局部地面高程（兼容平层与长走廊缓坡）。"""
    if points is None or len(points) == 0:
        return float(z_fallback), 0
    if cache is not None:
        points = cache.nearby(x, y, 2 * radius)
    dx = points[:, 0] - float(x)
    dy = points[:, 1] - float(y)
    d2 = dx * dx + dy * dy
    z_ok = (points[:, 2] >= max(float(z_lo), z_fallback - 0.60)) & (points[:, 2] <= min(float(z_hi), z_fallback + 0.60))
    m = (d2 <= radius * radius) & z_ok
    if not np.any(m):
        m = (d2 <= (radius * 2.0) ** 2) & z_ok
    if not np.any(m):
        return float(z_fallback), 0
    zs = points[m, 2]
    z_p12 = float(np.percentile(zs, 12))
    return z_p12, int(len(zs))


def _smooth_flat_waypoints_z(pts_3d, max_slope=0.14):
    """对同一平层路径的局部地面 Z 做温和限坡平滑，防止墙边噪点引起突刺，同时忠实贴合走廊坡度。"""
    if len(pts_3d) <= 2:
        return [(round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)) for p in pts_3d]
    zs = [float(p[2]) for p in pts_3d]
    med = list(zs)
    for i in range(1, len(zs) - 1):
        med[i] = sorted((zs[i - 1], zs[i], zs[i + 1]))[1]
    out = [med[0]]
    for i in range(1, len(med)):
        ds = math.hypot(pts_3d[i][0] - pts_3d[i - 1][0], pts_3d[i][1] - pts_3d[i - 1][1])
        lim = max(0.08, ds * max_slope + 0.05)
        dz = max(-lim, min(lim, med[i] - out[-1]))
        out.append(out[-1] + dz)
    out[-1] = zs[-1]
    return [
        (round(float(pts_3d[i][0]), 4), round(float(pts_3d[i][1]), 4), round(float(out[i]), 4))
        for i in range(len(pts_3d))
    ]


def build_2d_occupancy_grid(
    points,
    z_floor,
    resolution=0.10,
    inflate_radius=0.18,
    obs_z_lo=0.30,
    obs_z_hi=0.90,
    ground_z_lo=-0.35,
    ground_z_hi=0.22,
    padding_m=1.0,
    structural_only=False,
    z_band_lo=None,
    z_band_hi=None,
    retain_obstacles=False,
):
    """基于指定楼层高度构建 2D 占据膨胀栅格，用于单点目标的避墙 2D A* 路由。

    当提供 `z_band_lo` / `z_band_hi` 时，先按 0.6m 粗网格估计每个局部区域的真实地面高程，
    再计算相对局部地面的高度差 `h_above_gnd`，使大尺度缓坡/漂移长走廊的地面与墙体都能精准识别。
    """
    if points is None or len(points) == 0:
        return None

    use_local_gnd = z_band_lo is not None and z_band_hi is not None and float(z_band_hi) > float(z_band_lo) + 1.0
    if use_local_gnd:
        # The lower storey's ceiling or a descending flight must not become the
        # ground reference on a landing. Retain +/- 1.25 m for long sloping corridors.
        lower = max(float(z_band_lo), z_floor - 1.25)
        upper = min(float(z_band_hi), z_floor + (3.05 if structural_only else obs_z_hi + 1.25))
        mask_slice = (points[:, 2] >= lower) & (points[:, 2] <= upper)
    else:
        z_slice_top = z_floor + (2.40 if structural_only else obs_z_hi)
        mask_slice = (points[:, 2] >= z_floor + ground_z_lo) & (points[:, 2] <= z_slice_top)
    sub = points[mask_slice]
    if len(sub) == 0:
        return None

    x_min = float(sub[:, 0].min()) - padding_m
    x_max = float(sub[:, 0].max()) + padding_m
    y_min = float(sub[:, 1].min()) - padding_m
    y_max = float(sub[:, 1].max()) + padding_m

    width = max(4, int(math.ceil((x_max - x_min) / resolution)))
    height = max(4, int(math.ceil((y_max - y_min) / resolution)))
    # 防止超大空洞点云导致内存暴涨
    if width * height > 2_500_000:
        scale = math.sqrt((width * height) / 2_000_000.0)
        resolution = resolution * scale
        width = max(4, int(math.ceil((x_max - x_min) / resolution)))
        height = max(4, int(math.ceil((y_max - y_min) / resolution)))

    if use_local_gnd:
        coarse_res = 0.60
        cw = max(2, int(math.ceil((x_max - x_min) / coarse_res)))
        ch = max(2, int(math.ceil((y_max - y_min) / coarse_res)))
        cgx = np.clip(((sub[:, 0] - x_min) / coarse_res).astype(np.int32), 0, cw - 1)
        cgy = np.clip(((sub[:, 1] - y_min) / coarse_res).astype(np.int32), 0, ch - 1)
        cid = cgy * cw + cgx
        order = np.lexsort((sub[:, 2], cid))
        cid_s = cid[order]
        z_s = sub[order, 2]
        uniq_c, first_idx, counts = np.unique(cid_s, return_index=True, return_counts=True)
        p12_idx = first_idx + (counts * 0.12).astype(np.int64)
        cell_gnd = np.full(ch * cw, np.inf, dtype=np.float32)
        cell_gnd[uniq_c] = z_s[p12_idx]
        g2d = cell_gnd.reshape(ch, cw)
        pad = np.pad(g2d, 1, mode="edge")
        # A single low return on the landing used to move the ground estimate
        # for all nine tiles. Use the lower quartile of supported neighbors.
        neighbors = np.stack([pad[j:j + ch, i:i + cw] for j in range(3) for i in range(3)])
        neighbors.sort(axis=0)
        ranks = np.sum(np.isfinite(neighbors), axis=0) // 4
        ref_z = neighbors[ranks[cgy, cgx], cgy, cgx]
        ref_z = np.clip(ref_z, z_floor - 1.20, z_floor + 1.20)
        rel_z = sub[:, 2] - ref_z
    else:
        rel_z = sub[:, 2] - float(z_floor)

    obs_mask = (rel_z >= obs_z_lo) & (rel_z <= obs_z_hi)
    obs_pts = sub[obs_mask]
    gnd_mask = (rel_z >= ground_z_lo) & (rel_z <= ground_z_hi)
    gnd_pts = sub[gnd_mask]

    obstacle = np.zeros((height, width), dtype=bool)
    if len(obs_pts) > 0:
        gx = np.clip(((obs_pts[:, 0] - x_min) / resolution).astype(np.int32), 0, width - 1)
        gy = np.clip(((obs_pts[:, 1] - y_min) / resolution).astype(np.int32), 0, height - 1)
        obs_cnt = np.zeros((height, width), dtype=np.int16)
        np.add.at(obs_cnt, (gy, gx), 1)
        if structural_only:
            # 1.80~2.02 m 位于站立操作员头顶 (<=1.75 m) 之上、标准门洞过梁 (>=2.05 m) 之下，
            # 可精准提取所有建筑实墙与门框立柱，同时彻底放行敞开的楼梯间门洞与走廊操作员残影！
            hi_mask = (rel_z >= 1.80) & (rel_z <= 2.02)
            hi_pts = sub[hi_mask]
            if len(hi_pts) > 30:
                hx = np.clip(((hi_pts[:, 0] - x_min) / resolution).astype(np.int32), 0, width - 1)
                hy = np.clip(((hi_pts[:, 1] - y_min) / resolution).astype(np.int32), 0, height - 1)
                hi_grid = np.zeros((height, width), dtype=bool)
                hi_grid[hy, hx] = True
                obstacle = (obs_cnt >= 2) & hi_grid
            else:
                obstacle = obs_cnt >= 2
        else:
            # 当用户将机身切片下界调低至 0.28 m 以下（靠近地面）时，需 >=2 点才判实障，避免孤立地面噪点被膨胀成墙
            obstacle = obs_cnt >= (2 if obs_z_lo < 0.28 else 1)

    inf_cells = max(1, int(math.ceil(inflate_radius / resolution)))
    inflated = _dilate_binary_grid(obstacle, inf_cells)

    # 平层 2D A* 仅按机身高度障碍膨胀判定，不再因地面点云稀疏/缓坡导致平层误报无支撑；
    # 楼梯间踏面支撑仍由 stairwell_planner 3D 体素规划与桥接层独立保留。
    if len(gnd_pts) > 0:
        ground = np.zeros((height, width), dtype=bool)
        ggx = np.clip(((gnd_pts[:, 0] - x_min) / resolution).astype(np.int32), 0, width - 1)
        ggy = np.clip(((gnd_pts[:, 1] - y_min) / resolution).astype(np.int32), 0, height - 1)
        ground[ggy, ggx] = True
        gnd_bridge_cells = max(2, int(math.ceil(0.30 / resolution)))
        traversable_floor = _dilate_binary_grid(ground, gnd_bridge_cells)
    else:
        traversable_floor = np.ones_like(inflated)
    blocked = inflated

    # 靠墙缓冲带：A* 优先走走廊/门口中心，尽量不贴墙
    near_wall = _dilate_binary_grid(blocked, max(1, int(math.ceil(0.25 / resolution))))

    return {
        "x_min": x_min,
        "y_min": y_min,
        "resolution": resolution,
        "width": width,
        "height": height,
        "obstacle": obstacle,
        "obstacle_xy": obs_pts[:, :2].copy() if retain_obstacles else None,
        "traversable_floor": traversable_floor,
        "inflated": blocked,
        "near_wall": near_wall,
    }


def _world_to_grid(grid, x, y):
    gx = int(math.floor((x - grid["x_min"]) / grid["resolution"]))
    gy = int(math.floor((y - grid["y_min"]) / grid["resolution"]))
    return gx, gy


def _grid_to_world(grid, gx, gy):
    x = grid["x_min"] + (gx + 0.5) * grid["resolution"]
    y = grid["y_min"] + (gy + 0.5) * grid["resolution"]
    return (x, y)


def _line_of_sight_free(grid, p0, p1):
    """Trace the actual line between clicks, including cells touched at corners."""
    blocked = grid["inflated"]
    x, y = _world_to_grid(grid, *p0)
    ex, ey = _world_to_grid(grid, *p1)
    if not (0 <= x < blocked.shape[1] and 0 <= y < blocked.shape[0]
            and 0 <= ex < blocked.shape[1] and 0 <= ey < blocked.shape[0]):
        return False
    res = grid["resolution"]
    u = (p0[0] - grid["x_min"]) / res
    v = (p0[1] - grid["y_min"]) / res
    dx, dy = (p1[0] - p0[0]) / res, (p1[1] - p0[1]) / res
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    while not blocked[y, x]:
        if x == ex and y == ey:
            return True
        tx = (x + (sx > 0) - u) / dx if x != ex else math.inf
        ty = (y + (sy > 0) - v) / dy if y != ey else math.inf
        if abs(tx - ty) <= 1e-10:
            if blocked[y, x + sx] or blocked[y + sy, x]:
                return False
            x, y = x + sx, y + sy
        elif tx < ty:
            x += sx
        else:
            y += sy
    return False


def resample_polyline_2d(pts, spacing=1.0):
    """将 2D 折线按目标间距均匀重采样，保留全部拐点与起终点。"""
    if len(pts) <= 1:
        return list(pts)
    out = [pts[0]]
    for i in range(1, len(pts)):
        p0 = out[-1]
        p1 = pts[i]
        seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if seg_len < 1e-4:
            continue
        if seg_len <= spacing * 1.35:
            out.append(p1)
        else:
            steps = max(2, int(round(seg_len / max(0.5, spacing))))
            for k in range(1, steps + 1):
                ratio = k / float(steps)
                out.append((p0[0] + (p1[0] - p0[0]) * ratio, p0[1] + (p1[1] - p0[1]) * ratio))
    return out


def _round_grid_turns(grid, pts):
    """Bounded tight quadratic fillets on an A* leg. Never move user waypoints."""
    out = [pts[0]]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        u, v = math.dist(a, b), math.dist(b, c)
        cut = min(0.25, 0.25 * min(u, v))
        replacement = [b]
        for radius in (cut, cut * 0.60):
            if radius < 0.12:
                break
            entry = tuple(y + radius * (x-y) / u for x, y in zip(a, b))
            exit_pt = tuple(y + radius * (z-y) / v for y, z in zip(b, c))
            mid = tuple(0.25 * (x + 2*y + z) for x, y, z in zip(entry, b, exit_pt))
            arc = [out[-1], entry, mid, exit_pt, c]
            if all(_line_of_sight_free(grid, x, y) for x, y in zip(arc, arc[1:])):
                replacement = arc[1:-1]
                break
        out.extend(replacement)
    out.append(pts[-1])
    return out


def plan_2d_astar_path(grid, start_xy, goal_xy, spacing=1.0, max_expansions=150000):
    """在 2D 膨胀占据栅格上执行 8 邻域 A* + 视线拉直 + 均匀重采样。"""
    if grid is None:
        return None, "2D 栅格为空"

    w, h = grid["width"], grid["height"]
    inflated = grid["inflated"]
    near_wall = grid["near_wall"]

    s_raw = _world_to_grid(grid, start_xy[0], start_xy[1])
    g_raw = _world_to_grid(grid, goal_xy[0], goal_xy[1])
    start_cell, goal_cell = s_raw, g_raw
    sx, sy = s_raw
    if not (0 <= sx < w and 0 <= sy < h):
        return None, "起点净空不足，请重新选点"
    start_snapped = False
    if inflated[sy, sx]:
        # 若机器人自身格/上一段终点落入墙体膨胀边带，或平层模式下轻微落入障碍，
        # 自动吸附到最近自由格起步（实车运行期仍有 3D 实时避障兜底）。
        raw_obs = grid.get("obstacle")
        is_raw_obs = False if raw_obs is None else bool(raw_obs[sy, sx])
        if FLAT_ONLY_MODE or not is_raw_obs:
            snap_radius = 1.20 if FLAT_ONLY_MODE else 0.40
            max_r = max(1, int(math.ceil(snap_radius / max(1e-3, grid["resolution"]))))
            best_c = None
            best_d2 = max_r * max_r + 1
            for dy in range(-max_r, max_r + 1):
                ny = sy + dy
                if not (0 <= ny < h):
                    continue
                for dx in range(-max_r, max_r + 1):
                    nx = sx + dx
                    if not (0 <= nx < w) or inflated[ny, nx]:
                        continue
                    d2 = dx * dx + dy * dy
                    if d2 <= max_r * max_r and d2 < best_d2:
                        best_d2 = d2
                        best_c = (nx, ny)
            if best_c is not None:
                start_cell = best_c
                start_snapped = True
            else:
                return None, "起点净空不足，请重新选点"
        else:
            return None, "起点净空不足，请重新选点"

    gx_c, gy_c = g_raw
    if not (0 <= gx_c < w and 0 <= gy_c < h):
        return None, "目标点净空不足，请重新选点"
    goal_snapped = False
    if inflated[gy_c, gx_c]:
        raw_obs = grid.get("obstacle")
        is_raw_obs = False if raw_obs is None else bool(raw_obs[gy_c, gx_c])
        if FLAT_ONLY_MODE:
            # 若选点落入障碍或膨胀区，自动吸附到 1.20m 内最近可达自由点并继续串联后续路径
            max_r = max(1, int(math.ceil(1.20 / max(1e-3, grid["resolution"]))))
            best_c = None
            best_d2 = max_r * max_r + 1
            for dy in range(-max_r, max_r + 1):
                ny = gy_c + dy
                if not (0 <= ny < h):
                    continue
                for dx in range(-max_r, max_r + 1):
                    nx = gx_c + dx
                    if not (0 <= nx < w) or inflated[ny, nx]:
                        continue
                    d2 = dx * dx + dy * dy
                    if d2 <= max_r * max_r and d2 < best_d2:
                        best_d2 = d2
                        best_c = (nx, ny)
            if best_c is not None:
                goal_cell = best_c
                goal_snapped = True
            else:
                return None, "目标点净空不足，请重新选点"
        else:
            return None, "目标点净空不足，请重新选点"
    eff_start = _grid_to_world(grid, *start_cell) if start_snapped else tuple(start_xy)
    eff_goal = _grid_to_world(grid, *goal_cell) if goal_snapped else tuple(goal_xy)
    if start_cell == goal_cell:
        return [eff_start, eff_goal], None

    # 若起终点间直线无遮挡，直接快速返回平滑重采样直线
    if not start_snapped and not goal_snapped and _line_of_sight_free(grid, start_xy, goal_xy):
        return resample_polyline_2d([tuple(start_xy), tuple(goal_xy)], spacing=spacing), None

    def heuristic(a, b):
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)

    neighbors = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.41421356),
        (1, -1, 1.41421356),
        (-1, 1, 1.41421356),
        (-1, -1, 1.41421356),
    )

    open_heap = [(heuristic(start_cell, goal_cell), 0.0, start_cell)]
    g_score = {start_cell: 0.0}
    came_from = {}
    closed = set()
    expansions = 0

    found = False
    while open_heap and expansions < max_expansions:
        _f, cur_g, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == goal_cell:
            found = True
            break
        closed.add(cur)
        expansions += 1
        cx, cy = cur

        for dx, dy, step_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            if inflated[ny, nx]:
                continue
            # 禁止对角线擦墙穿角
            if dx != 0 and dy != 0 and (inflated[cy, nx] or inflated[ny, cx]):
                continue
            nxt = (nx, ny)
            if nxt in closed:
                continue
            wall_pen = 0.35 if near_wall[ny, nx] else 0.0
            cand_g = cur_g + step_cost + wall_pen
            if cand_g < g_score.get(nxt, 1e18):
                g_score[nxt] = cand_g
                came_from[nxt] = cur
                heapq.heappush(open_heap, (cand_g + heuristic(nxt, goal_cell), cand_g, nxt))

    if not found:
        return None, "2D A* 未找到无碰路径（目标与起点之间可能被墙体完全隔断）"

    # 回溯栅格路径
    cells = [goal_cell]
    cur = goal_cell
    while cur in came_from:
        cur = came_from[cur]
        cells.append(cur)
    cells.reverse()

    # 视线贪心拉直，去除锯齿
    candidates = [_grid_to_world(grid, *cell) for cell in cells]
    if not start_snapped:
        candidates[0] = tuple(start_xy)
    if not goal_snapped:
        candidates[-1] = tuple(goal_xy)
    world_pts = [candidates[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        far = len(cells) - 1
        # Avoid a quadratic scan on a long obstructed corridor. Only accept
        # tested chords. Visibility need not be monotone around two corners,
        # so prune any redundant bend again on the next pass.
        if not _line_of_sight_free(grid, candidates[anchor], candidates[far]):
            lo, hi = anchor, far
            while hi - lo > 8:
                mid = (lo + hi) // 2
                if _line_of_sight_free(grid, candidates[anchor], candidates[mid]):
                    lo = mid
                else:
                    hi = mid
            far = hi - 1
            while far > lo and not _line_of_sight_free(grid, candidates[anchor], candidates[far]):
                far -= 1
        if far == anchor:
            return None, "选点靠近不可通行的栅格边缘，请重新选点"
        while len(world_pts) >= 2 and _line_of_sight_free(grid, world_pts[-2], candidates[far]):
            world_pts.pop()
        world_pts.append(candidates[far])
        anchor = far
    rounded = _round_grid_turns(grid, world_pts)
    if start_snapped and math.hypot(rounded[0][0] - start_xy[0], rounded[0][1] - start_xy[1]) > 1e-3:
        rounded = [tuple(start_xy)] + list(rounded)
    return resample_polyline_2d(rounded, spacing=spacing), None


def validate_waypoints_list(
    waypoints,
    frame_id="world",
    max_spacing_m=2.5,
    max_slope_deg=32.0,
    pcd_points=None,
    min_clearance=0.35,
    cache=None,
):
    """对内存中的 3D 地面航点列表执行与 validate_route.py 一致的校验 + 离墙距离检测。"""
    errors = []
    warnings = []
    pts = []
    for idx, raw in enumerate(waypoints or [], 1):
        if len(raw) < 3:
            errors.append(f"点 #{idx} 缺少 x/y/z 分量")
            continue
        pt = (float(raw[0]), float(raw[1]), float(raw[2]))
        if not all(math.isfinite(v) for v in pt):
            errors.append(f"点 #{idx} 含 NaN/Inf")
            continue
        pts.append(pt)

    if len(pts) < 2:
        errors.append("Mode 3 路线至少需要 2 个有效航点")
        return {
            "passed": False,
            "errors": errors,
            "warnings": warnings,
            "stats": {"frame_id": frame_id, "num_points": len(pts)},
            "clearances": [],
        }

    total_len = 0.0
    zs = [p[2] for p in pts]
    overall_dz = pts[-1][2] - pts[0][2]
    max_slope = 0.0
    reversals = 0

    for i in range(1, len(pts)):
        p0, p1 = pts[i - 1], pts[i]
        d = math.dist(p0, p1)
        dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dz = p1[2] - p0[2]
        total_len += d
        if d < 1e-3:
            errors.append(f"相邻点 #{i} 与 #{i + 1} 坐标重复")
            continue
        if d < 0.05 and i < len(pts) - 1:
            warnings.append(f"段 {i}→{i + 1} 间距 {d:.2f}m < 0.05m（M20 会抽稀中间点）")
        if d > max_spacing_m:
            warnings.append(f"段 {i}→{i + 1} 间距 {d:.2f}m > {max_spacing_m:.2f}m（拐角有切角风险）")
        slope = math.degrees(math.atan2(abs(dz), max(1e-6, dxy)))
        max_slope = max(max_slope, slope)
        if abs(dz) > 0.05 and slope > max_slope_deg:
            warnings.append(f"段 {i}→{i + 1} 坡度 {slope:.1f}° > {max_slope_deg:.1f}° (M20 楼梯上限 30°)")
        if abs(overall_dz) > 0.5:
            if (overall_dz > 0.0 and dz < -0.08) or (overall_dz < 0.0 and dz > 0.08):
                reversals += 1
                warnings.append(f"段 {i}→{i + 1} 高程反转 Δz={dz:+.2f}m")

    clearances = []
    min_clr = None
    if pcd_points is not None and len(pcd_points) > 0:
        for idx, (px, py, pz) in enumerate(pts, 1):
            info = estimate_ground_z_and_clearance(
                pcd_points,
                px,
                py,
                z_min=pz - 0.35,
                z_max=pz + 1.55,
                flat_lock_z=pz, cache=cache,
                min_clearance=min_clearance,
            )
            clr = info["clearance_m"]
            clearances.append(clr)
            if clr is not None:
                min_clr = clr if min_clr is None else min(min_clr, clr)
                if clr < min_clearance:
                    warnings.append(f"点 #{idx} 离障碍物仅 {clr:.2f}m < {min_clearance:.2f}m")

    return {
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "clearances": clearances,
        "stats": {
            "frame_id": frame_id,
            "num_points": len(pts),
            "total_length_m": round(total_len, 2),
            "z_min_m": round(min(zs), 3),
            "z_max_m": round(max(zs), 3),
            "overall_dz_m": round(overall_dz, 3),
            "max_slope_deg": round(max_slope, 1),
            "z_reversals": reversals,
            "min_clearance_m": round(min_clr, 3) if min_clr is not None else None,
        },
    }


def transfer_error(waypoints, floors, zones, body_height, bridge_status):
    """Check both directions at each known floor transition, including imported paths."""
    if FLAT_ONLY_MODE or len(floors) < 2:
        return ""
    ordered = sorted(floors, key=lambda f: f["z_floor"])
    for lower, upper in zip(ordered, ordered[1:]):
        mid = (lower["z_floor"] + upper["z_floor"]) * 0.5
        for a, b in zip(waypoints, waypoints[1:]):
            if not min(a[2], b[2]) < mid <= max(a[2], b[2]):
                continue
            t = (mid-a[2]) / (b[2]-a[2])
            x, y = (a[i] + t*(b[i]-a[i]) for i in range(2))
            pair = [z for z in zones if z.get("from_floor") == lower["id"] and
                    z.get("to_floor") == upper["id"] and z.get("entry_lower") and z.get("entry_upper")]
            if not find_active_stairwell_zone(x, y, mid + body_height, pair):
                return "跨层路线未经过已标定的楼梯间，请核对上下层入口和范围"
            if bridge_status.get("gait_zone_bounds") != zone_bounds(zones):
                return "底盘桥接尚未确认最新楼梯区域，请核对步态配置及通信后再执行"
    return ""


def execution_route_error(cache, waypoints, obs_z_lo=0.29, obs_z_hi=0.80):
    """Check the whole polyline, including imported YAML and cached stair paths.

    The body-center band excludes the tread, not the vertical wall. This is a
    prior-map veto; the live swept-footprint guard still applies to every twist.
    """
    if not len(cache.points):
        return "没有先验点云，无法核对路线"
    if FLAT_ONLY_MODE:
        # 大平面模式：关闭地面/踏面支撑、陡升降与先验点云重复通道拦截，
        # 仅保留航点间距基本校验（路线避墙已由 2D A* 按机身切片完成，实车仍有实时 3D 避障兜底）。
        for idx, (a, b) in enumerate(zip(waypoints, waypoints[1:]), 1):
            if math.dist(a, b) > 2.5:
                return f"段 {idx} 过长，请添加中间点后重新规划"
        return ""
    oz_lo = max(0.28, float(obs_z_lo))
    oz_hi = max(oz_lo + 0.10, float(obs_z_hi))
    for idx, (a, b) in enumerate(zip(waypoints, waypoints[1:]), 1):
        length = math.dist(a, b)
        if length > 2.5:
            return f"段 {idx} 过长，请添加中间点后重新规划"
        dx, dy, dz = (b[k] - a[k] for k in range(3))
        d2 = dx*dx + dy*dy
        if abs(dz) > 0.12 and abs(dz) > 0.85 * math.sqrt(d2):
            return f"段 {idx} 存在陡升降，请核对楼层或楼梯标定"
        local = cache.nearby(a[0] + dx/2, a[1] + dy/2, length/2 + 0.35)
        x, y, z = (local - np.asarray(a)).T
        t = np.clip((x*dx + y*dy) / max(1e-9, d2), 0, 1)
        height = z - t*dz
        dist2 = (x - dx*t)**2 + (y - dy*t)**2
        if int(np.sum((dist2 < 0.28**2) & (height >= oz_lo) & (height <= oz_hi))) >= 3:
            return f"段 {idx} 机身通道内有点云障碍，请复核原图、重新选点或重录地图"
        # 仅在跨高程/楼梯段 (|dz| > 0.12 m) 保留踏面支撑校验；平层不再因稀疏地面点拦截发车
        if abs(dz) > 0.12:
            support = t[(dist2 <= 0.35**2) & (np.abs(height) <= 0.22)]
            if not len(support) or np.max(np.diff(np.r_[0., np.sort(support), 1.])) * length > 0.60:
                return f"段 {idx} 地面或踏面支撑不足，请核对地图"
    return ""


def _deduplicate_3d_waypoints(pts, min_dist=0.35):
    """合并拼接处距离过近的重复点（严格保留首尾点）。"""
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    for i, pt in enumerate(pts[1:-1], 1):
        d = math.dist(out[-1], pt)
        if d < 0.05:
            continue
        # At a stair portal the estimated floor and the calibrated tread
        # can share XY but differ slightly in Z. Avoid a vertical micro-segment.
        if math.dist(out[-1][:2], pt[:2]) < 0.02 and d < 0.12:
            continue
        # Only collapse short collinear joins. Deleting a short bend can
        # reconnect the two sides of a wall that A* just routed around.
        nxt = pts[i + 1]
        if d >= min_dist or d + math.dist(pt, nxt) - math.dist(out[-1], nxt) > 1e-6:
            out.append(pt)
    last_distance = math.dist(out[-1], pts[-1])
    if len(out) > 1 and (last_distance < 0.05 or
                         (math.dist(out[-1][:2], pts[-1][:2]) < 0.02 and last_distance < 0.12)):
        out[-1] = pts[-1]
    else:
        out.append(pts[-1])
    return out


def _nearest_floor_index(floors, z_val):
    """根据地面高程 z 查找最匹配的楼层下标（0-based）。"""
    if not floors:
        return 0
    best_i = 0
    best_d = abs(float(floors[0]["z_floor"]) - float(z_val))
    for i in range(1, len(floors)):
        d = abs(float(floors[i]["z_floor"]) - float(z_val))
        if d < best_d:
            best_d = d
            best_i = i
    return best_i


def _local_floor_grid(cache, start, goal, z, band, radius, padding=2., obs_z_lo=0.30, obs_z_hi=0.90):
    """Bounded fine grid with the same physical radius and floor test."""
    # Cap both raster work and A* on the GOS. Keep the search away from crop
    # edges so a missing wall beyond the submap cannot manufacture a bypass.
    low = np.minimum(start, goal) - padding
    high = np.maximum(start, goal) + padding
    if np.prod(high-low+3.) > 400. or max(high-low) > 40.:
        return None
    center = (low+high)/2
    nearby = cache.nearby(*center, max(high-low)/2)
    pts = nearby[np.all((nearby[:, :2] >= low) & (nearby[:, :2] <= high), axis=1)]
    lo, hi = band or (None, None)
    # The half-cell padding places the extreme wall returns in cell centers.
    grid = build_2d_occupancy_grid(pts, z, .05, radius, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi,
                                   padding_m=1.025, z_band_lo=lo, z_band_hi=hi, retain_obstacles=True)
    if grid is None:
        return None
    xs = grid["x_min"] + (np.arange(grid["width"]) + .5) * grid["resolution"]
    ys = grid["y_min"] + (np.arange(grid["height"]) + .5) * grid["resolution"]
    grid["inflated"][:, (xs < low[0]+.8) | (xs > high[0]-.8)] = True
    grid["inflated"][(ys < low[1]+.8) | (ys > high[1]-.8), :] = True
    return grid


def _metric_edges_clear(grid, path, radius):
    # A diagonal passing two cell corners can still cut inside the requested
    # metric clearance. Check the actual resampled edges against the returns.
    obs = grid["obstacle_xy"]
    for a, b in zip(path, path[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        x, y = obs[:, 0] - float(a[0]), obs[:, 1] - float(a[1])
        t = np.clip((x*dx+y*dy)/max(1e-12, dx*dx+dy*dy), 0., 1.)
        if np.any((x-t*dx)**2 + (y-t*dy)**2 < radius**2):
            return False
    return True


def _corridor_direction(points, origin, direction):
    """Refine the grid heading only if wall samples support a straight run."""
    normal = np.array([-direction[1], direction[0]])
    forward, side = (points-origin) @ direction, (points-origin) @ normal
    slopes, intercepts = [], []
    for sign in (1, -1):
        mask = (forward > 0.) & (forward < 1.) & (side*sign > .3) & (side*sign < .85)
        x, y = forward[mask], side[mask]
        # A thin divider contributes both faces. Fit the near face, using
        # a narrow longitudinal bin to distinguish it from an angled wall.
        if len(x) >= 12:
            bins = (x*10).astype(int)
            near = np.full(10, np.inf)
            np.minimum.at(near, bins, sign*y)
            face = sign*y <= near[bins]+.035
            x, y = x[face], y[face]
        if len(x) < 6 or np.ptp(x) < .55:
            continue
        mx, my = x.mean(), y.mean()
        x, y = x-mx, y-my
        slope = (x @ y) / (x @ x)
        if abs(slope) < .20 and np.std(y-slope*x) < .025:
            slopes.append(slope)
            intercepts.append(my - slope*mx)
    if not slopes:
        return origin, direction
    slope = float(np.mean(slopes))
    # A slight initial lateral error should not offset the entire bend.
    if len(slopes) == 2 and abs(slopes[0]-slopes[1]) < .05:
        origin = origin + np.clip(np.mean(intercepts), -.12, .12)*normal
    return origin, (direction + slope*normal) / math.hypot(1., slope)


def _fit_return_bends(path, xy, grid, source, u, dest, v, radius, spacing):
    """Joint fillets for near-parallel entry and exit with a shared cross aisle."""
    sign = 1. if u @ v > 0 else -1.
    if abs(u @ v) < .995:
        return path
    u = u + sign*v
    u /= np.linalg.norm(u)
    normal = np.array([-u[1], u[0]])
    if (dest-source) @ normal < 0:
        normal *= -1
    span = (dest-source) @ normal
    if span < (.3 if sign > 0 else .8) or span > 6.:
        return path
    # Locate one crossing of the bisector in the actual A* leg, then
    # recenter between facing wall returns instead of trusting grid phase.
    y = (xy-source) @ normal
    k = np.flatnonzero((y[:-1] <= span/2) & (y[1:] > span/2))
    if len(k) != 1 or np.any(np.diff(y) < -.12):
        return path
    i = k[0]
    t = (span/2-y[i]) / (y[i+1]-y[i])
    x = (xy[i]+t*(xy[i+1]-xy[i])-source) @ u
    hits = grid["obstacle_xy"]
    along = (hits-source) @ normal
    pad = .25 if sign > 0 and span < .9 else -.18*span
    band = hits[(along > -pad) & (along < span+pad)]
    across = (band-source) @ u - x
    lo, hi = across[(across < -.25) & (across > -1.)], across[(across > .25) & (across < 1.)]
    if not len(lo) or not len(hi):
        return path
    x += (lo.max()+hi.min())/2
    vertex = source + x*u
    other = vertex + span*normal
    legs = min(x, (dest-other) @ (sign*u))
    if legs < .85:
        return path
    # A second bend may leave no straight portion between tangency points.
    # Share available length between both arcs, never extrapolate past the join.
    max_cut = min(legs-.25, 1.35, span/2 if sign < 0 else .5*span+.5)
    mid_dist = np.abs((xy-vertex) @ u)
    if np.any(np.minimum.reduce([np.abs(y), np.abs(span-y), mid_dist]) > .40):
        return path
    nearby = hits[(np.abs((hits-vertex) @ u) < 2.) & (along > -1.) & (along < span+1.)]
    _, ids = np.unique(np.floor(nearby/.025).astype(np.int32), axis=0, return_index=True)
    sample = nearby[ids]
    if not len(sample) or len(sample) > 2500:
        return path
    choices = []
    for cut in np.linspace(max_cut, .35, 13):
        # An S with closely spaced corners can use two tangent arcs with
        # a peak heading below 90 degrees. A U must still reverse heading.
        angle = min(math.pi/2, 2.*math.atan2(.5*span, cut))
        r = cut / math.sin(angle)
        t = np.linspace(0., angle, 25)[:, None]
        c, s = np.cos(t), np.sin(t)
        arc_a = vertex + (r*s-cut)*u+r*(1.-c)*normal
        arc_b = other + sign*(cut-r*s[::-1])*u-r*(1.-c[::-1])*normal
        direction = np.vstack((c*u+s*normal, c[::-1]*sign*u+s[::-1]*normal))
        cx, cy = direction[:, :1], direction[:, 1:]
        dx, dy = (sample[None, :, :] - np.vstack((arc_a, arc_b))[:, None, :]).transpose(2, 0, 1)
        # Rounding the reference and tracking the moving yaw can cut inside
        # both bends. Reserve half the 14 cm tracking window on that side.
        inward = np.vstack((c*normal-s*u, s[::-1]*sign*u-c[::-1]*normal))
        lateral = dx*inward[:, :1] + dy*inward[:, 1:]
        margin = np.maximum(np.abs(dx*cx + dy*cy)-.49,
                            np.abs(lateral)-.33-.07*(lateral > 0.)).min()
        if margin > 0.:
            choices.append((float(margin), np.vstack((arc_a[::3], arc_b[::3]))))
    for _, points in sorted(choices, key=lambda pair: -pair[0]):
        poly = [tuple(xy[0])] + list(map(tuple, points)) + [tuple(xy[-1])]
        if all(_line_of_sight_free(grid, a, b) for a, b in zip(poly, poly[1:])):
            route = resample_polyline_2d(poly, spacing)
            if _metric_edges_clear(grid, route, radius):
                return route
    return path


def _fit_floor_bend(cache, path, z, band, radius, spacing, grid=None, obs_z_lo=0.30, obs_z_hi=0.90):
    """Round one turn or a connected pair between pinned user points."""
    if len(path) < 3 or len(path) > 32:
        return path
    xy = np.asarray(path, dtype=float)
    edges = np.diff(xy, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    if min(lengths) < 1e-4:
        return path
    a, b = xy[0], xy[-1]
    # Measure direction over a run, so an individual grid step cannot
    # define the tangent. The original user-specified endpoints stay pinned.

    def first_run(pts):
        rel = pts[1:] - pts[0]
        dist = np.linalg.norm(rel, axis=1)
        i = np.argmax(dist >= .60)
        return rel[i] / dist[i]

    entry, back = first_run(xy), first_run(xy[::-1])
    if abs(entry @ back) > .82 and (len(xy) < 5 or np.max(np.linalg.norm(
            xy - a - ((xy-a) @ entry)[:, None]*entry, axis=1)) < .25):
        return path
    if grid is None:
        grid = _local_floor_grid(cache, xy.min(axis=0), xy.max(axis=0), z, band, radius, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
    if grid is None:
        return path
    hits = grid["obstacle_xy"]
    if not len(hits) or len(hits) > 60000:
        return path
    source, u = _corridor_direction(hits, a, entry)
    dest, reverse = _corridor_direction(hits, b, back)
    v = -reverse
    cosine = float(u @ v)
    if abs(cosine) > .9:
        return _fit_return_bends(path, xy, grid, source, u, dest, v, radius, spacing)
    # The entry and exit lines meet at a virtual vertex. No assumption about
    # a map axis, turn direction or corridor width.
    arm_a, arm_b = np.linalg.solve(np.column_stack((u, v)), dest-source)
    if min(arm_a, arm_b) < .85 or arm_a+arm_b > 1.35*lengths.sum():
        return path
    vertex = source + arm_a*u
    if np.linalg.norm(xy-vertex, axis=1).min() > .85:
        return path
    # Limit replacement to one elbow. Do not bridge two separate turns.

    def deviation(origin, axis, span):
        vec = xy - origin
        return np.linalg.norm(vec - np.clip(vec @ axis, 0., span)[:, None]*axis, axis=1)

    if np.max(np.minimum(deviation(source, u, arm_a), deviation(dest, -v, arm_b))) > .40:
        return path
    nearby = hits[np.all(np.abs(hits-vertex) < 2.2, axis=1)]
    if not len(nearby):
        return path
    # Use representative returns only for scoring. The final metric veto
    # below always sees every original obstacle, including isolated points.
    _, ids = np.unique(np.floor(nearby/.025).astype(np.int32), axis=0, return_index=True)
    sample = nearby[ids]
    if len(sample) > 2500:
        return path
    theta = math.acos(cosine)
    tangent = math.tan(theta/2)
    t = np.linspace(0., theta, 41)[:, None]
    normal = (v - cosine*u) / math.sin(theta)
    forward = np.cos(t)*u + np.sin(t)*normal
    cx, cy = forward[:, :1], forward[:, 1:]
    unit_arc = np.sin(t)*u + (1.-np.cos(t))*normal
    xy_scores = []
    for cut in np.linspace(.90*min(arm_a, arm_b, 1.45), .30, 13):
        r = cut / tangent
        start = vertex - cut*u
        if (np.linalg.norm(a-source) > .03 or np.linalg.norm(b-dest) > .03) and min(arm_a, arm_b)-cut < .50:
            continue
        points = start + r*unit_arc
        dx, dy = (sample[None, :, :] - points[:, None, :]).transpose(2, 0, 1)
        # Same padded M20 footprint as the live guard. Only a ranking
        # heuristic here. The static route and live spline checks still apply.
        margin = np.maximum(np.abs(dx*cx + dy*cy)-.49, np.abs(dy*cx - dx*cy)-.33).min()
        if margin > 0.:
            xy_scores.append((float(margin), points))
    for _, points in sorted(xy_scores, key=lambda x: -x[0]):
        poly = [tuple(a)] + list(map(tuple, points[::5])) + [tuple(b)]
        if not all(_line_of_sight_free(grid, x, y) for x, y in zip(poly, poly[1:])):
            continue
        route = resample_polyline_2d(poly, spacing)
        if _metric_edges_clear(grid, route, radius):
            return route
    return path


def _plan_floor_xy(cache, a, b, z, band, resolution, radius, spacing, use_astar,
                   allow_doorway_fallback, notes, label, obs_z_lo=0.30, obs_z_hi=0.90):
    start, goal = a[:2], b[:2]
    if not use_astar:
        return resample_polyline_2d([start, goal], spacing), None
    if cache is None or not len(cache.points):
        return None, "没有点云，无法验证平层路径"
    if math.dist(start, goal) < 1e-4 and abs(a[2] - b[2]) <= 0.35:
        return [start], None
    grid = cache.grid(z, resolution, radius, band, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
    path, err = plan_2d_astar_path(grid, start, goal, spacing)
    if not err:
        if abs(a[2]-b[2]) < .05:
            path = _fit_floor_bend(cache, path, z, band, radius, spacing, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
        return path, None
    if resolution > .05:
        # A short Euclidean separation can conceal a return around a wall.
        # Keep the same grid/expansion budgets, but leave room for that loop.
        pad = 4. if math.dist(start, goal) <= 4. else 2.
        fine = _local_floor_grid(cache, start, goal, z, band, radius, padding=pad, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
        if fine is not None:
            refined, problem = plan_2d_astar_path(fine, start, goal, spacing, max_expansions=12000)
            if not problem:
                if abs(a[2]-b[2]) < .05:
                    refined = _fit_floor_bend(cache, refined, z, band, radius, spacing, fine, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
                if _metric_edges_clear(fine, refined, radius):
                    return refined, None
    if not allow_doorway_fallback:
        return None, f"{label} 2D A* 规划失败: {err}"
    # Compatibility preview only. Never present a failed search as a straight connection.
    grid = cache.grid(z, resolution, radius, band, structural=True, obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
    path, err = plan_2d_astar_path(grid, start, goal, spacing)
    if err:
        return None, f"{label} 2D A* 规划失败: {err}"
    notes.append(f"{label} 仅按结构墙预览，未校验低障碍，禁止直接执行")
    return path, None


def plan_mode3_goal_route(
    points,
    start_ground,
    goal_xy,
    goal_z_min,
    goal_z_max,
    stair_skeleton=None,
    floors=None,
    stairwell_zones=None,
    floor_z_threshold=0.8,
    resolution=0.10,
    inflate_radius=0.18,
    waypoint_spacing=1.0,
    flat_lock_goal_z=None,
    use_astar=True,
    ref_height=DEFAULT_REF_HEIGHT_M,
    allow_doorway_fallback=False,
    cache=None,
    obs_z_lo=0.30,
    obs_z_hi=0.90,
):
    """单点选目标 (x, y) -> 自动生成 Mode 3 连续 3D 地面路线。

    支持三种场景：
      1. 同楼层目标：平层 2D 膨胀占据栅格 A* 避墙规划；
      2. 多楼层目标（已配置 stairwell_zones + 各层楼梯口 stair1/stair2...）：
         平台内自动 2D A*，进入楼梯间坐标框自动调用 3D 体素膨胀 A*（离地 ref_height=0.50 m 居中无碰），
         支持任意 N 层连续上下楼（如 1F→2F、2F→1F、1F→3F、3F→1F）；
      3. 兼容旧版单段 `stair_skeleton` 跨层骨架拼接。
    """
    cache = cache or (PlanningCache(points) if points is not None else None)
    sx, sy, sz = float(start_ground[0]), float(start_ground[1]), float(start_ground[2])
    gx, gy = float(goal_xy[0]), float(goal_xy[1])

    goal_probe = estimate_ground_z_and_clearance(
        points,
        gx,
        gy,
        z_min=goal_z_min,
        z_max=goal_z_max,
        z_hint=sz,
        flat_lock_z=flat_lock_goal_z, cache=cache,
    )
    gz = float(goal_probe["z"])
    dz = gz - sz

    if math.hypot(gx - sx, gy - sy) < 0.25 and abs(dz) < 0.25:
        return {
            "ok": False,
            "error": "目标点距离当前起点过近 (< 0.25 m)",
            "goal_probe": goal_probe,
        }

    doorway_fallback_notes = []

    def _route_planar_segment(p_start, p_end, z_level, lock_flat, z_band=None):
        z_lo, z_hi = z_band or (None, None)
        xy_path, err = _plan_floor_xy(
            cache, p_start, p_end, z_level, z_band, resolution, inflate_radius,
            waypoint_spacing, use_astar, allow_doorway_fallback, doorway_fallback_notes, "平层段",
            obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
        if err:
            return None, err
        out_3d = []
        n = max(1, len(xy_path) - 1)
        flat_close = lock_flat and abs(p_start[2] - z_level) <= 0.25 and abs(p_end[2] - z_level) <= 0.25
        for idx, (wx, wy) in enumerate(xy_path):
            if idx == 0:
                wz = p_start[2]
            elif idx == len(xy_path) - 1:
                wz = p_end[2]
            else:
                interp_z = p_start[2] + (p_end[2] - p_start[2]) * (idx / float(n))
                if z_band is not None:
                    wz_loc, cnt = _estimate_local_surface_z(points, wx, wy, z_lo, z_hi, interp_z, cache=cache)
                    if flat_close and cnt > 0 and abs(wz_loc - z_level) <= 0.06:
                        wz = z_level
                    else:
                        wz = wz_loc if cnt > 0 else interp_z
                elif flat_close:
                    wz = z_level
                else:
                    pr = estimate_ground_z_and_clearance(
                        points, wx, wy, z_min=interp_z - 0.45, z_max=interp_z + 0.90, z_hint=interp_z, cache=cache
                    )
                    wz = pr["z"] if pr["point_count"] > 0 else interp_z
            out_3d.append((round(float(wx), 4), round(float(wy), 4), round(float(wz), 4)))
        out_3d = _smooth_flat_waypoints_z(out_3d)
        return out_3d, None

    # 情形 1：同楼层目标（直接在该层做 2D 避墙 A*；自动按最近楼层判断，兼容长走廊高程漂移）
    same_floor_by_idx = (
        floors and len(floors) >= 1
        and _nearest_floor_index(floors, sz) == _nearest_floor_index(floors, gz)
    )
    if abs(dz) < floor_z_threshold or same_floor_by_idx:
        fl_idx = _nearest_floor_index(floors, 0.5 * (sz + gz)) if floors else 0
        z_band = _floor_voronoi_band(floors, fl_idx, 0.5 * (sz + gz)) if floors else None
        lock_flat = flat_lock_goal_z is not None or abs(dz) < 0.18
        z_floor_mid = float(flat_lock_goal_z) if flat_lock_goal_z is not None else 0.5 * (sz + gz)
        seg, err = _route_planar_segment((sx, sy, sz), (gx, gy, gz), z_floor_mid, lock_flat, z_band=z_band)
        if err is not None:
            return {"ok": False, "error": err, "goal_probe": goal_probe}
        waypoints = _deduplicate_3d_waypoints(seg, min_dist=0.35)
        com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
        report = validate_waypoints_list(waypoints, pcd_points=points, cache=cache)
        if doorway_fallback_notes:
            report["warnings"] = list(report.get("warnings", [])) + doorway_fallback_notes
        return {
            "ok": True,
            "route_kind": "same_floor_astar" if use_astar else "same_floor_direct",
            "waypoints": waypoints,
            "com_waypoints": com_waypoints,
            "segments": [{"kind": "flat_floor", "count": len(waypoints)}],
            "goal_probe": goal_probe,
            "validation": report,
        }

    # 情形 2A：多楼层自动体素楼梯间寻路（优先使用各相邻楼层框定的 stairwell_zones）
    if floors and stairwell_zones and len(floors) >= 2:
        idx_s = _nearest_floor_index(floors, sz)
        idx_g = _nearest_floor_index(floors, gz)
        if idx_s != idx_g:
            step = 1 if idx_g > idx_s else -1
            zone_by_pair = {}
            for z in stairwell_zones:
                zone_by_pair[(z.get("from_floor"), z.get("to_floor"))] = z

            combined = []
            segments = []
            stairwell_metrics = []
            cur_pt = (sx, sy, sz)

            for fi in range(idx_s, idx_g, step):
                lo_i = min(fi, fi + step)
                hi_i = max(fi, fi + step)
                fl_lo = floors[lo_i]
                fl_hi = floors[hi_i]
                zone = zone_by_pair.get((fl_lo["id"], fl_hi["id"]))
                if zone is None:
                    return {
                        "ok": False,
                        "error": f"缺少 {fl_lo['name']} 与 {fl_hi['name']} 之间的楼梯间坐标范围配置",
                        "goal_probe": goal_probe,
                    }
                ent_lo = zone.get("entry_lower")
                ent_hi = zone.get("entry_upper")
                if not ent_lo or not ent_hi:
                    return {
                        "ok": False,
                        "error": (
                            f"楼梯间 [{zone.get('name', zone['id'])}] 尚未标定两端楼梯口点"
                            f"（请先在 {lo_i + 1}F 标定 stair{lo_i + 1}、在 {hi_i + 1}F 标定 stair{hi_i + 1}）"
                        ),
                        "goal_probe": goal_probe,
                    }

                portal_in = tuple(float(v) for v in (ent_lo if step > 0 else ent_hi)[:3])
                portal_out = tuple(float(v) for v in (ent_hi if step > 0 else ent_lo)[:3])
                cur_floor_z = float(floors[fi]["z_floor"])

                # 1) 当前平层 2D A* -> 本层楼梯口
                seg_flat, err_flat = _route_planar_segment(cur_pt, portal_in, cur_floor_z, lock_flat=True)
                if err_flat is not None:
                    return {
                        "ok": False,
                        "error": f"{fi + 1}F 平层到楼梯口规划失败: {err_flat}",
                        "goal_probe": goal_probe,
                    }
                combined.extend(seg_flat)
                segments.append({"kind": "flat_floor", "floor": floors[fi]["id"], "count": len(seg_flat)})

                # 2) 楼梯间内自动 3D 体素膨胀 A*（stair_k -> stair_{k+1}）
                cached_auto = zone.get("auto_path") or []
                use_cached = (
                    len(cached_auto) >= 2
                    and math.dist(cached_auto[0], ent_lo) < 0.20
                    and math.dist(cached_auto[-1], ent_hi) < 0.20
                )
                if use_cached:
                    stair_pts = [tuple(float(v) for v in p[:3]) for p in (cached_auto if step > 0 else reversed(cached_auto))]
                    stairwell_metrics.append(
                        {"zone_id": zone["id"], "cached": True, **(zone.get("auto_metrics") or {})}
                    )
                else:
                    s_res = plan_stairwell_3d_voxel_astar(
                        points,
                        start_ground=portal_in,
                        goal_ground=portal_out,
                        zone_bounds=zone,
                        voxel_size=float(zone.get("voxel_size_m", DEFAULT_VOXEL_SIZE_M)),
                        ref_height=float(zone.get("ref_height_m", ref_height)),
                        inflate_hard_m=float(zone.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M)),
                        inflate_soft_m=float(zone.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M)),
                    )
                    if not s_res.get("ok"):
                        return {
                            "ok": False,
                            "error": f"楼梯间 [{zone.get('name', zone['id'])}] 自动 3D 寻路失败: {s_res.get('error')}",
                            "failed_zone_id": zone["id"],
                            "failed_zone_name": zone.get("name", zone["id"]),
                            "diagnosis": s_res.get("diagnosis"),
                            "goal_probe": goal_probe,
                        }
                    stair_pts = [tuple(float(v) for v in p[:3]) for p in s_res["ground_waypoints"]]
                    stairwell_metrics.append({"zone_id": zone["id"], "cached": False, **s_res["metrics"]})

                combined.extend(stair_pts)
                segments.append({"kind": "stairwell_auto_3d", "zone_id": zone["id"], "count": len(stair_pts)})
                cur_pt = portal_out

            # 3) 目标楼层楼梯出口 -> 目标点 (x, y) 2D A*
            goal_floor_z = float(floors[idx_g]["z_floor"])
            seg_end, err_end = _route_planar_segment(cur_pt, (gx, gy, gz), goal_floor_z, lock_flat=True)
            if err_end is not None:
                return {"ok": False, "error": f"{idx_g + 1}F 楼梯出口到目标点规划失败: {err_end}", "goal_probe": goal_probe}
            combined.extend(seg_end)
            segments.append({"kind": "flat_floor", "floor": floors[idx_g]["id"], "count": len(seg_end)})

            waypoints = _deduplicate_3d_waypoints(combined, min_dist=0.40)
            com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
            report = validate_waypoints_list(waypoints, pcd_points=points, cache=cache)
            if doorway_fallback_notes:
                report["warnings"] = list(report.get("warnings", [])) + doorway_fallback_notes
            return {
                "ok": True,
                "route_kind": "multifloor_auto_stairwell_astar",
                "waypoints": waypoints,
                "com_waypoints": com_waypoints,
                "segments": segments,
                "stairwell_metrics": stairwell_metrics,
                "goal_probe": goal_probe,
                "validation": report,
            }

    # 情形 2B：兼容旧版单段楼梯骨架拼接（用于单元测试或外部手动导入骨架）
    skeleton = [tuple(float(v) for v in p[:3]) for p in (stair_skeleton or []) if len(p) >= 3]
    if len(skeleton) < 2:
        return {
            "ok": False,
            "error": (
                f"检测到跨楼层目标 (起点 z={sz:+.2f}m → 目标 z={gz:+.2f}m, Δz={dz:+.2f}m)，"
                "请先框定楼梯间范围并在两层平层上标定楼梯口点（stair1 / stair2）以自动生成楼梯路径。"
            ),
            "goal_probe": goal_probe,
        }

    skel_dz = skeleton[-1][2] - skeleton[0][2]
    ordered_skel = list(skeleton) if (skel_dz * dz >= 0.0) else list(reversed(skeleton))

    seg_start, err1 = _route_planar_segment((sx, sy, sz), ordered_skel[0], sz, lock_flat=True)
    if err1 is not None:
        return {"ok": False, "error": f"起始楼层到楼梯口规划失败: {err1}", "goal_probe": goal_probe}

    seg_end, err2 = _route_planar_segment(ordered_skel[-1], (gx, gy, gz), gz, lock_flat=True)
    if err2 is not None:
        return {"ok": False, "error": f"楼梯出口到目标点规划失败: {err2}", "goal_probe": goal_probe}

    combined = seg_start + ordered_skel + seg_end
    waypoints = _deduplicate_3d_waypoints(combined, min_dist=0.40)
    com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
    report = validate_waypoints_list(waypoints, pcd_points=points, cache=cache)
    return {
        "ok": True,
        "route_kind": "cross_floor_stair_astar",
        "waypoints": waypoints,
        "com_waypoints": com_waypoints,
        "goal_probe": goal_probe,
        "validation": report,
    }


def plan_multifloor_connected_route(
    points,
    floor_paths,
    floors,
    stairwell_zones,
    resolution=0.10,
    inflate_radius=0.18,
    waypoint_spacing=1.0,
    use_astar=True,
    ref_height=DEFAULT_REF_HEIGHT_M,
    allow_doorway_fallback=False,
    cache=None,
    obs_z_lo=0.30,
    obs_z_hi=0.90,
):
    """联通用户在多个楼层分别选取的路径（如 flr1 路径 + flr3 路径），楼层间自动穿楼梯间 3D 体素 A*。

    参数:
      floor_paths: [{"floor_id": "floor_1", "points": [[x,y,z], ...]}, ...]（按行走先后顺序）
    """
    cache = cache or (PlanningCache(points) if points is not None else None)
    ordered_legs = []
    floor_by_id = {f["id"]: (idx, f) for idx, f in enumerate(floors or [])}
    for leg in floor_paths or []:
        fid = str(leg.get("floor_id") or "")
        raw_pts = [tuple(float(v) for v in p[:3]) for p in (leg.get("points") or []) if len(p) >= 2]
        if not raw_pts:
            continue
        if fid in floor_by_id:
            f_idx, fl = floor_by_id[fid]
            zf = float(fl["z_floor"])
        else:
            zf = float(raw_pts[0][2]) if len(raw_pts[0]) >= 3 else -0.45
            f_idx = _nearest_floor_index(floors, zf) if floors else 0
            fid = floors[f_idx]["id"] if floors else "floor_1"
            zf = float(floors[f_idx]["z_floor"]) if floors else zf
        z_lo, z_hi = _floor_voronoi_band(floors, f_idx, zf)
        norm_pts = []
        for p in raw_pts:
            pz_raw = float(p[2]) if len(p) >= 3 else zf
            wz_loc, cnt = _estimate_local_surface_z(points, p[0], p[1], z_lo, z_hi, pz_raw, cache=cache)
            if cnt > 0 and abs(wz_loc - zf) <= 1.20:
                wz = wz_loc if abs(wz_loc - zf) > 0.06 else zf
            else:
                wz = pz_raw if (z_lo <= pz_raw <= z_hi) else zf
            norm_pts.append((round(p[0], 4), round(p[1], 4), round(wz, 4)))
        ordered_legs.append(
            {"floor_id": fid, "floor_idx": f_idx, "z_floor": zf, "z_band": (z_lo, z_hi), "points": norm_pts}
        )

    total_clicks = sum(len(l["points"]) for l in ordered_legs)
    if total_clicks < 2:
        return {"ok": False, "error": "请至少在不同楼层或同一楼层选取 2 个路径点"}

    zone_by_pair = {}
    for z in stairwell_zones or []:
        zone_by_pair[(z.get("from_floor"), z.get("to_floor"))] = z

    doorway_notes = []

    def _planar_leg(p_a, p_b, z_level, label, z_band=None):
        z_lo, z_hi = z_band or (None, None)
        xy_path, err = _plan_floor_xy(
            cache, p_a, p_b, z_level, z_band, resolution, inflate_radius,
            waypoint_spacing, use_astar, allow_doorway_fallback, doorway_notes, label,
            obs_z_lo=obs_z_lo, obs_z_hi=obs_z_hi)
        if err:
            return None, err
        out_3d = []
        n = max(1, len(xy_path) - 1)
        flat_close = abs(p_a[2] - z_level) <= 0.22 and abs(p_b[2] - z_level) <= 0.22
        for idx, (wx, wy) in enumerate(xy_path):
            if idx == 0:
                wz = p_a[2]
            elif idx == len(xy_path) - 1:
                wz = p_b[2]
            else:
                interp_z = p_a[2] + (p_b[2] - p_a[2]) * (idx / float(n))
                if z_band is not None and points is not None and len(points) > 0:
                    wz_loc, cnt = _estimate_local_surface_z(points, wx, wy, z_lo, z_hi, interp_z, cache=cache)
                    if flat_close and cnt > 0 and abs(wz_loc - z_level) <= 0.06:
                        wz = z_level
                    else:
                        wz = wz_loc if cnt > 0 else interp_z
                else:
                    wz = z_level if flat_close else interp_z
            out_3d.append((round(float(wx), 4), round(float(wy), 4), round(float(wz), 4)))
        out_3d = _smooth_flat_waypoints_z(out_3d)
        return out_3d, None

    combined = []
    segments = []
    stairwell_metrics = []

    for leg_i, leg in enumerate(ordered_legs):
        pts_f = leg["points"]
        zf = leg["z_floor"]
        z_band_f = leg["z_band"]
        fid = leg["floor_id"]
        fl_label = f"{leg['floor_idx'] + 1}F"

        # 1) 本楼层内依次连接用户点击的平层路径点
        if len(pts_f) == 1:
            combined.append(pts_f[0])
            segments.append({"kind": "flat_floor", "floor": fid, "count": 1})
        else:
            for k in range(len(pts_f) - 1):
                seg_f, err_f = _planar_leg(pts_f[k], pts_f[k + 1], zf, f"{fl_label} 平层段#{k + 1}", z_band=z_band_f)
                if err_f is not None:
                    return {"ok": False, "error": err_f}
                combined.extend(seg_f)
                segments.append({"kind": "flat_floor", "floor": fid, "count": len(seg_f)})

        # 2) 若还有下一段楼层路径，自动通过楼梯间 3D 体素 A* 联通到下一目标楼层
        if leg_i + 1 < len(ordered_legs):
            next_leg = ordered_legs[leg_i + 1]
            idx_s = leg["floor_idx"]
            idx_g = next_leg["floor_idx"]
            cur_pt = pts_f[-1]
            next_start = next_leg["points"][0]

            if idx_s == idx_g:
                seg_join, err_j = _planar_leg(cur_pt, next_start, zf, f"{fl_label} 拼接段", z_band=z_band_f)
                if err_j is not None:
                    return {"ok": False, "error": err_j}
                combined.extend(seg_join)
                segments.append({"kind": "flat_floor", "floor": fid, "count": len(seg_join)})
            else:
                step = 1 if idx_g > idx_s else -1
                for fi in range(idx_s, idx_g, step):
                    lo_i = min(fi, fi + step)
                    hi_i = max(fi, fi + step)
                    fl_lo = floors[lo_i]
                    fl_hi = floors[hi_i]
                    zone = zone_by_pair.get((fl_lo["id"], fl_hi["id"]))
                    if zone is None:
                        return {
                            "ok": False,
                            "error": f"缺少 {lo_i + 1}F 与 {hi_i + 1}F 之间的楼梯间坐标范围配置",
                        }
                    ent_lo = zone.get("entry_lower")
                    ent_hi = zone.get("entry_upper")
                    if not ent_lo or not ent_hi:
                        return {
                            "ok": False,
                            "error": f"楼梯间 [{zone.get('name', zone['id'])}] 尚未标定 stair{lo_i + 1}/stair{hi_i + 1}",
                        }
                    portal_in = tuple(float(v) for v in (ent_lo if step > 0 else ent_hi)[:3])
                    portal_out = tuple(float(v) for v in (ent_hi if step > 0 else ent_lo)[:3])
                    cur_fz = float(floors[fi]["z_floor"])
                    cur_band = _floor_voronoi_band(floors, fi, cur_fz)

                    seg_to_stair, err_s = _planar_leg(
                        cur_pt, portal_in, cur_fz, f"{fi + 1}F→stair{fi + 1}", z_band=cur_band
                    )
                    if err_s is not None:
                        return {"ok": False, "error": err_s}
                    combined.extend(seg_to_stair)
                    segments.append({"kind": "flat_floor", "floor": floors[fi]["id"], "count": len(seg_to_stair)})

                    cached_auto = zone.get("auto_path") or []
                    use_cached = (
                        len(cached_auto) >= 2
                        and math.dist(cached_auto[0], ent_lo) < 0.20
                        and math.dist(cached_auto[-1], ent_hi) < 0.20
                    )
                    if use_cached:
                        stair_pts = [
                            tuple(float(v) for v in p[:3])
                            for p in (cached_auto if step > 0 else reversed(cached_auto))
                        ]
                        stairwell_metrics.append(
                            {"zone_id": zone["id"], "cached": True, **(zone.get("auto_metrics") or {})}
                        )
                    else:
                        s_res = plan_stairwell_3d_voxel_astar(
                            points,
                            start_ground=portal_in,
                            goal_ground=portal_out,
                            zone_bounds=zone,
                            voxel_size=float(zone.get("voxel_size_m", DEFAULT_VOXEL_SIZE_M)),
                            ref_height=float(zone.get("ref_height_m", ref_height)),
                            inflate_hard_m=float(zone.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M)),
                            inflate_soft_m=float(zone.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M)),
                        )
                        if not s_res.get("ok"):
                            return {
                                "ok": False,
                                "error": f"楼梯间 [{zone.get('name', zone['id'])}] 3D 寻路失败: {s_res.get('error')}",
                                "failed_zone_id": zone["id"],
                                "failed_zone_name": zone.get("name", zone["id"]),
                                "diagnosis": s_res.get("diagnosis"),
                            }
                        stair_pts = [tuple(float(v) for v in p[:3]) for p in s_res["ground_waypoints"]]
                        stairwell_metrics.append({"zone_id": zone["id"], "cached": False, **s_res["metrics"]})

                    combined.extend(stair_pts)
                    segments.append({"kind": "stairwell_auto_3d", "zone_id": zone["id"], "count": len(stair_pts)})
                    cur_pt = portal_out

                # 到达目标楼层楼梯出口 -> 连接到该楼层用户路径起点
                seg_exit, err_e = _planar_leg(
                    cur_pt, next_start, next_leg["z_floor"], f"stair{idx_g + 1}→{idx_g + 1}F 路径", z_band=next_leg["z_band"]
                )
                if err_e is not None:
                    return {"ok": False, "error": err_e}
                combined.extend(seg_exit)
                segments.append({"kind": "flat_floor", "floor": next_leg["floor_id"], "count": len(seg_exit)})

    waypoints = _deduplicate_3d_waypoints(combined, min_dist=0.38)
    com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
    report = validate_waypoints_list(waypoints, pcd_points=points, cache=cache)
    if doorway_notes:
        report["warnings"] = list(report.get("warnings", [])) + doorway_notes
    return {
        "ok": True,
        "route_kind": "multifloor_connected_floor_paths",
        "waypoints": waypoints,
        "com_waypoints": com_waypoints,
        "segments": segments,
        "stairwell_metrics": stairwell_metrics,
        "doorway_notes": doorway_notes,
        "validation": report,
    }


def extract_slice_payload(
    points,
    z_min,
    z_max,
    z_floor=None,
    max_points=35000,
    view_mode="full",
    body_lo=0.40,
    body_hi=0.60,
):
    """提取指定 Z 切片的俯视点云，区分地面点与墙体障碍点供浏览器高速 Canvas 渲染。

    当 view_mode='body' 时，基于局部地面高程仅提取机身身高带 [body_lo, body_hi]（默认 0.40~0.60 m）
    内的点云，避免低矮管廊天花板、上方管线与多层结构重叠。
    """
    if points is None or len(points) == 0:
        return {
            "ground_xy": [],
            "obs_xy": [],
            "bounds": {"x_min": -5.0, "x_max": 5.0, "y_min": -5.0, "y_max": 5.0, "z_min": z_min, "z_max": z_max},
            "total_in_slice": 0,
            "rendered_points": 0,
            "view_mode": view_mode,
        }

    mask = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
    sub = points[mask]
    total = int(len(sub))
    if total == 0:
        return {
            "ground_xy": [],
            "obs_xy": [],
            "bounds": {
                "x_min": round(float(points[:, 0].min()), 3),
                "x_max": round(float(points[:, 0].max()), 3),
                "y_min": round(float(points[:, 1].min()), 3),
                "y_max": round(float(points[:, 1].max()), 3),
                "z_min": z_min,
                "z_max": z_max,
            },
            "total_in_slice": 0,
            "rendered_points": 0,
            "view_mode": view_mode,
        }

    if z_floor is None:
        z_floor = float(np.percentile(sub[:, 2], 12))

    if view_mode == "body":
        lo_h = float(min(body_lo, body_hi))
        hi_h = float(max(body_lo, body_hi))
        band_m = (points[:, 2] >= max(z_min - 0.80, z_floor - 1.25)) & (points[:, 2] <= min(z_max + 0.50, z_floor + hi_h + 1.25))
        band = points[band_m]
        if len(band) > 0:
            x0 = float(band[:, 0].min()) - 0.5
            x1 = float(band[:, 0].max()) + 0.5
            y0 = float(band[:, 1].min()) - 0.5
            y1 = float(band[:, 1].max()) + 0.5
            coarse_res = 0.60
            cw = max(2, int(math.ceil((x1 - x0) / coarse_res)))
            ch = max(2, int(math.ceil((y1 - y0) / coarse_res)))
            cgx = np.clip(((band[:, 0] - x0) / coarse_res).astype(np.int32), 0, cw - 1)
            cgy = np.clip(((band[:, 1] - y0) / coarse_res).astype(np.int32), 0, ch - 1)
            cid = cgy * cw + cgx
            order = np.lexsort((band[:, 2], cid))
            cid_s = cid[order]
            z_s = band[order, 2]
            uniq_c, first_idx, counts = np.unique(cid_s, return_index=True, return_counts=True)
            p12_idx = first_idx + (counts * 0.12).astype(np.int64)
            cell_gnd = np.full(ch * cw, np.inf, dtype=np.float32)
            cell_gnd[uniq_c] = z_s[p12_idx]
            g2d = cell_gnd.reshape(ch, cw)
            pad = np.pad(g2d, 1, mode="edge")
            neighbors = np.stack([pad[j:j + ch, i:i + cw] for j in range(3) for i in range(3)])
            neighbors.sort(axis=0)
            ranks = np.sum(np.isfinite(neighbors), axis=0) // 4
            ref_z = np.clip(neighbors[ranks[cgy, cgx], cgy, cgx], z_floor - 1.20, z_floor + 1.20)
            rel_z = band[:, 2] - ref_z
            body_pts = band[(rel_z >= lo_h) & (rel_z <= hi_h)]
        else:
            body_pts = sub[:0]
        total = int(len(body_pts))
        if total > max_points:
            stride = max(1, total // max_points)
            body_pts = body_pts[::stride]
        obs_pts = body_pts
        gnd_pts = body_pts[:0]
        rendered = int(len(obs_pts))
    else:
        if total > max_points:
            stride = max(1, total // max_points)
            sub = sub[::stride]
        is_obs = (sub[:, 2] >= z_floor + 0.25) & (sub[:, 2] <= z_floor + 0.90)
        obs_pts = sub[is_obs]
        gnd_pts = sub[~is_obs]
        rendered = int(len(sub))

    return {
        "ground_xy": np.round(gnd_pts[:, :2], 3).ravel().tolist(),
        "obs_xy": np.round(obs_pts[:, :2], 3).ravel().tolist(),
        "bounds": {
            "x_min": round(float(points[:, 0].min()), 3),
            "x_max": round(float(points[:, 0].max()), 3),
            "y_min": round(float(points[:, 1].min()), 3),
            "y_max": round(float(points[:, 1].max()), 3),
            "z_min": round(float(z_min), 3),
            "z_max": round(float(z_max), 3),
            "z_floor": round(float(z_floor), 3),
        },
        "total_in_slice": total,
        "rendered_points": rendered,
        "view_mode": view_mode,
    }


def extract_pointcloud_3d_payload(points, voxel_size=0.15, max_points=55000):
    """提取全建筑 3D 体素抽稀点云，供 v2 「3D 全图 (RViz View)」WebGL 视口流畅渲染。"""
    if points is None or len(points) == 0:
        return {
            "ok": True,
            "xyz": [],
            "count": 0,
            "total_points": 0,
            "voxel_size": float(voxel_size),
            "bounds": {
                "x_min": -5.0,
                "x_max": 5.0,
                "y_min": -5.0,
                "y_max": 5.0,
                "z_min": -0.5,
                "z_max": 5.0,
            },
        }

    vs = max(0.05, min(1.0, float(voxel_size)))
    max_pts = max(2000, min(120000, int(max_points)))
    total = int(len(points))

    # 纯 NumPy 3D 空间哈希体素去重（10~20 ms 处理 60 万点，零外部库依赖）
    mins = points.min(axis=0)
    coords = np.floor((points - mins) / vs).astype(np.int64)
    # 打包 3D 整型体素键 (支持单轴跨度高达 2^20 * vs > 100 km)
    keys = (coords[:, 0] << 40) | ((coords[:, 1] & 0xFFFFF) << 20) | (coords[:, 2] & 0xFFFFF)
    _, uniq_idx = np.unique(keys, return_index=True)
    sub = points[uniq_idx]

    if len(sub) > max_pts:
        sel = np.linspace(0, len(sub) - 1, max_pts, dtype=np.int64)
        sub = sub[sel]

    # 使用 1%~99% 分位估算核心建筑包围盒以防极远飞点拉歪 3D 相机，同时保留全图 Z 范围
    if len(sub) >= 40:
        qx_lo, qx_hi = np.percentile(sub[:, 0], [1, 99])
        qy_lo, qy_hi = np.percentile(sub[:, 1], [1, 99])
    else:
        qx_lo, qx_hi = float(sub[:, 0].min()), float(sub[:, 0].max())
        qy_lo, qy_hi = float(sub[:, 1].min()), float(sub[:, 1].max())

    return {
        "ok": True,
        "xyz": np.round(sub, 3).ravel().tolist(),
        "count": int(len(sub)),
        "total_points": total,
        "voxel_size": vs,
        "bounds": {
            "x_min": round(float(qx_lo), 3),
            "x_max": round(float(qx_hi), 3),
            "y_min": round(float(qy_lo), 3),
            "y_max": round(float(qy_hi), 3),
            "z_min": round(float(sub[:, 2].min()), 3),
            "z_max": round(float(sub[:, 2].max()), 3),
        },
    }


def extract_local_ego_points(points, x, y, ground_z, radius=4.5, max_points=1200, cache=None):
    """提取以机器狗为中心的局部点云切片，供右下角「实时机载监控 (LOCAL EGO-MONITOR)」渲染。"""
    if points is None or len(points) == 0:
        return {"obs_xy": [], "ground_xy": []}
    rx = float(x)
    ry = float(y)
    gz = float(ground_z)
    r = float(radius)
    if cache is not None:
        points = cache.nearby(rx, ry, r)

    mask = (
        (points[:, 0] >= rx - r)
        & (points[:, 0] <= rx + r)
        & (points[:, 1] >= ry - r)
        & (points[:, 1] <= ry + r)
        & (points[:, 2] >= gz - 0.40)
        & (points[:, 2] <= gz + 1.35)
    )
    sub = points[mask]
    if len(sub) == 0:
        return {"obs_xy": [], "ground_xy": []}
    dx = sub[:, 0] - rx
    dy = sub[:, 1] - ry
    sub = sub[(dx * dx + dy * dy) <= r * r]
    if len(sub) == 0:
        return {"obs_xy": [], "ground_xy": []}
    if len(sub) > max_points:
        sub = sub[:: max(1, len(sub) // max_points)]

    is_obs = (sub[:, 2] >= gz + 0.25) & (sub[:, 2] <= gz + 1.35)
    obs = sub[is_obs]
    gnd = sub[~is_obs]
    return {
        "obs_xy": np.round(obs[:, :2], 3).ravel().tolist(),
        "ground_xy": np.round(gnd[:, :2], 3).ravel().tolist(),
    }


class ClosedLoopRouteSimulator:
    """20 Hz 闭环 Mode 3 循迹仿真器（离线/在线均可使用，实时输出位姿/速度/步态/局部轨迹）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._stop_evt = threading.Event()
        self._running = False
        self._finished = False
        self._estop = False
        self._waypoints = []
        self._cum_s = []
        self._zones = []
        self._body_height = 0.50
        self._speed_flat = 0.45
        self._speed_stair = 0.30
        self._hz = 20.0
        self._s = 0.0
        self._total_len = 0.0
        self._pose = None
        self._yaw = 0.0
        self._pitch = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._vyaw = 0.0
        self._motion_state = "IDLE"
        self._in_stairwell = False
        self._active_zone = None
        self._replan_count = 0
        self._tracking_err = 0.0
        self._cur_wp_idx = 0
        self._trail = []
        self._local_bspline = []
        self._last_zone_id = None

    @staticmethod
    def _wrap_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _sample_at_s(self, s_val):
        pts = self._waypoints
        cs = self._cum_s
        if not pts:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0)
        if s_val <= 0.0 or len(pts) == 1:
            p0 = pts[0]
            p1 = pts[min(1, len(pts) - 1)]
            yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0]) if len(pts) > 1 else 0.0
            dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            pitch = math.atan2(p1[2] - p0[2], max(1e-4, dxy)) if len(pts) > 1 else 0.0
            return (p0[0], p0[1], p0[2], yaw, pitch, 0)
        if s_val >= cs[-1]:
            p_prev = pts[-2]
            p_end = pts[-1]
            yaw = math.atan2(p_end[1] - p_prev[1], p_end[0] - p_prev[0])
            dxy = math.hypot(p_end[0] - p_prev[0], p_end[1] - p_prev[1])
            pitch = math.atan2(p_end[2] - p_prev[2], max(1e-4, dxy))
            return (p_end[0], p_end[1], p_end[2], yaw, pitch, len(pts) - 1)
        lo, hi = 0, len(cs) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if cs[mid] <= s_val:
                lo = mid
            else:
                hi = mid
        seg = max(1e-6, cs[hi] - cs[lo])
        t = (s_val - cs[lo]) / seg
        p0, p1 = pts[lo], pts[hi]
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        z = p0[2] + (p1[2] - p0[2]) * t
        dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else self._yaw
        pitch = math.atan2(dz, max(1e-4, math.hypot(dx, dy)))
        return (x, y, z, yaw, pitch, lo)

    def start(self, waypoints, stairwell_zones=None, body_height=0.50, speed_flat=0.45, speed_stair=0.30, hz=20.0):
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in (waypoints or []) if len(p) >= 3]
        if len(pts) < 2:
            raise ValueError("仿真至少需要 2 个有效航点")

        self.stop(reset=False)

        cum = [0.0]
        for i in range(1, len(pts)):
            cum.append(cum[-1] + math.dist(pts[i - 1], pts[i]))

        with self._lock:
            self._waypoints = pts
            self._cum_s = cum
            self._total_len = cum[-1]
            self._zones = list(stairwell_zones or [])
            self._body_height = float(body_height)
            self._speed_flat = max(0.15, min(1.5, float(speed_flat)))
            self._speed_stair = max(0.12, min(1.0, float(speed_stair)))
            self._hz = max(5.0, min(50.0, float(hz)))
            self._s = 0.0
            self._finished = False
            self._estop = False
            self._replan_count = 0
            self._tracking_err = 0.014
            self._last_zone_id = None
            x0, y0, z0, yaw0, pitch0, _ = self._sample_at_s(0.0)
            self._yaw = yaw0
            self._pitch = pitch0
            self._pose = {
                "x": round(x0, 4),
                "y": round(y0, 4),
                "z": round(z0 + self._body_height, 4),
                "ground_z": round(z0, 4),
                "yaw": round(yaw0, 4),
                "pitch": round(pitch0, 4),
                "frame_id": "world",
            }
            self._trail = [[round(x0, 3), round(y0, 3), round(z0, 3)]]
            self._local_bspline = self._build_lookahead_locked(0.0)
            self._motion_state = "FLAT CRUISE"
            self._vx = self._speed_flat
            self._vy = 0.0
            self._vyaw = 0.0
            self._running = True
            self._stop_evt.clear()

        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def _build_lookahead_locked(self, s_cur, lookahead_m=2.6, samples=10):
        out = []
        s_end = min(self._total_len, s_cur + lookahead_m)
        if s_end <= s_cur + 1e-3:
            return out
        for k in range(samples + 1):
            sv = s_cur + (s_end - s_cur) * (k / float(samples))
            x, y, gz, _, _, _ = self._sample_at_s(sv)
            out.append([round(x, 3), round(y, 3), round(gz + self._body_height, 3)])
        return out

    def _run_loop(self):
        t_step = 0
        while not self._stop_evt.is_set():
            dt = 1.0 / self._hz
            time.sleep(dt)
            with self._lock:
                if not self._running:
                    break
                if self._estop:
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "E-STOP"
                    continue
                if self._finished or self._total_len <= 1e-4:
                    self._running = False
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "GOAL REACHED"
                    break

                # 当前点所处楼层/楼梯间判定
                cx, cy, cgz, _, _, _ = self._sample_at_s(self._s)
                az = find_active_stairwell_zone(cx, cy, cgz + self._body_height, self._zones)
                self._in_stairwell = az is not None
                self._active_zone = {"id": az["id"], "name": az.get("name", "")} if az is not None else None
                cur_zid = az["id"] if az is not None else None
                if cur_zid != self._last_zone_id and cur_zid is not None:
                    self._replan_count += 1
                self._last_zone_id = cur_zid

                # 依据目标朝向角差平滑转弯并减速（模拟闭环控制器原地/小半径转弯特性）
                _, _, _, tgt_yaw, tgt_pitch, wp_idx = self._sample_at_s(min(self._total_len, self._s + 0.35))
                yaw_err = self._wrap_angle(tgt_yaw - self._yaw)
                max_vyaw = 0.45 if self._in_stairwell else 0.65
                vyaw = max(-max_vyaw, min(max_vyaw, yaw_err * 2.4))
                self._yaw = self._wrap_angle(self._yaw + vyaw * dt)

                base_spd = self._speed_stair if self._in_stairwell else self._speed_flat
                turn_scale = max(0.30, math.cos(min(math.pi * 0.48, abs(yaw_err))))
                vx = base_spd * turn_scale
                self._s = min(self._total_len, self._s + vx * dt)

                nx, ny, ngz, _, npitch, wp_idx = self._sample_at_s(self._s)
                t_step += 1
                # 微幅闭环跟踪抖动 (1.2~2.6 cm)
                self._tracking_err = round(0.018 + 0.006 * abs(math.sin(t_step * 0.17)) + (0.005 if self._in_stairwell else 0.0), 3)
                self._pitch = npitch
                self._vx = round(vx, 3)
                self._vy = round(0.02 * math.sin(t_step * 0.21) if self._in_stairwell else 0.0, 3)
                self._vyaw = round(vyaw, 3)
                self._cur_wp_idx = int(wp_idx)
                self._pose = {
                    "x": round(nx, 4),
                    "y": round(ny, 4),
                    "z": round(ngz + self._body_height, 4),
                    "ground_z": round(ngz, 4),
                    "yaw": round(self._yaw, 4),
                    "pitch": round(npitch, 4),
                    "frame_id": "world",
                }
                if not self._trail or math.dist(self._trail[-1], (nx, ny, ngz)) >= 0.12:
                    self._trail.append([round(nx, 3), round(ny, 3), round(ngz, 3)])
                    if len(self._trail) > 260:
                        self._trail = self._trail[-260:]
                self._local_bspline = self._build_lookahead_locked(self._s)

                if self._in_stairwell:
                    self._motion_state = "STAIR CLIMB" if npitch >= -0.02 else "STAIR DESCEND"
                else:
                    self._motion_state = "FLAT CRUISE"

                if self._s >= self._total_len - 1e-3:
                    self._finished = True
                    self._running = False
                    self._vx = 0.0
                    self._vy = 0.0
                    self._vyaw = 0.0
                    self._motion_state = "GOAL REACHED"
                    break

    def stop(self, reset=False):
        self._stop_evt.set()
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=0.6)
        with self._lock:
            self._running = False
            self._vx = 0.0
            self._vy = 0.0
            self._vyaw = 0.0
            if reset:
                self._s = 0.0
                self._finished = False
                self._estop = False
                self._trail = []
                self._local_bspline = []
                self._pose = None
                self._motion_state = "IDLE"
                self._replan_count = 0
                self._tracking_err = 0.0
            elif not self._finished and not self._estop:
                self._motion_state = "PAUSED"

    def set_estop(self, active):
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._vx = 0.0
                self._vy = 0.0
                self._vyaw = 0.0
                self._motion_state = "E-STOP"
            elif self._running:
                self._motion_state = "STAIR CLIMB" if self._in_stairwell else "FLAT CRUISE"
            else:
                self._motion_state = "IDLE"

    def get_status(self, points=None, cache=None):
        with self._lock:
            pose_copy = dict(self._pose) if self._pose else None
            limits = [0.32, 0.25, 0.45] if self._in_stairwell else [self._speed_flat, 0.40, 0.65]
            st = {
                "running": self._running,
                "finished": self._finished,
                "estop": self._estop,
                "robot_pose": pose_copy,
                "motion_state": self._motion_state,
                "in_stairwell": self._in_stairwell,
                "active_stairwell_zone": dict(self._active_zone) if self._active_zone else None,
                "gait_code": "0x3003",
                "gait_name": "0x3003 (楼梯敏捷)" if self._in_stairwell else "0x3003 (楼梯敏捷)",
                "vx": self._vx,
                "vy": self._vy,
                "vyaw": self._vyaw,
                "limits": [round(v, 2) for v in limits],
                "replan_count": self._replan_count,
                "tracking_error_3d": self._tracking_err,
                "progress_s": round(self._s, 2),
                "total_length": round(self._total_len, 2),
                "dist_to_goal": round(max(0.0, self._total_len - self._s), 2),
                "current_wp_idx": self._cur_wp_idx,
                "trail": list(self._trail),
                "local_bspline": list(self._local_bspline),
            }
        if points is not None and pose_copy is not None:
            ego = extract_local_ego_points(points, pose_copy["x"], pose_copy["y"], pose_copy["ground_z"], cache=cache)
            st["local_obs_xy"] = ego["obs_xy"]
            st["local_ground_xy"] = ego["ground_xy"]
        else:
            st["local_obs_xy"] = []
            st["local_ground_xy"] = []
        return st

    def shutdown(self):
        self.stop(reset=False)


def parse_route_yaml_text(yaml_text):
    """从 Mode 3 路线 YAML 文本解析航点列表与元数据。"""
    data = yaml.safe_load(yaml_text) or {}
    params = data.get("reference_path_publisher", {}).get("ros__parameters", {})
    raw = params.get("waypoints", [])
    if not isinstance(raw, list) or len(raw) % 3 != 0:
        raise ValueError("Invalid Mode 3 YAML: waypoints must be a flat list of (x, y, z) triples")
    pts = [
        (float(raw[i]), float(raw[i + 1]), float(raw[i + 2]))
        for i in range(0, len(raw), 3)
    ]
    return {
        "frame_id": str(params.get("frame_id", "world")),
        "publish_delay_sec": float(params.get("publish_delay_sec", 0.5)),
        "waypoints": pts,
    }


# ==============================================================================
# 3. 可选 ROS 2 在线桥接（离线模式完全不依赖 rclpy）
# ==============================================================================
def _extract_occ_xy_slice(xs, ys, zs, rx, ry, rz, z_half=0.28, xy_half=3.6, cell_m=0.10, max_pts=1200):
    """提取机身同高切片内的 GridMap 占据体素 2D 坐标，均匀覆盖前后左右，避免按 X 截断单侧。"""
    mask = (
        np.isfinite(xs)
        & np.isfinite(ys)
        & np.isfinite(zs)
        & (np.abs(zs - rz) <= z_half)
        & (np.abs(xs - rx) <= xy_half)
        & (np.abs(ys - ry) <= xy_half)
    )
    if not np.any(mask):
        return []
    fx = xs[mask]
    fy = ys[mask]
    qx = np.round(fx / cell_m).astype(np.int32)
    qy = np.round(fy / cell_m).astype(np.int32)
    keys = (qx.astype(np.int64) << 32) ^ (qy.astype(np.int64) & 0xFFFFFFFF)
    _, uidx = np.unique(keys, return_index=True)
    if len(uidx) > max_pts:
        sel = np.linspace(0, len(uidx) - 1, max_pts, dtype=np.int64)
        uidx = uidx[sel]
    xy = np.column_stack([np.round(fx[uidx], 2), np.round(fy[uidx], 2)])
    return xy.ravel().tolist()


class Ros2EditorBridge:
    """后台 ROS 2 通信线程：订阅位姿/轨迹/底盘状态，按前端指令发 /initial_path、/initialpose、急停。"""

    def __init__(
        self,
        frame_id="world",
        odom_topic="/lio/odom",
        initial_path_topic="/initial_path",
        initial_pose_topic="/initialpose",
        editor_estop_topic="/m20/editor_estop",
        bridge_status_topic="/m20/bridge_status",
        stairwell_zones_topic="/m20/stairwell_zones",
        bspline_topic="/planning/bspline",
        # 订阅未膨胀原始占据体素 (/grid_map/occupancy，点数比 occupancy_inflate 少 ~50 倍)，
        # 避免触发单线程 scan_planner_node 以 20 Hz 序列化 ~20 万膨胀点云拖慢避障响应！
        occ_inflate_topic="/grid_map/occupancy",
        ros_argv=None,
    ):
        import rclpy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry, Path
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Bool, String

        try:
            from scan_planner_msgs.msg import Bspline
        except ImportError:
            Bspline = None

        self._rclpy = rclpy
        self._PoseStamped = PoseStamped
        self._PoseWithCovarianceStamped = PoseWithCovarianceStamped
        self._Path = Path
        self._Bool = Bool
        self._String = String
        self.frame_id = frame_id

        self._lock = threading.Lock()
        self._latest_odom = None
        self._latest_odom_mono = 0.0
        self._latest_odom_speed = 0.0
        self._latest_odom_stamp_lag = None
        self._odom_history = deque(maxlen=60)
        self._route_stamp = None
        self._route_status = ""
        self._latest_bridge_status = None
        self._latest_bridge_mono = 0.0
        self._latest_bspline_pts = []
        self._latest_bspline_mono = 0.0
        self._latest_occ_xy = []
        self._latest_occ_mono = 0.0
        self._editor_estop = False
        self._running = True

        rclpy.init(args=ros_argv)
        self._node = Node("map_route_editor")

        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._path_pub = self._node.create_publisher(Path, initial_path_topic, path_qos)
        self._zones_pub = self._node.create_publisher(String, stairwell_zones_topic, path_qos)
        self._initpose_pub = self._node.create_publisher(
            PoseWithCovarianceStamped, initial_pose_topic, rel_qos
        )
        # /m20/editor_estop 使用 TRANSIENT_LOCAL + 激活期 5Hz 周期重发，防跨 RMW 丢包
        self._estop_pub = self._node.create_publisher(Bool, editor_estop_topic, path_qos)
        self._last_estop_repub_mono = 0.0

        # 火源接管与返航 ROS 2 接口（发布任务状态/地图系火源位姿/头尾换向触发/驻停锁，订阅火源告警与灭火完成）
        self._fire_state_pub = self._node.create_publisher(String, "/m20/fire_mission_state", path_qos)
        self._fire_pose_pub = self._node.create_publisher(PoseStamped, "/m20/fire_target_pose", path_qos)
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
        self._Twist = Twist
        self._fire_hold_pub = self._node.create_publisher(Bool, "/m20/fire_hold", path_qos)
        self._reverse_return_pub = self._node.create_publisher(Bool, "/m20/reverse_return", path_qos)
        self._charge_yield_pub = self._node.create_publisher(Bool, "/m20/charge_yield", path_qos)
        self._manual_override_pub = self._node.create_publisher(Bool, "/m20/manual_override", path_qos)
        self._smoke_mode_pub = self._node.create_publisher(String, "/m20/smoke_filter_mode", path_qos)
        self._dock_align_pub = self._node.create_publisher(Twist, "/m20/dock_align_cmd", 1)
        self._head_tail_flip_pub = self._node.create_publisher(String, "/m20/head_tail_flip", rel_qos)
        self._fire_alert_cb = None
        self._fire_ext_done_cb = None
        self._fire_alert_sub = self._node.create_subscription(
            String, "/m20/fire_alert", self._on_fire_alert_msg, rel_qos
        )
        self._fire_ext_done_sub = self._node.create_subscription(
            Bool, "/m20/fire_extinguish_done", self._on_fire_ext_done_msg, rel_qos
        )

        self._odom_sub = self._node.create_subscription(
            Odometry, odom_topic, self._on_odom, qos_profile_sensor_data
        )
        self._route_sub = self._node.create_subscription(
            String, "planning/route_status", self._on_route_status, 10)
        self._status_sub = self._node.create_subscription(
            String, bridge_status_topic, self._on_bridge_status, 10
        )
        self._occ_sub = self._node.create_subscription(
            PointCloud2, occ_inflate_topic, self._on_occ_inflate, qos_profile_sensor_data
        )
        if Bspline is not None:
            self._bspline_sub = self._node.create_subscription(
                Bspline, bspline_topic, self._on_bspline, 10
            )

        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()

    def set_fire_callbacks(self, on_alert=None, on_ext_done=None):
        self._fire_alert_cb = on_alert
        self._fire_ext_done_cb = on_ext_done

    def _on_fire_alert_msg(self, msg):
        if self._fire_alert_cb is None:
            return
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict):
                self._fire_alert_cb(payload)
        except Exception:
            pass

    def _on_fire_ext_done_msg(self, msg):
        if self._fire_ext_done_cb is None:
            return
        if bool(getattr(msg, "data", False)):
            try:
                self._fire_ext_done_cb("ROS2 /m20/fire_extinguish_done")
            except Exception:
                pass

    def publish_fire_mission_state(self, snapshot):
        msg = self._String()
        msg.data = json.dumps(snapshot, ensure_ascii=False)
        self._fire_state_pub.publish(msg)

    def publish_fire_target_pose(self, fire_w, standoff_w):
        if not standoff_w:
            return
        ps = self._PoseStamped()
        ps.header.frame_id = self.frame_id
        ps.header.stamp = self._node.get_clock().now().to_msg()
        ps.pose.position.x = float(standoff_w["x"])
        ps.pose.position.y = float(standoff_w["y"])
        ps.pose.position.z = float(standoff_w.get("z", 0.0))
        yaw = float(standoff_w.get("yaw", 0.0))
        ps.pose.orientation.z = math.sin(yaw * 0.5)
        ps.pose.orientation.w = math.cos(yaw * 0.5)
        self._fire_pose_pub.publish(ps)

    def publish_head_tail_flip(self, channel="gait", code=0):
        msg = self._String()
        msg.data = json.dumps({"channel": str(channel), "code": int(code), "ts": round(time.time(), 3)})
        self._head_tail_flip_pub.publish(msg)

    def publish_fire_hold(self, hold: bool):
        msg = self._Bool()
        msg.data = bool(hold)
        self._fire_hold_pub.publish(msg)

    def publish_reverse_return(self, enabled: bool):
        msg = self._Bool()
        msg.data = bool(enabled)
        self._reverse_return_pub.publish(msg)

    def publish_charge_yield(self, active: bool):
        msg = self._Bool()
        msg.data = bool(active)
        self._charge_yield_pub.publish(msg)

    def publish_manual_override(self, active: bool):
        msg = self._Bool()
        msg.data = bool(active)
        self._manual_override_pub.publish(msg)

    def publish_smoke_filter_mode(self, mode: str):
        msg = self._String()
        msg.data = str(mode)
        self._smoke_mode_pub.publish(msg)
        return int(self._smoke_mode_pub.get_subscription_count())

    def publish_dock_align_yaw(self, vyaw: float):
        msg = self._Twist()
        msg.angular.z = float(vyaw)
        self._dock_align_pub.publish(msg)

    def _spin_loop(self):
        while self._running and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.05)
                # 急停激活期间以 5 Hz 持续重发 Bool(True)，确保跨 RMW / 重连底盘桥接立即收到
                now_m = time.monotonic()
                with self._lock:
                    estop_on = self._editor_estop
                if estop_on and (now_m - self._last_estop_repub_mono) >= 0.20:
                    self._last_estop_repub_mono = now_m
                    msg = self._Bool()
                    msg.data = True
                    self._estop_pub.publish(msg)
            except Exception:
                break

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        v = msg.twist.twist.linear
        vx = float(v.x) if math.isfinite(v.x) else 0.0
        vy = float(v.y) if math.isfinite(v.y) else 0.0
        vz = float(v.z) if math.isfinite(v.z) else 0.0
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        now_m = time.monotonic()
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        stamp_lag = None
        if stamp_sec > 1.0:
            now_ros_sec = self._node.get_clock().now().nanoseconds * 1e-9
            lag = now_ros_sec - stamp_sec
            if abs(lag) < 60.0:
                stamp_lag = round(lag, 3)
        with self._lock:
            self._latest_odom = {
                "x": round(float(p.x), 4),
                "y": round(float(p.y), 4),
                "z": round(float(p.z), 4),
                "yaw": round(float(yaw), 4),
                "vx": round(vx, 3),
                "vy": round(vy, 3),
                "vz": round(vz, 3),
                "frame_id": msg.header.frame_id or self.frame_id,
            }
            self._latest_odom_speed = speed
            self._latest_odom_mono = now_m
            self._latest_odom_stamp_lag = stamp_lag
            if not self._odom_history or (now_m - self._odom_history[-1][0]) >= 0.10:
                self._odom_history.append((now_m, float(p.x), float(p.y), float(p.z)))

    def _on_route_status(self, msg):
        stamp, _, state = msg.data.partition(" ")
        with self._lock:
            if stamp == self._route_stamp:
                self._route_status = state

    def _on_bridge_status(self, msg):
        try:
            parsed = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            self._latest_bridge_status = parsed
            self._latest_bridge_mono = time.monotonic()

    def _on_bspline(self, msg):
        pts = [[round(float(p.x), 3), round(float(p.y), 3), round(float(p.z), 3)] for p in msg.pos_pts]
        with self._lock:
            self._latest_bspline_pts = pts
            self._latest_bspline_mono = time.monotonic()

    def _on_occ_inflate(self, msg):
        now_m = time.monotonic()
        with self._lock:
            if (now_m - self._latest_occ_mono) < 0.20:
                return
            if not msg.width and not msg.data:
                self._latest_occ_xy = []
                self._latest_occ_mono = now_m
                return
            rp = self._latest_odom
        if rp is None or msg.point_step < 12 or not msg.data:
            return
        try:
            offs = {f.name: int(f.offset) for f in msg.fields}
            if not ("x" in offs and "y" in offs and "z" in offs):
                return
            ox, oy, oz = offs["x"], offs["y"], offs["z"]
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            n_pts = len(raw) // int(msg.point_step)
            if n_pts <= 0:
                return
            mat = raw[: n_pts * int(msg.point_step)].reshape(n_pts, int(msg.point_step))
            xs = np.ascontiguousarray(mat[:, ox : ox + 4]).view(np.float32).ravel()
            ys = np.ascontiguousarray(mat[:, oy : oy + 4]).view(np.float32).ravel()
            zs = np.ascontiguousarray(mat[:, oz : oz + 4]).view(np.float32).ravel()
            rx, ry, rz = float(rp["x"]), float(rp["y"]), float(rp["z"])
            out_xy = _extract_occ_xy_slice(xs, ys, zs, rx, ry, rz)
            with self._lock:
                self._latest_occ_xy = out_xy
                self._latest_occ_mono = now_m
        except Exception:
            return

    def _planner_count(self):
        # The velocity bridge also subscribes to /initial_path. Counting
        # that endpoint as the planner would report a false ready state.
        return sum(info.node_name == "scan_planner_node" for info in
                   self._node.get_subscriptions_info_by_topic(self._path_pub.topic_name))

    def get_live_state(self):
        now = time.monotonic()
        with self._lock:
            odom_age = round(now - self._latest_odom_mono, 2) if self._latest_odom else None
            status_age = round(now - self._latest_bridge_mono, 2) if self._latest_bridge_status else None
            occ_age = round(now - self._latest_occ_mono, 2) if self._latest_occ_mono > 0.0 else None
            # 计算最近 ~1.0s 的位置漂移量
            drift_1s = 0.0
            if self._latest_odom is not None and len(self._odom_history) >= 2:
                cur_x, cur_y, cur_z = (
                    float(self._latest_odom["x"]),
                    float(self._latest_odom["y"]),
                    float(self._latest_odom["z"]),
                )
                ref = None
                for item in reversed(self._odom_history):
                    if (now - item[0]) >= 0.8:
                        ref = item
                        break
                if ref is None:
                    ref = self._odom_history[0]
                dt_hist = now - ref[0]
                if 0.35 <= dt_hist <= 2.5:
                    drift_1s = math.dist((cur_x, cur_y, cur_z), (ref[1], ref[2], ref[3])) / max(0.8, dt_hist)
            bsp_age = round(now - self._latest_bspline_mono, 2) if self._latest_bspline_mono > 0.0 else None
            # 超过 12s 未更新的历史局部 B-spline 自动过期，避免上一趟跑完后旧轨迹残留在地图上
            bsp = list(self._latest_bspline_pts) if (bsp_age is not None and bsp_age < 12.0) else []
            hover_stop = False
            if len(bsp) >= 4 and bsp_age is not None and bsp_age < 8.0:
                p0 = bsp[0]
                spread = max(math.dist(p0, p) for p in bsp)
                hover_stop = spread < 0.06
            return {
                "robot_pose": self._latest_odom,
                "odom_age_sec": odom_age,
                "odom_alive": odom_age is not None and odom_age < 0.4,
                "odom_speed_mps": round(float(self._latest_odom_speed), 3),
                "odom_drift_1s_m": round(float(drift_1s), 3),
                "odom_stamp_lag_sec": self._latest_odom_stamp_lag,
                "bridge_status": self._latest_bridge_status,
                "route_status": self._route_status,
                "bridge_age_sec": status_age,
                "bridge_alive": status_age is not None and status_age < 1.25,
                "bspline_pts": bsp,
                "planner_hover_stop": hover_stop,
                "live_occ_xy": list(self._latest_occ_xy) if (occ_age is not None and occ_age < 4.0) else [],
                "live_occ_count": len(self._latest_occ_xy) // 2 if (occ_age is not None and occ_age < 4.0) else 0,
                "editor_estop": self._editor_estop,
                "planner_subscribers": self._planner_count(),
                "initpose_subscribers": int(self._initpose_pub.get_subscription_count()),
                "estop_subscribers": int(self._estop_pub.get_subscription_count()),
                "zones_subscribers": int(self._zones_pub.get_subscription_count()),
            }

    def clear_view_cache(self):
        with self._lock:
            self._latest_bspline_pts = []
            self._latest_bspline_mono = 0.0

    def publish_path(self, waypoints, frame_id=None):
        msg = self._Path()
        msg.header.frame_id = frame_id or self.frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        for x, y, z in waypoints:
            pose = self._PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = float(z)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        with self._lock:
            self._route_stamp = str(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
            self._route_status = "PENDING"
        self._path_pub.publish(msg)
        return self._planner_count()

    def publish_initialpose(self, x, y, z, yaw=0.0, frame_id=None):
        msg = self._PoseWithCovarianceStamped()
        msg.header.frame_id = frame_id or self.frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.z = math.sin(0.5 * float(yaw))
        msg.pose.pose.orientation.w = math.cos(0.5 * float(yaw))
        self._initpose_pub.publish(msg)
        return int(self._initpose_pub.get_subscription_count())

    def publish_estop(self, active):
        flag = bool(active)
        with self._lock:
            self._editor_estop = flag
        self._last_estop_repub_mono = time.monotonic()
        msg = self._Bool()
        msg.data = flag
        self._estop_pub.publish(msg)
        return int(self._estop_pub.get_subscription_count())

    def publish_stairwell_zones(self, zones, frame_id=None):
        """将框定的楼梯间坐标范围同步发布至 /m20/stairwell_zones，供底盘桥接节点自动切爬楼模式。"""
        compact = []
        for z in zones or []:
            compact.append(
                {
                    "id": z.get("id", ""),
                    "name": z.get("name", ""),
                    "from_floor": z.get("from_floor", ""),
                    "to_floor": z.get("to_floor", ""),
                    "x_min": z.get("x_min"),
                    "x_max": z.get("x_max"),
                    "y_min": z.get("y_min"),
                    "y_max": z.get("y_max"),
                    "z_min": z.get("z_min"),
                    "z_max": z.get("z_max"),
                    "ref_height_m": z.get("ref_height_m", DEFAULT_REF_HEIGHT_M),
                    "inflate_hard_m": z.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M),
                    "inflate_soft_m": z.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M),
                }
            )
        msg = self._String()
        msg.data = json.dumps(
            {"frame_id": frame_id or self.frame_id, "zones": compact},
            ensure_ascii=False,
        )
        self._zones_pub.publish(msg)
        return int(self._zones_pub.get_subscription_count())

    def shutdown(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            self._rclpy.try_shutdown()
        except Exception:
            pass


# ==============================================================================
# 4. Web 应用状态与 HTTP API
# ==============================================================================
class EditorAppState:
    """管理当前先验地图、楼层切片、楼梯骨架与离线/在线状态。"""

    def __init__(
        self,
        pcd_path="",
        maps_dir="",
        routes_dir="",
        body_height=0.50,
        frame_id="world",
        initial_route_path="",
        stair_skeleton_path="",
        ros_bridge=None,
    ):
        self.lock = threading.Lock()
        self.body_height = float(body_height)
        self.frame_id = frame_id
        self.ros_bridge = ros_bridge
        self.maps_dir = os.path.abspath(maps_dir) if maps_dir else (
            os.path.dirname(os.path.abspath(pcd_path)) if pcd_path else os.getcwd()
        )
        self.routes_dir = os.path.abspath(routes_dir) if routes_dir else os.path.join(os.getcwd(), "routes")
        os.makedirs(self.routes_dir, exist_ok=True)
        self.map_search_dirs, self.route_search_dirs = self._discover_data_dirs()
        self.last_sync_summary = self.sync_maps_from_peers()

        self.pcd_path = ""
        self.raw_points = np.zeros((0, 3), dtype=np.float32)
        self.points = np.zeros((0, 3), dtype=np.float32)
        self.erase_strokes = []
        self.erased_points_count = 0
        self.saved_slice_meta = None
        self.planning_cache = PlanningCache(self.points)
        self.floors = []
        self.story_heights = []
        self.landings = []
        self.stairwell_zones = []
        self.layers = []
        self.stair_skeleton = []
        self.initial_waypoints = []
        self.inflation_design = build_inflation_design_summary()
        self.simulator = ClosedLoopRouteSimulator()
        self._cloud3d_cache = {}
        self._active_patrol_targets = []
        self._active_patrol_dense = []
        self._manual_paused_patrol = False
        self.smoke_filter_mode = "heavy"
        from m20_fire_mission import FireMissionManager
        self.fire_mission = FireMissionManager(
            get_live_state_fn=self._get_live_for_fire,
            plan_and_publish_fn=self.plan_and_publish_fire_targets,
            stop_nav_fn=self.stop_navigation_at_current_pose,
            publish_fire_hold_fn=(
                self.ros_bridge.publish_fire_hold if self.ros_bridge is not None else None
            ),
            publish_reverse_return_fn=(
                self.ros_bridge.publish_reverse_return if self.ros_bridge is not None else None
            ),
            publish_mission_state_fn=(
                self.ros_bridge.publish_fire_mission_state if self.ros_bridge is not None else None
            ),
            publish_fire_pose_fn=(
                self.ros_bridge.publish_fire_target_pose if self.ros_bridge is not None else None
            ),
            publish_head_tail_flip_fn=(
                self.ros_bridge.publish_head_tail_flip if self.ros_bridge is not None else None
            ),
            publish_initialpose_fn=(
                (lambda x, y, z, yaw=0.0: self.ros_bridge.publish_initialpose(x, y, z, yaw=yaw, frame_id=self.frame_id))
                if self.ros_bridge is not None
                else None
            ),
            publish_yaw_align_fn=(
                self.ros_bridge.publish_dock_align_yaw if self.ros_bridge is not None else None
            ),
            get_dock_pose_fn=lambda: dict(self.charge_mission.dock_pose),
            on_returned_to_dock_fn=lambda: self.charge_mission.start_auto_charge(
                direct=False, trigger="fire_return_dock"
            ),
            is_manual_override_fn=lambda: bool(self.charge_mission.manual_override_active),
        )
        if self.ros_bridge is not None:
            self.ros_bridge.set_fire_callbacks(
                on_alert=lambda p: self.fire_mission.on_fire_alert(p, from_udp=False),
                on_ext_done=lambda n: self.fire_mission.on_extinguish_done(note=n),
            )
        from m20_charge_mission import ChargeMissionManager
        self.charge_mission = ChargeMissionManager(
            get_live_state_fn=self._get_live_for_fire,
            plan_and_publish_fn=self.plan_and_publish_fire_targets,
            stop_nav_fn=self.stop_navigation_at_current_pose,
            publish_charge_yield_fn=(
                self.ros_bridge.publish_charge_yield if self.ros_bridge is not None else None
            ),
            publish_manual_override_fn=(
                self.ros_bridge.publish_manual_override if self.ros_bridge is not None else None
            ),
            publish_reverse_return_fn=(
                self.ros_bridge.publish_reverse_return if self.ros_bridge is not None else None
            ),
            publish_fire_hold_fn=(
                self.ros_bridge.publish_fire_hold if self.ros_bridge is not None else None
            ),
            publish_dock_align_fn=(
                self.ros_bridge.publish_dock_align_yaw if self.ros_bridge is not None else None
            ),
            publish_initialpose_fn=(
                (lambda x, y, z, yaw=0.0: self.ros_bridge.publish_initialpose(x, y, z, yaw=yaw, frame_id=self.frame_id))
                if self.ros_bridge is not None
                else None
            ),
            on_manual_pause_fn=self._on_manual_pause,
            on_manual_resume_fn=self._on_manual_resume,
            is_fire_active_fn=lambda: bool(self.fire_mission.snapshot().get("active")),
            config_path=os.path.join(self.routes_dir, "dock_pose.json"),
        )

        if pcd_path and os.path.isfile(pcd_path):
            self.load_pcd(pcd_path)
        else:
            self.layers = detect_z_layers(self.points)

        if initial_route_path and os.path.isfile(initial_route_path):
            with open(initial_route_path, "r", encoding="utf-8") as handle:
                parsed = parse_route_yaml_text(handle.read())
                self.initial_waypoints = parsed["waypoints"]

        if stair_skeleton_path and os.path.isfile(stair_skeleton_path):
            with open(stair_skeleton_path, "r", encoding="utf-8") as handle:
                parsed = parse_route_yaml_text(handle.read())
                self.stair_skeleton = parsed["waypoints"]

    def _get_live_for_fire(self):
        if self.ros_bridge is None:
            return {"robot_pose": None, "odom_alive": False, "route_status": ""}
        return self.ros_bridge.get_live_state()

    def record_active_patrol(self, patrol_waypoints, dense_waypoints):
        """记录当前正在执行的巡检航点，用于遥控器临时切常规模式后再切回导航模式时自动续跑。"""
        targets = []
        for p in (patrol_waypoints or []):
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                targets.append([float(p[0]), float(p[1])])
        if not targets and dense_waypoints:
            # 无点击序列（如 YAML 路线）：按 ~2.5m 抽样并保留终点
            prev = None
            for idx, p in enumerate(dense_waypoints):
                xy = [float(p[0]), float(p[1])]
                if idx == len(dense_waypoints) - 1 or prev is None or math.hypot(xy[0] - prev[0], xy[1] - prev[1]) >= 2.5:
                    targets.append(xy)
                    prev = xy
        dense = [[float(p[0]), float(p[1])] for p in (dense_waypoints or []) if len(p) >= 2]
        with self.lock:
            self._active_patrol_targets = targets
            self._active_patrol_dense = dense
            self._manual_paused_patrol = False

    def clear_active_patrol(self):
        with self.lock:
            self._active_patrol_targets = []
            self._active_patrol_dense = []
            self._manual_paused_patrol = False

    def _on_manual_pause(self):
        """遥控器切入常规模式 (ControlUsageMode=0)：记录暂停状态，绝不覆盖遥控器控制权。"""
        try:
            self.fire_mission.pause_for_manual()
        except Exception as exc:
            print(f"[manual_pause] fire_mission pause err: {exc}", flush=True)
        live = self._get_live_for_fire()
        rs = str(live.get("route_status") or "")
        fire_active = bool(self.fire_mission.snapshot().get("active"))
        with self.lock:
            has_targets = len(self._active_patrol_targets) > 0
            if has_targets and not fire_active and rs != "REACHED":
                rp = live.get("robot_pose")
                last_xy = self._active_patrol_targets[-1]
                dist_end = math.hypot(float(rp["x"]) - last_xy[0], float(rp["y"]) - last_xy[1]) if rp else 99.0
                if dist_end > 0.65:
                    self._manual_paused_patrol = True
                    print(
                        f"[WEB-ACTION {time.strftime('%H:%M:%S')}] manual_pause: "
                        f"paused normal patrol ({len(self._active_patrol_targets)} wps, dist_end={dist_end:.2f}m)",
                        flush=True,
                    )

    def _on_manual_resume(self):
        """遥控器从常规模式 (0) 切回导航模式 (1)：自动恢复被暂停的返航或剩余巡检航点。"""
        try:
            if self.fire_mission.resume_after_manual():
                return
        except Exception as exc:
            print(f"[manual_resume] fire_mission resume err: {exc}", flush=True)

        with self.lock:
            if not self._manual_paused_patrol or not self._active_patrol_targets:
                return
            targets = [list(p) for p in self._active_patrol_targets]
            dense = [list(p) for p in self._active_patrol_dense]
            self._manual_paused_patrol = False

        live = self._get_live_for_fire()
        if live.get("editor_estop") or (live.get("bridge_status") or {}).get("hard_estop"):
            print("[manual_resume] estop active, skip auto-resume patrol.", flush=True)
            return
        rp = live.get("robot_pose")
        if not rp or not live.get("odom_alive"):
            print("[manual_resume] no live odom, skip auto-resume patrol.", flush=True)
            return
        rx, ry = float(rp["x"]), float(rp["y"])
        if math.hypot(targets[-1][0] - rx, targets[-1][1] - ry) <= 0.65:
            self.clear_active_patrol()
            print("[manual_resume] already within 0.65m of final patrol waypoint; marked done.", flush=True)
            return

        # 利用弧长投影剔除机器狗身后的已过航点，仅保留前方未走航点
        ref_line = dense if len(dense) >= 2 else ([[rx, ry]] + targets)
        cum_s = [0.0]
        for i in range(1, len(ref_line)):
            cum_s.append(cum_s[-1] + math.hypot(ref_line[i][0] - ref_line[i - 1][0], ref_line[i][1] - ref_line[i - 1][1]))

        def _proj_s(px, py):
            best_d2, best_s = float("inf"), 0.0
            for i in range(len(ref_line) - 1):
                ax, ay = ref_line[i]
                dx, dy = ref_line[i + 1][0] - ax, ref_line[i + 1][1] - ay
                l2 = dx * dx + dy * dy
                t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2)) if l2 > 1e-8 else 0.0
                qx, qy = ax + t * dx, ay + t * dy
                d2 = (px - qx) ** 2 + (py - qy) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_s = cum_s[i] + t * math.sqrt(l2)
            return best_s

        robot_s = _proj_s(rx, ry)
        rem = [p for p in targets if _proj_s(p[0], p[1]) > robot_s + 0.50 and math.hypot(p[0] - rx, p[1] - ry) > 0.50]
        if not rem:
            rem = [targets[-1]]

        if self.ros_bridge is not None:
            self.ros_bridge.publish_reverse_return(False)
            self.ros_bridge.publish_fire_hold(False)
            time.sleep(0.05)
        ok, info = self.plan_and_publish_fire_targets(rem, reason="manual_resume_patrol")
        if ok:
            with self.lock:
                self._active_patrol_targets = rem
                self._active_patrol_dense = [[float(p[0]), float(p[1])] for p in (info.get("waypoints") or [])]
            self.charge_mission.on_patrol_started(goal_xy=rem[-1])
            print(
                f"[WEB-ACTION {time.strftime('%H:%M:%S')}] manual_resume_patrol: "
                f"resumed {len(rem)} remaining targets -> goal={rem[-1]}",
                flush=True,
            )
        else:
            print(f"[manual_resume] plan_and_publish failed: {info}", flush=True)

    def stop_navigation_at_current_pose(self):
        """向规划器下发当前位置原地 2 点路径，立即中止旧巡检并进入 REACHED/WAIT_TARGET。"""
        if self.ros_bridge is None:
            return
        live = self.ros_bridge.get_live_state()
        rp = live.get("robot_pose")
        if not rp:
            return
        with self.lock:
            bh = self.body_height
            fid = self.frame_id
        gz = round(float(rp["z"]) - bh, 3)
        pt = [round(float(rp["x"]), 3), round(float(rp["y"]), 3), gz]
        self.ros_bridge.publish_path([pt, [pt[0] + 0.01, pt[1], gz]], frame_id=fid)
        print(f"[WEB-ACTION {time.strftime('%H:%M:%S')}] fire_mission(stop_at_standoff): pose={pt}", flush=True)

    def plan_xy_targets_from_pose(self, xy_targets, rp, obs_lo=0.25, obs_hi=0.70):
        """从给定实时位姿 rp 出发，用 2D A* 依次规划无碰撞路径（用于退桩后直接瞄准首航点出发，不回充电桩顶上）。"""
        rx, ry, rz = float(rp["x"]), float(rp["y"]), float(rp["z"])
        with self.lock:
            cache = self.planning_cache
            bh = self.body_height
            floors = list(self.floors)
        ground_z = rz - bh
        floor_z = float(floors[0].get("z_floor", ground_z)) if floors else ground_z

        cur_xy = (rx, ry)
        full_wps = [(round(rx, 3), round(ry, 3), round(ground_z, 3))]
        for tgt in xy_targets:
            tx, ty = float(tgt[0]), float(tgt[1])
            if math.hypot(tx - cur_xy[0], ty - cur_xy[1]) < 0.25:
                continue
            grid = None
            try:
                grid = _local_floor_grid(
                    cache, cur_xy, (tx, ty), floor_z, None, 0.10,
                    padding=3.0, obs_z_lo=float(obs_lo), obs_z_hi=float(obs_hi),
                )
            except Exception as exc:
                print(f"[plan_from_pose] _local_floor_grid fallback: {exc}", flush=True)
                grid = None
            seg_xy = None
            if grid is not None:
                seg_xy, _err = plan_2d_astar_path(grid, cur_xy, (tx, ty), spacing=0.9)
            if not seg_xy or len(seg_xy) < 2:
                d = math.hypot(tx - cur_xy[0], ty - cur_xy[1])
                n = max(2, int(math.ceil(d / 0.8)))
                seg_xy = [
                    (cur_xy[0] + (tx - cur_xy[0]) * k / n, cur_xy[1] + (ty - cur_xy[1]) * k / n)
                    for k in range(n + 1)
                ]
            for px, py in seg_xy[1:]:
                full_wps.append((round(float(px), 3), round(float(py), 3), round(ground_z, 3)))
            cur_xy = (full_wps[-1][0], full_wps[-1][1])
        return full_wps

    def plan_and_publish_fire_targets(self, xy_targets, reason="fire_approach"):
        """从机器狗当前位姿出发，用 2D A* 依次规划无碰撞路径并直接下发 /initial_path。"""
        if self.ros_bridge is None:
            return False, {"error": "离线模式无法下发实机火源/返航路径"}
        live = self.ros_bridge.get_live_state()
        rp = live.get("robot_pose")
        if not rp or not live.get("odom_alive"):
            return False, {"error": "未获取到有效 /lio/odom 位姿"}
        rx, ry, rz = float(rp["x"]), float(rp["y"]), float(rp["z"])
        with self.lock:
            cache = self.planning_cache
            bh = self.body_height
            floors = list(self.floors)
            fid = self.frame_id
        ground_z = rz - bh
        floor_z = float(floors[0].get("z_floor", ground_z)) if floors else ground_z
        obs_lo, obs_hi = 0.25, 0.70

        cur_xy = (rx, ry)
        full_wps = [[round(rx, 3), round(ry, 3), round(ground_z, 3)]]
        for tx, ty in xy_targets:
            tx, ty = float(tx), float(ty)
            if math.hypot(tx - cur_xy[0], ty - cur_xy[1]) < 0.25:
                continue
            grid = None
            try:
                grid = _local_floor_grid(
                    cache, cur_xy, (tx, ty), floor_z, None, 0.10,
                    padding=3.0, obs_z_lo=obs_lo, obs_z_hi=obs_hi,
                )
            except Exception as exc:
                print(f"[fire_mission] _local_floor_grid fallback: {exc}", flush=True)
                grid = None
            seg_xy = None
            if grid is not None:
                seg_xy, _err = plan_2d_astar_path(grid, cur_xy, (tx, ty), spacing=0.9)
            if not seg_xy or len(seg_xy) < 2:
                # 若先验图上无法连通（如点云空白区），退化为均匀直连交由实时 3D 避障绕行
                d = math.hypot(tx - cur_xy[0], ty - cur_xy[1])
                n = max(2, int(math.ceil(d / 0.8)))
                seg_xy = [
                    (cur_xy[0] + (tx - cur_xy[0]) * k / n, cur_xy[1] + (ty - cur_xy[1]) * k / n)
                    for k in range(n + 1)
                ]
            for px, py in seg_xy[1:]:
                full_wps.append([round(float(px), 3), round(float(py), 3), round(ground_z, 3)])
            cur_xy = (full_wps[-1][0], full_wps[-1][1])

        if len(full_wps) < 2:
            return False, {"error": "目标点与当前位置重合，无需移动"}
        self._sync_zones_to_ros()
        subs = self.ros_bridge.publish_path(full_wps, frame_id=fid)
        print(f"[WEB-ACTION {time.strftime('%H:%M:%S')}] fire_mission({reason}): pts={len(full_wps)} subs={subs} goal={full_wps[-1]}", flush=True)
        return True, {"waypoints": full_wps, "subscribers": subs}

    def _discover_data_dirs(self):
        """自动发现运行期与仓库内全部标准 maps/routes 目录（解决 /ws/data/maps 与仓库 data/maps 割裂丢图问题）。"""
        repo_root = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", "..", ".."))
        ws_parent = os.path.abspath(os.path.join(repo_root, ".."))
        map_cands = [
            self.maps_dir,
            os.path.join(ws_parent, "data", "maps"),
            os.path.join(repo_root, "data", "maps"),
            "/ws/data/maps",
        ]
        route_cands = [
            self.routes_dir,
            os.path.join(ws_parent, "data", "routes"),
            os.path.join(repo_root, "data", "routes"),
            "/ws/data/routes",
        ]

        def _uniq_existing(cands, primary):
            seen = set()
            out = []
            for p in cands:
                if not p:
                    continue
                ap = os.path.abspath(p)
                if ap in seen:
                    continue
                if ap == os.path.abspath(primary) or os.path.isdir(ap):
                    seen.add(ap)
                    out.append(ap)
            return out

        return _uniq_existing(map_cands, self.maps_dir), _uniq_existing(route_cands, self.routes_dir)

    def sync_maps_from_peers(self):
        """启动与刷新时非破坏性地双向发现并补齐缺失的 .pcd 与 .stairwell_zones.json。"""
        copied_maps = []
        copied_routes = []
        if os.path.isdir(self.maps_dir) and os.access(self.maps_dir, os.W_OK):
            for src_dir in self.map_search_dirs[1:]:
                if not os.path.isdir(src_dir):
                    continue
                try:
                    for entry in sorted(os.listdir(src_dir)):
                        if not entry.lower().endswith(".pcd"):
                            continue
                        src_f = os.path.join(src_dir, entry)
                        dst_f = os.path.join(self.maps_dir, entry)
                        if not os.path.isfile(src_f):
                            continue
                        if not os.path.exists(dst_f):
                            try:
                                shutil.copy2(src_f, dst_f)
                                copied_maps.append(entry)
                            except OSError:
                                pass
                except OSError:
                    pass

        if os.path.isdir(self.routes_dir) and os.access(self.routes_dir, os.W_OK):
            for src_dir in self.route_search_dirs[1:]:
                if not os.path.isdir(src_dir):
                    continue
                try:
                    for entry in sorted(os.listdir(src_dir)):
                        if not (entry.lower().endswith(".stairwell_zones.json") or entry.lower().endswith(".yaml")):
                            continue
                        src_f = os.path.join(src_dir, entry)
                        dst_f = os.path.join(self.routes_dir, entry)
                        if os.path.isfile(src_f) and not os.path.isfile(dst_f):
                            try:
                                shutil.copy2(src_f, dst_f)
                                copied_routes.append(entry)
                            except OSError:
                                pass
                except OSError:
                    pass
        return {"copied_maps": copied_maps, "copied_routes": copied_routes}

    def list_available_maps(self):
        """实时扫描全部已发现地图目录，返回按文件名去重排序的 .pcd 列表。"""
        self.map_search_dirs, self.route_search_dirs = self._discover_data_dirs()
        seen = {}
        for d in self.map_search_dirs:
            if not os.path.isdir(d):
                continue
            try:
                for entry in sorted(os.listdir(d)):
                    if entry.lower().endswith(".pcd") and os.path.isfile(os.path.join(d, entry)):
                        if entry not in seen:
                            seen[entry] = os.path.join(d, entry)
            except OSError:
                pass
        return sorted(seen.keys())

    def resolve_map_path(self, filename):
        """优先在主 maps_dir 中查找，其次在所有自动发现的备选地图目录中查找 .pcd 文件。"""
        if filename and os.path.isabs(filename) and os.path.isfile(filename):
            return filename
        clean = os.path.basename(str(filename or "").strip())
        if not clean:
            raise ValueError("文件名不能为空")
        if not clean.lower().endswith(".pcd"):
            clean += ".pcd"
        for d in self.map_search_dirs:
            cand = os.path.join(d, clean)
            if os.path.isfile(cand):
                return cand
        return os.path.join(self.maps_dir, clean)

    def _slice_mask_path(self, pcd_path=None):
        p = pcd_path or self.pcd_path
        if not p:
            return ""
        stem = os.path.splitext(os.path.basename(p))[0]
        return os.path.join(self.routes_dir, f"{stem}.slice_mask.json")

    def _find_existing_slice_mask(self, pcd_path=None):
        p = pcd_path or self.pcd_path
        if not p:
            return ""
        stem = os.path.splitext(os.path.basename(p))[0]
        fname = f"{stem}.slice_mask.json"
        for d in self.route_search_dirs:
            cand = os.path.join(d, fname)
            if os.path.isfile(cand):
                return cand
        return ""

    @staticmethod
    def _apply_erase_strokes(raw_pts, strokes):
        """对当前切片执行非破坏性橡皮擦过滤（绝不改动原始 .pcd 文件）。"""
        if raw_pts is None or len(raw_pts) == 0 or not strokes:
            return raw_pts, 0
        keep = np.ones(len(raw_pts), dtype=bool)
        xs = raw_pts[:, 0]
        ys = raw_pts[:, 1]
        zs = raw_pts[:, 2]
        for st in strokes:
            circles = st.get("circles") or []
            if not circles:
                continue
            bx0 = min(float(c[0]) - float(c[2]) for c in circles)
            bx1 = max(float(c[0]) + float(c[2]) for c in circles)
            by0 = min(float(c[1]) - float(c[2]) for c in circles)
            by1 = max(float(c[1]) + float(c[2]) for c in circles)
            cand_idx = np.flatnonzero(keep & (xs >= bx0) & (xs <= bx1) & (ys >= by0) & (ys <= by1))
            if len(cand_idx) == 0:
                continue
            cx_arr = xs[cand_idx]
            cy_arr = ys[cand_idx]
            cz_arr = zs[cand_idx]
            hit = np.zeros(len(cand_idx), dtype=bool)
            for c in circles:
                cx, cy, r = float(c[0]), float(c[1]), max(0.05, float(c[2]))
                hit |= ((cx_arr - cx) ** 2 + (cy_arr - cy) ** 2) <= (r * r)
            if not np.any(hit):
                continue
            z_floor = float(st.get("z_floor", 0.0))
            vmode = str(st.get("view_mode") or "body").lower()
            if vmode == "body":
                lo = float(st.get("body_lo", 0.40))
                hi = float(st.get("body_hi", 0.60))
                lo_h, hi_h = min(lo, hi), max(lo, hi)
                # 用擦除区附近 0.8 m 邻域的 P12 估计局部地面，与当前机身切片显示完全对齐
                gnd_mask = (
                    (xs >= bx0 - 0.8) & (xs <= bx1 + 0.8)
                    & (ys >= by0 - 0.8) & (ys <= by1 + 0.8)
                    & (zs >= z_floor - 1.25) & (zs <= z_floor + hi_h + 1.25)
                )
                gnd_zs = zs[gnd_mask]
                if len(gnd_zs) >= 5:
                    ref_z = float(np.clip(np.percentile(gnd_zs, 12), z_floor - 1.20, z_floor + 1.20))
                else:
                    ref_z = z_floor
                rel_z = cz_arr - ref_z
                in_z = (rel_z >= (lo_h - 0.06)) & (rel_z <= (hi_h + 0.06))
                erase_mask = hit & in_z
            else:
                erase_mask = hit & (cz_arr >= (z_floor + 0.08))
            if np.any(erase_mask):
                keep[cand_idx[erase_mask]] = False
        erased = int(len(raw_pts) - int(np.count_nonzero(keep)))
        return raw_pts[keep], erased

    def _rebuild_working_cloud_locked(self):
        pts_clean, erased = self._apply_erase_strokes(self.raw_points, self.erase_strokes)
        self.points = pts_clean
        self.erased_points_count = erased
        self.planning_cache = PlanningCache(pts_clean)
        self._cloud3d_cache = {}
        return {
            "stroke_count": len(self.erase_strokes),
            "erased_points": erased,
            "remaining_points": int(len(pts_clean)),
        }

    def apply_erase_stroke(self, circles, view_mode="body", body_lo=0.40, body_hi=0.60, z_floor=0.0):
        norm_circles = [
            [round(float(c[0]), 4), round(float(c[1]), 4), round(max(0.05, min(3.0, float(c[2]))), 3)]
            for c in (circles or [])
            if len(c) >= 3
        ]
        if not norm_circles:
            raise ValueError("擦除笔划为空")
        stroke = {
            "circles": norm_circles,
            "view_mode": str(view_mode or "body"),
            "body_lo": round(float(body_lo), 3),
            "body_hi": round(float(body_hi), 3),
            "z_floor": round(float(z_floor), 3),
        }
        with self.lock:
            self.erase_strokes.append(stroke)
            return self._rebuild_working_cloud_locked()

    def undo_erase_stroke(self):
        with self.lock:
            if self.erase_strokes:
                self.erase_strokes.pop()
            return self._rebuild_working_cloud_locked()

    def reset_erase_strokes(self):
        with self.lock:
            self.erase_strokes = []
            return self._rebuild_working_cloud_locked()

    def save_slice_mask(self, view_mode="body", body_lo=0.40, body_hi=0.60):
        """将当前切片参数与橡皮擦记录额外保存为 .slice_mask.json（绝不修改原始 .pcd 地图）。"""
        with self.lock:
            out_path = self._slice_mask_path()
            if not out_path:
                raise ValueError("当前未加载先验地图")
            payload = {
                "pcd_name": os.path.basename(self.pcd_path),
                "view_mode": str(view_mode or "body"),
                "body_lo": round(float(body_lo), 3),
                "body_hi": round(float(body_hi), 3),
                "strokes": list(self.erase_strokes),
                "erased_points": int(self.erased_points_count),
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            atomic_write(out_path, json.dumps(payload, ensure_ascii=False, indent=2))
            self.saved_slice_meta = {
                "path": out_path,
                "view_mode": payload["view_mode"],
                "body_lo": payload["body_lo"],
                "body_hi": payload["body_hi"],
                "stroke_count": len(payload["strokes"]),
                "erased_points": payload["erased_points"],
                "saved_at": payload["saved_at"],
            }
            return dict(self.saved_slice_meta)

    def _zones_sidecar_path(self, pcd_path=None):
        p = pcd_path or self.pcd_path
        if not p:
            return ""
        stem = os.path.splitext(os.path.basename(p))[0]
        return os.path.join(self.routes_dir, f"{stem}.stairwell_zones.json")

    def _find_existing_zones_sidecar(self, pcd_path=None):
        p = pcd_path or self.pcd_path
        if not p:
            return ""
        stem = os.path.splitext(os.path.basename(p))[0]
        fname = f"{stem}.stairwell_zones.json"
        for d in self.route_search_dirs:
            cand = os.path.join(d, fname)
            if os.path.isfile(cand):
                return cand
        return ""

    def _save_zones_sidecar(self):
        sidecar = self._zones_sidecar_path()
        if not sidecar:
            return
        with self.lock:
            payload = {
                "pcd_name": os.path.basename(self.pcd_path),
                "frame_id": self.frame_id,
                "floors": self.floors,
                "story_heights": self.story_heights,
                "stairwell_zones": self.stairwell_zones,
            }
        try:
            atomic_write(sidecar, json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
        except Exception:
            pass

    def _sync_zones_to_ros(self):
        if self.ros_bridge is None:
            return 0
        with self.lock:
            zones_copy = list(self.stairwell_zones)
            fid = self.frame_id
        return self.ros_bridge.publish_stairwell_zones(zones_copy, frame_id=fid)

    def load_pcd(self, path):
        abs_path = os.path.abspath(path)
        pts = load_pcd_points(abs_path)
        floors, story_heights, landings = detect_floors_and_heights(pts)
        zones = auto_propose_stairwell_zones(pts, floors, story_heights)

        # 若已存在同地图的楼梯间标定配置（stairwell_zones.json），自动恢复用户框定范围与楼梯口点
        sidecar = self._find_existing_zones_sidecar(abs_path)
        if sidecar and os.path.isfile(sidecar):
            try:
                saved = json.loads(open(sidecar, "r", encoding="utf-8").read())
                if isinstance(saved.get("floors"), list) and len(saved["floors"]) >= 1:
                    floors = saved["floors"]
                if isinstance(saved.get("story_heights"), list):
                    story_heights = saved["story_heights"]
                if isinstance(saved.get("stairwell_zones"), list) and len(saved["stairwell_zones"]) >= 1:
                    zones = [normalize_stairwell_zone(z) for z in saved["stairwell_zones"]]
            except Exception:
                pass

        if FLAT_ONLY_MODE:
            floors = floors[:1] if floors else [{
                "id": "floor_1", "floor_index": 1, "label": "1F",
                "name": "1F (z=+0.00m)", "z_floor": 0.0,
                "z_min": -1.25, "z_max": 2.65, "area_m2": 0.0, "walk_m2": 0.0,
            }]
            story_heights = []
            zones = []

        layers = _build_layers_from_floors(pts, floors, story_heights)
        loaded_strokes = []
        saved_slice_meta = None
        mask_sidecar = self._find_existing_slice_mask(abs_path)
        if mask_sidecar and os.path.isfile(mask_sidecar):
            try:
                m_data = json.loads(open(mask_sidecar, "r", encoding="utf-8").read())
                if isinstance(m_data.get("strokes"), list):
                    loaded_strokes = m_data["strokes"]
                    saved_slice_meta = {
                        "path": mask_sidecar,
                        "view_mode": str(m_data.get("view_mode") or "body"),
                        "body_lo": float(m_data.get("body_lo", 0.40)),
                        "body_hi": float(m_data.get("body_hi", 0.60)),
                        "stroke_count": len(loaded_strokes),
                        "saved_at": str(m_data.get("saved_at") or ""),
                    }
            except Exception:
                loaded_strokes = []
                saved_slice_meta = None

        work_pts, erased_cnt = self._apply_erase_strokes(pts, loaded_strokes)
        cache = PlanningCache(work_pts)
        with self.lock:
            self.planning_cache = cache
            self.pcd_path = abs_path
            self.raw_points = pts
            self.points = work_pts
            self.erase_strokes = loaded_strokes
            self.erased_points_count = erased_cnt
            self.saved_slice_meta = saved_slice_meta
            self.floors = floors
            self.story_heights = story_heights
            self.landings = landings
            self.stairwell_zones = zones
            self.layers = layers
            self._cloud3d_cache = {}
        self.simulator.stop(reset=True)
        self._sync_zones_to_ros()
        return {
            "pcd_path": abs_path,
            "num_points": int(len(pts)),
            "floors": floors,
            "story_heights": story_heights,
            "landings": landings,
            "stairwell_zones": zones,
            "layers": layers,
        }

    def update_floors(self, raw_floors):
        """按用户编辑后的楼层高程列表重建楼层切片、层高 ΔH 与楼梯间绑定。"""
        cleaned = []
        for raw in raw_floors or []:
            zf = round(float(raw["z_floor"]), 3)
            cleaned.append(
                {
                    "z_floor": zf,
                    "z_min": round(float(raw.get("z_min", zf - 0.35)), 2),
                    "z_max": round(float(raw.get("z_max", zf + 1.55)), 2),
                    "area_m2": float(raw.get("area_m2", 0.0)),
                    "walk_m2": float(raw.get("walk_m2", 0.0)),
                    "label": str(raw.get("label", "")).strip(),
                }
            )
        if not cleaned:
            raise ValueError("至少需要保留 1 个楼层平台")
        cleaned.sort(key=lambda f: f["z_floor"])

        new_floors = []
        for i, fl in enumerate(cleaned):
            zf = fl["z_floor"]
            tag = fl["label"] or f"{i + 1}F"
            new_floors.append(
                {
                    "id": f"floor_{i + 1}",
                    "floor_index": i + 1,
                    "label": tag,
                    "name": f"{tag} (z={zf:+.2f}m)",
                    "z_floor": zf,
                    "z_min": fl["z_min"],
                    "z_max": fl["z_max"],
                    "area_m2": fl["area_m2"],
                    "walk_m2": fl["walk_m2"],
                }
            )

        new_stories = []
        for i in range(len(new_floors) - 1):
            za = new_floors[i]["z_floor"]
            zb = new_floors[i + 1]["z_floor"]
            la = new_floors[i]["label"]
            lb = new_floors[i + 1]["label"]
            new_stories.append(
                {
                    "id": f"stair_{i + 1}_{i + 2}",
                    "from_floor": new_floors[i]["id"],
                    "to_floor": new_floors[i + 1]["id"],
                    "from_index": i + 1,
                    "to_index": i + 2,
                    "label": f"{la}→{lb}",
                    "delta_h_m": round(zb - za, 3),
                    "z_lower": za,
                    "z_upper": zb,
                    "landings_z": [
                        l["z"] for l in self.landings if za + 0.8 < l["z"] < zb - 0.8
                    ],
                }
            )

        with self.lock:
            pts = self.points
            old_by_id = {z["id"]: z for z in self.stairwell_zones}
        proposed = auto_propose_stairwell_zones(pts, new_floors, new_stories)
        merged_zones = []
        for z in proposed:
            if z["id"] in old_by_id:
                prev = dict(old_by_id[z["id"]])
                prev["z_min"] = z["z_min"]
                prev["z_max"] = z["z_max"]
                prev["label"] = z["label"]
                prev["name"] = z["name"]
                merged_zones.append(normalize_stairwell_zone(prev))
            else:
                merged_zones.append(z)

        new_layers = _build_layers_from_floors(pts, new_floors, new_stories)
        with self.lock:
            self.floors = new_floors
            self.story_heights = new_stories
            self.stairwell_zones = merged_zones
            self.layers = new_layers
        self._save_zones_sidecar()
        self._sync_zones_to_ros()
        return {
            "floors": new_floors,
            "story_heights": new_stories,
            "stairwell_zones": merged_zones,
            "layers": new_layers,
        }

    def upsert_stairwell_zone(self, raw_zone):
        """新增或更新单个楼梯间坐标范围、楼梯口点或膨胀参数，并同步至 ROS 2 与磁盘。"""
        norm = normalize_stairwell_zone(raw_zone)
        with self.lock:
            updated = False
            for idx, existing in enumerate(self.stairwell_zones):
                if existing["id"] == norm["id"]:
                    # 若包围盒、楼梯口点或膨胀参数变化，清空旧缓存的 auto_path 促使重新规划
                    keys_check = (
                        "x_min", "x_max", "y_min", "y_max", "z_min", "z_max",
                        "entry_lower", "entry_upper", "ref_height_m", "voxel_size_m",
                        "inflate_hard_m", "inflate_soft_m",
                    )
                    if any(existing.get(k) != norm.get(k) for k in keys_check):
                        norm["auto_path"] = []
                        norm["auto_com_path"] = []
                        norm["auto_metrics"] = None
                    else:
                        norm["auto_path"] = existing.get("auto_path", [])
                        norm["auto_com_path"] = existing.get("auto_com_path", [])
                        norm["auto_metrics"] = existing.get("auto_metrics")
                    self.stairwell_zones[idx] = norm
                    updated = True
                    break
            if not updated:
                self.stairwell_zones.append(norm)
            zones_out = list(self.stairwell_zones)
        self._save_zones_sidecar()
        subs = self._sync_zones_to_ros()
        return norm, zones_out, subs

    def list_files(self, directory, suffix):
        if not directory or not os.path.isdir(directory):
            return []
        found = []
        for entry in sorted(os.listdir(directory)):
            if entry.lower().endswith(suffix):
                found.append(entry)
        return found

    def resolve_safe_path(self, base_dir, filename, expected_ext):
        clean = os.path.basename(str(filename or "").strip())
        if not clean:
            raise ValueError("文件名不能为空")
        if expected_ext and not clean.lower().endswith(expected_ext):
            clean += expected_ext
        return os.path.join(base_dir, clean)

    def get_pointcloud_3d(self, voxel_size=0.15, max_points=55000):
        key = (self.pcd_path, round(float(voxel_size), 3), int(max_points))
        with self.lock:
            cached = self._cloud3d_cache.get(key)
            if cached is not None:
                return cached
            pts = self.points
        payload = extract_pointcloud_3d_payload(pts, voxel_size=voxel_size, max_points=max_points)
        with self.lock:
            self._cloud3d_cache[key] = payload
        return payload


def _locate_html_path():
    candidates = [
        os.path.join(SCRIPT_DIR, "..", "web", "map_route_editor.html"),
        os.path.join(SCRIPT_DIR, "map_route_editor.html"),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = get_package_share_directory("scan_planner")
        candidates.append(os.path.join(share_dir, "web", "map_route_editor.html"))
    except Exception:
        pass
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)
    raise FileNotFoundError(f"Could not locate map_route_editor.html in: {candidates}")


def _check_pose_bounds(rp, pts, bounds=None):
    """Check whether live /lio/odom pose has diverged or left the loaded PCD map bounds."""
    if not rp:
        return False, ""
    try:
        rx = float(rp.get("x", 0.0))
        ry = float(rp.get("y", 0.0))
        rz = float(rp.get("z", 0.0))
    except Exception:
        return True, "定位数据异常（非有限值）"
    if not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(rz)) or max(abs(rx), abs(ry), abs(rz)) > 500.0:
        return True, f"定位发散/严重越界 ({rx:.1f}, {ry:.1f}, {rz:.1f}m)，请点击 [设起点/重定位] 或重启导航"
    if pts is not None and len(pts) > 0:
        pmin, pmax = bounds if bounds is not None else (pts.min(axis=0), pts.max(axis=0))
        if (
            rx < float(pmin[0]) - 6.0 or rx > float(pmax[0]) + 6.0
            or ry < float(pmin[1]) - 6.0 or ry > float(pmax[1]) + 6.0
            or rz < float(pmin[2]) - 3.5 or rz > float(pmax[2]) + 3.5
        ):
            return True, (
                f"位姿 ({rx:.2f}, {ry:.2f}, {rz:.2f}m) 超出当前地图范围 "
                f"X[{pmin[0]:.1f}..{pmax[0]:.1f}] Y[{pmin[1]:.1f}..{pmax[1]:.1f}] Z[{pmin[2]:.1f}..{pmax[2]:.1f}]"
            )
    return False, ""


def _check_pose_drift(live):
    """Detect /lio/odom queue latency or abnormal velocity/drift while chassis /NAV_CMD is zero."""
    if not live or not live.get("odom_alive"):
        return False, ""
    lag = live.get("odom_stamp_lag_sec")
    if lag is not None:
        try:
            lag_f = float(lag)
        except Exception:
            lag_f = 0.0
        if 0.80 < lag_f < 60.0:
            return True, (
                f"定位队列延迟过高 ({lag_f:.2f}s > 0.80s)，/lio/odom 滞后实车！"
                "禁止发车，请重启导航或检查 GOS 负载"
            )
    bs = live.get("bridge_status") or {}
    cmd_out = bs.get("cmd_out") or [0.0, 0.0, 0.0]
    cmd_zero = max((abs(float(c)) for c in cmd_out), default=0.0) < 0.02
    if not cmd_zero:
        return False, ""
    spd = float(live.get("odom_speed_mps") or 0.0)
    drift = float(live.get("odom_drift_1s_m") or 0.0)
    if spd > 0.14 or drift > 0.22:
        return True, (
            f"定位静止漂移/速度异常 (v={spd:.2f}m/s, 1s位移={drift:.2f}m)，"
            "疑似重定位错位或正在手动牵行！请停稳静置 3 秒确认收敛或重新重定位"
        )
    return False, ""


def _check_route_start_proximity(rp, wps, body_height, max_dz_m=1.2, max_dist_m=3.0):
    """校验起点，在线执行调用方传入 0.35 m 高差和 0.60 m 三维距离。"""
    if rp is None or not wps:
        return False, "", None, None
    rgz = float(rp["z"]) - float(body_height)
    wp0 = wps[0]
    start_dist_m = round(math.dist((float(rp["x"]), float(rp["y"]), rgz), (float(wp0[0]), float(wp0[1]), float(wp0[2]))), 2)
    start_dz_m = round(abs(rgz - float(wp0[2])), 2)
    if start_dz_m > float(max_dz_m):
        return (
            True,
            (
                f"安全拦截：路线起点高程 ({wp0[2]:.2f}m) 与机器狗当前地面 ({rgz:.2f}m) 相差 {start_dz_m:.2f}m（跨错楼层），"
                "禁止发车！请点击「全部清空」后重新选点（系统会自动从机器狗当前位置起步）。"
            ),
            start_dist_m,
            start_dz_m,
        )
    if start_dist_m > float(max_dist_m):
        return (
            True,
            (
                f"安全拦截：路线起点距机器狗当前位置 {start_dist_m:.2f}m (> {max_dist_m:.1f}m)，"
                "疑似忘记清空旧路线！请点击「全部清空」后重新选点（系统会自动从机器狗当前位置起步）。"
            ),
            start_dist_m,
            start_dz_m,
        )
    return False, "", start_dist_m, start_dz_m


def create_http_server(app_state, host="0.0.0.0", port=8088, html_path=None):
    html_file = html_path or _locate_html_path()

    class EditorHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            # 静默常规高频轮询日志，保持终端清爽
            if args and any(tok in str(args[0]) for tok in ("/api/state", "/api/live", "/api/sim/status")):
                return
            sys.stderr.write(f"[map_route_editor] {fmt % args}\n")
            sys.stderr.flush()

        def _audit_log(self, action, detail):
            ts = time.strftime("%H:%M:%S")
            sys.stderr.write(f"[WEB-ACTION {ts}] {action}: {detail}\n")
            sys.stderr.flush()

        def _send_json(self, payload, status=HTTPStatus.OK):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path in ("/", "/index.html"):
                with open(html_file, "rb") as handle:
                    data = handle.read()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            if parsed.path.startswith("/vendor/"):
                fname = os.path.basename(parsed.path[len("/vendor/"):])
                vendor_file = os.path.join(os.path.dirname(html_file), "vendor", fname)
                if fname and os.path.isfile(vendor_file):
                    with open(vendor_file, "rb") as handle:
                        data = handle.read()
                    ctype = "application/javascript; charset=utf-8" if fname.endswith(".js") else "application/octet-stream"
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Content-Length", str(len(data)))
                    self.send_header("Cache-Control", "public, max-age=3600")
                    self.end_headers()
                    self.wfile.write(data)
                    return
                self._send_json({"error": f"Vendor asset not found: {fname}"}, HTTPStatus.NOT_FOUND)
                return

            if parsed.path == "/api/pointcloud_3d":
                qs = urllib.parse.parse_qs(parsed.query)
                vs = float(qs.get("voxel_size", ["0.15"])[0])
                mp = int(qs.get("max_points", ["55000"])[0])
                payload = app_state.get_pointcloud_3d(voxel_size=vs, max_points=mp)
                self._send_json(payload)
                return

            if parsed.path == "/api/sim/status":
                with app_state.lock:
                    pts = app_state.points
                self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                return

            if parsed.path == "/api/live":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                    }
                )
                with app_state.lock:
                    pts = app_state.points
                    cache = app_state.planning_cache
                    bounds = cache.bounds
                    zones = list(app_state.stairwell_zones)
                    bh = app_state.body_height
                rp = live.get("robot_pose")
                active_zone = (
                    find_active_stairwell_zone(rp["x"], rp["y"], rp["z"], zones)
                    if rp is not None
                    else None
                )
                pose_diverged, pose_bounds_msg = _check_pose_bounds(rp, pts, bounds) if live.get("odom_alive") else (False, "")
                odom_drifting, odom_drift_msg = _check_pose_drift(live) if (live.get("odom_alive") and not pose_diverged) else (False, "")
                live_enriched = dict(live)
                live_enriched["pose_diverged"] = pose_diverged
                live_enriched["pose_bounds_msg"] = pose_bounds_msg
                live_enriched["odom_drifting"] = odom_drifting
                live_enriched["odom_drift_msg"] = odom_drift_msg
                live_enriched["in_stairwell"] = (active_zone is not None) and (not pose_diverged)
                live_enriched["active_stairwell_zone"] = (
                    {"id": active_zone["id"], "name": active_zone.get("name", "")}
                    if (active_zone is not None and not pose_diverged)
                    else None
                )
                if rp is not None and not pose_diverged:
                    ego_real = extract_local_ego_points(pts, rp["x"], rp["y"], rp["z"] - bh, cache=cache)
                    live_enriched["local_obs_xy"] = ego_real["obs_xy"]
                    live_enriched["local_ground_xy"] = ego_real["ground_xy"]
                else:
                    live_enriched["local_obs_xy"] = []
                    live_enriched["local_ground_xy"] = []
                sim_st = app_state.simulator.get_status(points=pts, cache=cache)
                self._send_json({
                    "ok": True,
                    "online": app_state.ros_bridge is not None,
                    "live": live_enriched,
                    "sim": sim_st,
                    "fire_mission": app_state.fire_mission.snapshot(),
                    "charge_mission": app_state.charge_mission.snapshot(),
                })
                return

            if parsed.path == "/api/fire/status":
                self._send_json({"ok": True, "fire_mission": app_state.fire_mission.snapshot()})
                return

            if parsed.path == "/api/charge/status":
                self._send_json({"ok": True, "charge_mission": app_state.charge_mission.snapshot()})
                return

            if parsed.path == "/api/maps":
                sync_res = app_state.sync_maps_from_peers()
                maps_list = app_state.list_available_maps()
                self._send_json(
                    {
                        "ok": True,
                        "maps_dir": app_state.maps_dir,
                        "map_search_dirs": app_state.map_search_dirs,
                        "available_maps": maps_list,
                        "current_map": os.path.basename(app_state.pcd_path) if app_state.pcd_path else "",
                        "synced": sync_res,
                    }
                )
                return

            if parsed.path == "/api/preflight":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bridge_alive": False,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                        "initpose_subscribers": 0,
                        "estop_subscribers": 0,
                        "zones_subscribers": 0,
                    }
                )
                bs = live.get("bridge_status") or {}
                online = app_state.ros_bridge is not None
                odom_ok = bool(live.get("odom_alive"))
                initpose_subs = int(live.get("initpose_subscribers") or 0)
                planner_subs = int(live.get("planner_subscribers") or 0)
                estop_subs = int(live.get("estop_subscribers") or 0)
                bridge_alive = bool(live.get("bridge_alive"))
                dryrun = bs.get("dryrun")
                m_state = bs.get("motion_state")
                gait_ok = bool(bs.get("gait_confirmed"))
                active_gait = bs.get("active_gait_name", "unknown")
                estop_active = bool(live.get("editor_estop") or bs.get("editor_estop") or bs.get("hard_estop") or bs.get("soft_estop"))
                estop_wait = bool(bs.get("estop_wait_new_path"))

                if not online:
                    reloc_item = {"status": "offline", "title": "重定位 (/lio/odom)", "detail": "离线模式（未连接机载 ROS 2）"}
                    exec_item = {"status": "offline", "title": "路线执行 (/initial_path)", "detail": "离线模式（仅仿真可用）"}
                    estop_item = {"status": "offline", "title": "急停保护 (/m20/editor_estop)", "detail": "离线仿真急停可用"}
                else:
                    pose_diverged = False
                    pose_out_msg = ""
                    odom_drifting = False
                    odom_drift_msg = ""
                    if odom_ok:
                        rp = live.get("robot_pose") or {}
                        with app_state.lock:
                            cache = app_state.planning_cache
                        pose_diverged, pose_out_msg = _check_pose_bounds(rp, cache.points, cache.bounds)
                        if not pose_diverged:
                            odom_drifting, odom_drift_msg = _check_pose_drift(live)
                        live["pose_diverged"] = pose_diverged
                        live["pose_bounds_msg"] = pose_out_msg
                        live["odom_drifting"] = odom_drifting
                        live["odom_drift_msg"] = odom_drift_msg
                        if pose_diverged:
                            reloc_item = {
                                "status": "fail",
                                "title": "重定位 (/lio/odom)",
                                "detail": pose_out_msg + (" · /initialpose 已锁定需重启" if initpose_subs == 0 else " · 可直接点击重定位"),
                            }
                        elif odom_drifting:
                            reloc_item = {
                                "status": "fail",
                                "title": "重定位 (/lio/odom)",
                                "detail": odom_drift_msg,
                            }
                        else:
                            rx = float(rp.get("x", 0.0))
                            ry = float(rp.get("y", 0.0))
                            rz = float(rp.get("z", 0.0))
                            reloc_item = {
                                "status": "pass",
                                "title": "重定位 (/lio/odom)",
                                "detail": f"在线 ({rx:.2f}, {ry:.2f}, {rz:.2f}m)"
                                + (" · 已锁定" if initpose_subs == 0 else " · 可随时重定位"),
                            }
                    elif initpose_subs > 0:
                        reloc_item = {
                            "status": "warn",
                            "title": "重定位 (/lio/odom)",
                            "detail": f"等待 /initialpose 初值（重定位节点已订阅={initpose_subs}，请在地图拖拽定位并设 Yaw°）",
                        }
                    else:
                        reloc_item = {
                            "status": "fail",
                            "title": "重定位 (/lio/odom)",
                            "detail": "无 /lio/odom 且 /initialpose 无订阅者，请先启动 reloc-start / nav-dryrun / nav-live",
                        }

                    if planner_subs <= 0:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "scan_planner_node 未订阅 /initial_path"}
                    elif pose_diverged:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "定位已发散/越界，已禁止下发路径！请先重启重定位"}
                    elif odom_drifting:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "检测到静止定位漂移/移动中，已拦截发车！请停稳确认稳定后再执行"}
                    elif not odom_ok:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "规划器已就绪，但尚无 /lio/odom（下发会被忽略）"}
                    elif not bridge_alive:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "规划器已就绪，但未收到 /m20/bridge_status（底盘桥接未启或跨 RMW 未通）"}
                    elif bs.get("guard_reason"):
                        exec_item = {"status": "fail", "title": "Mode 3 速度保护", "detail": bs["guard_reason"]}
                    elif dryrun:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": "当前为 DRYRUN 空跑模式（仅发 /cmd_vel_dryrun，底盘不会移动）"}
                    elif m_state != 17:
                        exec_item = {"status": "warn", "title": "路线执行 (/initial_path)", "detail": f"底盘未进入 RL(17) 控制（当前 state={m_state}），下发后底盘将保持零速"}
                    elif estop_active:
                        exec_item = {"status": "fail", "title": "路线执行 (/initial_path)", "detail": "急停处于激活状态，请先安全核查并解除急停"}
                    else:
                        exec_item = {
                            "status": "pass",
                            "title": "路线执行 (/initial_path)",
                            "detail": f"LIVE 就绪 · RL(17) · 步态 {active_gait}" + (" · 已确认" if gait_ok else " · 静止自动切步态"),
                        }

                    if estop_subs <= 0 and not bridge_alive:
                        estop_item = {"status": "fail", "title": "急停保护 (/m20/editor_estop)", "detail": "底盘桥接未订阅 /m20/editor_estop，实机请务必手握实体遥控急停"}
                    elif estop_active:
                        estop_item = {"status": "warn", "title": "急停保护 (/m20/editor_estop)", "detail": f"急停已触发并 5Hz 锁止（订阅={estop_subs}，桥接确认={bool(bs.get('editor_estop'))}）"}
                    elif estop_wait:
                        estop_item = {"status": "warn", "title": "急停保护 (/m20/editor_estop)", "detail": "已解除急停，防窜车锁生效中（重新点击开始执行后恢复移动）"}
                    else:
                        estop_item = {"status": "pass", "title": "急停保护 (/m20/editor_estop)", "detail": f"链路连通（订阅={estop_subs} · TRANSIENT_LOCAL + 5Hz 重发防丢包）"}

                self._send_json(
                    {
                        "ok": True,
                        "online": online,
                        "checks": {
                            "relocalization": reloc_item,
                            "execution": exec_item,
                            "estop": estop_item,
                        },
                        "live": live,
                    }
                )
                return

            if parsed.path == "/api/state":
                live = (
                    app_state.ros_bridge.get_live_state()
                    if app_state.ros_bridge is not None
                    else {
                        "robot_pose": None,
                        "odom_age_sec": None,
                        "odom_alive": False,
                        "bridge_status": None,
                        "bridge_age_sec": None,
                        "bspline_pts": [],
                        "editor_estop": False,
                        "planner_subscribers": 0,
                    }
                )
                with app_state.lock:
                    rp = live.get("robot_pose")
                    active_zone = (
                        find_active_stairwell_zone(
                            rp["x"], rp["y"], rp["z"], app_state.stairwell_zones
                        )
                        if rp is not None
                        else None
                    )
                    live_enriched = dict(live)
                    live_enriched["in_stairwell"] = active_zone is not None
                    live_enriched["active_stairwell_zone"] = (
                        {"id": active_zone["id"], "name": active_zone.get("name", "")}
                        if active_zone is not None
                        else None
                    )
                    resp = {
                        "version": "2.0",
                        "online": app_state.ros_bridge is not None,
                        "pcd_path": app_state.pcd_path,
                        "pcd_name": os.path.basename(app_state.pcd_path) if app_state.pcd_path else "",
                        "num_points": int(len(app_state.points)),
                        "floors": app_state.floors,
                        "story_heights": app_state.story_heights,
                        "landings": app_state.landings,
                        "stairwell_zones": app_state.stairwell_zones,
                        "inflation_design": app_state.inflation_design,
                        "layers": app_state.layers,
                        "body_height": app_state.body_height,
                        "frame_id": app_state.frame_id,
                        "maps_dir": app_state.maps_dir,
                        "map_search_dirs": app_state.map_search_dirs,
                        "routes_dir": app_state.routes_dir,
                        "available_maps": app_state.list_available_maps(),
                        "available_routes": app_state.list_files(app_state.routes_dir, ".yaml"),
                        "stair_skeleton": app_state.stair_skeleton,
                        "initial_waypoints": app_state.initial_waypoints,
                        "eraser": {
                            "stroke_count": len(app_state.erase_strokes),
                            "erased_points": int(app_state.erased_points_count),
                            "saved_slice_meta": app_state.saved_slice_meta,
                        },
                        "live": live_enriched,
                        "sim": app_state.simulator.get_status(points=None),
                        "fire_mission": app_state.fire_mission.snapshot(),
                        "charge_mission": app_state.charge_mission.snapshot(),
                    }
                self._send_json(resp)
                return

            if parsed.path == "/api/map_slice":
                qs = urllib.parse.parse_qs(parsed.query)
                with app_state.lock:
                    default_layer = app_state.layers[0] if app_state.layers else {"z_min": -1.0, "z_max": 5.0, "z_floor": -0.45}
                    z_min = float(qs.get("z_min", [default_layer["z_min"]])[0])
                    z_max = float(qs.get("z_max", [default_layer["z_max"]])[0])
                    z_floor_raw = qs.get("z_floor", [None])[0]
                    z_floor = float(z_floor_raw) if z_floor_raw not in (None, "", "null") else None
                    view_mode = str(qs.get("view_mode", ["full"])[0] or "full").strip().lower()
                    body_lo = float(qs.get("body_lo", ["0.40"])[0])
                    body_hi = float(qs.get("body_hi", ["0.60"])[0])
                    payload = extract_slice_payload(
                        app_state.points,
                        z_min,
                        z_max,
                        z_floor=z_floor,
                        view_mode=view_mode,
                        body_lo=body_lo,
                        body_hi=body_hi,
                    )
                self._send_json(payload)
                return

            self._send_json({"error": f"Not found: {parsed.path}"}, HTTPStatus.NOT_FOUND)

        def do_POST(self):
            parsed = urllib.parse.urlparse(self.path)
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json({"ok": False, "error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return

            try:
                if parsed.path == "/api/eraser/apply":
                    res = app_state.apply_erase_stroke(
                        circles=body.get("circles", []),
                        view_mode=body.get("view_mode", "body"),
                        body_lo=float(body.get("body_lo", 0.40)),
                        body_hi=float(body.get("body_hi", 0.60)),
                        z_floor=float(body.get("z_floor", 0.0)),
                    )
                    self._audit_log("eraser_apply", f"strokes={res['stroke_count']} erased={res['erased_points']}")
                    self._send_json({"ok": True, **res})
                    return

                if parsed.path == "/api/eraser/undo":
                    res = app_state.undo_erase_stroke()
                    self._audit_log("eraser_undo", f"strokes={res['stroke_count']} erased={res['erased_points']}")
                    self._send_json({"ok": True, **res})
                    return

                if parsed.path == "/api/eraser/reset":
                    res = app_state.reset_erase_strokes()
                    self._audit_log("eraser_reset", "restored raw points")
                    self._send_json({"ok": True, **res})
                    return

                if parsed.path == "/api/eraser/save":
                    meta = app_state.save_slice_mask(
                        view_mode=body.get("view_mode", "body"),
                        body_lo=float(body.get("body_lo", 0.40)),
                        body_hi=float(body.get("body_hi", 0.60)),
                    )
                    self._audit_log("eraser_save", f"path={meta['path']} strokes={meta['stroke_count']}")
                    self._send_json({"ok": True, **meta})
                    return

                if parsed.path == "/api/probe_point":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                        zones = list(app_state.stairwell_zones)
                    px = float(body["x"])
                    py = float(body["y"])
                    res = estimate_ground_z_and_clearance(
                        pts,
                        x=px,
                        y=py,
                        z_min=float(body.get("z_min", -1.0)),
                        z_max=float(body.get("z_max", 5.0)),
                        z_hint=body.get("z_hint"),
                        flat_lock_z=body.get("flat_lock_z"), cache=cache,
                    )
                    in_z = find_active_stairwell_zone(px, py, res["z"] + app_state.body_height, zones, margin_xy=0.0, margin_z=0.35)
                    if res["point_count"] == 0:
                        surf = "无点云"
                    elif res["clearance_m"] is not None and res["clearance_m"] < 0.35:
                        surf = "近墙/障碍"
                    elif in_z is not None:
                        surf = "楼梯踏面"
                    else:
                        surf = "踏面"
                    res["surface_type"] = surf
                    self._send_json({"ok": True, **res})
                    return

                def _resolve_obs_band(payload, default_lo=0.30, default_hi=0.90):
                    if str(payload.get("view_mode") or "").lower() == "body" or (
                        payload.get("body_lo") is not None and payload.get("body_hi") is not None
                    ):
                        lo = max(0.08, min(1.80, float(payload.get("body_lo", 0.40))))
                        hi = max(lo + 0.05, min(2.20, float(payload.get("body_hi", 0.60))))
                        return lo, hi
                    return default_lo, default_hi

                if parsed.path == "/api/plan_goal":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                        skel = list(app_state.stair_skeleton)
                        floors = list(app_state.floors)
                        zones = list(app_state.stairwell_zones)
                        bh = app_state.body_height

                    obs_lo, obs_hi = _resolve_obs_band(body, 0.30, 0.90)
                    start_xyz = body.get("start_xyz")
                    if start_xyz is None and app_state.ros_bridge is not None:
                        live = app_state.ros_bridge.get_live_state()
                        rp = live.get("robot_pose")
                        if rp is not None:
                            start_xyz = [rp["x"], rp["y"], rp["z"] - bh]
                    if start_xyz is None:
                        start_xyz = [0.0, 0.0, float(body.get("default_floor_z", -bh))]

                    started = time.perf_counter()
                    res = plan_mode3_goal_route(
                        pts,
                        start_ground=start_xyz,
                        goal_xy=(float(body["goal_x"]), float(body["goal_y"])),
                        goal_z_min=float(body.get("z_min", -1.0)),
                        goal_z_max=float(body.get("z_max", 5.0)),
                        stair_skeleton=skel,
                        floors=floors,
                        stairwell_zones=zones,
                        flat_lock_goal_z=body.get("flat_lock_z"),
                        use_astar=app_state.ros_bridge is not None or bool(body.get("use_astar", True)),
                        cache=cache,
                        ref_height=float(body.get("ref_height", DEFAULT_REF_HEIGHT_M)),
                        allow_doorway_fallback=app_state.ros_bridge is None and bool(body.get("allow_doorway_fallback", False)),
                        obs_z_lo=obs_lo,
                        obs_z_hi=obs_hi,
                    )
                    if res.get("ok") and app_state.ros_bridge is not None:
                        report = res["validation"]
                        problem = (execution_route_error(cache, res["waypoints"], obs_z_lo=obs_lo, obs_z_hi=obs_hi)
                                   if report["passed"] else "路线校验未通过")
                        if problem:
                            res.update(ok=False, error=problem)
                            res["validation"]["passed"] = False
                            res["validation"]["errors"].append(problem)
                    res["planning_ms"] = round((time.perf_counter() - started) * 1000, 1)
                    if res.get("ok"):
                        wps_out = res.get("waypoints") or []
                        self._audit_log(
                            "plan_goal",
                            f"ok=True pts={len(wps_out)} start=({start_xyz[0]:.2f},{start_xyz[1]:.2f},{start_xyz[2]:.2f}) "
                            f"goal=({float(body['goal_x']):.2f},{float(body['goal_y']):.2f})",
                        )
                    else:
                        self._audit_log("plan_goal", f"ok=False error={res.get('error')}")
                    self._send_json(res)
                    return

                if parsed.path == "/api/connect_floor_paths":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                        floors = list(app_state.floors)
                        zones = list(app_state.stairwell_zones)
                    obs_lo, obs_hi = _resolve_obs_band(body, 0.30, 0.90)
                    legs_in = body.get("floor_paths", []) or []
                    started = time.perf_counter()
                    res = plan_multifloor_connected_route(
                        pts,
                        floor_paths=legs_in,
                        floors=floors,
                        stairwell_zones=zones,
                        use_astar=app_state.ros_bridge is not None or bool(body.get("use_astar", True)),
                        cache=cache,
                        ref_height=float(body.get("ref_height", DEFAULT_REF_HEIGHT_M)),
                        allow_doorway_fallback=app_state.ros_bridge is None and bool(body.get("allow_doorway_fallback", False)),
                        obs_z_lo=obs_lo,
                        obs_z_hi=obs_hi,
                    )
                    clicks_desc = ",".join(
                        f"{l.get('floor_id')}:{len(l.get('points') or [])}" for l in legs_in
                    )
                    if res.get("ok") and app_state.ros_bridge is not None:
                        report = res["validation"]
                        problem = (execution_route_error(cache, res["waypoints"], obs_z_lo=obs_lo, obs_z_hi=obs_hi)
                                   if report["passed"] else "路线校验未通过")
                        if problem:
                            res.update(ok=False, error=problem)
                            res["validation"]["passed"] = False
                            res["validation"]["errors"].append(problem)
                    res["planning_ms"] = round((time.perf_counter() - started) * 1000, 1)
                    if res.get("ok"):
                        wps_out = res.get("waypoints") or []
                        st_out = (res.get("validation") or {}).get("stats") or {}
                        p0 = wps_out[0] if wps_out else None
                        p1 = wps_out[-1] if wps_out else None
                        self._audit_log(
                            "connect_floor_paths",
                            f"ok=True legs=[{clicks_desc}] wps={len(wps_out)} len={st_out.get('total_length_m')}m "
                            f"start={tuple(round(v, 2) for v in p0) if p0 else None} "
                            f"end={tuple(round(v, 2) for v in p1) if p1 else None}",
                        )
                    else:
                        self._audit_log(
                            "connect_floor_paths",
                            f"ok=False legs=[{clicks_desc}] error={res.get('error')}",
                        )
                    self._send_json(res)
                    return

                if parsed.path == "/api/update_floors":
                    if body.get("auto_detect", False):
                        with app_state.lock:
                            pts = app_state.points
                        floors, stories, landings = detect_floors_and_heights(pts)
                        zones = auto_propose_stairwell_zones(pts, floors, stories)
                        layers = _build_layers_from_floors(pts, floors, stories)
                        with app_state.lock:
                            app_state.floors = floors
                            app_state.story_heights = stories
                            app_state.landings = landings
                            app_state.stairwell_zones = zones
                            app_state.layers = layers
                        app_state._save_zones_sidecar()
                        app_state._sync_zones_to_ros()
                        self._send_json(
                            {
                                "ok": True,
                                "floors": floors,
                                "story_heights": stories,
                                "landings": landings,
                                "stairwell_zones": zones,
                                "layers": layers,
                            }
                        )
                        return
                    info = app_state.update_floors(body.get("floors", []))
                    self._send_json({"ok": True, **info})
                    return

                if parsed.path == "/api/update_stairwell_zone":
                    zone_payload = body.get("zone", body)
                    norm, all_zones, subs = app_state.upsert_stairwell_zone(zone_payload)
                    self._send_json(
                        {"ok": True, "zone": norm, "stairwell_zones": all_zones, "ros_zone_subscribers": subs}
                    )
                    return

                if parsed.path == "/api/plan_stairwell":
                    zone_id = str(body.get("zone_id") or "")
                    with app_state.lock:
                        pts = app_state.points
                        target_idx = -1
                        target_zone = None
                        for idx, z in enumerate(app_state.stairwell_zones):
                            if z["id"] == zone_id:
                                target_idx = idx
                                target_zone = dict(z)
                                break
                    if target_zone is None:
                        self._send_json({"ok": False, "error": f"未找到楼梯间区域: {zone_id}"}, HTTPStatus.BAD_REQUEST)
                        return
                    # 允许前端一次传入更新后的包围盒/参数/楼梯口
                    if isinstance(body.get("zone"), dict):
                        target_zone.update(body["zone"])
                        target_zone = normalize_stairwell_zone(target_zone)
                    ent_lo = target_zone.get("entry_lower")
                    ent_hi = target_zone.get("entry_upper")
                    if not ent_lo or not ent_hi:
                        self._send_json(
                            {
                                "ok": False,
                                "error": "请先在两层平层地图上分别标定下层楼梯口 (stair1) 和上层楼梯口 (stair2)",
                            },
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    direction = str(body.get("direction", "up")).lower()
                    s_pt = ent_lo if direction != "down" else ent_hi
                    g_pt = ent_hi if direction != "down" else ent_lo
                    res = plan_stairwell_3d_voxel_astar(
                        pts,
                        start_ground=s_pt,
                        goal_ground=g_pt,
                        zone_bounds=target_zone,
                        voxel_size=float(target_zone.get("voxel_size_m", DEFAULT_VOXEL_SIZE_M)),
                        ref_height=float(target_zone.get("ref_height_m", DEFAULT_REF_HEIGHT_M)),
                        inflate_hard_m=float(target_zone.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M)),
                        inflate_soft_m=float(target_zone.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M)),
                    )
                    if not res.get("ok"):
                        self._send_json(
                            {
                                **res,
                                "failed_zone_id": target_zone["id"],
                                "failed_zone_name": target_zone.get("name", target_zone["id"]),
                            },
                            HTTPStatus.OK,
                        )
                        return

                    # 按从下到上方向缓存到 stairwell_zone，双向跨层可直接复用
                    g_wps = res["ground_waypoints"]
                    c_wps = res["com_waypoints"]
                    target_zone["auto_path"] = g_wps if direction != "down" else list(reversed(g_wps))
                    target_zone["auto_com_path"] = c_wps if direction != "down" else list(reversed(c_wps))
                    target_zone["auto_metrics"] = res["metrics"]
                    with app_state.lock:
                        app_state.stairwell_zones[target_idx] = target_zone
                        all_zones = list(app_state.stairwell_zones)
                    app_state._save_zones_sidecar()
                    app_state._sync_zones_to_ros()
                    self._send_json(
                        {
                            "ok": True,
                            "zone": target_zone,
                            "stairwell_zones": all_zones,
                            **res,
                        }
                    )
                    return

                if parsed.path == "/api/validate_route":
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                    obs_lo, obs_hi = _resolve_obs_band(body, 0.29, 0.80)
                    report = validate_waypoints_list(
                        body.get("waypoints", []), frame_id=app_state.frame_id, pcd_points=pts, cache=cache
                    )
                    if report["passed"] and app_state.ros_bridge is not None:
                        problem = execution_route_error(cache, body["waypoints"], obs_z_lo=obs_lo, obs_z_hi=obs_hi)
                        if problem:
                            report["passed"] = False
                            report["errors"].append(problem)
                    self._send_json({"ok": True, "validation": report})
                    return

                if parsed.path == "/api/save_route":
                    waypoints = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                    if len(waypoints) < 2:
                        self._send_json({"ok": False, "error": "至少需要 2 个航点才能保存"}, HTTPStatus.BAD_REQUEST)
                        return
                    out_path = app_state.resolve_safe_path(
                        app_state.routes_dir, body.get("filename", "route_editor.yaml"), ".yaml"
                    )
                    yaml_text = build_reference_path_yaml(
                        waypoints, frame_id=app_state.frame_id, body_height=app_state.body_height
                    )
                    atomic_write(out_path, yaml_text)

                    rev_path = ""
                    if body.get("also_reverse", False):
                        stem = os.path.splitext(os.path.basename(out_path))[0]
                        rev_name = "route_2f_1f.yaml" if stem == "route_1f_2f" else f"{stem}_rev.yaml"
                        rev_path = os.path.join(app_state.routes_dir, rev_name)
                        rev_text = build_reference_path_yaml(
                            list(reversed(waypoints)),
                            frame_id=app_state.frame_id,
                            body_height=app_state.body_height,
                        )
                        atomic_write(rev_path, rev_text)

                    self._send_json(
                        {
                            "ok": True,
                            "path": out_path,
                            "rev_path": rev_path,
                            "yaml_text": yaml_text,
                        }
                    )
                    return

                if parsed.path == "/api/load_route":
                    if "yaml_text" in body and body["yaml_text"]:
                        parsed_route = parse_route_yaml_text(body["yaml_text"])
                    else:
                        in_path = app_state.resolve_safe_path(
                            app_state.routes_dir, body.get("filename", ""), ".yaml"
                        )
                        with open(in_path, "r", encoding="utf-8") as handle:
                            parsed_route = parse_route_yaml_text(handle.read())
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                    report = validate_waypoints_list(
                        parsed_route["waypoints"], frame_id=parsed_route["frame_id"], pcd_points=pts, cache=cache
                    )
                    self._send_json({"ok": True, **parsed_route, "validation": report})
                    return

                if parsed.path == "/api/set_stair_skeleton":
                    if body.get("clear", False):
                        with app_state.lock:
                            app_state.stair_skeleton = []
                        self._send_json({"ok": True, "count": 0})
                        return
                    wps = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                    if len(wps) < 2:
                        self._send_json({"ok": False, "error": "楼梯骨架至少需要 2 个点"}, HTTPStatus.BAD_REQUEST)
                        return
                    with app_state.lock:
                        app_state.stair_skeleton = wps
                    self._send_json({"ok": True, "count": len(wps), "stair_skeleton": wps})
                    return

                if parsed.path == "/api/auto_calibrate_stairwell":
                    calibrate_all = bool(body.get("all", False))
                    zone_id = str(body.get("zone_id") or "")
                    with app_state.lock:
                        pts = app_state.points
                        floors = list(app_state.floors)
                        stories = list(app_state.story_heights)
                        zones_snapshot = [dict(z) for z in app_state.stairwell_zones]

                    if not zones_snapshot:
                        self._send_json({"ok": False, "error": "当前地图尚未识别到跨楼层楼梯间（请先核对楼层信息）"}, HTTPStatus.BAD_REQUEST)
                        return

                    target_indices = (
                        list(range(len(zones_snapshot)))
                        if calibrate_all
                        else [idx for idx, z in enumerate(zones_snapshot) if z["id"] == zone_id]
                    )
                    if not target_indices:
                        self._send_json({"ok": False, "error": f"未找到楼梯间区域: {zone_id}"}, HTTPStatus.BAD_REQUEST)
                        return

                    # 全部自动标定时，先尝试已定位明显的层，再把成功结果传给相邻楼层（同楼梯井竖向对齐）
                    results = []
                    success_count = 0
                    updated_zones = list(zones_snapshot)
                    pending = list(target_indices)
                    for _pass in range(2):
                        still_failed = []
                        progressed = False
                        for idx in pending:
                            z_cur = updated_zones[idx]
                            cal = auto_calibrate_stairwell_zone(
                                pts,
                                z_cur,
                                floors=floors,
                                story_heights=stories,
                                existing_zones=updated_zones,
                                voxel_size=float(z_cur.get("voxel_size_m", DEFAULT_VOXEL_SIZE_M)),
                                ref_height=float(z_cur.get("ref_height_m", DEFAULT_REF_HEIGHT_M)),
                                inflate_hard_m=float(z_cur.get("inflate_hard_m", DEFAULT_INFLATE_HARD_M)),
                                inflate_soft_m=float(z_cur.get("inflate_soft_m", DEFAULT_INFLATE_SOFT_M)),
                            )
                            if cal.get("ok"):
                                updated_zones[idx] = cal["zone"]
                                success_count += 1
                                progressed = True
                                results.append(
                                    {
                                        "zone_id": z_cur["id"],
                                        "name": z_cur.get("name", z_cur["id"]),
                                        "ok": True,
                                        "metrics": cal["metrics"],
                                        "auto_calibrate_ms": cal["auto_calibrate_ms"],
                                        "used_relaxed_hard_m": cal.get("used_relaxed_hard_m"),
                                    }
                                )
                            else:
                                still_failed.append((idx, cal))
                        if not still_failed or not progressed or _pass == 1:
                            for idx, cal in still_failed:
                                z_cur = updated_zones[idx]
                                results.append(
                                    {
                                        "zone_id": z_cur["id"],
                                        "name": z_cur.get("name", z_cur["id"]),
                                        "ok": False,
                                        "error": cal.get("error", "自动标定失败"),
                                        "diagnosis": cal.get("diagnosis"),
                                    }
                                )
                            break
                        pending = [idx for idx, _ in still_failed]

                    with app_state.lock:
                        app_state.stairwell_zones = updated_zones
                    if success_count > 0:
                        app_state._save_zones_sidecar()
                        app_state._sync_zones_to_ros()

                    ok_flag = success_count > 0 if calibrate_all else (len(results) > 0 and results[0]["ok"])
                    err_msg = ""
                    if not ok_flag and results:
                        err_msg = "; ".join(r.get("error", "") for r in results if not r.get("ok"))
                    self._send_json(
                        {
                            "ok": ok_flag,
                            "error": err_msg or None,
                            "calibrated_count": success_count,
                            "total_count": len(target_indices),
                            "results": results,
                            "stairwell_zones": updated_zones,
                            "zone": updated_zones[target_indices[0]] if len(target_indices) == 1 else None,
                        }
                    )
                    return

                if parsed.path == "/api/refresh_maps":
                    sync_res = app_state.sync_maps_from_peers()
                    maps_list = app_state.list_available_maps()
                    self._send_json(
                        {
                            "ok": True,
                            "available_maps": maps_list,
                            "maps_dir": app_state.maps_dir,
                            "map_search_dirs": app_state.map_search_dirs,
                            "synced": sync_res,
                        }
                    )
                    return

                if parsed.path == "/api/load_pcd":
                    raw_name = body.get("filename", "")
                    cand = app_state.resolve_map_path(raw_name)
                    if (app_state.ros_bridge and app_state.pcd_path and
                            os.path.realpath(cand) != os.path.realpath(app_state.pcd_path) and
                            app_state.ros_bridge.get_live_state().get("planner_subscribers")):
                        self._send_json({"ok": False, "error": "规划器正在使用当前地图，请停机后用新地图重启导航"},
                                        HTTPStatus.BAD_REQUEST)
                        return
                    info = app_state.load_pcd(cand)
                    self._send_json({"ok": True, **info, "available_maps": app_state.list_available_maps()})
                    return

                if parsed.path == "/api/publish_path":
                    if app_state.ros_bridge is None:
                        self._audit_log("publish_path", "blocked=offline")
                        self._send_json(
                            {"ok": False, "error": "当前为离线模式，无法直接向 ROS 2 下发；请先保存 YAML 后传至 GOS"},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    live_now = app_state.ros_bridge.get_live_state()
                    bs_now = live_now.get("bridge_status") or {}
                    if not live_now.get("planner_subscribers"):
                        self._send_json({"ok": False, "error": "scan_planner_node 未订阅 /initial_path"},
                                        HTTPStatus.BAD_REQUEST)
                        return
                    guard_reason_now = str(bs_now.get("guard_reason") or "").strip()
                    # 允许在碰撞保护停车 (guard_reason == "obstacle") 时下发从当前位置重规划的新路线脱困；
                    # 传感器/定位/急停等故障依然严格拦截（底盘 CollisionGuard 仍实时守护危险方向）。
                    if (live_now.get("editor_estop") or bs_now.get("editor_estop")
                            or bs_now.get("hard_estop") or bs_now.get("soft_estop")):
                        self._audit_log("publish_path", "blocked=estop_active")
                        self._send_json(
                            {"ok": False, "error": "当前处于 E-STOP 急停锁定状态，请先核实安全并解除急停后再下发路线"},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    is_fire_internal = bool(body.get("is_fire_internal"))
                    is_auto_retry = bool(body.get("is_auto_retry"))
                    if is_auto_retry and app_state.charge_mission.manual_override_active:
                        self._audit_log("publish_path", "blocked=manual_override_auto_retry")
                        self._send_json(
                            {"ok": False, "error": "遥控器处于常规模式，已暂停自动重试（切回导航模式后自动继续）"},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    prep_info = None
                    # 仅在人工显式点击「开始执行」时执行自动离桩/切导航模式；后台自动重试绝不覆盖遥控器的常规模式！
                    if not is_fire_internal and not is_auto_retry and not bs_now.get("dryrun"):
                        # 先清空旧巡检恢复队列与旧自动回充武装，防止退桩切导航期间被旧任务或旧 REACHED 误触发回充！
                        app_state.clear_active_patrol()
                        app_state.charge_mission.disarm_patrol_auto_charge("new_patrol_prepare")
                        # 自动出发前就绪：若在充电桩上先自动退桩站立、若趴下自动起立、若为常规模式自动切导航模式！
                        prep_info = app_state.charge_mission.prepare_for_patrol()
                        if not prep_info.get("ok"):
                            self._audit_log("publish_path", f"blocked=prepare_failed err={prep_info.get('error')}")
                            self._send_json(
                                {"ok": False, "error": prep_info.get("error") or "出发前离桩/切导航模式失败"},
                                HTTPStatus.BAD_REQUEST,
                            )
                            return
                        live_now = app_state.ros_bridge.get_live_state()
                        bs_now = live_now.get("bridge_status") or {}
                        guard_reason_now = str(bs_now.get("guard_reason") or "")
                    # 若刚完成退桩，允许最多等待 3.0s 让桥接 / 里程计刷新出稳定 RL(17) 状态，避免瞬态抖动误报 400
                    if prep_info and (prep_info.get("did_undock") or prep_info.get("did_stand")):
                        t_settle = time.monotonic()
                        while time.monotonic() - t_settle < 3.0:
                            live_now = app_state.ros_bridge.get_live_state()
                            bs_now = live_now.get("bridge_status") or {}
                            guard_reason_now = str(bs_now.get("guard_reason") or "").strip()
                            if (
                                live_now.get("odom_alive")
                                and live_now.get("robot_pose")
                                and live_now.get("bridge_alive")
                                and guard_reason_now in ("", "obstacle")
                                and bs_now.get("motion_state") == 17
                            ):
                                break
                            time.sleep(0.25)
                    blocking_guard = guard_reason_now not in ("", "obstacle")
                    if (not live_now.get("odom_alive") or not live_now.get("robot_pose")
                            or not live_now.get("bridge_alive") or blocking_guard
                            or (not bs_now.get("dryrun") and bs_now.get("motion_state") != 17)):
                        self._audit_log(
                            "publish_path",
                            f"blocked=precheck_failed odom={live_now.get('odom_alive')} bridge={live_now.get('bridge_alive')} "
                            f"guard={guard_reason_now!r} motion={bs_now.get('motion_state')} yield={bs_now.get('charge_yield_active')} "
                            f"manual={bs_now.get('manual_override_active')}",
                        )
                        self._send_json({"ok": False, "error": "请先检查定位、桥接及速度保护状态 "
                                         + (guard_reason_now or f"(motion={bs_now.get('motion_state')})")}, HTTPStatus.BAD_REQUEST)
                        return
                    wps = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                    did_undock_replan = False
                    # 退桩完成后绝不再开回充电桩顶上！直接原地转向瞄准第一个巡检路径点，再从退桩后位置直奔首航点出发！
                    if prep_info and prep_info.get("did_undock") and wps and live_now.get("robot_pose"):
                        rp_u = live_now["robot_pose"]
                        dp_u = app_state.charge_mission.dock_pose
                        raw_patrol = [
                            [float(p[0]), float(p[1])]
                            for p in (body.get("patrol_waypoints") or [])
                            if isinstance(p, (list, tuple)) and len(p) >= 2
                        ]
                        post_targets = []
                        if raw_patrol:
                            for idx_p, pt in enumerate(raw_patrol):
                                # 跳过误点在充电桩顶上或与退桩位置重合的首点（只要后面还有点）
                                near_dock = math.hypot(pt[0] - dp_u["x"], pt[1] - dp_u["y"]) <= 0.65
                                near_me = math.hypot(pt[0] - float(rp_u["x"]), pt[1] - float(rp_u["y"])) <= 0.40
                                if not post_targets and (near_dock or near_me) and idx_p < len(raw_patrol) - 1:
                                    continue
                                post_targets.append(pt)
                            if not post_targets:
                                post_targets = [raw_patrol[-1]]
                        else:
                            # 无显式点击序列（如 YAML 路线）：仅剔除开头的充电桩周边前导段（绝不误删闭环路线尾部！），
                            # 退桩转向后只重规划「退桩位 -> 首个离桩航点」衔接段，完整保留后续整条 YAML 路线！
                            k_start = 0
                            while k_start < len(wps) - 1:
                                p_k = wps[k_start]
                                near_dock_k = math.hypot(p_k[0] - dp_u["x"], p_k[1] - dp_u["y"]) <= 1.25
                                near_me_k = math.hypot(p_k[0] - float(rp_u["x"]), p_k[1] - float(rp_u["y"])) <= 0.55
                                if near_dock_k or near_me_k:
                                    k_start += 1
                                else:
                                    break
                            yaml_tail_wps = list(wps[k_start:])
                            if yaml_tail_wps:
                                post_targets = [[yaml_tail_wps[0][0], yaml_tail_wps[0][1]]]
                            else:
                                post_targets = [[wps[-1][0], wps[-1][1]]]

                        if post_targets:
                            first_xy = post_targets[0]
                            dx_f = first_xy[0] - float(rp_u["x"])
                            dy_f = first_xy[1] - float(rp_u["y"])
                            if math.hypot(dx_f, dy_f) > 0.35:
                                aim_yaw = math.atan2(dy_f, dx_f)
                                align_res = app_state.charge_mission.align_yaw_in_place(
                                    aim_yaw, tol_deg=10.0, timeout_sec=10.0, label="首航点"
                                )
                                if not align_res.get("ok"):
                                    self._audit_log("publish_path", f"blocked=undock_align_aborted err={align_res.get('error')}")
                                    self._send_json(
                                        {"ok": False, "error": align_res.get("error") or "退桩后原地转向被中止"},
                                        HTTPStatus.BAD_REQUEST,
                                    )
                                    return
                                live_now = app_state.ros_bridge.get_live_state()
                                bs_now = live_now.get("bridge_status") or {}
                                rp_u = live_now.get("robot_pose") or rp_u
                            obs_lo_u, obs_hi_u = _resolve_obs_band(body, 0.25, 0.70)
                            if raw_patrol:
                                replanned = app_state.plan_xy_targets_from_pose(
                                    post_targets, rp_u, obs_lo=obs_lo_u, obs_hi=obs_hi_u
                                )
                            else:
                                # YAML 路线：仅用 2D A* 衔接「退桩位 -> 首个离桩点」，后续原样接回整条 YAML 路线
                                lead_in = app_state.plan_xy_targets_from_pose(
                                    post_targets, rp_u, obs_lo=obs_lo_u, obs_hi=obs_hi_u
                                )
                                if len(lead_in) >= 2 and yaml_tail_wps:
                                    replanned = list(lead_in)
                                    for wp_t in yaml_tail_wps[1:]:
                                        if math.hypot(wp_t[0] - replanned[-1][0], wp_t[1] - replanned[-1][1]) >= 0.15:
                                            replanned.append(wp_t)
                                else:
                                    replanned = list(yaml_tail_wps)
                            if len(replanned) >= 2:
                                wps = replanned
                                did_undock_replan = True
                                self._audit_log(
                                    "publish_path",
                                    f"post_undock_replan=True pts={len(wps)} first_target={first_xy} pose=({rp_u['x']:.2f},{rp_u['y']:.2f})",
                                )
                    with app_state.lock:
                        pts = app_state.points
                        cache = app_state.planning_cache
                        bh = app_state.body_height
                        floors = list(app_state.floors)
                        zones = list(app_state.stairwell_zones)
                    report = validate_waypoints_list(wps, frame_id=app_state.frame_id, pcd_points=pts, cache=cache)
                    if report["passed"]:
                        obs_lo, obs_hi = _resolve_obs_band(body, 0.29, 0.80)
                        rp = live_now["robot_pose"]
                        anchor = (rp["x"], rp["y"], rp["z"] - bh)
                        check_pts = [anchor, *wps] if math.dist(anchor, wps[0]) > 0.05 else wps
                        problem = (execution_route_error(cache, check_pts, obs_z_lo=obs_lo, obs_z_hi=obs_hi) or
                                   transfer_error(check_pts, floors, zones, bh, bs_now))
                        if problem:
                            report["errors"].append(problem)
                            report["passed"] = False
                    if not report["passed"]:
                        self._audit_log("publish_path", f"blocked=validation_failed errors={report['errors']}")
                        self._send_json(
                            {"ok": False, "error": "路线校验未通过: " + "; ".join(report["errors"]), "validation": report},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    start_dist_m = None
                    rp = live_now.get("robot_pose")
                    if rp is not None and live_now.get("odom_alive"):
                        rx, ry, rz = float(rp.get("x", 0.0)), float(rp.get("y", 0.0)), float(rp.get("z", 0.0))
                        out_of_bounds = (
                            not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(rz))
                            or max(abs(rx), abs(ry), abs(rz)) > 500.0
                        )
                        if not out_of_bounds and len(pts) > 0:
                            pmin, pmax = cache.bounds
                            out_of_bounds = (
                                rx < float(pmin[0]) - 10.0 or rx > float(pmax[0]) + 10.0
                                or ry < float(pmin[1]) - 10.0 or ry > float(pmax[1]) + 10.0
                                or rz < float(pmin[2]) - 5.0 or rz > float(pmax[2]) + 5.0
                            )
                        if out_of_bounds:
                            self._audit_log("publish_path", f"blocked=pose_out_of_bounds pose=({rx:.2f},{ry:.2f},{rz:.2f})")
                            self._send_json(
                                {
                                    "ok": False,
                                    "error": (
                                        f"安全拦截：当前 /lio/odom 位姿 ({rx:.2f}, {ry:.2f}, {rz:.2f}m) 已严重越界或发散，"
                                        "禁止下发实机路线！请确认机器狗在对应先验地图现场并重启重定位。"
                                    ),
                                },
                                HTTPStatus.BAD_REQUEST,
                            )
                            return
                        drifting_now, drift_msg_now = _check_pose_drift(live_now)
                        if drifting_now:
                            self._audit_log(
                                "publish_path",
                                f"blocked=odom_drifting speed={live_now.get('odom_speed_mps')} drift1s={live_now.get('odom_drift_1s_m')}",
                            )
                            self._send_json(
                                {
                                    "ok": False,
                                    "error": f"安全拦截：{drift_msg_now}",
                                },
                                HTTPStatus.BAD_REQUEST,
                            )
                            return
                    start_dz_m = None
                    if rp is not None and wps:
                        blocked_prox, prox_msg, start_dist_m, start_dz_m = _check_route_start_proximity(
                            rp, wps, bh, max_dz_m=0.35, max_dist_m=0.60
                        )
                        if blocked_prox and live_now.get("odom_alive"):
                            self._audit_log(
                                "publish_path",
                                f"blocked=start_proximity dist={start_dist_m}m dz={start_dz_m}m wp0={tuple(round(v, 2) for v in wps[0])}",
                            )
                            self._send_json({"ok": False, "error": prox_msg}, HTTPStatus.BAD_REQUEST)
                            return
                    if (cache is not app_state.planning_cache or floors != app_state.floors or
                            zones != app_state.stairwell_zones):
                        self._send_json({"ok": False, "error": "地图或楼梯配置已变更，请重新规划"}, HTTPStatus.BAD_REQUEST)
                        return
                    z_subs = app_state._sync_zones_to_ros()
                    if not body.get("is_fire_internal"):
                        # 任何人工下发的新任务/巡检/继续任务一律强制切回「车头朝前」并解除灭火驻停锁
                        app_state.ros_bridge.publish_reverse_return(False)
                        app_state.ros_bridge.publish_fire_hold(False)
                        time.sleep(0.05)
                    subs = app_state.ros_bridge.publish_path(wps, frame_id=app_state.frame_id)
                    if not is_fire_internal:
                        rp_now = live_now.get("robot_pose")
                        st_pose = [rp_now["x"], rp_now["y"], rp_now["z"] - bh] if rp_now else None
                        eff_patrol_wps = list(body.get("patrol_waypoints") or [])
                        if not eff_patrol_wps and len(wps) >= 2:
                            # YAML 路线未提供手点序列时，按拐点/每 3.0m 抽稀关键巡检点，保证火源原路返航同样有完整航点序列
                            for idx_w, wp_w in enumerate(wps):
                                is_edge = (idx_w == 0 or idx_w == len(wps) - 1)
                                is_turn = False
                                if not is_edge:
                                    p_prev, p_next = wps[idx_w - 1], wps[idx_w + 1]
                                    ax, ay = wp_w[0] - p_prev[0], wp_w[1] - p_prev[1]
                                    bx, by = p_next[0] - wp_w[0], p_next[1] - wp_w[1]
                                    na, nb = math.hypot(ax, ay), math.hypot(bx, by)
                                    if na > 0.05 and nb > 0.05:
                                        cos_a = max(-1.0, min(1.0, (ax * bx + ay * by) / (na * nb)))
                                        if math.acos(cos_a) >= math.radians(18.0):
                                            is_turn = True
                                far_ok = (not eff_patrol_wps) or (
                                    math.hypot(wp_w[0] - eff_patrol_wps[-1][0], wp_w[1] - eff_patrol_wps[-1][1]) >= 3.0
                                )
                                if is_edge or is_turn or far_ok:
                                    eff_patrol_wps.append([wp_w[0], wp_w[1], wp_w[2]])
                        app_state.fire_mission.record_patrol(
                            eff_patrol_wps,
                            wps,
                            start_pose=st_pose,
                            rearm_fire=(not is_auto_retry),
                        )
                        app_state.record_active_patrol(eff_patrol_wps, wps)
                        app_state.charge_mission.on_patrol_started(goal_xy=(wps[-1][:2] if wps else None))
                    warnings_exec = []
                    if subs == 0:
                        warnings_exec.append("scan_planner_node 未订阅 /initial_path（请确认已启动 nav-dryrun 或 nav-live）")
                    if not live_now.get("odom_alive"):
                        warnings_exec.append("当前无活跃 /lio/odom，规划器在重定位收敛前会忽略本次路径")
                    if start_dz_m is not None and start_dz_m > 0.45:
                        warnings_exec.append(
                            f"首航点地面高程 ({wps[0][2]:.2f}m) 与机器狗当前地面 ({rp['z'] - bh:.2f}m) 相差 {start_dz_m:.2f}m，请重新点击「一键联通」刷新贴地航点"
                        )
                    elif start_dist_m is not None and start_dist_m > 1.5:
                        warnings_exec.append(
                            f"机器狗当前位姿距路线起点 {start_dist_m:.2f}m，请核对起点是否与当前位置一致（若开始新路线请先点「全部清空」再选新点）"
                        )
                    if bs_now.get("dryrun") is True:
                        warnings_exec.append("底盘桥接当前处于 DRYRUN 空跑模式（仅发 /cmd_vel_dryrun，狗不会实体移动）")
                    self._audit_log(
                        "publish_path",
                        f"ok=True pts={len(wps)} subs={subs} start_dist={start_dist_m}m dz={start_dz_m}m "
                        f"wp0={tuple(round(v, 2) for v in wps[0]) if wps else None} "
                        f"wpN={tuple(round(v, 2) for v in wps[-1]) if wps else None} "
                        f"warnings={len(warnings_exec)}",
                    )
                    self._send_json(
                        {
                            "ok": True,
                            "published_points": len(wps),
                            "subscribers": subs,
                            "zones_subscribers": z_subs,
                            "odom_alive": bool(live_now.get("odom_alive")),
                            "start_dist_m": start_dist_m,
                            "bridge_dryrun": bs_now.get("dryrun"),
                            "did_undock": bool(prep_info and prep_info.get("did_undock")),
                            "replanned_waypoints": [list(p) for p in wps] if did_undock_replan else None,
                            "warnings": warnings_exec,
                            "validation": report,
                        }
                    )
                    return

                if parsed.path in ("/api/fire/alert", "/api/fire_alert"):
                    res = app_state.fire_mission.on_fire_alert(body or {}, from_udp=False)
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path in ("/api/fire/extinguish_done", "/api/fire_extinguish_done"):
                    res = app_state.fire_mission.on_extinguish_done(note=str((body or {}).get("note") or "HTTP"))
                    self._send_json(res)
                    return

                if parsed.path == "/api/fire/return":
                    app_state.clear_active_patrol()
                    app_state.charge_mission.disarm_patrol_auto_charge("fire_return")
                    res = app_state.fire_mission.trigger_return(skip_flip=bool((body or {}).get("skip_flip", False)))
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/fire/clear":
                    self._send_json(app_state.fire_mission.clear_alarm())
                    return

                if parsed.path == "/api/fire/config":
                    self._send_json(app_state.fire_mission.update_config(body or {}))
                    return

                if parsed.path == "/api/charge/start":
                    res = app_state.charge_mission.start_auto_charge(
                        direct=bool((body or {}).get("direct", False)),
                        trigger="manual",
                    )
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/charge/undock":
                    res = app_state.charge_mission.trigger_undock_only()
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/charge/cancel":
                    res = app_state.charge_mission.cancel_charge()
                    self._send_json(res)
                    return

                if parsed.path == "/api/charge/nav_mode":
                    mode_val = int((body or {}).get("mode", 1))
                    res = app_state.charge_mission.ensure_nav_mode(mode=mode_val)
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/charge/config":
                    if (body or {}).get("use_current_pose"):
                        res = app_state.charge_mission.set_dock_to_current_pose()
                    else:
                        res = app_state.charge_mission.update_config(body or {})
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/charge/reloc_dock":
                    res = app_state.charge_mission.relocalize_at_dock(wait_sec=2.5)
                    self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
                    return

                if parsed.path == "/api/smoke_filter":
                    mode = str((body or {}).get("mode") or "standard").strip().lower()
                    if mode not in ("off", "standard", "heavy"):
                        self._send_json({"ok": False, "error": f"无效滤烟模式: {mode}"}, HTTPStatus.BAD_REQUEST)
                        return
                    app_state.smoke_filter_mode = mode
                    subs = 0
                    if app_state.ros_bridge is not None:
                        subs = app_state.ros_bridge.publish_smoke_filter_mode(mode)
                    self._audit_log("smoke_filter", f"mode={mode} subs={subs}")
                    self._send_json({"ok": True, "mode": mode, "subscribers": subs})
                    return

                if parsed.path == "/api/publish_initialpose":
                    if app_state.ros_bridge is None:
                        self._send_json({"ok": False, "error": "离线模式无法发布 /initialpose"}, HTTPStatus.BAD_REQUEST)
                        return
                    x = float(body["x"])
                    y = float(body["y"])
                    yaw = float(body.get("yaw", 0.0))
                    if "z" in body and body["z"] is not None:
                        z = float(body["z"])
                    else:
                        z = float(body.get("ground_z", -app_state.body_height)) + app_state.body_height
                    subs = app_state.ros_bridge.publish_initialpose(x, y, z, yaw=yaw, frame_id=app_state.frame_id)
                    live_now = app_state.ros_bridge.get_live_state()
                    warn_msg = None
                    if subs == 0:
                        if live_now.get("odom_alive"):
                            warn_msg = "Super-LIO 已完成首次初始化并锁定（/initialpose 订阅数=0）。若当前定位偏离，请重启 reloc-start 或带 --init-pose 重启导航。"
                        else:
                            warn_msg = "当前无节点订阅 /initialpose（请先启动 reloc-start、nav-dryrun 或 nav-live）。"
                    self._audit_log(
                        "publish_initialpose",
                        f"pose=({x:.2f},{y:.2f},{z:.2f},yaw={yaw:.2f}) subs={subs} warn={bool(warn_msg)}",
                    )
                    self._send_json(
                        {
                            "ok": True,
                            "pose": {"x": x, "y": y, "z": round(z, 3), "yaw": round(yaw, 3)},
                            "subscribers": subs,
                            "odom_alive": bool(live_now.get("odom_alive")),
                            "warning": warn_msg,
                        }
                    )
                    return

                if parsed.path == "/api/sim/start":
                    wps = body.get("waypoints") or app_state.initial_waypoints
                    if not wps or len(wps) < 2:
                        self._send_json({"ok": False, "error": "请先生成至少包含 2 个航点的完整路径再启动仿真"}, HTTPStatus.BAD_REQUEST)
                        return
                    with app_state.lock:
                        zones = list(app_state.stairwell_zones)
                        bh = app_state.body_height
                        pts = app_state.points
                    app_state.simulator.start(
                        wps,
                        stairwell_zones=zones,
                        body_height=bh,
                        speed_flat=float(body.get("speed_flat", 0.45)),
                        speed_stair=float(body.get("speed_stair", 0.30)),
                        hz=float(body.get("hz", 20.0)),
                    )
                    self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                    return

                if parsed.path == "/api/sim/stop":
                    reset = bool(body.get("reset", False))
                    app_state.simulator.stop(reset=reset)
                    with app_state.lock:
                        pts = app_state.points
                    self._send_json({"ok": True, "sim": app_state.simulator.get_status(points=pts)})
                    return

                if parsed.path == "/api/clear_view":
                    if app_state.ros_bridge is not None:
                        app_state.ros_bridge.clear_view_cache()
                    app_state.simulator.stop(reset=True)
                    self._send_json({"ok": True})
                    return

                if parsed.path == "/api/estop":
                    active = bool(body.get("active", True))
                    if active:
                        app_state.clear_active_patrol()
                        app_state.charge_mission.disarm_patrol_auto_charge("estop")
                    app_state.simulator.set_estop(active)
                    if app_state.ros_bridge is not None:
                        subs = app_state.ros_bridge.publish_estop(active)
                        live_now = app_state.ros_bridge.get_live_state()
                        bs_now = live_now.get("bridge_status") or {}
                        warn_msg = (
                            "底盘桥接当前未订阅 /m20/editor_estop，请同步使用实体遥控器急停！"
                            if (active and subs == 0 and not live_now.get("bridge_alive"))
                            else None
                        )
                        self._audit_log("estop", f"active={active} subs={subs} mode=ros2")
                        self._send_json(
                            {
                                "ok": True,
                                "editor_estop": active,
                                "sim_estop": active,
                                "subscribers": subs,
                                "bridge_confirmed": bool(bs_now.get("editor_estop")) == active if live_now.get("bridge_alive") else None,
                                "estop_wait_new_path": bool(bs_now.get("estop_wait_new_path")),
                                "warning": warn_msg,
                                "mode": "ros2",
                            }
                        )
                        return
                    self._audit_log("estop", f"active={active} mode=sim")
                    self._send_json({"ok": True, "editor_estop": active, "sim_estop": active, "mode": "sim"})
                    return

                self._send_json({"ok": False, "error": f"Unknown API: {parsed.path}"}, HTTPStatus.NOT_FOUND)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)

    class ReusableThreadingHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    server = ReusableThreadingHTTPServer((host, int(port)), EditorHandler)
    return server


def main():
    parser = argparse.ArgumentParser(
        description="Lynx M20 Pro Mode 3 Web Map Point & Route Editor (offline + online ROS 2)."
    )
    parser.add_argument("--pcd", default="", help="Path to prior .pcd point cloud map")
    parser.add_argument("--maps-dir", default="", help="Directory of .pcd maps for switching in UI")
    parser.add_argument("--routes-dir", default="", help="Directory for saving/loading Mode 3 route YAMLs")
    parser.add_argument("--route", default="", help="Optional initial route YAML to preload in editor")
    parser.add_argument("--stair-skeleton", default="", help="Optional stair centerline YAML for cross-floor A* goals")
    parser.add_argument("--body-height", type=float, default=0.50, help="Robot standing base_link height (m)")
    parser.add_argument("--frame-id", default="world", help="Global coordinate frame (default: world)")
    parser.add_argument("--odom", default="/lio/odom", help="Live odometry topic in online mode")
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8088, help="HTTP server port (default: 8088)")
    parser.add_argument("--offline", action="store_true", help="Force offline mode (no ROS 2 / rclpy)")
    parser.add_argument("--open-browser", action="store_true", help="Open local browser automatically (offline use)")

    try:
        from rclpy.utilities import remove_ros_args

        cli_args = remove_ros_args(args=sys.argv)[1:]
    except ImportError:
        cli_args = sys.argv[1:]

    args = parser.parse_args(cli_args)

    ros_bridge = None
    if not args.offline:
        try:
            ros_bridge = Ros2EditorBridge(
                frame_id=args.frame_id,
                odom_topic=args.odom,
                ros_argv=sys.argv,
            )
            print(f"[map_route_editor] Online ROS 2 bridge active (odom={args.odom}, pub=/initial_path)")
        except ImportError:
            print("[map_route_editor] rclpy not found; falling back to OFFLINE mode.")
            ros_bridge = None

    app_state = EditorAppState(
        pcd_path=args.pcd,
        maps_dir=args.maps_dir,
        routes_dir=args.routes_dir,
        body_height=args.body_height,
        frame_id=args.frame_id,
        initial_route_path=args.route,
        stair_skeleton_path=args.stair_skeleton,
        ros_bridge=ros_bridge,
    )

    server = create_http_server(app_state, host=args.host, port=args.port)
    display_host = "127.0.0.1" if args.host in ("0.0.0.0", "") else args.host
    mode_label = "ONLINE (ROS 2)" if ros_bridge is not None else "OFFLINE"
    print("========================================================================")
    print(f" M20 Pro Mode 3 Web 地图选点编辑器已启动 [{mode_label}]")
    print(f"   访问地址 : http://{display_host}:{args.port}  (GOS 机载访问: http://10.21.31.104:{args.port})")
    print(f"   当前地图 : {app_state.pcd_path or '(未指定，可在页面选择)'} ({len(app_state.points)} pts)")
    print(f"   路线目录 : {app_state.routes_dir}")
    print("========================================================================")

    if args.open_browser:
        webbrowser.open(f"http://{display_host}:{args.port}")

    import signal

    def _request_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    try:
        signal.signal(signal.SIGTERM, _request_shutdown)
        signal.signal(signal.SIGINT, _request_shutdown)
    except Exception:
        pass

    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        print("\n[map_route_editor] Shutting down...")
    finally:
        server.server_close()
        app_state.simulator.shutdown()
        if ros_bridge is not None:
            ros_bridge.shutdown()


if __name__ == "__main__":
    main()
