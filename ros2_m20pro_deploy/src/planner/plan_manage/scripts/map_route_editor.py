#!/usr/bin/env python3
"""山猫 M20 Pro Web 俯视地图选点编辑器（离线 + 机载在线双模式，适配 SCAN-Planner Mode 3）。

Interactive top-down PCD map point & route editor for SCAN-Planner Mode 3.

双模式运行 / Dual-Mode Operation:
  1. 离线模式（Windows / Linux / macOS 任意电脑，无需 ROS 2，仅需 Python 3 + NumPy）:
       python map_route_editor.py --pcd path/to/map.pcd --offline
     在浏览器打开 http://127.0.0.1:8088，即可分层浏览先验点云地图、鼠标点击或手输 (x, y)
     选点（自动反算地面高度 z 与离墙距离）、测试单点 2D A* / 跨层楼梯骨架路径规划、
     导入/导出与反向 Mode 3 标准 YAML 路线文件。
  2. 机载在线模式（GOS 10.21.31.104 ROS 2 Humble 容器内，零额外 pip 依赖）:
       ros2 run scan_planner map_route_editor.py --pcd /ws/data/maps/hall_stair_1f_2f.pcd
     电脑连上机器狗 WiFi 后浏览器打开 http://10.21.31.104:8088，除离线全部功能外，
     还可实时查看 /lio/odom 机器狗位姿、/planning/bspline 规划轨迹、/m20/bridge_status
     （RL 状态与 0x3003 楼梯步态确认），一键向 /initial_path 下发目标路径、
     下发 3D /initialpose 重定位初值，或点击红色急停按钮立刻归零 /NAV_CMD。
"""

import argparse
import heapq
import json
import math
import os
import struct
import sys
import threading
import time
import urllib.parse
import webbrowser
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
    auto_propose_stairwell_zones,
    build_inflation_design_summary,
    detect_floors_and_heights,
    find_active_stairwell_zone,
    normalize_stairwell_zone,
    plan_stairwell_3d_voxel_astar,
)
from validate_map import _dtype_char, parse_pcd_header  # noqa: E402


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


def _build_layers_from_floors(points, floors, story_heights):
    """根据已识别/用户调整的主楼层与层高列表生成前端切片列表（兼容旧版 floor_*/stair_*/all 格式）。"""
    layers = []
    for i, fl in enumerate(floors):
        zf = round(float(fl["z_floor"]), 3)
        layers.append(
            {
                "id": fl.get("id") or f"floor_{i + 1}",
                "floor_index": i + 1,
                "name": fl.get("name") or f"{i + 1}F (z={zf:+.2f}m)",
                "z_min": round(float(fl.get("z_min", zf - 0.35)), 2),
                "z_max": round(float(fl.get("z_max", zf + 1.55)), 2),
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
        z_ground = float(flat_lock_z)
    elif point_count > 0:
        # P15 分位稳健命中地面/台阶踏面，同时过滤少量地面下方离群点与墙体高点
        z_ground = float(np.percentile(local_z, 15))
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


def build_2d_occupancy_grid(
    points,
    z_floor,
    resolution=0.10,
    inflate_radius=0.35,
    obs_z_lo=0.30,
    obs_z_hi=1.35,
    ground_z_lo=-0.35,
    ground_z_hi=0.22,
    padding_m=1.0,
    structural_only=False,
):
    """基于指定楼层高度构建 2D 占据膨胀栅格，用于单点目标的避墙 2D A* 路由。

    当 `structural_only=True` 且室内地图存在高墙（>1.75m）时，仅将延伸至 1.75~2.35m 的
    建筑实体墙柱作为硬障碍膨胀，自动滤除建图时机器狗机身自反射与遥控操作员跟随残影。
    """
    if points is None or len(points) == 0:
        return None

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

    obs_mask = (sub[:, 2] >= z_floor + obs_z_lo) & (sub[:, 2] <= z_floor + obs_z_hi)
    obs_pts = sub[obs_mask]
    gnd_mask = (sub[:, 2] >= z_floor + ground_z_lo) & (sub[:, 2] <= z_floor + ground_z_hi)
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
            hi_mask = (sub[:, 2] >= z_floor + 1.80) & (sub[:, 2] <= z_floor + 2.02)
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
            obstacle = obs_cnt >= 1

    inf_cells = max(1, int(math.ceil(inflate_radius / resolution)))
    inflated = _dilate_binary_grid(obstacle, inf_cells)

    # 仅允许在有先验地面点云支撑的区域内通行（桥接 <=0.30m 稀疏扫描缝隙），
    # 彻底防止 A* 绕到地图外空白区或楼梯井悬空区！
    if len(gnd_pts) > 0:
        ground = np.zeros((height, width), dtype=bool)
        ggx = np.clip(((gnd_pts[:, 0] - x_min) / resolution).astype(np.int32), 0, width - 1)
        ggy = np.clip(((gnd_pts[:, 1] - y_min) / resolution).astype(np.int32), 0, height - 1)
        ground[ggy, ggx] = True
        gnd_bridge_cells = max(2, int(math.ceil(0.30 / resolution)))
        traversable_floor = _dilate_binary_grid(ground, gnd_bridge_cells)
        blocked = inflated | (~traversable_floor)
    else:
        blocked = inflated

    # 靠墙缓冲带：A* 优先走走廊/门口中心，尽量不贴墙
    near_wall = _dilate_binary_grid(blocked, max(1, int(math.ceil(0.35 / resolution))))

    return {
        "x_min": x_min,
        "y_min": y_min,
        "resolution": resolution,
        "width": width,
        "height": height,
        "obstacle": obstacle,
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


def _nearest_free_cell(grid, gx, gy, max_radius_cells=5):
    """若起/终点刚好擦到膨胀边缘，在极小半径内寻找最近自由格。"""
    w, h = grid["width"], grid["height"]
    inflated = grid["inflated"]
    if 0 <= gx < w and 0 <= gy < h and not inflated[gy, gx]:
        return (gx, gy)
    best = None
    best_d2 = 1e18
    for r in range(1, max_radius_cells + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                nx, ny = gx + dx, gy + dy
                if 0 <= nx < w and 0 <= ny < h and not inflated[ny, nx]:
                    d2 = dx * dx + dy * dy
                    if d2 < best_d2:
                        best_d2 = d2
                        best = (nx, ny)
        if best is not None:
            return best
    return None


def _line_of_sight_free(inflated, p0, p1):
    """Bresenham 视线检测：判断两栅格点连线是否完全不穿过障碍膨胀区。"""
    x0, y0 = p0
    x1, y1 = p1
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    while True:
        if inflated[y0, x0]:
            return False
        if x0 == x1 and y0 == y1:
            return True
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def resample_polyline_2d(pts, spacing=1.0):
    """将 2D 折线按目标间距均匀重采样，保留全部拐点与起终点（兼容 Mode 3 >=0.5m 抽稀规则）。"""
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


def plan_2d_astar_path(grid, start_xy, goal_xy, spacing=1.0, max_expansions=150000):
    """在 2D 膨胀占据栅格上执行 8 邻域 A* + 视线拉直 + 均匀重采样。"""
    if grid is None:
        return None, "2D 栅格为空"

    w, h = grid["width"], grid["height"]
    inflated = grid["inflated"]
    near_wall = grid["near_wall"]

    s_raw = _world_to_grid(grid, start_xy[0], start_xy[1])
    g_raw = _world_to_grid(grid, goal_xy[0], goal_xy[1])
    snap_cells = max(3, int(math.ceil(0.45 / grid["resolution"])))
    start_cell = _nearest_free_cell(grid, s_raw[0], s_raw[1], max_radius_cells=snap_cells)
    goal_cell = _nearest_free_cell(grid, g_raw[0], g_raw[1], max_radius_cells=snap_cells)
    if start_cell is None:
        return None, "起点处于墙体/障碍物内部或地图范围之外"
    if goal_cell is None:
        return None, "目标点处于墙体/障碍物内部或地图范围之外"

    if start_cell == goal_cell:
        return [tuple(start_xy), tuple(goal_xy)], None

    # 若起终点间直线无遮挡，直接快速返回平滑重采样直线
    if _line_of_sight_free(inflated, start_cell, goal_cell):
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
    simplified = [cells[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        far = len(cells) - 1
        while far > anchor + 1 and not _line_of_sight_free(inflated, cells[anchor], cells[far]):
            far -= 1
        simplified.append(cells[far])
        anchor = far

    world_pts = [_grid_to_world(grid, gx, gy) for gx, gy in simplified]
    world_pts[0] = (float(start_xy[0]), float(start_xy[1]))
    world_pts[-1] = (float(goal_xy[0]), float(goal_xy[1]))
    return resample_polyline_2d(world_pts, spacing=spacing), None


def validate_waypoints_list(
    waypoints,
    frame_id="world",
    max_spacing_m=2.5,
    max_slope_deg=32.0,
    pcd_points=None,
    min_clearance=0.35,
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
        if d < 0.5 and i < len(pts) - 1:
            warnings.append(f"段 {i}→{i + 1} 间距 {d:.2f}m < 0.50m（规划器将自动抽稀中间点）")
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
                flat_lock_z=pz,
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


def _deduplicate_3d_waypoints(pts, min_dist=0.35):
    """合并拼接处距离过近的重复点（严格保留首尾点）。"""
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    for pt in pts[1:-1]:
        if math.dist(out[-1], pt) >= min_dist:
            out.append(pt)
    if math.dist(out[-1], pts[-1]) < 0.15 and len(out) > 1:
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
    inflate_radius=0.35,
    waypoint_spacing=1.0,
    flat_lock_goal_z=None,
    use_astar=True,
    ref_height=DEFAULT_REF_HEIGHT_M,
    allow_doorway_fallback=False,
):
    """单点选目标 (x, y) -> 自动生成 Mode 3 连续 3D 地面路线。

    支持三种场景：
      1. 同楼层目标：平层 2D 膨胀占据栅格 A* 避墙规划；
      2. 多楼层目标（已配置 stairwell_zones + 各层楼梯口 stair1/stair2...）：
         平台内自动 2D A*，进入楼梯间坐标框自动调用 3D 体素膨胀 A*（离地 ref_height=0.50 m 居中无碰），
         支持任意 N 层连续上下楼（如 1F→2F、2F→1F、1F→3F、3F→1F）；
      3. 兼容旧版单段 `stair_skeleton` 跨层骨架拼接。
    """
    sx, sy, sz = float(start_ground[0]), float(start_ground[1]), float(start_ground[2])
    gx, gy = float(goal_xy[0]), float(goal_xy[1])

    goal_probe = estimate_ground_z_and_clearance(
        points,
        gx,
        gy,
        z_min=goal_z_min,
        z_max=goal_z_max,
        z_hint=sz,
        flat_lock_z=flat_lock_goal_z,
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

    def _route_planar_segment(p_start, p_end, z_level, lock_flat):
        if math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1]) < 0.20:
            return [
                (round(float(p_start[0]), 4), round(float(p_start[1]), 4), round(float(p_start[2]), 4)),
                (round(float(p_end[0]), 4), round(float(p_end[1]), 4), round(float(p_end[2]), 4)),
            ], None
        if use_astar and points is not None and len(points) > 0:
            grid = build_2d_occupancy_grid(
                points, z_floor=z_level, resolution=resolution, inflate_radius=inflate_radius, structural_only=False
            )
            xy_path, err = plan_2d_astar_path(
                grid, (p_start[0], p_start[1]), (p_end[0], p_end[1]), spacing=waypoint_spacing
            )
            if err is not None:
                # 回退 1：结构实墙（滤除建图时操作员/机身残影），保持 M20 硬膨胀 0.30 m
                grid_struct = build_2d_occupancy_grid(
                    points,
                    z_floor=z_level,
                    resolution=resolution,
                    inflate_radius=min(inflate_radius, 0.30),
                    structural_only=True,
                )
                xy_path, err = plan_2d_astar_path(
                    grid_struct, (p_start[0], p_start[1]), (p_end[0], p_end[1]), spacing=waypoint_spacing
                )
            if err is not None:
                # 回退 2：窄防火门洞通道（按 M20 正常站立半宽 0.215 m -> 0.20 m 膨胀放行半开防火门）
                grid_door = build_2d_occupancy_grid(
                    points,
                    z_floor=z_level,
                    resolution=resolution,
                    inflate_radius=0.20,
                    structural_only=True,
                )
                xy_path, err = plan_2d_astar_path(
                    grid_door, (p_start[0], p_start[1]), (p_end[0], p_end[1]), spacing=waypoint_spacing
                )
            if err is not None:
                if allow_doorway_fallback:
                    xy_path = resample_polyline_2d(
                        [(p_start[0], p_start[1]), (p_end[0], p_end[1])], spacing=waypoint_spacing
                    )
                    doorway_fallback_notes.append(
                        f"平层段 ({p_start[0]:.1f},{p_start[1]:.1f})→({p_end[0]:.1f},{p_end[1]:.1f}) "
                        f"触发穿门洞直连回退（旧图防火门半关/障碍阻隔 2D A*）"
                    )
                else:
                    return None, err
        else:
            xy_path = resample_polyline_2d(
                [(p_start[0], p_start[1]), (p_end[0], p_end[1])], spacing=waypoint_spacing
            )

        out_3d = []
        n = max(1, len(xy_path) - 1)
        for idx, (wx, wy) in enumerate(xy_path):
            if idx == 0:
                wz = p_start[2]
            elif idx == len(xy_path) - 1:
                wz = p_end[2]
            elif lock_flat:
                wz = z_level
            else:
                interp_z = p_start[2] + (p_end[2] - p_start[2]) * (idx / float(n))
                pr = estimate_ground_z_and_clearance(
                    points, wx, wy, z_min=interp_z - 0.45, z_max=interp_z + 0.90, z_hint=interp_z
                )
                wz = pr["z"] if pr["point_count"] > 0 else interp_z
            out_3d.append((round(float(wx), 4), round(float(wy), 4), round(float(wz), 4)))
        return out_3d, None

    # 情形 1：同楼层目标（直接在该层做 2D 避墙 A*）
    if abs(dz) < floor_z_threshold:
        lock_flat = flat_lock_goal_z is not None or abs(dz) < 0.18
        z_floor_mid = float(flat_lock_goal_z) if flat_lock_goal_z is not None else 0.5 * (sz + gz)
        seg, err = _route_planar_segment((sx, sy, sz), (gx, gy, gz), z_floor_mid, lock_flat)
        if err is not None:
            return {"ok": False, "error": err, "goal_probe": goal_probe}
        waypoints = _deduplicate_3d_waypoints(seg, min_dist=0.35)
        com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
        report = validate_waypoints_list(waypoints, pcd_points=points)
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
            report = validate_waypoints_list(waypoints, pcd_points=points)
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
    report = validate_waypoints_list(waypoints, pcd_points=points)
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
    inflate_radius=0.35,
    waypoint_spacing=1.0,
    use_astar=True,
    ref_height=DEFAULT_REF_HEIGHT_M,
    allow_doorway_fallback=True,
):
    """联通用户在多个楼层分别选取的路径（如 flr1 路径 + flr3 路径），楼层间自动穿楼梯间 3D 体素 A*。

    参数:
      floor_paths: [{"floor_id": "floor_1", "points": [[x,y,z], ...]}, ...]（按行走先后顺序）
    """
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
        norm_pts = [(round(p[0], 4), round(p[1], 4), round(zf, 4)) for p in raw_pts]
        ordered_legs.append({"floor_id": fid, "floor_idx": f_idx, "z_floor": zf, "points": norm_pts})

    total_clicks = sum(len(l["points"]) for l in ordered_legs)
    if total_clicks < 2:
        return {"ok": False, "error": "请至少在不同楼层或同一楼层选取 2 个路径点"}

    zone_by_pair = {}
    for z in stairwell_zones or []:
        zone_by_pair[(z.get("from_floor"), z.get("to_floor"))] = z

    doorway_notes = []

    def _planar_leg(p_a, p_b, z_level, label):
        if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) < 0.20:
            return [p_a, p_b], None
        if use_astar and points is not None and len(points) > 0:
            grid = build_2d_occupancy_grid(
                points, z_floor=z_level, resolution=resolution, inflate_radius=inflate_radius, structural_only=False
            )
            xy_path, err = plan_2d_astar_path(grid, (p_a[0], p_a[1]), (p_b[0], p_b[1]), spacing=waypoint_spacing)
            if err is not None:
                grid_s = build_2d_occupancy_grid(
                    points,
                    z_floor=z_level,
                    resolution=resolution,
                    inflate_radius=min(inflate_radius, 0.30),
                    structural_only=True,
                )
                xy_path, err = plan_2d_astar_path(grid_s, (p_a[0], p_a[1]), (p_b[0], p_b[1]), spacing=waypoint_spacing)
            if err is not None:
                grid_d = build_2d_occupancy_grid(
                    points,
                    z_floor=z_level,
                    resolution=resolution,
                    inflate_radius=0.20,
                    structural_only=True,
                )
                xy_path, err = plan_2d_astar_path(grid_d, (p_a[0], p_a[1]), (p_b[0], p_b[1]), spacing=waypoint_spacing)
            if err is not None:
                if allow_doorway_fallback:
                    xy_path = resample_polyline_2d(
                        [(p_a[0], p_a[1]), (p_b[0], p_b[1])], spacing=waypoint_spacing
                    )
                    doorway_notes.append(f"{label} 触发穿门洞直连回退（旧图防火门半关/障碍阻隔 2D A*）")
                else:
                    return None, f"{label} 2D A* 规划失败: {err}"
        else:
            xy_path = resample_polyline_2d([(p_a[0], p_a[1]), (p_b[0], p_b[1])], spacing=waypoint_spacing)

        return [(round(float(wx), 4), round(float(wy), 4), round(float(z_level), 4)) for wx, wy in xy_path], None

    combined = []
    segments = []
    stairwell_metrics = []

    for leg_i, leg in enumerate(ordered_legs):
        pts_f = leg["points"]
        zf = leg["z_floor"]
        fid = leg["floor_id"]
        fl_label = f"{leg['floor_idx'] + 1}F"

        # 1) 本楼层内依次连接用户点击的平层路径点
        if len(pts_f) == 1:
            combined.append(pts_f[0])
            segments.append({"kind": "flat_floor", "floor": fid, "count": 1})
        else:
            for k in range(len(pts_f) - 1):
                seg_f, err_f = _planar_leg(pts_f[k], pts_f[k + 1], zf, f"{fl_label} 平层段#{k + 1}")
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
                seg_join, err_j = _planar_leg(cur_pt, next_start, zf, f"{fl_label} 拼接段")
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

                    seg_to_stair, err_s = _planar_leg(
                        cur_pt, portal_in, cur_fz, f"{fi + 1}F→stair{fi + 1}"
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
                            }
                        stair_pts = [tuple(float(v) for v in p[:3]) for p in s_res["ground_waypoints"]]
                        stairwell_metrics.append({"zone_id": zone["id"], "cached": False, **s_res["metrics"]})

                    combined.extend(stair_pts)
                    segments.append({"kind": "stairwell_auto_3d", "zone_id": zone["id"], "count": len(stair_pts)})
                    cur_pt = portal_out

                # 到达目标楼层楼梯出口 -> 连接到该楼层用户路径起点
                seg_exit, err_e = _planar_leg(
                    cur_pt, next_start, next_leg["z_floor"], f"stair{idx_g + 1}→{idx_g + 1}F 路径"
                )
                if err_e is not None:
                    return {"ok": False, "error": err_e}
                combined.extend(seg_exit)
                segments.append({"kind": "flat_floor", "floor": next_leg["floor_id"], "count": len(seg_exit)})

    waypoints = _deduplicate_3d_waypoints(combined, min_dist=0.38)
    com_waypoints = [[p[0], p[1], round(p[2] + float(ref_height), 4)] for p in waypoints]
    report = validate_waypoints_list(waypoints, pcd_points=points)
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


def extract_slice_payload(points, z_min, z_max, z_floor=None, max_points=35000):
    """提取指定 Z 切片的俯视点云，区分地面点与墙体障碍点供浏览器高速 Canvas 渲染。"""
    if points is None or len(points) == 0:
        return {
            "ground_xy": [],
            "obs_xy": [],
            "bounds": {"x_min": -5.0, "x_max": 5.0, "y_min": -5.0, "y_max": 5.0, "z_min": z_min, "z_max": z_max},
            "total_in_slice": 0,
            "rendered_points": 0,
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
        }

    if total > max_points:
        stride = max(1, total // max_points)
        sub = sub[::stride]

    if z_floor is None:
        z_floor = float(np.percentile(sub[:, 2], 12))

    # 在当前切片高度内，距地 [0.25, 1.35] m 标为清晰墙体/栏杆障碍，其余标为地面/结构参考
    is_obs = (sub[:, 2] >= z_floor + 0.25) & (sub[:, 2] <= z_floor + 1.35)
    obs_pts = sub[is_obs]
    gnd_pts = sub[~is_obs]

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
        "rendered_points": int(len(sub)),
    }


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
        ros_argv=None,
    ):
        import rclpy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry, Path
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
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
        self._latest_bridge_status = None
        self._latest_bridge_mono = 0.0
        self._latest_bspline_pts = []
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
        self._estop_pub = self._node.create_publisher(Bool, editor_estop_topic, rel_qos)

        self._odom_sub = self._node.create_subscription(
            Odometry, odom_topic, self._on_odom, qos_profile_sensor_data
        )
        self._status_sub = self._node.create_subscription(
            String, bridge_status_topic, self._on_bridge_status, 10
        )
        if Bspline is not None:
            self._bspline_sub = self._node.create_subscription(
                Bspline, bspline_topic, self._on_bspline, 10
            )

        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()

    def _spin_loop(self):
        while self._running and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.05)
            except Exception:
                break

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        with self._lock:
            self._latest_odom = {
                "x": round(float(p.x), 4),
                "y": round(float(p.y), 4),
                "z": round(float(p.z), 4),
                "yaw": round(float(yaw), 4),
                "frame_id": msg.header.frame_id or self.frame_id,
            }
            self._latest_odom_mono = time.monotonic()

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

    def get_live_state(self):
        now = time.monotonic()
        with self._lock:
            odom_age = round(now - self._latest_odom_mono, 2) if self._latest_odom else None
            status_age = round(now - self._latest_bridge_mono, 2) if self._latest_bridge_status else None
            return {
                "robot_pose": self._latest_odom,
                "odom_age_sec": odom_age,
                "odom_alive": odom_age is not None and odom_age < 2.0,
                "bridge_status": self._latest_bridge_status,
                "bridge_age_sec": status_age,
                "bspline_pts": list(self._latest_bspline_pts),
                "editor_estop": self._editor_estop,
                "planner_subscribers": int(self._path_pub.get_subscription_count()),
            }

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
        self._path_pub.publish(msg)
        return int(self._path_pub.get_subscription_count())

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

    def publish_estop(self, active):
        flag = bool(active)
        with self._lock:
            self._editor_estop = flag
        msg = self._Bool()
        msg.data = flag
        self._estop_pub.publish(msg)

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
        body_height=0.45,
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

        self.pcd_path = ""
        self.points = np.zeros((0, 3), dtype=np.float32)
        self.floors = []
        self.story_heights = []
        self.landings = []
        self.stairwell_zones = []
        self.layers = []
        self.stair_skeleton = []
        self.initial_waypoints = []
        self.inflation_design = build_inflation_design_summary()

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

    def _zones_sidecar_path(self, pcd_path=None):
        p = pcd_path or self.pcd_path
        if not p:
            return ""
        stem = os.path.splitext(os.path.basename(p))[0]
        return os.path.join(self.routes_dir, f"{stem}.stairwell_zones.json")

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
        sidecar = self._zones_sidecar_path(abs_path)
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

        layers = _build_layers_from_floors(pts, floors, story_heights)
        with self.lock:
            self.pcd_path = abs_path
            self.points = pts
            self.floors = floors
            self.story_heights = story_heights
            self.landings = landings
            self.stairwell_zones = zones
            self.layers = layers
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
                }
            )
        if not cleaned:
            raise ValueError("至少需要保留 1 个楼层平台")
        cleaned.sort(key=lambda f: f["z_floor"])

        new_floors = []
        for i, fl in enumerate(cleaned):
            zf = fl["z_floor"]
            new_floors.append(
                {
                    "id": f"floor_{i + 1}",
                    "floor_index": i + 1,
                    "name": f"{i + 1}F (z={zf:+.2f}m)",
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
            new_stories.append(
                {
                    "id": f"stair_{i + 1}_{i + 2}",
                    "from_floor": new_floors[i]["id"],
                    "to_floor": new_floors[i + 1]["id"],
                    "from_index": i + 1,
                    "to_index": i + 2,
                    "label": f"{i + 1}F→{i + 2}F",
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


def create_http_server(app_state, host="0.0.0.0", port=8088, html_path=None):
    html_file = html_path or _locate_html_path()

    class EditorHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            # 静默常规高频轮询日志，保持终端清爽
            if args and "/api/state" in str(args[0]):
                return
            sys.stderr.write(f"[map_route_editor] {fmt % args}\n")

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
                        "routes_dir": app_state.routes_dir,
                        "available_maps": app_state.list_files(app_state.maps_dir, ".pcd"),
                        "available_routes": app_state.list_files(app_state.routes_dir, ".yaml"),
                        "stair_skeleton": app_state.stair_skeleton,
                        "initial_waypoints": app_state.initial_waypoints,
                        "live": live_enriched,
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
                    payload = extract_slice_payload(app_state.points, z_min, z_max, z_floor=z_floor)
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
                if parsed.path == "/api/probe_point":
                    with app_state.lock:
                        pts = app_state.points
                    res = estimate_ground_z_and_clearance(
                        pts,
                        x=float(body["x"]),
                        y=float(body["y"]),
                        z_min=float(body.get("z_min", -1.0)),
                        z_max=float(body.get("z_max", 5.0)),
                        z_hint=body.get("z_hint"),
                        flat_lock_z=body.get("flat_lock_z"),
                    )
                    self._send_json({"ok": True, **res})
                    return

                if parsed.path == "/api/plan_goal":
                    with app_state.lock:
                        pts = app_state.points
                        skel = list(app_state.stair_skeleton)
                        floors = list(app_state.floors)
                        zones = list(app_state.stairwell_zones)
                        bh = app_state.body_height

                    start_xyz = body.get("start_xyz")
                    if start_xyz is None and app_state.ros_bridge is not None:
                        live = app_state.ros_bridge.get_live_state()
                        rp = live.get("robot_pose")
                        if rp is not None:
                            start_xyz = [rp["x"], rp["y"], rp["z"] - bh]
                    if start_xyz is None:
                        start_xyz = [0.0, 0.0, float(body.get("default_floor_z", -bh))]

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
                        use_astar=bool(body.get("use_astar", True)),
                        ref_height=float(body.get("ref_height", DEFAULT_REF_HEIGHT_M)),
                        allow_doorway_fallback=bool(body.get("allow_doorway_fallback", False)),
                    )
                    self._send_json(res)
                    return

                if parsed.path == "/api/connect_floor_paths":
                    with app_state.lock:
                        pts = app_state.points
                        floors = list(app_state.floors)
                        zones = list(app_state.stairwell_zones)
                    res = plan_multifloor_connected_route(
                        pts,
                        floor_paths=body.get("floor_paths", []),
                        floors=floors,
                        stairwell_zones=zones,
                        use_astar=bool(body.get("use_astar", True)),
                        ref_height=float(body.get("ref_height", DEFAULT_REF_HEIGHT_M)),
                        allow_doorway_fallback=bool(body.get("allow_doorway_fallback", True)),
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
                        self._send_json(res, HTTPStatus.OK)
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
                    report = validate_waypoints_list(
                        body.get("waypoints", []), frame_id=app_state.frame_id, pcd_points=pts
                    )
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
                    report = validate_waypoints_list(
                        parsed_route["waypoints"], frame_id=parsed_route["frame_id"], pcd_points=pts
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

                if parsed.path == "/api/load_pcd":
                    raw_name = body.get("filename", "")
                    cand = raw_name if os.path.isabs(raw_name) and os.path.isfile(raw_name) else app_state.resolve_safe_path(app_state.maps_dir, raw_name, ".pcd")
                    info = app_state.load_pcd(cand)
                    self._send_json({"ok": True, **info})
                    return

                if parsed.path == "/api/publish_path":
                    if app_state.ros_bridge is None:
                        self._send_json(
                            {"ok": False, "error": "当前为离线模式，无法直接向 ROS 2 下发；请先保存 YAML 后传至 GOS"},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    wps = [tuple(float(v) for v in p[:3]) for p in body.get("waypoints", [])]
                    with app_state.lock:
                        pts = app_state.points
                    report = validate_waypoints_list(wps, frame_id=app_state.frame_id, pcd_points=pts)
                    if not report["passed"]:
                        self._send_json(
                            {"ok": False, "error": "路线校验未通过: " + "; ".join(report["errors"]), "validation": report},
                            HTTPStatus.BAD_REQUEST,
                        )
                        return
                    app_state._sync_zones_to_ros()
                    subs = app_state.ros_bridge.publish_path(wps, frame_id=app_state.frame_id)
                    self._send_json({"ok": True, "published_points": len(wps), "subscribers": subs, "validation": report})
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
                    app_state.ros_bridge.publish_initialpose(x, y, z, yaw=yaw, frame_id=app_state.frame_id)
                    self._send_json({"ok": True, "pose": {"x": x, "y": y, "z": round(z, 3), "yaw": round(yaw, 3)}})
                    return

                if parsed.path == "/api/estop":
                    if app_state.ros_bridge is None:
                        self._send_json({"ok": False, "error": "离线模式无急停话题"}, HTTPStatus.BAD_REQUEST)
                        return
                    active = bool(body.get("active", True))
                    app_state.ros_bridge.publish_estop(active)
                    self._send_json({"ok": True, "editor_estop": active})
                    return

                self._send_json({"ok": False, "error": f"Unknown API: {parsed.path}"}, HTTPStatus.NOT_FOUND)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)

    server = ThreadingHTTPServer((host, int(port)), EditorHandler)
    server.daemon_threads = True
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
    parser.add_argument("--body-height", type=float, default=0.45, help="Robot standing base_link height (m)")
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

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[map_route_editor] Shutting down...")
    finally:
        server.server_close()
        if ros_bridge is not None:
            ros_bridge.shutdown()


if __name__ == "__main__":
    main()
