#!/usr/bin/env python3
"""
山猫 M20 Pro 火源接管、1.2m 灭火抵近、灭火协同与按原路返航状态机 (运行于 GOS :8088 后端)

完整流程：
  1. 巡检期间实时记录用户标注航点 WP1..WPN 的已通过进度 (highest_visited_idx)。
  2. 收到火源告警（支持 Orin UDP :9100 `m20_orin_fire_pose/v2` / HTTP `/api/fire/alert` / ROS 2 `/m20/fire_alert`）：
     - 立即中止剩余巡检航点（不再去 WP5..WPN），锁定原路返航序列 `WP4 -> WP3 -> WP2 -> WP1`；
     - 将 `base_link` 或 `world` 火源坐标转换到地图系 `world`，计算火源前 `1.2 m` 灭火抵近点；
     - 规划无碰撞避障路径直接下发 `/initial_path`，状态切入 `APPROACHING_FIRE`（触发地图火苗 + 8090 红色闪烁报警）。
  3. 抵达火源前 `1.2 m` 后切入 `ARRIVED_FIRE`：
     - 保持静止不计时（交由灭火进程固定姿态喷射），异步回调 Orin `POST http://10.21.31.50:8095/api/fire/gos_arrived`
       并发布 ROS 2 `/m20/fire_mission_state`。
  4. 收到灭火完成信号（`/api/fire/extinguish_done` / UDP / ROS 2）切入 `EXTINGUISHED_WAIT_RETURN`，
     继续原地等待，**直到人工点击「返航」按钮**（`POST /api/fire/return`）。
  5. 人工点击返航后：
     - 触发 M20 原厂头尾切换指令（通过 `/m20/head_tail_flip` 交由 `twist_to_nav_cmd_bridge.py` 执行）；
     - 规划从当前灭火位置经 `WP4 -> ... -> WP1` 的无碰撞返航路径并下发 `/initial_path`，切入 `RETURNING`。
  6. 抵达 `WP1` 后切入 `RETURNED`，自动解除红色闪烁报警。
"""

import json
import math
import os
import socket
import threading
import time
import urllib.request


class FireMissionManager:
    def __init__(
        self,
        get_live_state_fn,
        plan_and_publish_fn,
        stop_nav_fn=None,
        publish_fire_hold_fn=None,
        publish_reverse_return_fn=None,
        publish_mission_state_fn=None,
        publish_fire_pose_fn=None,
        publish_head_tail_flip_fn=None,
        publish_initialpose_fn=None,
        publish_yaw_align_fn=None,
        get_dock_pose_fn=None,
        on_returned_to_dock_fn=None,
        is_manual_override_fn=None,
        udp_port=9100,
        standoff_m=1.8,
        coarse_standoff_m=3.0,
        coarse_lock_sec=2.0,
        refocus_hold_sec=2.0,
        lock_settle_sec=0.5,
        lock_max_wait_sec=4.5,
        hard_stop_cam_m=1.85,
        cam_edge_margin_px=40.0,
        orin_arrived_url="http://10.21.31.50:8095/api/fire/gos_arrived",
        log_fn=None,
    ):
        self._get_live_state = get_live_state_fn
        self._plan_and_publish = plan_and_publish_fn
        self._stop_nav = stop_nav_fn
        self._publish_fire_hold = publish_fire_hold_fn
        self._publish_reverse_return = publish_reverse_return_fn
        self._publish_mission_state = publish_mission_state_fn
        self._publish_fire_pose = publish_fire_pose_fn
        self._publish_head_tail_flip = publish_head_tail_flip_fn
        self._publish_initialpose = publish_initialpose_fn
        self._publish_yaw_align = publish_yaw_align_fn
        self._get_dock_pose = get_dock_pose_fn or (lambda: {"x": 8.505, "y": -4.176, "z": 0.199, "yaw": 1.2531})
        self._on_returned_to_dock = on_returned_to_dock_fn
        self._is_manual_override = is_manual_override_fn or (lambda: False)
        self._log = log_fn or (lambda msg: print(f"[fire_mission] {msg}", flush=True))

        self.udp_port = int(os.environ.get("M20_FIRE_UDP_PORT", str(udp_port)))
        self.standoff_m = float(os.environ.get("M20_FIRE_STANDOFF_M", str(standoff_m)))
        self.coarse_standoff_m = float(os.environ.get("M20_FIRE_COARSE_STANDOFF_M", str(coarse_standoff_m)))
        self.coarse_lock_sec = float(os.environ.get("M20_FIRE_COARSE_LOCK_SEC", str(coarse_lock_sec)))
        self.refocus_hold_sec = float(os.environ.get("M20_FIRE_REFOCUS_SEC", str(refocus_hold_sec)))
        self.lock_settle_sec = float(os.environ.get("M20_FIRE_LOCK_SETTLE_SEC", str(lock_settle_sec)))
        self.lock_max_wait_sec = float(os.environ.get("M20_FIRE_LOCK_MAX_WAIT_SEC", str(lock_max_wait_sec)))
        self.hard_stop_cam_m = float(os.environ.get("M20_FIRE_HARD_STOP_M", str(hard_stop_cam_m)))
        self.cam_edge_margin_px = float(os.environ.get("M20_FIRE_CAM_EDGE_PX", str(cam_edge_margin_px)))
        self.orin_arrived_url = os.environ.get("M20_ORIN_ARRIVED_URL", orin_arrived_url)
        self.head_tail_flip_channel = os.environ.get("M20_HEAD_TAIL_CHANNEL", "reverse_return")
        self.head_tail_flip_code = int(os.environ.get("M20_HEAD_TAIL_CODE", "0"), 0)
        self.head_tail_wait_sec = float(os.environ.get("M20_HEAD_TAIL_WAIT_SEC", "1.5"))

        self._lock = threading.Lock()
        self.state = "IDLE"  # IDLE | PATROL_CLOSING | TURNING_TO_FIRE | COARSE_LOCKING | APPROACHING_FIRE | REFOCUSING | ARRIVED_FIRE | EXTINGUISHED_WAIT_RETURN | RETURNING | RETURNED
        self._closing_is_cam_stream = True
        self._closing_last_cam_ts = 0.0
        self._closing_edge_streak = 0
        self.edge_turn_world = None   # {"x": float, "y": float, "z": float, "yaw": float} 沿原路径行至相机边缘的转向点
        self._turn_cancel_evt = threading.Event()
        self.approach_phase = "final"  # "coarse" (粗定位后抵近 2.5m) | "final" (精定位后抵近 1.2m)
        self.lock_stage = "none"       # "none" | "coarse" | "fine"
        self._lock_start_ts = 0.0
        self._refocus_start_ts = 0.0
        self._refocus_samples = []     # [(fx, fy, fz), ...] 静止粗/精定位期间采集的火源世界坐标样本
        self.coarse_fire_world = None
        self.fine_fire_world = None
        self.message = "待机监控中"
        self.fire_world = None        # {"x": float, "y": float, "z": float}
        self.standoff_world = None    # {"x": float, "y": float, "z": float, "yaw": float}
        # 抵达灭火点时记录的干净锚定位姿（用于侧身灭火后若仍发生漂移/丢定位时自动重定位恢复）
        self.fire_anchor_pose = None  # {"x": float, "y": float, "z": float, "yaw": float, "aim_yaw": float, "ts": float}
        self.confidence = 0.0
        self.max_temp_c = None
        self.source = ""
        self.detected_ts = 0.0
        self.arrived_ts = 0.0
        self.extinguished_ts = 0.0
        self.return_started_ts = 0.0
        self.orin_notified = False
        self.orin_notify_msg = ""
        self.head_tail_flipped = False

        # 巡检航点与已通过记录（WP1..WPN）
        self.patrol_waypoints = []      # [[x, y, z], ...] 用户标注的原始航点 WP1..WPN
        self.patrol_start_pose = None   # [x, y, z] 巡检出发点（用于尚未过 WP1 时兜底）
        self.patrol_dense = []          # [[x, y, z], ...] 下发的稠密折线
        self.patrol_cum_s = []
        self.patrol_wp_s = []
        self._patrol_progress_s = 0.0
        self.highest_visited_idx = -1   # 0-based: 3 表示已过 WP1..WP4
        self.return_waypoints = []      # [[x, y, z], ...] 锁定后的返航航点 WP4..WP1
        self.active_fire_path = []      # [[x, y, z], ...] 当前抵近/返航路径预览

        # UDP 连续帧防抖（5Hz 流连续 2 帧确认触发）与近距硬刹防抖（防单帧双目跳变误刹）
        self._udp_streak = 0
        self._udp_last_rx = 0.0
        self._hard_stop_streak = 0
        self._arrived_far_samples = []
        self._far_unlock_count = 0
        self._approach_retry_count = 0
        self._return_retry_count = 0
        self._manual_paused_return = False
        # 火警布防开关：启动待机/解除火警/点击「屁股变头返航」后均保持屏蔽，直至人工点击「开始执行」才重新布防！
        self.fire_detection_armed = False
        self._last_publish_ts = 0.0
        self._last_state_broadcast_ts = 0.0
        self._stop_evt = threading.Event()
        self._sock = None

        self._start_threads()

    def _start_threads(self):
        threading.Thread(target=self._udp_loop, name="fire_udp_rx", daemon=True).start()
        threading.Thread(target=self._tick_loop, name="fire_mission_tick", daemon=True).start()

    def shutdown(self):
        self._stop_evt.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass

    # ------------------------------------------------------------------
    # 巡检航点记录与进度跟踪 (WP1..WP4 vs WP5..WP7)
    # ------------------------------------------------------------------
    def _build_arc(self, pts):
        cum = [0.0]
        for i in range(1, len(pts)):
            cum.append(cum[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
        return cum

    def _project_arc(self, x, y, pts, cum):
        if len(pts) < 2:
            return 0.0
        best_d2 = float("inf")
        best_s = 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i][0], pts[i][1]
            dx, dy = pts[i + 1][0] - ax, pts[i + 1][1] - ay
            l2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2)) if l2 > 1e-8 else 0.0
            qx, qy = ax + t * dx, ay + t * dy
            d2 = (x - qx) ** 2 + (y - qy) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_s = cum[i] + t * math.sqrt(l2)
        return best_s

    def record_patrol(self, patrol_waypoints, dense_waypoints, start_pose=None, rearm_fire=True):
        """用户点击开始执行正常巡检路线时记录 WP1..WPN，恢复车头朝前并重新开启火源报警监控。"""
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        with self._lock:
            self.head_tail_flipped = False
            self._manual_paused_return = False
            if rearm_fire:
                self.fire_detection_armed = True
                self.fire_anchor_pose = None
            if self.state in ("PATROL_CLOSING", "TURNING_TO_FIRE", "COARSE_LOCKING", "APPROACHING_FIRE", "REFOCUSING", "ARRIVED_FIRE", "EXTINGUISHED_WAIT_RETURN"):
                # 灭火任务期间不覆盖原始已走航点历史，但确保非倒行
                return
            if self.state in ("RETURNING", "RETURNED"):
                self.state = "IDLE"
                self.return_waypoints = []
                self.active_fire_path = []
                self.fire_world = None
                self.standoff_world = None
                self.message = "巡检中，火源报警已重新布防监控"
            wps = [[float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0] for p in (patrol_waypoints or [])]
            dense = [[float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0] for p in (dense_waypoints or [])]
            if not wps and len(dense) >= 2:
                wps = [dense[0], dense[-1]]
            self.patrol_waypoints = wps
            self.patrol_dense = dense if len(dense) >= 2 else wps
            self.patrol_cum_s = self._build_arc(self.patrol_dense)
            self.patrol_wp_s = [
                self._project_arc(p[0], p[1], self.patrol_dense, self.patrol_cum_s)
                for p in self.patrol_waypoints
            ]
            self._patrol_progress_s = 0.0
            if start_pose is not None:
                self.patrol_start_pose = [float(start_pose[0]), float(start_pose[1]), float(start_pose[2])]
            elif self.patrol_dense:
                self.patrol_start_pose = list(self.patrol_dense[0])
            self.highest_visited_idx = -1
            if self.state == "RETURNED":
                self.state = "IDLE"
                self.message = "巡检中，正在监控火源"
            self._set_fire_hold(False)
            self._set_reverse_return(False)
            self._log(f"Recorded patrol with {len(self.patrol_waypoints)} user waypoints.")

    def _set_fire_hold(self, hold: bool):
        if self._publish_fire_hold is not None:
            try:
                self._publish_fire_hold(bool(hold))
            except Exception:
                pass

    def _set_reverse_return(self, enabled: bool):
        if self._publish_reverse_return is not None:
            try:
                self._publish_reverse_return(bool(enabled))
            except Exception:
                pass

    def _project_arc_monotone(self, x, y, pts, cum, prev_s, max_step=2.5):
        """仅在 [prev_s, prev_s + max_step] 窗口内做弧长投影，防止环路/折返路线误跳到远端航点。"""
        if len(pts) < 2:
            return prev_s
        s_hi = min(cum[-1], prev_s + max_step)
        best_d2 = float("inf")
        best_s = prev_s
        for i in range(len(pts) - 1):
            if cum[i + 1] < prev_s - 0.1 or cum[i] > s_hi + 0.1:
                continue
            ax, ay = pts[i][0], pts[i][1]
            dx, dy = pts[i + 1][0] - ax, pts[i + 1][1] - ay
            l2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2)) if l2 > 1e-8 else 0.0
            s_cand = cum[i] + t * math.sqrt(l2)
            s_cand = max(prev_s, min(s_hi, s_cand))
            # 重新按夹紧后的 s_cand 插值求距离
            frac = (s_cand - cum[i]) / max(1e-8, cum[i + 1] - cum[i])
            qx, qy = ax + frac * dx, ay + frac * dy
            d2 = (x - qx) ** 2 + (y - qy) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_s = s_cand
        return best_s

    def _update_patrol_progress_locked(self, rp):
        if not rp or not self.patrol_waypoints or self.state not in ("IDLE", "PATROL_CLOSING"):
            return
        rx, ry = float(rp["x"]), float(rp["y"])
        self._patrol_progress_s = self._project_arc_monotone(
            rx, ry, self.patrol_dense, self.patrol_cum_s, self._patrol_progress_s, max_step=2.5
        )
        # 严格按顺序推进下一个未通过航点（禁止跨点误跳）
        while self.highest_visited_idx + 1 < len(self.patrol_waypoints):
            nxt = self.highest_visited_idx + 1
            wp = self.patrol_waypoints[nxt]
            dist = math.hypot(rx - wp[0], ry - wp[1])
            wp_s = self.patrol_wp_s[nxt] if nxt < len(self.patrol_wp_s) else 0.0
            if dist <= 0.90 or (len(self.patrol_dense) >= 2 and self._patrol_progress_s >= wp_s - 0.25 and dist <= 1.8):
                self.highest_visited_idx = nxt
            else:
                break

    def _freeze_return_waypoints_locked(self, rp):
        """锁定已走过的航点逆序（如已过 WP1..WP4 -> [WP4, WP3, WP2, WP1]）。"""
        if self.return_waypoints:
            return
        if self.patrol_waypoints and self.highest_visited_idx >= 0:
            visited = self.patrol_waypoints[: self.highest_visited_idx + 1]
            self.return_waypoints = [list(p) for p in reversed(visited)]
        elif self.patrol_start_pose is not None:
            self.return_waypoints = [list(self.patrol_start_pose)]
        elif self.patrol_waypoints:
            self.return_waypoints = [list(self.patrol_waypoints[0])]
        elif rp is not None:
            self.return_waypoints = [[float(rp["x"]), float(rp["y"]), float(rp.get("z", 0.0))]]

    # ------------------------------------------------------------------
    # 火源告警处理 (base_link / world -> 1.2m 灭火点 -> 避障直奔)
    # ------------------------------------------------------------------
    def _resolve_fire_and_standoff(self, payload, rp):
        frame = str(payload.get("frame") or "").strip().lower()
        req_standoff = float(payload.get("standoff_m") or self.standoff_m)
        # 安全底线：禁止外部告警包将灭火安全距离缩小到 self.standoff_m (默认 1.8m) 以内！
        standoff_m = max(self.standoff_m, min(3.5, req_standoff))

        rx = float(rp["x"]) if rp else 0.0
        ry = float(rp["y"]) if rp else 0.0
        rz = float(rp.get("z", 0.0)) if rp else 0.0
        ryaw = float(rp.get("yaw", 0.0)) if rp else 0.0

        # 1. 解析火源世界坐标 fire_world：
        #    当 frame == "base_link" 或携带 fire_base 时，始终优先用 GOS 实时 /lio/odom 变换 fire_base，
        #    防止 Orin 负载里夹带历史缓存的旧 fire_world 坐标！
        fire_world = None
        prefer_base = (frame == "base_link") or (
            isinstance(payload.get("fire_base"), dict) and frame not in ("world", "map")
        )
        if prefer_base:
            if rp is None:
                raise ValueError("收到 base_link 火源坐标，但当前无有效 /lio/odom 位姿")
            fb = payload.get("fire_base") if isinstance(payload.get("fire_base"), dict) else payload
            fx_b = float(fb.get("x", 0.0))
            fy_b = float(fb.get("y", 0.0))
            fz_b = float(fb.get("z", 0.0))
            c, s = math.cos(ryaw), math.sin(ryaw)
            fire_world = {
                "x": round(rx + c * fx_b - s * fy_b, 3),
                "y": round(ry + s * fx_b + c * fy_b, 3),
                "z": round(rz + fz_b, 3),
            }
        elif isinstance(payload.get("fire_world"), dict):
            fw = payload["fire_world"]
            fire_world = {
                "x": float(fw["x"]),
                "y": float(fw["y"]),
                "z": float(fw.get("z", rz)),
            }
        elif frame in ("world", "map") and "x" in payload and "y" in payload:
            fire_world = {
                "x": float(payload["x"]),
                "y": float(payload["y"]),
                "z": float(payload.get("z", rz)),
            }
        elif "x" in payload and "y" in payload:
            # 默认按 world 坐标解释（如网页点击模拟火源）
            fire_world = {
                "x": float(payload["x"]),
                "y": float(payload["y"]),
                "z": float(payload.get("z", rz)),
            }
        else:
            raise ValueError("缺少火源坐标 (fire_world 或 fire_base)")

        # 2. 计算火源前 standoff_m (默认 1.8m) 灭火抵近点（朝向正对火源）
        standoff_world = None
        if not prefer_base and isinstance(payload.get("standoff_world"), dict):
            sw = payload["standoff_world"]
            d_sw = math.hypot(float(sw["x"]) - fire_world["x"], float(sw["y"]) - fire_world["y"])
            if d_sw >= standoff_m - 0.10:
                standoff_world = {
                    "x": float(sw["x"]),
                    "y": float(sw["y"]),
                    "z": float(sw.get("z", rz)),
                    "yaw": float(sw.get("yaw", math.atan2(fire_world["y"] - float(sw["y"]), fire_world["x"] - float(sw["x"])))),
                }
        if standoff_world is None:
            dx = fire_world["x"] - rx
            dy = fire_world["y"] - ry
            dist = math.hypot(dx, dy)
            if dist > 0.15:
                ux, uy = dx / dist, dy / dist
                sx = fire_world["x"] - standoff_m * ux
                sy = fire_world["y"] - standoff_m * uy
                syaw = math.atan2(dy, dx)
            else:
                sx, sy, syaw = rx, ry, ryaw
            standoff_world = {
                "x": round(sx, 3),
                "y": round(sy, 3),
                "z": round(rz, 3),
                "yaw": round(syaw, 4),
            }

        return fire_world, standoff_world, standoff_m

    @staticmethod
    def _wrap_angle(a):
        return (a + math.pi) % (2.0 * math.pi) - math.pi

    def _project_fire_to_stereo_px(self, fx_b, fy_b):
        """利用双目红外标定内参 (640x512, fx≈836, B=0.1167m, x_cam=0.18m) 计算火源在左右相机中的水平像素位置。
        返回 (u_left, u_right, at_edge, near_hard_edge, edge_side)。
        """
        cam_x = 0.18
        half_b = 0.05833
        w = 640.0
        fx_l, cx_l = 836.11, 313.35
        fx_r, cx_r = 840.36, 321.59
        margin = float(self.cam_edge_margin_px)
        hard_margin = min(20.0, margin * 0.50)

        z_c = float(fx_b) - cam_x
        if z_c <= 0.25:
            side = "left" if fy_b >= 0.0 else "right"
            u_ext = -100.0 if fy_b >= 0.0 else w + 100.0
            return u_ext, u_ext, True, True, side

        u_l = cx_l - fx_l * (float(fy_b) - half_b) / z_c
        u_r = cx_r - fx_r * (float(fy_b) + half_b) / z_c
        at_edge = (u_l <= margin) or (u_l >= w - margin) or (u_r <= margin) or (u_r >= w - margin)
        near_hard = (u_l <= hard_margin) or (u_l >= w - hard_margin) or (u_r <= hard_margin) or (u_r >= w - hard_margin)
        if min(u_l, u_r) <= margin:
            side = "left"
        elif max(u_l, u_r) >= w - margin:
            side = "right"
        else:
            side = "center"
        return u_l, u_r, at_edge, near_hard, side

    def _world_to_base_xy(self, fire_w, rp):
        dx = float(fire_w["x"]) - float(rp["x"])
        dy = float(fire_w["y"]) - float(rp["y"])
        yaw = float(rp.get("yaw", 0.0))
        c, s = math.cos(yaw), math.sin(yaw)
        fx_b = c * dx + s * dy
        fy_b = -s * dx + c * dy
        return fx_b, fy_b, math.hypot(dx, dy)

    def _compute_patrol_edge_and_standoff(self, fire_w, rp, standoff_m):
        """沿原定巡检路径从当前位置向前推演：找到火源首次到达左/右任一相机边缘（或最近点/直距 1.8m）的路径点 P_edge，
        再沿「P_edge → 火源」方向（绝非发现瞬间狗到火源的远距斜线！）计算 1.8m 灭火点 standoff_world！
        若通道较窄、P_edge 本身距火源已 <= standoff_m + 0.15m，则直接将灭火点定在安全通道中线 P_edge，绝不扎进货架/墙内。
        """
        rz = float(rp.get("z", 0.0)) if rp else 0.0
        fx, fy = float(fire_w["x"]), float(fire_w["y"])
        dense = list(self.patrol_dense) if self.patrol_dense else []
        if rp is None or len(dense) < 2:
            # 无巡检路径兜底：退回当前位姿到火源连线
            rx = float(rp["x"]) if rp else 0.0
            ry = float(rp["y"]) if rp else 0.0
            dx, dy = fx - rx, fy - ry
            d = math.hypot(dx, dy)
            if d <= standoff_m + 0.15:
                sw = {"x": round(rx, 3), "y": round(ry, 3), "z": round(rz, 3), "yaw": round(math.atan2(dy, dx) if d > 0.1 else 0.0, 4)}
            else:
                sw = {
                    "x": round(fx - standoff_m * dx / d, 3),
                    "y": round(fy - standoff_m * dy / d, 3),
                    "z": round(rz, 3),
                    "yaw": round(math.atan2(dy, dx), 4),
                }
            return None, sw

        rx, ry = float(rp["x"]), float(rp["y"])
        cum = self.patrol_cum_s if len(self.patrol_cum_s) == len(dense) else self._build_arc(dense)
        s_cur = self._project_arc_monotone(rx, ry, dense, cum, self._patrol_progress_s, max_step=6.0)

        # 按 0.25m 步长沿剩余巡检路径向前采样（覆盖当前位姿到路径终点）
        samples = []
        s_val = s_cur
        s_end = cum[-1]
        seg_i = 0
        while seg_i + 1 < len(cum) and cum[seg_i + 1] < s_val:
            seg_i += 1
        while s_val <= s_end + 1e-6:
            while seg_i + 1 < len(cum) - 1 and cum[seg_i + 1] < s_val:
                seg_i += 1
            seg_len = max(1e-6, cum[seg_i + 1] - cum[seg_i])
            t = max(0.0, min(1.0, (s_val - cum[seg_i]) / seg_len))
            px = dense[seg_i][0] + t * (dense[seg_i + 1][0] - dense[seg_i][0])
            py = dense[seg_i][1] + t * (dense[seg_i + 1][1] - dense[seg_i][1])
            yaw_p = math.atan2(dense[seg_i + 1][1] - dense[seg_i][1], dense[seg_i + 1][0] - dense[seg_i][0])
            samples.append((px, py, yaw_p, s_val))
            if s_val >= s_end:
                break
            s_val = min(s_end, s_val + 0.25)

        if not samples:
            return None, {
                "x": round(rx, 3), "y": round(ry, 3), "z": round(rz, 3),
                "yaw": round(math.atan2(fy - ry, fx - rx), 4),
            }

        # 先找前方路径上距火源最近的点作为保底（防路线拐弯导致火源始终在侧后方）
        best_closest = min(samples, key=lambda q: math.hypot(fx - q[0], fy - q[1]))
        edge_pt = None
        for px, py, yaw_p, _sv in samples:
            dx = fx - px
            dy = fy - py
            d_pf = math.hypot(dx, dy)
            c, s = math.cos(yaw_p), math.sin(yaw_p)
            fx_b = c * dx + s * dy
            fy_b = -s * dx + c * dy
            _ul, _ur, at_edge, _hard, _side = self._project_fire_to_stereo_px(fx_b, fy_b)
            # 1) 直距已进入 1.8m 灭火圈（正前方火源）
            if d_pf <= standoff_m + 0.10:
                edge_pt = (px, py, yaw_p)
                break
            # 2) 火源在前方合理视野内且已到达左/右任一相机边缘
            if fx_b > 0.25 and d_pf <= 10.0 and at_edge:
                edge_pt = (px, py, yaw_p)
                break
            # 3) 已走到与火源平行的最近点（不再越过火源）
            if fx_b <= 0.60 and d_pf <= 8.0:
                edge_pt = (px, py, yaw_p)
                break

        if edge_pt is None:
            edge_pt = (best_closest[0], best_closest[1], best_closest[2])

        ex, ey, eyaw = edge_pt
        dx_e = fx - ex
        dy_e = fy - ey
        dist_e = math.hypot(dx_e, dy_e)
        aim_yaw = math.atan2(dy_e, dx_e) if dist_e > 0.1 else eyaw

        edge_world = {
            "x": round(ex, 3),
            "y": round(ey, 3),
            "z": round(rz, 3),
            "yaw": round(aim_yaw, 4),
        }
        if dist_e <= standoff_m + 0.15:
            # 通道较窄或正前到位：灭火点直接设在安全通道中线 P_edge，绝不挤进货架/墙壁！
            standoff_world = dict(edge_world)
        else:
            standoff_world = {
                "x": round(fx - standoff_m * (dx_e / dist_e), 3),
                "y": round(fy - standoff_m * (dy_e / dist_e), 3),
                "z": round(rz, 3),
                "yaw": round(aim_yaw, 4),
            }
        return edge_world, standoff_world

    def _start_turn_to_fire(self, fire_w, rp, is_cam_stream, reason="camera_edge"):
        """到达相机边缘（或近距/最近点）后：立刻在安全通道中线刹停，先原地转向正对火源，再锁稳并直抵 1.8m 灭火点！"""
        self._turn_cancel_evt.clear()
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        with self._lock:
            self._update_patrol_progress_locked(rp)
            self.return_waypoints = []
            self._freeze_return_waypoints_locked(rp)
            self.fire_world = dict(fire_w)
            self.state = "TURNING_TO_FIRE"
            self.active_fire_path = []
            self._closing_edge_streak = 0
            vis_n = self.highest_visited_idx + 1
            if rp is not None:
                dx = float(fire_w["x"]) - float(rp["x"])
                dy = float(fire_w["y"]) - float(rp["y"])
                aim_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.15 else float(rp.get("yaw", 0.0))
                dist_m = math.hypot(dx, dy)
            else:
                aim_yaw = 0.0
                dist_m = 0.0
            self.message = (
                f"🔄 火源已到相机边缘({reason}，距{dist_m:.1f}m)！已在通道中线停稳，正原地转向正对火源再直抵 {self.standoff_m:.1f}m 灭火点"
                + (f"（已记录返航 WP{vis_n}→WP1）" if vis_n > 0 else "")
            )
        if self._publish_fire_pose and fire_w:
            try:
                self._publish_fire_pose(fire_w, self.standoff_world or fire_w)
            except Exception:
                pass
        self._broadcast_state()
        self._log(
            f"Edge trigger ({reason}): braked on patrol centerline, turning in-place toward fire "
            f"({fire_w['x']:.2f}, {fire_w['y']:.2f}), aim_yaw={math.degrees(aim_yaw):.1f}deg, is_cam={is_cam_stream}"
        )
        threading.Thread(
            target=self._turn_to_fire_worker,
            args=(aim_yaw, dict(fire_w), bool(is_cam_stream)),
            name="fire_turn_align",
            daemon=True,
        ).start()

    def _turn_to_fire_worker(self, target_yaw, fire_w, is_cam_stream):
        # 1. 原地闭环转向正对火源（把侧架火源转回双目正中央）
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        time.sleep(0.12)
        tol_rad = math.radians(7.5)
        settled = 0
        t0 = time.monotonic()
        aborted = False
        if self._publish_yaw_align is not None:
            try:
                while not self._stop_evt.is_set() and not self._turn_cancel_evt.is_set():
                    with self._lock:
                        if self.state != "TURNING_TO_FIRE":
                            aborted = True
                            break
                    if self._is_manual_override():
                        aborted = True
                        break
                    live = self._get_live_state() or {}
                    if live.get("estop_active") or live.get("editor_estop"):
                        aborted = True
                        break
                    rp = live.get("robot_pose")
                    if not rp or not live.get("odom_alive"):
                        break
                    if time.monotonic() - t0 > 8.5:
                        self._log("Turn-to-fire yaw align timeout (8.5s); proceeding.")
                        break
                    err = self._wrap_angle(float(target_yaw) - float(rp.get("yaw", target_yaw)))
                    if abs(err) <= tol_rad:
                        settled += 1
                        self._publish_yaw_align(0.0)
                        if settled >= 2:
                            self._log(f"Turned to face fire! err={math.degrees(err):+.1f}deg")
                            break
                    else:
                        settled = 0
                        vyaw = max(-0.48, min(0.48, 1.30 * err))
                        if abs(vyaw) < 0.16:
                            vyaw = math.copysign(0.16, err)
                        self._publish_yaw_align(vyaw)
                    time.sleep(0.10)
            finally:
                for _ in range(3):
                    try:
                        self._publish_yaw_align(0.0)
                    except Exception:
                        pass
                    time.sleep(0.05)

        if aborted or self._stop_evt.is_set() or self._turn_cancel_evt.is_set():
            return

        live_after = self._get_live_state() or {}
        rp_after = live_after.get("robot_pose")
        if is_cam_stream:
            # 2a. 实机双目流：转正后立刻驻停 2.0s 采静止双目正视中位数，再直抵 1.8m（若已 <=2.1m 则原地到位绝不扎货架！）
            self._set_fire_hold(True)
            if self._stop_nav is not None:
                try:
                    self._stop_nav()
                except Exception:
                    pass
            with self._lock:
                if self.state != "TURNING_TO_FIRE":
                    return
                self.state = "COARSE_LOCKING"
                self.approach_phase = "final"
                self._lock_start_ts = time.time()
                self._refocus_samples = []
                self._hard_stop_streak = 0
                self.message = (
                    f"🛑 已转向正对火源！正静止锁定 {self.coarse_lock_sec:.1f}s 确认精确坐标，随后直抵 {self.standoff_m:.1f}m 灭火点..."
                )
            self._broadcast_state()
            self._log("Turn-to-fire done -> entering stationary COARSE_LOCKING with fire centered in stereo cameras.")
            return

        # 2b. 模拟火源：已原地转正面向火源，优先沿用按原路径边缘点 P_edge -> 火源分配的合理 1.8m 灭火点
        st_m = self.standoff_m
        with self._lock:
            preset_sw = dict(self.standoff_world) if self.standoff_world else None
            preset_ew = dict(self.edge_turn_world) if self.edge_turn_world else None
        if rp_after is not None:
            dx = float(fire_w["x"]) - float(rp_after["x"])
            dy = float(fire_w["y"]) - float(rp_after["y"])
            dist = math.hypot(dx, dy)
            if dist <= st_m + 0.30:
                with self._lock:
                    self.standoff_world = {
                        "x": round(float(rp_after["x"]), 3),
                        "y": round(float(rp_after["y"]), 3),
                        "z": round(float(rp_after.get("z", 0.0)), 3),
                        "yaw": round(target_yaw, 4),
                    }
                    self.approach_phase = "final"
                    self.lock_stage = "fine"
                self._enter_arrived_fire(rp_after)
                return
            if preset_sw is not None:
                sw = preset_sw
            else:
                ux, uy = dx / max(1e-6, dist), dy / max(1e-6, dist)
                sw = {
                    "x": round(float(fire_w["x"]) - st_m * ux, 3),
                    "y": round(float(fire_w["y"]) - st_m * uy, 3),
                    "z": round(float(rp_after.get("z", 0.0)), 3),
                    "yaw": round(math.atan2(dy, dx), 4),
                }
        else:
            sw = preset_sw or dict(fire_w)
            sw["yaw"] = round(target_yaw, 4)

        # 若当前离边缘转向点 P_edge 较远（如静止时点图模拟远方侧架火源），先经 P_edge 再抵近 S_fire，避免斜穿货架！
        plan_targets = []
        if (
            preset_ew is not None
            and rp_after is not None
            and math.hypot(preset_ew["x"] - float(rp_after["x"]), preset_ew["y"] - float(rp_after["y"])) > 0.85
            and math.hypot(preset_ew["x"] - sw["x"], preset_ew["y"] - sw["y"]) > 0.45
        ):
            plan_targets.append([preset_ew["x"], preset_ew["y"]])
        plan_targets.append([sw["x"], sw["y"]])

        with self._lock:
            if self.state != "TURNING_TO_FIRE":
                return
            self.fire_world = dict(fire_w)
            self.standoff_world = sw
            self.approach_phase = "final"
            self.lock_stage = "fine"
            self.state = "APPROACHING_FIRE"
            self.message = f"🔥 已转向火源，正直接避障抵近 {st_m:.1f}m 灭火点 ({sw['x']:.2f}, {sw['y']:.2f})"
        if self._publish_fire_pose:
            try:
                self._publish_fire_pose(fire_w, sw)
            except Exception:
                pass
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish(plan_targets, reason="fire_approach_after_edge")
        with self._lock:
            self._last_publish_ts = time.time()
            if ok:
                self.active_fire_path = info.get("waypoints") or []
            else:
                self.message = f"🔥 转向后抵近规划失败：{info.get('error', 'unknown')}（已驻停保护）"
        if not ok:
            self._set_fire_hold(True)
        self._broadcast_state()

    def on_fire_alert(self, payload, from_udp=False):
        """触发火源接管：中止剩余巡检航点，直奔火源前 1.2m 灭火点。"""
        if not isinstance(payload, dict):
            return {"ok": False, "error": "invalid payload"}

        event = str(payload.get("event") or "").strip().lower()
        if event == "extinguish_done":
            return self.on_extinguish_done(note=str(payload.get("note") or "Orin UDP"))

        if payload.get("detected") is False:
            if from_udp:
                self._udp_streak = 0
            return {"ok": True, "ignored": True, "reason": "detected=false"}

        force_replan = bool(payload.get("force_replan", False))
        src_peek = str(payload.get("source") or "").strip().lower()
        # 启动待机或点击「屁股变头返航充电」/「解除火警」后屏蔽一切自动火源报警，直至下次点击「开始执行」才重新布防！
        if not self.fire_detection_armed and not force_replan and src_peek != "web_sim":
            return {"ok": True, "ignored": True, "reason": "fire_disarmed_until_next_start"}
        if self._is_manual_override() and not force_replan:
            return {"ok": True, "ignored": True, "reason": "manual_override_active"}

        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        try:
            fire_w, standoff_w, standoff_m = self._resolve_fire_and_standoff(payload, rp)
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

        now = time.time()
        force_replan = bool(payload.get("force_replan", False))
        src_name = str(payload.get("source") or ("orin_udp" if from_udp else "http"))
        is_cam_stream = from_udp or str(payload.get("frame") or "").strip().lower() == "base_link" or isinstance(payload.get("fire_base"), dict)

        # 实机相机流若明确标注 confirmed=False（如单帧双目跳变 confirm_frames=1），仅忽略不触发接管/重规划/误刹
        if is_cam_stream and payload.get("confirmed") is False and not force_replan:
            return {"ok": True, "ignored": True, "reason": "unconfirmed_frame"}

        # 防冲过头硬安全底线：若相机连续多帧确认火源已在 hard_stop_cam_m (1.35m) 内，立即原地刹停绝不继续往前冲！
        # （需连续确认帧防抖，免疫单帧双目视差异常跳变，如 6.6m 突跳 0.91m）
        cam_dist_m = None
        if isinstance(payload.get("fire_base"), dict):
            fb = payload["fire_base"]
            cam_dist_m = math.hypot(float(fb.get("x", 99.0)), float(fb.get("y", 99.0)))
        if self.state == "APPROACHING_FIRE" and cam_dist_m is not None:
            if 0.25 <= cam_dist_m <= self.hard_stop_cam_m:
                self._hard_stop_streak += 1
                prev_fw = self.fire_world
                odom_fire_d = math.hypot(prev_fw["x"] - rp["x"], prev_fw["y"] - rp["y"]) if (prev_fw and rp) else 0.0
                need_streak = 4 if odom_fire_d > 3.5 else 3
                if self._hard_stop_streak >= need_streak:
                    self._hard_stop_streak = 0
                    if self.approach_phase == "coarse":
                        # 远距粗抵近阶段触发近距保护：先急停 2.5s 静止复测确认真实距离，不盲目报“已抵达灭火位”！
                        self._log(
                            f"PROXIMITY GUARD during coarse approach: live camera dist={cam_dist_m:.2f}m <= {self.hard_stop_cam_m:.2f}m "
                            f"({need_streak} frames) -> pausing for stationary REFOCUSING verification!"
                        )
                        self._enter_refocus_pause(rp)
                        return {"ok": True, "state": self.state, "proximity_refocus": True, "fire_mission": self.snapshot()}
                    with self._lock:
                        self.fire_world = fire_w
                        self.standoff_world = {
                            "x": round(float(rp["x"]), 3),
                            "y": round(float(rp["y"]), 3),
                            "z": round(float(rp.get("z", 0.0)), 3),
                            "yaw": round(float(rp.get("yaw", 0.0)), 4),
                        } if rp else standoff_w
                    self._log(
                        f"HARD PROXIMITY STOP (final): live camera dist={cam_dist_m:.2f}m <= {self.hard_stop_cam_m:.2f}m "
                        f"(confirmed {need_streak} frames)!"
                    )
                    self._enter_arrived_fire(rp)
                    return {"ok": True, "state": self.state, "hard_proximity_stop": True, "fire_mission": self.snapshot()}
                else:
                    # 疑似单帧双目近距跳变，暂不改写目标，等下一帧验证
                    return {"ok": True, "state": self.state, "hard_stop_pending": self._hard_stop_streak}
            else:
                self._hard_stop_streak = 0

        # 1. 若当前正处于【沿原路线接近至相机边缘 (PATROL_CLOSING)】或【原地转向火源中 (TURNING_TO_FIRE)】：
        turn_now_args = None
        is_web_sim = (src_name == "web_sim")
        with self._lock:
            if self.state == "TURNING_TO_FIRE" and not force_replan and not is_web_sim:
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                return {"ok": True, "state": self.state, "turning_in_place": True}

            if self.state == "PATROL_CLOSING" and not force_replan and not is_web_sim:
                self._update_patrol_progress_locked(rp)
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                self._closing_last_cam_ts = now
                # 温和融合火源世界坐标供地图显示与边缘丢帧兜底（单帧跳变 >2.5m 时防飞）
                if self.fire_world is None:
                    self.fire_world = dict(fire_w)
                else:
                    jump_w = math.hypot(fire_w["x"] - self.fire_world["x"], fire_w["y"] - self.fire_world["y"])
                    if jump_w <= 2.5:
                        self.fire_world = {
                            "x": round(0.35 * fire_w["x"] + 0.65 * self.fire_world["x"], 3),
                            "y": round(0.35 * fire_w["y"] + 0.65 * self.fire_world["y"], 3),
                            "z": round(0.35 * fire_w["z"] + 0.65 * self.fire_world["z"], 3),
                        }
                # 优先用实时相机 fire_base 投影判断左右相机边缘，无 fire_base 时用世界坐标投影
                if isinstance(payload.get("fire_base"), dict):
                    fb_c = payload["fire_base"]
                    fx_b, fy_b = float(fb_c.get("x", 0.0)), float(fb_c.get("y", 0.0))
                    dist_c = math.hypot(fx_b, fy_b)
                elif rp is not None:
                    fx_b, fy_b, dist_c = self._world_to_base_xy(self.fire_world, rp)
                else:
                    fx_b, fy_b, dist_c = 99.0, 0.0, 99.0

                # 实时按「沿原路径到相机边缘点 P_edge -> 火源」刷新地图上的 1.8m 灭火点预览（绝不用远距斜线）
                ew_c, sw_c = self._compute_patrol_edge_and_standoff(self.fire_world, rp, self.standoff_m)
                if ew_c is not None:
                    self.edge_turn_world = ew_c
                self.standoff_world = sw_c

                u_l, u_r, at_edge, near_hard, edge_side = self._project_fire_to_stereo_px(fx_b, fy_b)
                close_straight = (0.25 <= dist_c <= max(self.standoff_m + 0.45, 2.25))
                abeam_now = (fx_b <= 0.80)
                if at_edge:
                    self._closing_edge_streak += 1
                else:
                    self._closing_edge_streak = 0

                if near_hard or self._closing_edge_streak >= 2 or close_straight or abeam_now:
                    trig_reason = (
                        f"{'左' if edge_side == 'left' else '右'}相机边缘 uL={u_l:.0f}/uR={u_r:.0f}"
                        if (near_hard or self._closing_edge_streak >= 2)
                        else (f"正前近距 {dist_c:.1f}m" if close_straight else f"平行最近点 fx={fx_b:.1f}m")
                    )
                    turn_now_args = (dict(self.fire_world), rp, is_cam_stream, trig_reason)
                else:
                    self.message = (
                        f"🔥 发现火源 ({self.fire_world['x']:.2f}, {self.fire_world['y']:.2f}，距{dist_c:.1f}m)，"
                        f"正沿原定路径安全前进至边缘转向点，随后直抵 {self.standoff_m:.1f}m 灭火点 ({sw_c['x']:.2f}, {sw_c['y']:.2f})（uL={u_l:.0f}, uR={u_r:.0f}）"
                    )
                    return {
                        "ok": True,
                        "state": self.state,
                        "patrol_closing": True,
                        "u_left": round(u_l, 1),
                        "u_right": round(u_r, 1),
                    }

        if turn_now_args is not None:
            self._start_turn_to_fire(*turn_now_args)
            return {"ok": True, "state": self.state, "edge_turn_triggered": True, "fire_mission": self.snapshot()}

        # 1b. 若当前正处于【急停粗定位 (COARSE_LOCKING)】或【静止精定位 (REFOCUSING)】：
        #     仅在刹停稳住 (>= lock_settle_sec=0.5s) 后采集静止有效样本，供中位数锁定，绝不记忆运动中坐标！
        with self._lock:
            if self.state in ("COARSE_LOCKING", "REFOCUSING"):
                start_ts = self._lock_start_ts if self.state == "COARSE_LOCKING" else self._refocus_start_ts
                settled = (now - start_ts) >= self.lock_settle_sec
                valid_range = (cam_dist_m is None) or (0.25 <= cam_dist_m <= 15.0)
                if settled and valid_range:
                    self._refocus_samples.append((fire_w["x"], fire_w["y"], fire_w["z"]))
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                return {
                    "ok": True,
                    "state": self.state,
                    "settled": settled,
                    "lock_samples": len(self._refocus_samples),
                }

            # 2. 已在灭火/等待返航/返航阶段时：
            #    若正处于 ARRIVED_FIRE 但停稳后连续多帧静止实测火源仍很远 (>2.0m)，自动解除“到达灭火点”标识并继续走过去细看！
            unlock_far_arrived = False
            if self.state == "ARRIVED_FIRE" and not force_replan and not is_web_sim:
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                far_unlock_thresh = self.standoff_m + 0.85
                if (
                    is_cam_stream
                    and cam_dist_m is not None
                    and (now - self.arrived_ts) >= 2.0
                    and self._far_unlock_count < 3
                ):
                    if far_unlock_thresh < cam_dist_m <= 15.0:
                        self._arrived_far_samples.append((fire_w["x"], fire_w["y"], fire_w["z"]))
                        if len(self._arrived_far_samples) >= 5:
                            unlock_far_arrived = True
                    else:
                        self._arrived_far_samples = []
                if not unlock_far_arrived:
                    return {"ok": True, "state": self.state, "locked_stationary_kept": True}
            elif self.state in ("EXTINGUISHED_WAIT_RETURN", "RETURNING") and not force_replan and not is_web_sim:
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                return {"ok": True, "state": self.state, "locked_stationary_kept": True}

            if unlock_far_arrived:
                self._refocus_samples = list(self._arrived_far_samples)
                self._arrived_far_samples = []
                self._far_unlock_count += 1
                self.orin_notified = False
                self.orin_notify_msg = ""
                self.arrived_ts = 0.0
                self.state = "COARSE_LOCKING"
                self.message = (
                    f"🔄 停车复测确认火源仍距 {cam_dist_m:.1f}m (>{far_unlock_thresh:.1f}m)，已自动解除到达灭火点标识，"
                    f"按静止中位数坐标继续抵近细看！"
                )
        if unlock_far_arrived:
            self._log(
                f"AUTO-UNLOCK ARRIVED_FIRE: stationary cam confirms fire still far ({cam_dist_m:.2f}m > {far_unlock_thresh:.2f}m); "
                f"resuming approach (#{self._far_unlock_count})!"
            )
            self._finish_coarse_lock_and_approach(rp)
            return {"ok": True, "state": self.state, "unlocked_far_arrived": True, "fire_mission": self.snapshot()}

        with self._lock:

            # 3. 抵近运动途中 (APPROACHING_FIRE)：严禁用运动中剧烈跳变的识别坐标改写已记忆的静止火源/目标点！
            if self.state == "APPROACHING_FIRE" and not force_replan and not is_web_sim:
                self.confidence = float(payload.get("confidence", self.confidence))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                return {"ok": True, "state": self.state, "motion_coords_ignored": True}

            # 4. 首次接管 (IDLE / RETURNED) 或 网页重新点图模拟新火源 (src_name == "web_sim")：
            #    新策略：先沿原定巡检路径推演相机边缘转向点 P_edge，再按「P_edge → 火源」分配 1.8m 灭火点！
            #    若当前正在沿原定巡检路径行进，且火源尚未到达左/右任一相机边缘，先切入 PATROL_CLOSING 沿原路径安全前进，
            #    到达边缘点 P_edge 后再原地转向火源并直抵 1.8m 灭火点（绝不从发现瞬间远距斜切冲货架/撞墙）！
            enter_patrol_closing = False
            enter_edge_turn = False
            edge_turn_reason = ""
            retrigger_sim = (src_name == "web_sim" and self.state not in ("IDLE", "RETURNED"))
            if self.state in ("IDLE", "RETURNED") or retrigger_sim:
                self._turn_cancel_evt.set()
                self._update_patrol_progress_locked(rp)
                self.return_waypoints = []
                self._freeze_return_waypoints_locked(rp)
                self.orin_notified = False
                self.orin_notify_msg = ""
                self.head_tail_flipped = False
                self._refocus_samples = []
                self._hard_stop_streak = 0
                self._arrived_far_samples = []
                self._far_unlock_count = 0
                self._approach_retry_count = 0
                self._closing_edge_streak = 0
                self._closing_is_cam_stream = bool(is_cam_stream)
                self._closing_last_cam_ts = now
                self.coarse_fire_world = None
                self.fine_fire_world = None
                self.lock_stage = "none"
                self.standoff_m = standoff_m
                self.confidence = float(payload.get("confidence", 1.0))
                if payload.get("max_temp_c") is not None:
                    self.max_temp_c = float(payload["max_temp_c"])
                self.source = src_name
                self.detected_ts = now

                # 计算火源在左右双目相机中的当前水平像素位置 + 沿原路径的边缘转向点 P_edge 与合理 1.8m 灭火点
                if isinstance(payload.get("fire_base"), dict):
                    fb_0 = payload["fire_base"]
                    fx0, fy0 = float(fb_0.get("x", 0.0)), float(fb_0.get("y", 0.0))
                    dist0 = math.hypot(fx0, fy0)
                elif rp is not None:
                    fx0, fy0, dist0 = self._world_to_base_xy(fire_w, rp)
                else:
                    fx0, fy0, dist0 = 0.0, 0.0, 0.0
                edge_w0, standoff_edge_w0 = self._compute_patrol_edge_and_standoff(fire_w, rp, standoff_m)
                self.edge_turn_world = edge_w0
                standoff_w = standoff_edge_w0  # 统一用「P_edge -> 火源」的合理灭火点替换发现瞬间的远距斜线点！

                u_l0, u_r0, at_edge0, _hard0, side0 = self._project_fire_to_stereo_px(fx0, fy0)
                is_active_patrol = (
                    len(self.patrol_dense) >= 2
                    and str(live.get("route_status") or "") == "TRACKING"
                    and rp is not None
                )
                edge_far_ahead = (
                    edge_w0 is not None
                    and rp is not None
                    and math.hypot(edge_w0["x"] - float(rp["x"]), edge_w0["y"] - float(rp["y"])) > 0.65
                )
                already_turn_ready = (
                    (at_edge0 and not edge_far_ahead)
                    or (0.25 <= dist0 <= max(standoff_m + 0.45, 2.25))
                    or (fx0 <= 0.80 and dist0 <= 8.0)
                )

                if is_active_patrol and not already_turn_ready and not force_replan:
                    enter_patrol_closing = True
                    enter_coarse_lock = False
                    self.state = "PATROL_CLOSING"
                    self.fire_world = dict(fire_w)
                    self.standoff_world = dict(standoff_w)
                    self.active_fire_path = []
                    self.message = (
                        f"🔥 发现火源 ({fire_w['x']:.2f}, {fire_w['y']:.2f}，距{dist0:.1f}m)！"
                        f"正沿原定安全路径前进至边缘转向点"
                        + (f" ({edge_w0['x']:.2f}, {edge_w0['y']:.2f})" if edge_w0 else "")
                        + f"，再转向直抵 {standoff_m:.1f}m 灭火点 ({standoff_w['x']:.2f}, {standoff_w['y']:.2f})"
                    )
                elif not force_replan:
                    enter_edge_turn = True
                    enter_coarse_lock = False
                    edge_turn_reason = (
                        f"{'左' if side0 == 'left' else '右'}相机边缘 uL={u_l0:.0f}/uR={u_r0:.0f}"
                        if at_edge0
                        else (f"正前近距 {dist0:.1f}m" if dist0 <= max(standoff_m + 0.45, 2.25) else "原地转向直抵")
                    )
                    self.fire_world = dict(fire_w)
                    self.standoff_world = dict(standoff_w)
                else:
                    # 显式 force_replan：依然采用按原路径 P_edge 分配的合理 1.8m 灭火点
                    enter_coarse_lock = False
                    self.approach_phase = "final"
                    self.lock_stage = "fine"
                    self.fire_world = fire_w
                    self.standoff_world = standoff_w
                    self.state = "APPROACHING_FIRE"
                    vis_n = self.highest_visited_idx + 1
                    self.message = (
                        f"🔥 发现火源 ({fire_w['x']:.2f}, {fire_w['y']:.2f})！已中止剩余巡检，"
                        f"正避障前往火源前 {standoff_m:.1f}m 灭火点 ({standoff_w['x']:.2f}, {standoff_w['y']:.2f})"
                        + (f"（已记录返航 WP{vis_n}→WP1）" if vis_n > 0 else "")
                    )
            else:
                enter_patrol_closing = False
                enter_edge_turn = False
                enter_coarse_lock = False
                self.approach_phase = "final"
                self.fire_world = fire_w
                self.standoff_world = standoff_w
                self.standoff_m = standoff_m
                self.state = "APPROACHING_FIRE"

        if enter_patrol_closing:
            if self._publish_fire_pose:
                try:
                    self._publish_fire_pose(fire_w, standoff_w)
                except Exception:
                    pass
            self._broadcast_state()
            self._log(
                f"Fire detected during patrol -> PATROL_CLOSING (staying on safe patrol path until camera edge): "
                f"fire={fire_w}, uL={u_l0:.0f}, uR={u_r0:.0f}, dist={dist0:.2f}m"
            )
            return {"ok": True, "state": self.state, "patrol_closing": True, "fire_mission": self.snapshot()}

        if enter_edge_turn:
            self._start_turn_to_fire(fire_w, rp, is_cam_stream, reason=edge_turn_reason)
            return {"ok": True, "state": self.state, "edge_turn_triggered": True, "fire_mission": self.snapshot()}

        if enter_coarse_lock:
            self._set_reverse_return(False)
            self._set_fire_hold(True)
            if self._stop_nav is not None:
                try:
                    self._stop_nav()
                except Exception:
                    pass
            self._broadcast_state()
            self._log(
                f"Initial fire alarm received: BRAKED for {self.coarse_lock_sec:.1f}s stationary COARSE_LOCKING "
                f"(ignoring moving-frame coords)."
            )
            return {"ok": True, "state": self.state, "coarse_locking": True, "fire_mission": self.snapshot()}

        self._set_reverse_return(False)

        if self._publish_fire_pose:
            try:
                self._publish_fire_pose(fire_w, standoff_w)
            except Exception:
                pass

        # 若当前已经在火源 1.2m 抵近点 0.55m 内，立即停车并进入到达态通知灭火进程
        if rp is not None and math.hypot(rp["x"] - standoff_w["x"], rp["y"] - standoff_w["y"]) <= 0.55:
            self._enter_arrived_fire(rp)
            return {"ok": True, "state": self.state, "already_at_standoff": True, "fire_mission": self.snapshot()}

        # 解除灭火驻停锁、强制切回车头朝前，再规划下发唯一任务：当前位置 -> 火源前 1.2m 灭火点
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish([[standoff_w["x"], standoff_w["y"]]], reason="fire_approach")
        with self._lock:
            self._last_publish_ts = time.time()
            if ok:
                self.active_fire_path = info.get("waypoints") or []
            else:
                self.message = f"🔥 发现火源但路径规划失败：{info.get('error', 'unknown')}（已刹停保护，可重试）"
        if not ok:
            self._set_fire_hold(True)
            if self._stop_nav is not None:
                try:
                    self._stop_nav()
                except Exception:
                    pass
        self._broadcast_state()
        self._log(f"Fire takeover: fire={fire_w}, standoff={standoff_w}, plan_ok={ok}, info={info.get('error', '')}")
        return {"ok": ok, "error": "" if ok else info.get("error", ""), "fire_mission": self.snapshot()}

    def _enter_arrived_fire(self, rp):
        # 立即锁停导航底盘并向规划器发送原地驻停路径，彻底中止旧巡检轨迹！
        self._set_fire_hold(True)
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        with self._lock:
            if self.state == "ARRIVED_FIRE":
                return
            self.state = "ARRIVED_FIRE"
            self.arrived_ts = time.time()
            self.active_fire_path = []
            # 记录进入灭火点时的干净锚定位姿（未侧身、未喷雾前），作为后续漂移自检与自动重定位基准！
            if rp is not None and all(math.isfinite(float(rp.get(k, 0.0))) for k in ("x", "y", "z", "yaw")):
                ax, ay, az, ayaw = float(rp["x"]), float(rp["y"]), float(rp["z"]), float(rp["yaw"])
                aim_yaw = ayaw
                if self.fire_world is not None:
                    dx_f = float(self.fire_world["x"]) - ax
                    dy_f = float(self.fire_world["y"]) - ay
                    if math.hypot(dx_f, dy_f) > 0.25:
                        aim_yaw = math.atan2(dy_f, dx_f)
                self.fire_anchor_pose = {
                    "x": round(ax, 3),
                    "y": round(ay, 3),
                    "z": round(az, 3),
                    "yaw": round(ayaw, 4),
                    "aim_yaw": round(aim_yaw, 4),
                    "ts": round(self.arrived_ts, 3),
                }
                self._log(
                    f"Recorded clean fire standoff anchor pose: ({ax:.2f}, {ay:.2f}, {az:.2f}, "
                    f"yaw={math.degrees(ayaw):.1f}deg, aim_yaw={math.degrees(aim_yaw):.1f}deg)"
                )
            vis_n = len(self.return_waypoints)
            self.message = (
                f"🎯 已抵达火源前 {self.standoff_m:.1f}m 灭火位置！已交由灭火进程固定姿态喷射，"
                f"灭完后请人工点击「屁股变头并按原路返航」"
                + (f"（将沿已走 {vis_n} 个航点返回）" if vis_n > 0 else "")
            )
            payload = {
                "schema": "m20_gos_fire_status/v1",
                "event": "arrived_standoff",
                "state": "ARRIVED_FIRE",
                "standoff_m": self.standoff_m,
                "robot_pose": dict(rp) if rp else None,
                "fire_world": dict(self.fire_world) if self.fire_world else None,
                "standoff_world": dict(self.standoff_world) if self.standoff_world else None,
                "ts": round(time.time(), 3),
            }
        self._broadcast_state()
        self._log(f"Arrived at {self.standoff_m:.1f}m fire standoff position; notifying Orin.")
        threading.Thread(target=self._notify_orin_arrived, args=(payload,), daemon=True).start()

    def _notify_orin_arrived(self, payload):
        url = self.orin_arrived_url
        if not url:
            return
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        last_err = ""
        for attempt in range(3):
            try:
                req = urllib.request.Request(
                    url,
                    data=data,
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=2.5) as resp:
                    if 200 <= resp.status < 300:
                        with self._lock:
                            self.orin_notified = True
                            self.orin_notify_msg = f"已通知 Orin (HTTP {resp.status})"
                        self._log(f"Notified Orin arrived: HTTP {resp.status}")
                        return
            except Exception as exc:
                last_err = str(exc)
            time.sleep(0.8)
        with self._lock:
            self.orin_notified = False
            self.orin_notify_msg = f"Orin 回调未连通 ({last_err[:60]})，已同步 ROS 2 话题"

    def _ensure_pose_recovered_from_anchor(self, reason="return", max_wait_sec=3.5):
        """灭火结束/解除火警/返航前检查是否因隧道侧身灭火发生定位漂移；若偏差 >0.65m 或丢定位，自动用灭火前锚定位姿重定位！"""
        with self._lock:
            anchor = dict(self.fire_anchor_pose) if self.fire_anchor_pose else None
        if not anchor or self._publish_initialpose is None:
            return {"checked": False, "recovered": False, "reason": "no_anchor_or_pub"}

        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        odom_alive = bool(live.get("odom_alive") and rp is not None)
        drift_xy = math.hypot(float(rp["x"]) - anchor["x"], float(rp["y"]) - anchor["y"]) if odom_alive else 999.0
        drift_z = abs(float(rp["z"]) - anchor["z"]) if odom_alive else 999.0
        vel_mag = math.hypot(float(rp.get("vx", 0.0)), float(rp.get("vy", 0.0))) if odom_alive else 999.0

        if odom_alive and drift_xy <= 0.65 and drift_z <= 0.35 and vel_mag <= 1.0:
            return {
                "checked": True,
                "needed": False,
                "drift_xy": round(drift_xy, 3),
                "drift_z": round(drift_z, 3),
                "vel_mag": round(vel_mag, 3),
            }

        # 优先使用当前实时航向（隧道中侧墙通常能锁住 yaw，漂移的是沿隧道轴向 XY）；若完全丢定位则先用朝向火源的 aim_yaw，超时再试 arrival yaw
        if odom_alive and math.isfinite(float(rp.get("yaw", float("nan")))):
            first_yaw = float(rp["yaw"])
        else:
            first_yaw = float(anchor.get("aim_yaw", anchor["yaw"]))
        fallback_yaw = float(anchor["yaw"])

        self._log(
            f"POST-FIRE DRIFT DETECTED ({reason}): odom_alive={odom_alive}, drift_xy={drift_xy:.2f}m, "
            f"drift_z={drift_z:.2f}m -> auto-relocalizing to anchor ({anchor['x']:.2f}, {anchor['y']:.2f}, "
            f"{anchor['z']:.2f}, yaw={math.degrees(first_yaw):.1f}deg)!"
        )
        with self._lock:
            self.message = (
                f"🧭 检测到侧身灭火后定位偏差 ({'丢定位' if not odom_alive else f'{drift_xy:.2f}m'})，"
                f"正用灭火位锚点 ({anchor['x']:.2f}, {anchor['y']:.2f}) 自动重定位恢复..."
            )
        self._broadcast_state()

        try:
            self._publish_initialpose(anchor["x"], anchor["y"], anchor["z"], yaw=first_yaw)
        except Exception as exc:
            self._log(f"Auto-reloc publish_initialpose failed: {exc}")
            return {"checked": True, "needed": True, "recovered": False, "error": str(exc)}

        if max_wait_sec <= 0.0:
            return {"checked": True, "needed": True, "triggered": True}

        t0 = time.monotonic()
        retried_fallback = False
        recovered = False
        final_drift = drift_xy
        time.sleep(0.6)
        while time.monotonic() - t0 < float(max_wait_sec):
            lv2 = self._get_live_state() or {}
            rp2 = lv2.get("robot_pose")
            if lv2.get("odom_alive") and rp2 is not None:
                d2 = math.hypot(float(rp2["x"]) - anchor["x"], float(rp2["y"]) - anchor["y"])
                dz2 = abs(float(rp2["z"]) - anchor["z"])
                final_drift = d2
                if d2 <= 0.85 and dz2 <= 0.40:
                    recovered = True
                    break
            if (not retried_fallback) and (time.monotonic() - t0) >= 1.9 and abs(fallback_yaw - first_yaw) > 0.25:
                retried_fallback = True
                try:
                    self._log(
                        f"Auto-reloc retry with arrival yaw={math.degrees(fallback_yaw):.1f}deg..."
                    )
                    self._publish_initialpose(anchor["x"], anchor["y"], anchor["z"], yaw=fallback_yaw)
                except Exception:
                    pass
            time.sleep(0.25)

        self._log(
            f"Auto-reloc finished ({reason}): recovered={recovered}, final_drift={final_drift:.2f}m, "
            f"elapsed={time.monotonic() - t0:.2f}s"
        )
        return {
            "checked": True,
            "needed": True,
            "recovered": recovered,
            "before_drift_xy": round(drift_xy, 3),
            "after_drift_xy": round(final_drift, 3),
        }

    def on_extinguish_done(self, note=""):
        """收到灭火结束信号：若定位漂移则后台自动锚点重定位，仍等待人工点击返航按钮（不自动跑）。"""
        with self._lock:
            self.extinguished_ts = time.time()
            if self.state in ("APPROACHING_FIRE", "ARRIVED_FIRE", "EXTINGUISHED_WAIT_RETURN"):
                self.state = "EXTINGUISHED_WAIT_RETURN"
                self.message = (
                    "✅ 灭火进程已结束！当前保持静止等待人工确认，"
                    "请点击「🔄 屁股变头返航充电(解除火警)」执行换向并返回充电桩。"
                )
            elif self.state == "IDLE":
                self.message = f"收到灭火结束信号 ({note or 'ok'})"
        self._broadcast_state()
        self._log(f"Extinguish done received ({note}); waiting for manual return click.")
        threading.Thread(
            target=self._ensure_pose_recovered_from_anchor,
            kwargs={"reason": "extinguish_done", "max_wait_sec": 3.5},
            daemon=True,
        ).start()
        return {"ok": True, "fire_mission": self.snapshot()}

    def trigger_return(self, skip_flip=False):
        """人工点击屁股变头返航按键：
        无论灭火是否顺利，若侧身灭火导致定位漂移则先用锚点自动重定位恢复；
        立即解除火警警告、屏蔽新火警直至下次点击「开始执行」，
        开启屁股变头倒行模式，沿着过来的航点 (WP4->...->WP1) 一路强制返回充电桩并自动进桩充电！
        """
        self._turn_cancel_evt.set()
        # 先释放 fire_hold（Super-LIO 已内置 ZUPT 零速锁，释放瞬间自动清零速度），等待 0.2s 后检查真实位姿是否漂移
        self._set_fire_hold(False)
        time.sleep(0.20)
        reloc_info = self._ensure_pose_recovered_from_anchor(reason="fire_return", max_wait_sec=3.8)
        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        dock = self._get_dock_pose() or {"x": 8.505, "y": -4.176, "z": 0.199, "yaw": 1.2531}
        dock_xy = [round(float(dock["x"]), 3), round(float(dock["y"]), 3)]

        with self._lock:
            # 1. 无论当前在何状态，先更新并锁定已走过的巡检航点逆序，再强制以充电桩作为最终目的地
            if self.state == "IDLE":
                self._update_patrol_progress_locked(rp)
                self.return_waypoints = []
                self._freeze_return_waypoints_locked(rp)
            ret_wps = [list(p) for p in self.return_waypoints]
            flip_ch = self.head_tail_flip_channel
            flip_code = self.head_tail_flip_code
            wait_s = self.head_tail_wait_sec

            # 2. 立即解除火警告警与闪烁，并在下次点「开始执行」前屏蔽新火警！
            self.fire_detection_armed = False
            self.fire_world = None
            self.standoff_world = None
            self.coarse_fire_world = None
            self.fine_fire_world = None
            self._refocus_samples = []
            self._udp_streak = 0
            self._hard_stop_streak = 0
            self._arrived_far_samples = []
            self.orin_notified = False
            self.orin_notify_msg = ""
            self._manual_paused_return = False
            self._return_retry_count = 0

        # 3. 构造「已走航点逆序 -> 充电桩 (8.505, -4.176)」全路径（即使未记录巡检点也强制直返充电桩）
        targets = []
        for p in ret_wps:
            if not targets and rp is not None and math.hypot(p[0] - rp["x"], p[1] - rp["y"]) <= 0.50:
                continue
            targets.append([round(float(p[0]), 3), round(float(p[1]), 3)])
        if not targets or math.hypot(targets[-1][0] - dock_xy[0], targets[-1][1] - dock_xy[1]) > 0.35:
            targets.append(dock_xy)
        else:
            targets[-1] = dock_xy

        with self._lock:
            self.return_waypoints = [[t[0], t[1], 0.0] for t in targets]

        # 若当前已在充电桩前 <= 0.65m，直接结束倒行并交由自动回充对准朝向进桩
        if rp is not None and math.hypot(float(rp["x"]) - dock_xy[0], float(rp["y"]) - dock_xy[1]) <= 0.65:
            self._set_fire_hold(False)
            self._set_reverse_return(False)
            with self._lock:
                self.state = "RETURNED"
                self.head_tail_flipped = False
                self.active_fire_path = []
                self.message = "✓ 火警已解除！当前已在充电桩前，正自动对齐朝向并进桩充电（下次点击「开始执行」后恢复火警监控）"
            self._broadcast_state()
            if self._on_returned_to_dock is not None:
                threading.Thread(target=self._on_returned_to_dock, daemon=True).start()
            return {"ok": True, "flip_note": "已在充电桩前，直接对准充电", "fire_mission": self.snapshot()}

        # 4. 开启「屁股变头」双向倒行模式
        flip_note = "已开启屁股变头倒行模式（火警已解除，一路返航至充电桩）"
        if not skip_flip:
            if flip_code > 0 and flip_ch in ("gait", "motion_state") and self._publish_head_tail_flip is not None:
                try:
                    self._publish_head_tail_flip(flip_ch, flip_code)
                    flip_note = f"已下发原厂头尾切换 {flip_ch}=0x{flip_code:X}，等待 {wait_s:.1f}s"
                    time.sleep(max(0.2, min(4.0, wait_s)))
                    with self._lock:
                        self.head_tail_flipped = True
                except Exception as exc:
                    flip_note = f"原厂换向异常({exc})，已自动切自研屁股变头倒行"
                    self._set_reverse_return(True)
            else:
                self._set_reverse_return(True)
                with self._lock:
                    self.head_tail_flipped = True
        else:
            self._set_reverse_return(False)
            flip_note = "常规车头向前返航至充电桩"

        # 5. 解除灭火驻停锁并下发沿原路返回充电桩路径
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish(targets, reason="fire_return_to_dock")
        with self._lock:
            if ok:
                self.state = "RETURNING"
                self.return_started_ts = time.time()
                self._last_publish_ts = self.return_started_ts
                self.active_fire_path = info.get("waypoints") or []
                self.message = (
                    f"🔄 火警已解除！屁股变头沿原路 {len(targets)} 点返回充电桩 ({dock_xy[0]:.2f}, {dock_xy[1]:.2f})"
                    f"（下次点击「开始执行」后重新开启火源报警）"
                )
            else:
                self.state = "IDLE"
                self.message = f"火警已解除，但返航充电桩路径规划失败：{info.get('error', 'unknown')}"
        self._broadcast_state()
        self._log(f"Forced return to dock triggered: targets={targets}, ok={ok}, reloc={reloc_info}")
        return {"ok": ok, "error": "" if ok else info.get("error", ""), "flip_note": flip_note, "reloc": reloc_info, "fire_mission": self.snapshot()}

    def pause_for_manual(self):
        """遥控器切常规模式时暂停屁股变头返航，保留剩余航点待切回导航模式后自动继续。"""
        with self._lock:
            if self.state == "RETURNING":
                self._manual_paused_return = True
                self.message = "🕹 遥控器已切常规模式，屁股变头返航充电已暂停（切回导航模式后自动继续）"
        self._broadcast_state()

    def resume_after_manual(self):
        """遥控器切回导航模式后，自动从当前位置续跑屁股变头返航充电桩！"""
        with self._lock:
            if not self._manual_paused_return or self.state != "RETURNING":
                return False
            self._manual_paused_return = False
            ret_wps = [list(p) for p in self.return_waypoints]
        if not ret_wps:
            return False
        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        targets = self._remaining_return_targets(ret_wps, rp)
        self._set_reverse_return(True)
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish(targets, reason="fire_return_manual_resume")
        with self._lock:
            self._last_publish_ts = time.time()
            if ok:
                self.active_fire_path = info.get("waypoints") or []
                self.message = f"🔄 遥控器已切回导航模式，继续屁股变头返回充电桩（剩余 {len(targets)} 点）"
        self._broadcast_state()
        self._log(f"Resumed rear-first return to dock after manual override: targets={targets}, ok={ok}")
        return ok

    def _remaining_return_targets(self, ret_wps, rp):
        if not ret_wps:
            dock = self._get_dock_pose() or {"x": 8.505, "y": -4.176}
            return [[round(float(dock["x"]), 3), round(float(dock["y"]), 3)]]
        if rp is None or len(ret_wps) == 1:
            return [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in ret_wps]
        rx, ry = float(rp["x"]), float(rp["y"])
        # 找到距当前位置最近的返航点，从该点往后继续直到充电桩（剔除 <=0.5m 的过近点）
        best_i = min(range(len(ret_wps)), key=lambda i: math.hypot(ret_wps[i][0] - rx, ret_wps[i][1] - ry))
        tail = ret_wps[best_i:]
        out = []
        for p in tail:
            if not out and math.hypot(p[0] - rx, p[1] - ry) <= 0.50 and len(tail) > 1:
                continue
            out.append([round(float(p[0]), 3), round(float(p[1]), 3)])
        if not out:
            out = [[round(float(ret_wps[-1][0]), 3), round(float(ret_wps[-1][1]), 3)]]
        return out

    def clear_alarm(self):
        # 必须先中止转向并释放 fire_hold（Super-LIO 释放瞬间会清零速度并交给 IMU ZUPT 锁住），
        # 再短暂观察真实位姿是否漂移/发散，避免在 fire_hold 钳位状态下误判无需重定位！
        self._turn_cancel_evt.set()
        self._set_fire_hold(False)
        self._set_reverse_return(False)
        time.sleep(0.25)
        reloc_info = self._ensure_pose_recovered_from_anchor(reason="clear_alarm", max_wait_sec=3.2)
        with self._lock:
            self.state = "IDLE"
            self.fire_detection_armed = False
            self.approach_phase = "final"
            self.lock_stage = "none"
            self._refocus_samples = []
            self.coarse_fire_world = None
            self.fine_fire_world = None
            self.head_tail_flipped = False
            self.message = "火警已解除并屏蔽新火警（下次点击「开始执行」后恢复火警监控）"
            self.fire_world = None
            self.standoff_world = None
            self.edge_turn_world = None
            self.active_fire_path = []
            self.orin_notified = False
            self.orin_notify_msg = ""
            self._udp_streak = 0
            self._hard_stop_streak = 0
            self._closing_edge_streak = 0
            self._arrived_far_samples = []
            self._far_unlock_count = 0
            self._approach_retry_count = 0
        self._broadcast_state()
        self._log(f"Fire alarm cleared (reloc={reloc_info}).")
        return {"ok": True, "reloc": reloc_info, "fire_mission": self.snapshot()}

    def update_config(self, cfg):
        with self._lock:
            if "standoff_m" in cfg:
                self.standoff_m = max(0.5, min(3.5, float(cfg["standoff_m"])))
            if "orin_arrived_url" in cfg:
                self.orin_arrived_url = str(cfg["orin_arrived_url"] or "").strip()
            if "head_tail_flip_channel" in cfg:
                ch = str(cfg["head_tail_flip_channel"]).strip().lower()
                if ch in ("gait", "motion_state", "none"):
                    self.head_tail_flip_channel = ch
            if "head_tail_flip_code" in cfg:
                raw = cfg["head_tail_flip_code"]
                self.head_tail_flip_code = int(raw, 0) if isinstance(raw, str) else int(raw)
            if "head_tail_wait_sec" in cfg:
                self.head_tail_wait_sec = max(0.2, min(5.0, float(cfg["head_tail_wait_sec"])))
        self._broadcast_state()
        return {"ok": True, "fire_mission": self.snapshot()}

    # ------------------------------------------------------------------
    # 后台 UDP :9100 监听与 2 Hz 状态巡检线程
    # ------------------------------------------------------------------
    def _udp_loop(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", self.udp_port))
            sock.settimeout(0.5)
            self._sock = sock
            self._log(f"Listening for Orin fire pose UDP on 0.0.0.0:{self.udp_port}")
        except Exception as exc:
            self._log(f"UDP :{self.udp_port} bind failed (HTTP/ROS2 still active): {exc}")
            return

        while not self._stop_evt.is_set():
            try:
                raw, _addr = sock.recvfrom(8192)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                payload = json.loads(raw.decode("utf-8"))
            except Exception:
                continue
            if not isinstance(payload, dict):
                continue

            event = str(payload.get("event") or "").strip().lower()
            if event == "extinguish_done":
                self.on_extinguish_done(note="Orin UDP")
                continue

            if not self.fire_detection_armed or self._is_manual_override():
                self._udp_streak = 0
                continue

            if payload.get("detected") and payload.get("confirmed", True):
                now = time.time()
                if now - self._udp_last_rx > 1.5:
                    self._udp_streak = 0
                self._udp_last_rx = now
                self._udp_streak += 1
                # 连续 2 帧确认（~0.4s @ 5Hz）后自动接管，防止单帧误检
                if self._udp_streak >= 2:
                    self.on_fire_alert(payload, from_udp=True)
            else:
                self._udp_streak = 0

    def _tick_loop(self):
        while not self._stop_evt.is_set():
            time.sleep(0.5)
            try:
                live = self._get_live_state() or {}
                rp = live.get("robot_pose")
                rs = str(live.get("route_status") or "")
                now = time.time()

                arrived_fire_now = False
                edge_turn_tick_args = None
                finish_coarse_lock_now = False
                enter_refocus_now = False
                finish_refocus_now = False
                retry_approach_now = False
                retry_target = None
                retry_return_now = False
                retry_return_wps = None
                returned_now = False
                with self._lock:
                    if self.state == "IDLE":
                        self._update_patrol_progress_locked(rp)
                    elif self.state == "PATROL_CLOSING" and self.fire_world is not None and rp is not None:
                        self._update_patrol_progress_locked(rp)
                        fx_b, fy_b, dist_p = self._world_to_base_xy(self.fire_world, rp)
                        u_l, u_r, at_edge, near_hard, edge_side = self._project_fire_to_stereo_px(fx_b, fy_b)
                        cam_dropout = (now - self._closing_last_cam_ts) >= 0.70
                        route_ended = rs in ("REACHED", "STALLED", "BLOCKED")
                        reached_edge_pt = (
                            self.edge_turn_world is not None
                            and math.hypot(float(rp["x"]) - self.edge_turn_world["x"], float(rp["y"]) - self.edge_turn_world["y"]) <= 0.45
                        )
                        should_turn_tick = (
                            reached_edge_pt
                            or (at_edge and (cam_dropout or not self._closing_is_cam_stream))
                            or near_hard
                            or dist_p <= max(self.standoff_m + 0.45, 2.25)
                            or (fx_b <= 0.80 and dist_p <= 8.0)
                            or route_ended
                            or (self._closing_is_cam_stream and (now - self._closing_last_cam_ts) >= 2.2)
                        )
                        if should_turn_tick:
                            r_txt = (
                                f"到达边缘转向点 ({self.edge_turn_world['x']:.2f},{self.edge_turn_world['y']:.2f})"
                                if reached_edge_pt
                                else (
                                    f"{'左' if edge_side == 'left' else '右'}相机边缘(投影 uL={u_l:.0f}/uR={u_r:.0f})"
                                    if (at_edge or near_hard)
                                    else (
                                        f"正前近距 {dist_p:.1f}m"
                                        if dist_p <= max(self.standoff_m + 0.45, 2.25)
                                        else (
                                            f"平行最近点 fx={fx_b:.1f}m"
                                            if fx_b <= 0.80
                                            else (f"原路线结束({rs})" if route_ended else "双目脱出视野")
                                        )
                                    )
                                )
                            )
                            edge_turn_tick_args = (dict(self.fire_world), rp, self._closing_is_cam_stream, r_txt)
                    elif self.state == "COARSE_LOCKING":
                        el = now - self._lock_start_ts
                        n_s = len(self._refocus_samples)
                        if (el >= self.coarse_lock_sec and n_s >= 3) or (el >= self.lock_max_wait_sec and n_s >= 1):
                            finish_coarse_lock_now = True
                        elif el >= self.lock_max_wait_sec and n_s == 0:
                            self.message = (
                                "⚠️ 急停粗定位等待中：停稳后暂未持续捕捉到静止火源，已保持安全驻停"
                                "（若火源再次出现将自动锁定，误报可点「解除火警」）"
                            )
                        else:
                            rem = max(0.0, self.coarse_lock_sec - el)
                            self.message = (
                                f"🛑 首次报警急停静止粗定位中（剩余 {rem:.1f}s，已采静止帧 {n_s} 帧，"
                                f"不采用运动中跳变坐标）..."
                            )
                    elif self.state == "APPROACHING_FIRE" and self.standoff_world is not None:
                        dist = math.hypot(rp["x"] - self.standoff_world["x"], rp["y"] - self.standoff_world["y"]) if rp else 999.0
                        elapsed_pub = now - self._last_publish_ts
                        # 严格防误判到达：必须实际靠近抵近点 (<=0.65m，或规划器 REACHED 且距抵近点 <=1.15m)！
                        if elapsed_pub >= 1.5 and (dist <= 0.65 or (rs == "REACHED" and dist <= 1.15)):
                            self._approach_retry_count = 0
                            if self.approach_phase == "coarse":
                                enter_refocus_now = True
                            else:
                                arrived_fire_now = True
                        elif (
                            elapsed_pub >= 2.8
                            and dist > 1.15
                            and rs in ("STALLED", "BLOCKED", "REACHED", "GOAL_MISSED")
                            and not live.get("estop_active")
                            and self._approach_retry_count < 4
                        ):
                            retry_approach_now = True
                            retry_target = [self.standoff_world["x"], self.standoff_world["y"]]
                            self._approach_retry_count += 1
                    elif self.state == "REFOCUSING":
                        el = now - self._refocus_start_ts
                        n_s = len(self._refocus_samples)
                        if (el >= self.refocus_hold_sec and n_s >= 3) or el >= self.lock_max_wait_sec:
                            finish_refocus_now = True
                        else:
                            rem = max(0.0, self.refocus_hold_sec - el)
                            self.message = (
                                f"🔍 已抵达 {self.coarse_standoff_m:.1f}m 停稳精定位中（剩余 {rem:.1f}s，"
                                f"已采静止帧 {n_s} 帧）..."
                            )
                    elif self.state == "RETURNING" and self.return_waypoints:
                        if self._is_manual_override() or self._manual_paused_return:
                            pass
                        else:
                            goal = self.return_waypoints[-1]
                            dist = math.hypot(rp["x"] - goal[0], rp["y"] - goal[1]) if rp else 999.0
                            el_ret = now - self._last_publish_ts
                            if el_ret >= 2.0 and (dist <= 0.65 or (rs == "REACHED" and dist <= 1.05)):
                                returned_now = True
                                self.state = "RETURNED"
                                self.head_tail_flipped = False
                                self.active_fire_path = []
                                self.message = (
                                    "✓ 屁股变头已沿原路返回充电桩！正自动切回车头朝前、转正朝向并进桩充电"
                                    "（下次点击「开始执行」后重新开启火源报警）"
                                )
                            elif (
                                el_ret >= 3.0
                                and dist > 1.05
                                and rs in ("STALLED", "BLOCKED", "REACHED", "GOAL_MISSED")
                                and not live.get("estop_active")
                                and self._return_retry_count < 6
                            ):
                                retry_return_now = True
                                retry_return_wps = [list(p) for p in self.return_waypoints]
                                self._return_retry_count += 1

                if edge_turn_tick_args is not None:
                    self._start_turn_to_fire(*edge_turn_tick_args)
                elif finish_coarse_lock_now:
                    self._finish_coarse_lock_and_approach(rp)
                elif retry_approach_now and retry_target is not None:
                    self._set_reverse_return(False)
                    self._set_fire_hold(False)
                    ok, info = self._plan_and_publish([retry_target], reason="fire_approach_retry")
                    with self._lock:
                        self._last_publish_ts = time.time()
                        if ok:
                            self.active_fire_path = info.get("waypoints") or []
                            self.message = f"🔄 赴火路径遇到短暂阻挡，自动重试第 {self._approach_retry_count} 次继续抵近..."
                    self._broadcast_state()
                    self._log(f"Auto-retried fire approach #{self._approach_retry_count}: target={retry_target}, ok={ok}")
                elif enter_refocus_now:
                    self._enter_refocus_pause(rp)
                elif finish_refocus_now:
                    self._finish_refocus_and_approach_final(rp)
                elif arrived_fire_now:
                    self._enter_arrived_fire(rp)
                elif retry_return_now and retry_return_wps is not None:
                    targets_r = self._remaining_return_targets(retry_return_wps, rp)
                    self._set_reverse_return(True)
                    self._set_fire_hold(False)
                    ok, info = self._plan_and_publish(targets_r, reason="fire_return_retry")
                    with self._lock:
                        self._last_publish_ts = time.time()
                        if ok:
                            self.active_fire_path = info.get("waypoints") or []
                            self.message = f"🔄 屁股变头返航充电遇阻，自动重试第 {self._return_retry_count} 次继续回充电桩..."
                    self._broadcast_state()
                    self._log(f"Auto-retried rear-first return to dock #{self._return_retry_count}: ok={ok}")
                elif returned_now:
                    self._set_reverse_return(False)
                    self._broadcast_state()
                    self._log("Returned to charging dock; reverse-return OFF -> handing off to dock yaw-align & charge!")
                    if self._on_returned_to_dock is not None:
                        threading.Thread(target=self._on_returned_to_dock, daemon=True).start()
                elif (now - self._last_state_broadcast_ts) >= 1.0:
                    self._broadcast_state()
            except Exception:
                pass

    def _median_fire_world(self, samples):
        xs = sorted(s[0] for s in samples)
        ys = sorted(s[1] for s in samples)
        zs = sorted(s[2] for s in samples)
        mid = len(samples) // 2
        return {"x": round(xs[mid], 3), "y": round(ys[mid], 3), "z": round(zs[mid], 3)}

    def _finish_coarse_lock_and_approach(self, rp):
        """急停 >=2.0s 静止粗定位完成：记忆中位数火源位置，再避障前往 2.5m（或已近则直抵 1.2m）。"""
        with self._lock:
            samples = list(self._refocus_samples)
            st_m = self.standoff_m
            coarse_m = self.coarse_standoff_m
            vis_n = self.highest_visited_idx + 1
        if not samples or not rp:
            return
        fw = self._median_fire_world(samples)
        dx = fw["x"] - float(rp["x"])
        dy = fw["y"] - float(rp["y"])
        dist = math.hypot(dx, dy)
        with self._lock:
            self.coarse_fire_world = fw
            self.fire_world = fw
            self.lock_stage = "coarse"
            self._refocus_samples = []

        if dist <= st_m + 0.30:
            with self._lock:
                self.fine_fire_world = fw
                self.lock_stage = "fine"
                self.approach_phase = "final"
                self.standoff_world = {
                    "x": round(float(rp["x"]), 3),
                    "y": round(float(rp["y"]), 3),
                    "z": round(float(rp.get("z", 0.0)), 3),
                    "yaw": round(math.atan2(dy, dx), 4) if dist > 0.1 else round(float(rp.get("yaw", 0.0)), 4),
                }
            if self._publish_fire_pose:
                try:
                    self._publish_fire_pose(fw, self.standoff_world)
                except Exception:
                    pass
            self._enter_arrived_fire(rp)
            return

        need_fine_stop = dist > max(coarse_m + 1.50, 4.50)
        target_standoff = coarse_m if need_fine_stop else st_m
        ux, uy = dx / max(1e-6, dist), dy / max(1e-6, dist)
        sw = {
            "x": round(fw["x"] - target_standoff * ux, 3),
            "y": round(fw["y"] - target_standoff * uy, 3),
            "z": round(float(rp.get("z", 0.0)), 3),
            "yaw": round(math.atan2(dy, dx), 4),
        }
        with self._lock:
            self.standoff_world = sw
            self.approach_phase = "coarse" if need_fine_stop else "final"
            self.state = "APPROACHING_FIRE"
            self._hard_stop_streak = 0
            if need_fine_stop:
                self.message = (
                    f"🔥 静止粗定位已记忆（{len(samples)}帧中位数: {fw['x']:.2f}, {fw['y']:.2f}，距{dist:.1f}m）！"
                    f"正避障抵近 {coarse_m:.1f}m 停稳精定位（运动中锁定该坐标不跳变）"
                    + (f"（返航 WP{vis_n}→WP1）" if vis_n > 0 else "")
                )
            else:
                self.message = (
                    f"🔥 近距静止定位已记忆（{len(samples)}帧中位数: {fw['x']:.2f}, {fw['y']:.2f}，距{dist:.1f}m）！"
                    f"正避障抵近 {st_m:.1f}m 灭火点"
                    + (f"（返航 WP{vis_n}→WP1）" if vis_n > 0 else "")
                )
        if self._publish_fire_pose:
            try:
                self._publish_fire_pose(fw, sw)
            except Exception:
                pass
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish([[sw["x"], sw["y"]]], reason="fire_coarse_approach")
        with self._lock:
            self._last_publish_ts = time.time()
            if ok:
                self.active_fire_path = info.get("waypoints") or []
            else:
                self.message = f"🔥 粗定位已记忆但路径规划失败：{info.get('error', 'unknown')}（已驻停保护）"
        if not ok:
            self._set_fire_hold(True)
            if self._stop_nav is not None:
                try:
                    self._stop_nav()
                except Exception:
                    pass
        self._broadcast_state()
        self._log(
            f"Coarse stationary lock DONE ({len(samples)} samples): fire={fw}, dist={dist:.2f}m, "
            f"phase={'coarse->2.5m' if need_fine_stop else 'final->1.2m'}, standoff={sw}, plan_ok={ok}"
        )

    def _enter_refocus_pause(self, rp):
        """抵达 2.5m 处刹停站稳 >=2.0 秒，让红外双目在零晃动下精定位确认并记忆火源精确位置。"""
        self._set_fire_hold(True)
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        with self._lock:
            self.state = "REFOCUSING"
            self._refocus_start_ts = time.time()
            self._refocus_samples = []
            self._hard_stop_streak = 0
            self.message = (
                f"🔍 已抵达火源前 {self.coarse_standoff_m:.1f}m，急停站稳 {self.refocus_hold_sec:.1f}s "
                f"进行静止精定位（取中位数更新记忆坐标）..."
            )
        self._broadcast_state()
        self._log(f"Paused at {self.coarse_standoff_m:.1f}m for {self.refocus_hold_sec:.1f}s stationary FINE lock.")

    def _finish_refocus_and_approach_final(self, rp):
        """对 2.5m 静止精定位期样本取中位数，更新记忆火源坐标后再精准抵近 1.2m 灭火点（运动中不改写）。"""
        with self._lock:
            samples = list(self._refocus_samples)
            fw = dict(self.fire_world) if self.fire_world else None
            st_m = self.standoff_m
        if samples:
            fw = self._median_fire_world(samples)
        if not fw or not rp:
            self._enter_arrived_fire(rp)
            return
        dx = fw["x"] - float(rp["x"])
        dy = fw["y"] - float(rp["y"])
        dist = math.hypot(dx, dy)
        with self._lock:
            self.fine_fire_world = fw
            self.fire_world = fw
            self.lock_stage = "fine"
            self._refocus_samples = []
        if dist <= st_m + 0.35:
            with self._lock:
                self.approach_phase = "final"
            self._enter_arrived_fire(rp)
            return
        ux, uy = dx / dist, dy / dist
        sw = {
            "x": round(fw["x"] - st_m * ux, 3),
            "y": round(fw["y"] - st_m * uy, 3),
            "z": round(float(rp.get("z", 0.0)), 3),
            "yaw": round(math.atan2(dy, dx), 4),
        }
        with self._lock:
            self.standoff_world = sw
            self.approach_phase = "final"
            self.state = "APPROACHING_FIRE"
            self._hard_stop_streak = 0
            src_txt = f"静止精定位完成（{len(samples)} 帧中位数）" if samples else "沿用静止粗定位坐标"
            self.message = (
                f"🎯 {src_txt}，记忆火源 ({fw['x']:.2f}, {fw['y']:.2f})，"
                f"正精准抵近至 {st_m:.1f}m 灭火点（运动中锁定不跳变）！"
            )
        if self._publish_fire_pose:
            try:
                self._publish_fire_pose(fw, sw)
            except Exception:
                pass
        self._set_reverse_return(False)
        self._set_fire_hold(False)
        time.sleep(0.05)
        ok, info = self._plan_and_publish([[sw["x"], sw["y"]]], reason="fire_final_approach")
        with self._lock:
            self._last_publish_ts = time.time()
            if ok:
                self.active_fire_path = info.get("waypoints") or []
            else:
                self.message = f"最终抵近规划失败 ({info.get('error', '')})，原地安全驻停"
        if not ok:
            self._enter_arrived_fire(rp)
        else:
            self._broadcast_state()
            self._log(f"Fine stationary lock DONE ({len(samples)} samples): fire={fw}, advancing to {st_m:.1f}m standoff {sw}")

    def _broadcast_state(self):
        self._last_state_broadcast_ts = time.time()
        if self._publish_mission_state:
            try:
                self._publish_mission_state(self.snapshot())
            except Exception:
                pass

    def snapshot(self):
        with self._lock:
            alarm_flashing = self.state in (
                "PATROL_CLOSING", "TURNING_TO_FIRE", "COARSE_LOCKING",
                "APPROACHING_FIRE", "REFOCUSING", "ARRIVED_FIRE", "EXTINGUISHED_WAIT_RETURN"
            )
            return {
                "state": self.state,
                "approach_phase": self.approach_phase,
                "lock_stage": self.lock_stage,
                "fire_detection_armed": bool(self.fire_detection_armed),
                "lock_samples": len(self._refocus_samples),
                "coarse_fire_world": dict(self.coarse_fire_world) if self.coarse_fire_world else None,
                "fine_fire_world": dict(self.fine_fire_world) if self.fine_fire_world else None,
                "active": self.state not in ("IDLE", "RETURNED"),
                "alarm_flashing": alarm_flashing,
                "message": self.message,
                "fire_world": dict(self.fire_world) if self.fire_world else None,
                "standoff_world": dict(self.standoff_world) if self.standoff_world else None,
                "edge_turn_world": dict(self.edge_turn_world) if self.edge_turn_world else None,
                "fire_anchor_pose": dict(self.fire_anchor_pose) if self.fire_anchor_pose else None,
                "standoff_m": self.standoff_m,
                "confidence": round(self.confidence, 3),
                "max_temp_c": self.max_temp_c,
                "source": self.source,
                "detected_ts": self.detected_ts,
                "arrived_ts": self.arrived_ts,
                "extinguished_ts": self.extinguished_ts,
                "orin_notified": self.orin_notified,
                "orin_notify_msg": self.orin_notify_msg,
                "patrol_count": len(self.patrol_waypoints),
                "highest_visited_idx": self.highest_visited_idx,
                "visited_label": f"WP1..WP{self.highest_visited_idx + 1}" if self.highest_visited_idx >= 0 else "起点",
                "return_waypoints": [list(p) for p in self.return_waypoints],
                "active_fire_path": [list(p) for p in self.active_fire_path],
                "head_tail_flip_channel": self.head_tail_flip_channel,
                "head_tail_flip_code": self.head_tail_flip_code,
                "head_tail_flip_code_hex": (
                    f"0x{self.head_tail_flip_code:X}"
                    if self.head_tail_flip_code > 0
                    else "自研屁股变头倒行(就绪)"
                ),
                "head_tail_flipped": self.head_tail_flipped,
                "udp_port": self.udp_port,
                "orin_arrived_url": self.orin_arrived_url,
            }
