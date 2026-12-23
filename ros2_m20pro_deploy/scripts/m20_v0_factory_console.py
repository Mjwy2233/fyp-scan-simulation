#!/usr/bin/env python3
"""
山猫 M20 Pro 原厂模式控制台 v0 (运行于 NOS 10.21.31.106:8091)
仿照「山猫 M20 控制台」设计，专为云深处原厂建图与导航栈打造：
  - 模式 1：原厂录制地图（自动停我方 GOS 导航 -> sudo drmap mapping -> stop_mapping -> drmap apply）
  - 模式 2：原厂地图预览、航点设置与实机执行（2D 栅格地图实时可视化、实时位姿与 /path_Astar、
            多点航点巡检下发 /GOAL_GLOBAL、避障/直线切换 /planner_mode、一键取消/急停）
"""

import io
import json
import math
import os
import re
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import yaml
from PIL import Image

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    _HAS_RCLPY = True
except Exception:
    _HAS_RCLPY = False

try:
    from drdds.msg import BatteryData, LocationStatus, MotionInfo, PlannerStatus
    _HAS_DRDDS_MSG = True
except Exception:
    _HAS_DRDDS_MSG = False

PORT = int(os.environ.get("M20_V0_PORT", "8091"))
MAPS_ROOT = Path(os.environ.get("M20_V0_MAPS_ROOT", "/var/opt/robot/data/maps"))
BASE_DIR = Path(os.environ.get("M20_V0_DIR", "/home/user/m20_v0"))
LOG_DIR = BASE_DIR / "logs"
ROUTES_DIR = BASE_DIR / "routes"
GOAL_CLI = Path(os.environ.get("M20_V0_GOAL_CLI", str(BASE_DIR / "m20_v0_goal_cli")))
GOS_HOST = os.environ.get("M20_GOS_HOST", "10.21.31.104")
GOS_USER = os.environ.get("M20_GOS_USER", "user")
SUDO_PASS = os.environ.get("M20_SUDO_PASS", "'")

ASKPASS_PATH = Path("/tmp/m20_v0_gos_askpass.sh")
MAPPING_LOG = LOG_DIR / "drmap_mapping.log"

LOG_DIR.mkdir(parents=True, exist_ok=True)
ROUTES_DIR.mkdir(parents=True, exist_ok=True)


def ensure_askpass():
    if not ASKPASS_PATH.exists():
        ASKPASS_PATH.write_text(f"#!/bin/sh\nprintf \"%s\\n\" \"{SUDO_PASS}\"\n", encoding="utf-8")
        ASKPASS_PATH.chmod(0o700)


def run_shell(cmd_str, timeout=30):
    proc = subprocess.run(
        ["bash", "-lc", cmd_str],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
    )
    return proc.returncode, proc.stdout


def run_sudo(cmd_str, timeout=60):
    # 使用 stdin 传入密码，避免交互阻塞
    proc = subprocess.run(
        ["sudo", "-S", "bash", "-lc", cmd_str],
        input=f"{SUDO_PASS}\n",
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
    )
    out = re.sub(r"\[sudo\] password for [^:]+:\s*", "", proc.stdout or "")
    return proc.returncode, out


def stop_gos_custom_stack():
    """切换到原厂模式前，自动停止 GOS 上的自研 SCAN-Planner 导航任务，避免 /NAV_CMD 冲突。"""
    ensure_askpass()
    env = os.environ.copy()
    env["SSH_ASKPASS"] = str(ASKPASS_PATH)
    env["SSH_ASKPASS_REQUIRE"] = "force"
    env["DISPLAY"] = "1"
    remote = (
        "SCRIPT=/var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2/scripts/m20_gos.sh; "
        "if [ -x \"$SCRIPT\" ]; then \"$SCRIPT\" stop || true; fi"
    )
    try:
        proc = subprocess.run(
            [
                "ssh",
                "-o", "StrictHostKeyChecking=no",
                "-o", "ConnectTimeout=4",
                f"{GOS_USER}@{GOS_HOST}",
                remote,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=18,
            env=env,
        )
        return proc.returncode == 0, (proc.stdout or "").strip()
    except Exception as exc:
        return False, f"跳过/无法连 GOS ({exc})"


def run_goal_cli(args, timeout=12):
    if not GOAL_CLI.is_file():
        return False, {"ok": False, "error": f"缺少 {GOAL_CLI}"}
    try:
        # 必须通过 sudo 执行：NOS 原厂 global_planner / planner 以 root 运行，
        # FastDDS SHM (/dev/shm/fast_datasharing_*) 需要 root 权限才能收发服务回包。
        proc = subprocess.run(
            ["sudo", "-S", str(GOAL_CLI)] + [str(a) for a in args],
            input=f"{SUDO_PASS}\n",
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout,
        )
        out = re.sub(r"\[sudo\] password for [^:]+:\s*", "", proc.stdout or "").strip()
        for line in reversed(out.splitlines()):
            line = line.strip()
            if line.startswith("{") and line.endswith("}"):
                data = json.loads(line)
                return bool(data.get("ok")), data
        return proc.returncode == 0, {"ok": proc.returncode == 0, "raw": out}
    except Exception as exc:
        return False, {"ok": False, "error": str(exc)}


def get_service_states():
    svcs = ["localization.service", "global_planner.service", "planner.service"]
    res = {}
    for s in svcs:
        rc, out = run_shell(f"systemctl is-active {s} 2>/dev/null || true", timeout=5)
        val = (out.strip().splitlines()[-1] if out.strip() else "unknown")
        res[s.replace(".service", "")] = val
    return res


def get_active_map_name():
    active = MAPS_ROOT / "active"
    if active.exists():
        try:
            return active.resolve().name
        except Exception:
            return active.name
    return ""


def parse_map_meta(map_dir: Path):
    yaml_path = map_dir / "occ_grid.yaml"
    pgm_path = map_dir / "occ_grid.pgm"
    if not yaml_path.is_file() or not pgm_path.is_file():
        return None
    try:
        meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8", errors="ignore")) or {}
        with Image.open(pgm_path) as im:
            w, h = im.size
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        return {
            "name": map_dir.name,
            "path": str(map_dir),
            "resolution": float(meta.get("resolution", 0.05)),
            "origin_x": float(origin[0]) if len(origin) > 0 else 0.0,
            "origin_y": float(origin[1]) if len(origin) > 1 else 0.0,
            "width": int(w),
            "height": int(h),
            "negate": int(meta.get("negate", 0)),
            "occupied_thresh": float(meta.get("occupied_thresh", 0.65)),
            "free_thresh": float(meta.get("free_thresh", 0.196)),
            "mtime": int(yaml_path.stat().st_mtime),
            "has_pcd": (map_dir / "full_cloud.pcd").is_file(),
        }
    except Exception:
        return None


def list_factory_maps():
    if not MAPS_ROOT.is_dir():
        return []
    active_name = get_active_map_name()
    items = []
    for child in sorted(MAPS_ROOT.iterdir(), key=lambda p: p.stat().st_mtime if p.exists() else 0, reverse=True):
        if child.name == "active" or child.is_symlink() or not child.is_dir():
            continue
        meta = parse_map_meta(child)
        if meta:
            meta["is_active"] = (child.name == active_name)
            items.append(meta)
    return items


_MAP_PNG_CACHE = {}


def render_map_png(map_name: str):
    if not map_name or map_name == "active":
        target = (MAPS_ROOT / "active").resolve()
    else:
        safe = os.path.basename(map_name)
        target = MAPS_ROOT / safe
    pgm_path = target / "occ_grid.pgm"
    if not pgm_path.is_file():
        return None
    st = pgm_path.stat()
    cache_key = (str(pgm_path), st.st_mtime_ns, st.st_size)
    if cache_key in _MAP_PNG_CACHE:
        return _MAP_PNG_CACHE[cache_key]

    with Image.open(pgm_path) as im:
        gray = im.convert("L")
        w, h = gray.size
        src = gray.tobytes()
        # 转换为与「山猫M20控制台」一致的高对比度清爽蓝白配色：
        # 障碍物(深灰/黑 <= 110) -> #1d4ed8 (蓝)
        # 未知区域(中灰 111..225) -> #f1f5f9 (浅灰蓝)
        # 可通行区域(亮白 >= 226) -> #ffffff (纯白)
        lut_r = bytes([29 if v <= 110 else (255 if v >= 226 else 241) for v in range(256)])
        lut_g = bytes([78 if v <= 110 else (255 if v >= 226 else 245) for v in range(256)])
        lut_b = bytes([216 if v <= 110 else (255 if v >= 226 else 249) for v in range(256)])
        r_img = gray.point(lut_r)
        g_img = gray.point(lut_g)
        b_img = gray.point(lut_b)
        rgb = Image.merge("RGB", (r_img, g_img, b_img))
        buf = io.BytesIO()
        rgb.save(buf, format="PNG", optimize=False)
        data = buf.getvalue()

    if len(_MAP_PNG_CACHE) > 8:
        _MAP_PNG_CACHE.clear()
    _MAP_PNG_CACHE[cache_key] = data
    return data


class TelemetryStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.ros_ready = False
        self.odom = {"valid": False, "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "ts": 0.0}
        self.trail = []
        self.astar_path = []
        self.astar_ts = 0.0
        self.global_status = None
        self.global_warning = None
        self.planner_status = None
        self.planner_warning = None
        self.loc_status = None
        self.vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.motion_state = None
        self.gait_state = None
        self.battery_pct = None
        self.battery_v = None
        self._ros_node = None
        self._initpose_pub = None

    def publish_initialpose(self, x: float, y: float, yaw: float):
        if not _HAS_RCLPY or self._ros_node is None or self._initpose_pub is None:
            return False, "ROS 2 /initialpose 发布器尚未就绪"
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(float(yaw) * 0.5)
        msg.pose.pose.orientation.w = math.cos(float(yaw) * 0.5)
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.06853891909122467
        msg.pose.covariance = cov
        for _ in range(3):
            msg.header.stamp = self._ros_node.get_clock().now().to_msg()
            self._initpose_pub.publish(msg)
            time.sleep(0.08)
        self.clear_trail()
        return True, f"已向原厂定位下发重定位初值 /initialpose: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)"

    def update_odom(self, x, y, z, yaw):
        now = time.time()
        finite_in_range = (
            math.isfinite(x) and math.isfinite(y)
            and abs(x) < 2000.0 and abs(y) < 2000.0
        )
        with self.lock:
            self.odom = {
                "valid": finite_in_range,
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
                "ts": now,
                "unlocalized": (not finite_in_range),
            }
            if finite_in_range and (
                not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.12
            ):
                self.trail.append([round(x, 3), round(y, 3)])
                if len(self.trail) > 600:
                    self.trail = self.trail[-600:]

    def clear_trail(self):
        with self.lock:
            self.trail = []

    def snapshot(self):
        now = time.time()
        with self.lock:
            od = dict(self.odom)
            od["age"] = round(now - od["ts"], 2) if od["ts"] > 0 else 999.0
            if od["age"] > 3.0:
                od["valid"] = False
            return {
                "ros_ready": self.ros_ready,
                "odom": od,
                "trail": list(self.trail[-300:]),
                "astar_path": list(self.astar_path) if (now - self.astar_ts < 30.0) else [],
                "global_status": self.global_status,
                "global_warning": self.global_warning,
                "planner_status": self.planner_status,
                "planner_warning": self.planner_warning,
                "loc_status": self.loc_status,
                "vel": dict(self.vel),
                "motion_state": self.motion_state,
                "gait_state": self.gait_state,
                "battery_pct": self.battery_pct,
                "battery_v": self.battery_v,
            }


def start_ros_telemetry(store: TelemetryStore):
    if not _HAS_RCLPY:
        return

    def worker():
        try:
            rclpy.init(args=None)
            node = Node("m20_v0_factory_console")
            qos_be = QoSProfile(
                depth=5,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            qos_rel = QoSProfile(
                depth=5,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            store._ros_node = node
            store._initpose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", qos_rel)

            def on_odom(msg: Odometry):
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                siny = 2.0 * (q.w * q.z + q.x * q.y)
                cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                yaw = math.atan2(siny, cosy)
                store.update_odom(float(p.x), float(p.y), float(p.z), float(yaw))

            def on_path(msg: RosPath):
                pts = []
                step = max(1, len(msg.poses) // 400)
                for ps in msg.poses[::step]:
                    pts.append([round(float(ps.pose.position.x), 3), round(float(ps.pose.position.y), 3)])
                if msg.poses:
                    last = msg.poses[-1].pose.position
                    pts.append([round(float(last.x), 3), round(float(last.y), 3)])
                with store.lock:
                    store.astar_path = pts
                    store.astar_ts = time.time()

            node.create_subscription(Odometry, "/ODOM", on_odom, qos_be)
            node.create_subscription(RosPath, "/path_Astar", on_path, qos_be)

            if _HAS_DRDDS_MSG:
                def on_gstatus(msg):
                    with store.lock:
                        store.global_status = int(msg.data.status)
                        store.global_warning = int(msg.data.warning_state)

                def on_pstatus(msg):
                    with store.lock:
                        store.planner_status = int(msg.data.status)
                        store.planner_warning = int(msg.data.warning_state)

                def on_lstatus(msg):
                    with store.lock:
                        store.loc_status = int(msg.data.total_status)

                def on_motion(msg):
                    with store.lock:
                        store.vel = {
                            "vx": round(float(msg.data.vel_x), 2),
                            "vy": round(float(msg.data.vel_y), 2),
                            "wz": round(float(msg.data.vel_yaw), 2),
                        }
                        try:
                            store.motion_state = int(msg.data.motion_state.state)
                        except Exception:
                            store.motion_state = str(msg.data.motion_state)
                        try:
                            store.gait_state = int(msg.data.gait_state.gait)
                        except Exception:
                            store.gait_state = str(msg.data.gait_state)

                def on_bat(msg):
                    try:
                        if msg.data:
                            pct = int(sum(int(b.battery_level) for b in msg.data) / len(msg.data))
                            volt = round(sum(float(b.voltage) for b in msg.data) / len(msg.data) * 0.01, 1)
                            with store.lock:
                                store.battery_pct = pct
                                store.battery_v = volt
                    except Exception:
                        pass

                node.create_subscription(PlannerStatus, "/GLOBAL_PLANNER_STATUS", on_gstatus, qos_be)
                node.create_subscription(PlannerStatus, "/PLANNER_STATUS", on_pstatus, qos_be)
                node.create_subscription(LocationStatus, "/LOCATION_STATUS", on_lstatus, qos_be)
                node.create_subscription(MotionInfo, "/MOTION_INFO", on_motion, qos_be)
                node.create_subscription(BatteryData, "/BATTERY_DATA", on_bat, qos_be)

            with store.lock:
                store.ros_ready = True
            rclpy.spin(node)
        except Exception as exc:
            print(f"[v0 ros telemetry error] {exc}", flush=True)

    threading.Thread(target=worker, daemon=True).start()


class V0Controller:
    def __init__(self, telemetry: TelemetryStore):
        self.telemetry = telemetry
        self.lock = threading.Lock()
        # 后台长任务状态（切模式/建图/存图/换图）
        self.busy = False
        self.busy_msg = ""
        self.last_action = ""
        self.last_ok = True
        self.last_output = ""

        # 建图状态
        self.mapping_proc = None
        self.mapping_name = ""
        self.mapping_started_ts = 0.0

        # 多航点巡检执行器状态
        self.mission_state = "IDLE"  # IDLE | RUNNING | REACHED | CANCELLED | FAILED
        self.mission_msg = "待机：点击左侧地图添加航点"
        self.mission_waypoints = []
        self.mission_idx = 0
        self.mission_mode = 1  # 1=自主避障, 0=直线导航
        self.mission_reach_tol = 0.60
        self.mission_stop_evt = threading.Event()
        self.mission_thread = None

        # 服务状态缓存
        self.svc_cache = {"data": {}, "ts": 0.0}

    def get_services(self, force=False):
        now = time.time()
        if not force and (now - self.svc_cache["ts"] < 3.0) and self.svc_cache["data"]:
            return self.svc_cache["data"]
        data = get_service_states()
        self.svc_cache = {"data": data, "ts": now}
        return data

    def is_mapping_running(self):
        if self.mapping_proc is not None and self.mapping_proc.poll() is None:
            return True
        rc, out = run_shell("pgrep -f 'drmap.*mapping|mapping_ddsnode|slam_mapping' >/dev/null && echo YES || echo NO", timeout=4)
        return out.strip().endswith("YES")

    def read_mapping_log(self, max_lines=40):
        if not MAPPING_LOG.is_file():
            return ""
        try:
            lines = MAPPING_LOG.read_text(encoding="utf-8", errors="replace").splitlines()
            return "\n".join(lines[-max_lines:])
        except Exception:
            return ""

    def start_job(self, desc, fn):
        with self.lock:
            if self.busy:
                return False, f"正在执行：{self.busy_msg}，请稍候"
            self.busy = True
            self.busy_msg = desc
            self.last_action = desc

        def runner():
            try:
                ok, out = fn()
                with self.lock:
                    self.last_ok = ok
                    self.last_output = out
            except Exception as exc:
                with self.lock:
                    self.last_ok = False
                    self.last_output = f"[EXCEPTION] {exc}"
            finally:
                with self.lock:
                    self.busy = False
                    self.busy_msg = ""
                self.get_services(force=True)

        threading.Thread(target=runner, daemon=True).start()
        return True, "started"

    def start_mapping(self, map_name: str, scene_mode: str):
        safe_name = re.sub(r"[^A-Za-z0-9_-]", "_", (map_name or "").strip()) or time.strftime("factory_%Y%m%d_%H%M")
        flag = "-o" if scene_mode == "outdoor" else "-i"

        def job():
            self.cancel_mission(silent=True)
            gos_ok, gos_out = stop_gos_custom_stack()
            MAPPING_LOG.write_text("", encoding="utf-8")
            log_f = open(MAPPING_LOG, "a", encoding="utf-8")
            proc = subprocess.Popen(
                ["sudo", "-S", "drmap", "mapping", "-n", safe_name, "-s", "-b", flag],
                stdin=subprocess.PIPE,
                stdout=log_f,
                stderr=subprocess.STDOUT,
                text=True,
            )
            try:
                proc.stdin.write(f"{SUDO_PASS}\n")
                proc.stdin.flush()
            except Exception:
                pass
            with self.lock:
                self.mapping_proc = proc
                self.mapping_name = safe_name
                self.mapping_started_ts = time.time()

            # 等待建图日志出现 Building map / 开始执行建图程序（最多 20s）
            ready = False
            for _ in range(10):
                time.sleep(2.0)
                txt = self.read_mapping_log(50)
                if "Building map" in txt or "开始执行建图程序" in txt:
                    ready = True
                    break
                if proc.poll() is not None:
                    break

            if ready:
                return True, f"原厂建图已就绪（{safe_name}，{'室外' if flag == '-o' else '室内'}模式）。GOS停机: {gos_ok}。现在请遥控慢走建图。"
            if proc.poll() is None:
                return True, f"drmap mapping 进程运行中（{safe_name}），请查看下方建图日志确认后遥控慢走。"
            return False, f"drmap mapping 启动失败，请确认机器狗已站立。\n{self.read_mapping_log(15)}"

        return self.start_job(f"模式 1: 启动原厂建图 ({safe_name})", job)

    def stop_mapping(self):
        def job():
            name = self.mapping_name
            rc1, out1 = run_sudo("drmap stop_mapping", timeout=35)
            time.sleep(3.0)
            rc2, out2 = run_sudo("drmap stop_mapping || true", timeout=35)

            # 轮询最新生成的地图目录（最多 90s）
            pattern = f"{name}-*" if name else "*"
            newest = None
            start_t = time.time()
            while time.time() - start_t < 90.0:
                cands = []
                for p in MAPS_ROOT.glob(pattern):
                    if p.is_dir() and not p.is_symlink() and (p / "occ_grid.yaml").is_file():
                        if p.stat().st_mtime >= self.mapping_started_ts - 5:
                            cands.append(p)
                if cands:
                    newest = max(cands, key=lambda p: p.stat().st_mtime)
                    break
                time.sleep(2.0)

            with self.lock:
                self.mapping_proc = None

            if not newest:
                return False, f"已发送 stop_mapping，但在 90s 内未检测到新生成的 occ_grid.yaml。\n{out1}\n{out2}"

            rc3, out3 = run_sudo(f"drmap apply '{newest}'", timeout=45)
            run_sudo("systemctl start localization.service global_planner.service planner.service", timeout=25)
            _MAP_PNG_CACHE.clear()
            ok = (rc3 == 0)
            return ok, f"建图保存并应用{'成功' if ok else '异常'}：{newest.name}\n{out3}".strip()

        return self.start_job("模式 1: 结束原厂建图并保存应用", job)

    def activate_factory_nav(self, map_name: str = ""):
        def job():
            self.cancel_mission(silent=True)
            logs = []
            gos_ok, gos_out = stop_gos_custom_stack()
            logs.append(f"[GOS停机] ok={gos_ok} {gos_out[:120]}")

            if map_name and map_name != get_active_map_name():
                target = MAPS_ROOT / os.path.basename(map_name)
                if not (target / "occ_grid.yaml").is_file():
                    return False, f"地图不存在或缺少 occ_grid.yaml: {map_name}"
                rc_a, out_a = run_sudo(f"drmap apply '{target}'", timeout=45)
                logs.append(f"[应用地图 {map_name}] rc={rc_a} {out_a.strip()[:160]}")
                _MAP_PNG_CACHE.clear()
                if rc_a != 0:
                    return False, "\n".join(logs)

            rc_s, out_s = run_sudo(
                "systemctl start localization.service global_planner.service planner.service",
                timeout=30,
            )
            time.sleep(1.5)
            svcs = self.get_services(force=True)
            logs.append(f"[原厂服务] {svcs} {out_s.strip()[:120]}")
            all_on = all(v == "active" for v in svcs.values())
            return all_on, "\n".join(logs)

        desc = f"模式 2: 启用原厂导航 ({map_name or get_active_map_name() or 'active'})"
        return self.start_job(desc, job)

    def start_mission(self, waypoints, planner_mode=1, start_index=0):
        if not waypoints:
            return False, "请先在地图上点击至少一个航点"
        svcs = self.get_services(force=True)
        if svcs.get("global_planner") != "active" or svcs.get("planner") != "active":
            return False, f"原厂规划服务未全部就绪（{svcs}），请先点击「🚀 启用原厂导航模式」"

        self.cancel_mission(silent=True)
        clean_wps = []
        od = self.telemetry.snapshot()["odom"]
        prev_x = od["x"] if od["valid"] else 0.0
        prev_y = od["y"] if od["valid"] else 0.0
        default_mode = 0 if int(planner_mode) == 0 else 1

        for idx, wp in enumerate(waypoints):
            x = float(wp["x"])
            y = float(wp["y"])
            if "yaw" in wp and wp["yaw"] is not None and str(wp["yaw"]) != "":
                yaw = float(wp["yaw"])
            else:
                dx, dy = x - prev_x, y - prev_y
                yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.05 else 0.0
            # 每点独立类型: "via" = 途经点(不停车连续通过), "stop" = 检查点(原厂停稳到位)
            wp_type = str(wp.get("type", "stop" if idx == len(waypoints) - 1 else "via")).lower()
            if wp_type not in ("via", "stop"):
                wp_type = "stop"
            # 每点可单独选导航模式 (1=自主避障, 0=直线), 未填则跟随全局
            wp_mode = wp.get("mode", None)
            if wp_mode in (0, 1, "0", "1"):
                wp_mode = int(wp_mode)
            else:
                wp_mode = default_mode
            clean_wps.append({
                "x": round(x, 3),
                "y": round(y, 3),
                "yaw": round(yaw, 3),
                "type": wp_type,
                "mode": wp_mode,
            })
            prev_x, prev_y = x, y

        start_index = max(0, min(int(start_index), len(clean_wps) - 1))

        self.mission_stop_evt.clear()
        with self.lock:
            self.mission_waypoints = clean_wps
            self.mission_idx = start_index
            self.mission_mode = default_mode
            self.mission_state = "RUNNING"
            self.mission_msg = f"正在下发航点 WP-{start_index + 1}/{len(clean_wps)}..."

        # 原厂所有运行态状态码：自主避障(1000/1001) + 直线导航(2001/2002/2003)
        ACTIVE_CODES = (1000, 1001, 2001, 2002, 2003)

        def runner():
            for idx in range(start_index, len(clean_wps)):
                if self.mission_stop_evt.is_set():
                    return
                wp = clean_wps[idx]
                is_last = (idx == len(clean_wps) - 1)
                # 最后一个点无论如何都需要停稳结束；中间点按用户选的 via / stop 执行
                is_via = (wp["type"] == "via") and (not is_last)
                wp_mode = wp["mode"]
                mode_label = "自主避障" if wp_mode == 1 else "直线导航"
                type_label = "途经不停车" if is_via else "停车检查点"

                with self.lock:
                    self.mission_idx = idx
                    self.mission_msg = (
                        f"下发 WP-{idx + 1}/{len(clean_wps)} ({wp['x']:.2f}, {wp['y']:.2f}) "
                        f"[{mode_label} · {type_label}]..."
                    )

                ok, res = run_goal_cli(
                    ["goal", wp["x"], wp["y"], wp["yaw"], wp_mode, 1 if is_via else 0],
                    timeout=12,
                )
                if not ok:
                    with self.lock:
                        self.mission_state = "FAILED"
                        self.mission_msg = f"下发 WP-{idx + 1} 失败：{res}"
                    return

                sent_ts = time.time()
                seen_active = False
                idle_streak = 0
                while not self.mission_stop_evt.is_set():
                    time.sleep(0.15)
                    snap = self.telemetry.snapshot()
                    od_now = snap["odom"]
                    p_st = snap.get("planner_status")
                    g_st = snap.get("global_status")
                    dist = None
                    dist_str = ""
                    if od_now["valid"]:
                        dist = math.hypot(od_now["x"] - wp["x"], od_now["y"] - wp["y"])
                        dist_str = f" · 距点 {dist:.2f} m"

                    # 1) 途经点（不停车）：在进入原厂近距微调刹车区(0.5m)前（<= 0.95m）即原子切换下一点，
                    #    利用 localPlanner V3.0.14 新目标原子替换机制直接连贯过渡，彻底避免停顿卡顿！
                    if is_via and dist is not None and dist <= 0.95 and (time.time() - sent_ts) >= 0.4:
                        break

                    if p_st in ACTIVE_CODES:
                        seen_active = True
                        idle_streak = 0
                        with self.lock:
                            self.mission_msg = (
                                f"原厂{mode_label}中：WP-{idx + 1}/{len(clean_wps)} [{type_label}]"
                                f"{dist_str} [status={p_st}]"
                            )
                    elif p_st in (1101, 2101, 2102):
                        seen_active = True
                        idle_streak = 0
                        with self.lock:
                            self.mission_msg = (
                                f"原厂提示遇障停顿 (status={p_st})：WP-{idx + 1}/{len(clean_wps)}{dist_str}"
                            )
                    elif p_st == 1102:
                        with self.lock:
                            self.mission_msg = (
                                f"原厂提示目标点在障碍物中 (status=1102)：WP-{idx + 1}/{len(clean_wps)}"
                            )
                    elif p_st == 999:
                        elapsed = time.time() - sent_ts
                        # 停车检查点：严格等待原厂 localPlanner 自己判定 goal_reached=true 切回 999
                        if seen_active or (elapsed >= 1.5 and dist is not None and dist <= 0.35):
                            idle_streak += 1
                            if idle_streak >= 2:
                                break
                    else:
                        with self.lock:
                            self.mission_msg = (
                                f"等待原厂响应：WP-{idx + 1}/{len(clean_wps)}{dist_str} "
                                f"[G={g_st}, L={p_st}]"
                            )

            if not self.mission_stop_evt.is_set():
                with self.lock:
                    self.mission_state = "REACHED"
                    self.mission_msg = f"巡检完成（共 {len(clean_wps)} 个航点）"

        t = threading.Thread(target=runner, daemon=True)
        self.mission_thread = t
        t.start()
        return True, "started"

    def cancel_mission(self, silent=False):
        self.mission_stop_evt.set()
        ok, res = run_goal_cli(["cancel"], timeout=6)
        with self.lock:
            if not silent:
                self.mission_state = "CANCELLED"
                self.mission_msg = "已取消原厂导航并停车"
        return ok, res

    def relocalize(self, x: float, y: float, yaw: float):
        svcs = self.get_services()
        if svcs.get("localization") != "active":
            return False, "原厂定位服务 localization.service 未运行，请先点击「🚀 切换地图并启用原厂导航模式」"
        return self.telemetry.publish_initialpose(x, y, yaw)

    def restart_localization(self):
        def job():
            rc, out = run_sudo("systemctl restart localization.service", timeout=25)
            time.sleep(2.0)
            self.telemetry.clear_trail()
            svcs = self.get_services(force=True)
            ok = (rc == 0 and svcs.get("localization") == "active")
            return ok, f"原厂定位服务重启{'成功' if ok else '失败'}：{svcs} {out.strip()[:120]}"

        return self.start_job("重启原厂定位服务 (localization.service)", job)

    def status_snapshot(self):
        svcs = self.get_services()
        mapping_active = self.is_mapping_running()
        mlog = self.read_mapping_log(45)
        mapping_ready = mapping_active and ("Building map" in mlog or "开始执行建图程序" in mlog)
        telem = self.telemetry.snapshot()
        active_map = get_active_map_name()
        maps = list_factory_maps()
        active_meta = next((m for m in maps if m["name"] == active_map), None)
        with self.lock:
            return {
                "ok": True,
                "services": svcs,
                "mapping_active": mapping_active,
                "mapping_ready": mapping_ready,
                "mapping_name": self.mapping_name,
                "mapping_log": mlog,
                "active_map": active_map,
                "active_meta": active_meta,
                "maps": maps,
                "busy": self.busy,
                "busy_msg": self.busy_msg,
                "last_action": self.last_action,
                "last_ok": self.last_ok,
                "last_output": self.last_output,
                "mission": {
                    "state": self.mission_state,
                    "msg": self.mission_msg,
                    "waypoints": list(self.mission_waypoints),
                    "idx": self.mission_idx,
                    "mode": self.mission_mode,
                    "reach_tol": self.mission_reach_tol,
                },
                "telemetry": telem,
                "goal_cli_ready": GOAL_CLI.is_file(),
            }


TELEMETRY = TelemetryStore()
CTRL = V0Controller(TELEMETRY)

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>山猫 M20 Pro 原厂控制台 v0</title>
<style>
  :root {
    --bg: #f1f5f9; --card: #ffffff; --ink: #0f172a; --muted: #64748b; --line: #e2e8f0;
    --blue: #2563eb; --green: #10b981; --amber: #f59e0b; --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
    background: var(--bg); color: var(--ink); height: 100vh; display: flex; flex-direction: column; overflow: hidden;
  }
  .topbar {
    background: #0f172a; color: #f8fafc; padding: 8px 16px;
    display: flex; align-items: center; justify-content: space-between; gap: 10px; flex-wrap: wrap;
    border-bottom: 1px solid #1e293b; flex-shrink: 0;
  }
  .brand { font-size: 16px; font-weight: 700; display: flex; align-items: center; gap: 8px; }
  .dot { width: 10px; height: 10px; border-radius: 50%; background: var(--green); display: inline-block; }
  .badges { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  .badge {
    font-size: 12px; padding: 3px 9px; border-radius: 999px;
    background: #1e293b; color: #cbd5e1; border: 1px solid #334155;
  }
  .badge.green { background: #064e3b; color: #a7f3d0; border-color: #059669; }
  .badge.blue { background: #1e3a8a; color: #bfdbfe; border-color: #3b82f6; }
  .badge.amber { background: #78350f; color: #fde68a; border-color: #d97706; }
  .badge.red { background: #7f1d1d; color: #fecaca; border-color: #dc2626; }
  .actions-top { display: flex; gap: 8px; align-items: center; }
  .btn {
    border: none; border-radius: 8px; padding: 7px 13px; font-size: 13px; font-weight: 600;
    cursor: pointer; transition: 0.15s; display: inline-flex; align-items: center; justify-content: center; gap: 5px;
  }
  .btn:disabled { opacity: 0.45; cursor: not-allowed; }
  .btn-primary { background: var(--blue); color: #fff; }
  .btn-primary:hover:not(:disabled) { background: #1d4ed8; }
  .btn-green { background: var(--green); color: #fff; }
  .btn-green:hover:not(:disabled) { background: #059669; }
  .btn-amber { background: var(--amber); color: #fff; }
  .btn-amber:hover:not(:disabled) { background: #d97706; }
  .btn-red { background: var(--red); color: #fff; }
  .btn-red:hover:not(:disabled) { background: #dc2626; }
  .btn-ghost { background: #f8fafc; color: #0f172a; border: 1px solid #cbd5e1; }
  .btn-ghost:hover:not(:disabled) { background: #e2e8f0; }

  .tabs {
    display: flex; gap: 8px; padding: 8px 16px 0; background: #fff;
    border-bottom: 1px solid var(--line); flex-shrink: 0; align-items: center; justify-content: space-between;
  }
  .tabs-left { display: flex; gap: 8px; }
  .tab {
    padding: 9px 18px; border-radius: 10px 10px 0 0; cursor: pointer;
    font-weight: 700; font-size: 14px; color: var(--muted);
    border: 1px solid transparent; border-bottom: none; background: transparent;
  }
  .tab.active {
    background: var(--bg); color: var(--blue); border-color: var(--line);
    position: relative; top: 1px;
  }

  .notice {
    margin: 8px 16px 0; padding: 8px 12px; border-radius: 8px; font-size: 13px;
    background: #eff6ff; border: 1px solid #bfdbfe; color: #1e3a8a; display: none; flex-shrink: 0;
  }
  .notice.ok { background: #ecfdf5; border-color: #6ee7b7; color: #065f46; }
  .notice.warn { background: #fffbeb; border-color: #fcd34d; color: #92400e; }
  .notice.err { background: #fef2f2; border-color: #fca5a5; color: #991b1b; }

  .main { flex: 1; min-height: 0; padding: 10px 16px 12px; display: flex; flex-direction: column; overflow: hidden; }
  .panel { display: none; flex: 1; min-height: 0; }
  .panel.active { display: flex; flex-direction: column; gap: 10px; }

  /* Mode 1 */
  .grid2 { display: grid; grid-template-columns: 1.15fr 1fr; gap: 14px; flex: 1; min-height: 0; overflow: auto; }
  .card {
    background: var(--card); border: 1px solid var(--line); border-radius: 12px;
    padding: 14px 16px; box-shadow: 0 1px 2px rgba(15,23,42,0.04);
    display: flex; flex-direction: column; min-height: 0;
  }
  .card h3 { margin: 0 0 10px; font-size: 15px; display: flex; align-items: center; justify-content: space-between; }
  .row { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; margin-bottom: 10px; }
  label { font-size: 13px; color: var(--muted); font-weight: 600; }
  input[type=text], input[type=number], select {
    padding: 6px 10px; border: 1px solid #cbd5e1; border-radius: 8px; font-size: 13px; background: #fff; color: var(--ink);
  }
  .banner {
    padding: 10px 12px; border-radius: 10px; font-size: 13px; line-height: 1.5;
    background: #eff6ff; border: 1px solid #bfdbfe; color: #1e3a8a; margin-bottom: 10px;
  }
  .banner.ok { background: #ecfdf5; border-color: #6ee7b7; color: #065f46; }
  .banner.warn { background: #fffbeb; border-color: #fcd34d; color: #92400e; }
  .banner.err { background: #fef2f2; border-color: #fca5a5; color: #991b1b; }
  pre.logbox {
    background: #0f172a; color: #e2e8f0; border-radius: 10px; padding: 10px 12px;
    font-size: 12px; line-height: 1.45; overflow: auto; flex: 1; min-height: 180px; margin: 0;
    font-family: Consolas, Monaco, monospace; white-space: pre-wrap;
  }
  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  th, td { padding: 7px 6px; border-bottom: 1px solid var(--line); text-align: left; }
  th { color: var(--muted); font-weight: 600; }

  /* Mode 2 */
  .nav-layout { display: grid; grid-template-columns: 1fr 340px; gap: 12px; flex: 1; min-height: 0; }
  .map-stage {
    position: relative; background: #f8fafc; border: 1px solid var(--line); border-radius: 12px;
    overflow: hidden; display: flex; flex-direction: column; min-height: 0;
  }
  .map-toolbar {
    position: absolute; top: 10px; left: 10px; z-index: 10;
    display: flex; gap: 6px; flex-wrap: wrap; align-items: center;
    background: rgba(255,255,255,0.92); backdrop-filter: blur(6px);
    padding: 6px 10px; border-radius: 10px; border: 1px solid var(--line);
    box-shadow: 0 2px 8px rgba(15,23,42,0.08);
  }
  .tool-btn {
    border: 1px solid #cbd5e1; background: #fff; color: #0f172a;
    border-radius: 7px; padding: 4px 9px; font-size: 12px; font-weight: 600; cursor: pointer;
  }
  .tool-btn.active { background: var(--blue); color: #fff; border-color: var(--blue); }
  .tool-btn:hover:not(.active) { background: #f1f5f9; }
  #mapCanvas {
    width: 100%; height: 100%; display: block;
    cursor: url("data:image/svg+xml;utf8,<svg xmlns='http://www.w3.org/2000/svg' width='28' height='28' viewBox='0 0 28 28'><line x1='14' y1='2' x2='14' y2='26' stroke='%23052e16' stroke-width='4' stroke-linecap='round'/><line x1='2' y1='14' x2='26' y2='14' stroke='%23052e16' stroke-width='4' stroke-linecap='round'/><line x1='14' y1='2' x2='14' y2='26' stroke='%2322c55e' stroke-width='2' stroke-linecap='round'/><line x1='2' y1='14' x2='26' y2='14' stroke='%2322c55e' stroke-width='2' stroke-linecap='round'/><circle cx='14' cy='14' r='2.5' fill='%2322c55e' stroke='%23052e16' stroke-width='1.2'/></svg>") 14 14, crosshair;
  }
  .map-legend {
    position: absolute; right: 12px; bottom: 12px; z-index: 10;
    background: rgba(255,255,255,0.92); border: 1px solid var(--line); border-radius: 9px;
    padding: 6px 10px; font-size: 11.5px; color: #334155; display: flex; gap: 10px; align-items: center;
  }
  .lg-dot { width: 9px; height: 9px; border-radius: 50%; display: inline-block; margin-right: 4px; }
  .done-pill {
    position: absolute; left: 14px; bottom: 14px; z-index: 15; display: none;
    background: #059669; color: #fff; padding: 9px 16px; border-radius: 999px;
    font-size: 14px; font-weight: 700; box-shadow: 0 6px 18px rgba(5,150,105,0.35);
    align-items: center; gap: 8px;
  }
  .coord-pill {
    position: absolute; left: 12px; top: 56px; z-index: 10;
    background: rgba(15,23,42,0.78); color: #e2e8f0; font-size: 11.5px;
    padding: 3px 9px; border-radius: 6px; font-family: Consolas, monospace;
  }

  .sidebar {
    display: flex; flex-direction: column; gap: 10px; min-height: 0; overflow-y: auto; padding-right: 2px;
  }
  .side-card {
    background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 12px;
  }
  .side-title {
    font-size: 12.5px; font-weight: 700; color: var(--muted); text-transform: uppercase;
    letter-spacing: 0.4px; margin-bottom: 8px; display: flex; justify-content: space-between; align-items: center;
  }
  .wp-list { max-height: 200px; overflow-y: auto; display: flex; flex-direction: column; gap: 5px; margin: 6px 0; }
  .wp-item {
    display: flex; align-items: center; justify-content: space-between;
    background: #f8fafc; border: 1px solid var(--line); border-radius: 8px; padding: 5px 8px; font-size: 12.5px;
  }
  .wp-item.active { border-color: var(--blue); background: #eff6ff; font-weight: 700; }
  .wp-item.done { border-color: #6ee7b7; background: #ecfdf5; color: #065f46; }
  .mission-box {
    font-size: 12.5px; padding: 8px 10px; border-radius: 8px; background: #f8fafc;
    border: 1px solid var(--line); color: #334155; line-height: 1.45; margin-top: 6px;
  }
</style>
</head>
<body>
  <div class="topbar">
    <div class="brand">
      <span class="dot"></span>
      山猫 M20 Pro 原厂控制台 v0
      <span style="font-size:11px;font-weight:500;color:#94a3b8;">Factory Mode · NOS :8091</span>
    </div>
    <div class="badges">
      <span class="badge" id="bdSvc">原厂服务: 检测中...</span>
      <span class="badge" id="bdMap">当前地图: --</span>
      <span class="badge" id="bdPose">位姿: --</span>
      <span class="badge" id="bdBat">电量: --</span>
      <span class="badge" id="bdMission">状态: 待机</span>
      <span class="badge amber" id="bdBusy" style="display:none;">⏳ 处理中...</span>
    </div>
    <div class="actions-top">
      <button class="btn btn-red" onclick="cancelNav()">■ 取消导航 / 急停</button>
    </div>
  </div>

  <div class="tabs">
    <div class="tabs-left">
      <button class="tab" id="tab1" onclick="switchTab(1)">① 原厂录制地图 (drmap)</button>
      <button class="tab active" id="tab2" onclick="switchTab(2)">② 原厂地图预览、设航点与实机导航</button>
    </div>
    <div style="font-size:12px;color:#64748b;padding-bottom:6px;">
      左键地图加航点 · 右键/中键拖拽平移 · 滚轮缩放
    </div>
  </div>

  <div class="notice" id="globalNotice"></div>

  <div class="main">
    <!-- TAB 1: 原厂录制地图 -->
    <div class="panel" id="panel1">
      <div class="grid2">
        <div class="card">
          <h3><span>🗺️ 原厂地图录制 (drmap mapping)</span></h3>
          <div class="banner" id="mapBanner">
            操作流程：确保机器狗在普通遥控模式下站立 → 输入地图名点 <b>「开始原厂建图」</b>（自动停止我方 GOS 导航避免冲突）→ 等待提示就绪后遥控慢走建图 → 走完停稳点 <b>「结束建图并保存应用」</b>。
          </div>
          <div class="row">
            <label>地图名称</label>
            <input type="text" id="mapNameInput" placeholder="例如 factory_lab" style="width:180px;" />
            <label>场景模式</label>
            <select id="sceneModeSel">
              <option value="indoor">室内模式 (-i, 默认)</option>
              <option value="outdoor">室外模式 (-o)</option>
            </select>
          </div>
          <div class="row">
            <button class="btn btn-green" id="btnMapStart" onclick="startMapping()">▶ 切换原厂模式并开始建图</button>
            <button class="btn btn-amber" id="btnMapStop" onclick="stopMapping()">■ 结束建图并保存应用</button>
            <button class="btn btn-ghost" onclick="switchTab(2)">➡ 前往设航点导航</button>
          </div>
          <div style="font-size:12px;color:#64748b;margin-bottom:6px;">原厂建图实时日志 (drmap_mapping.log)</div>
          <pre class="logbox" id="mappingLog">（暂无建图日志）</pre>
        </div>

        <div class="card">
          <h3>
            <span>📂 NOS 原厂地图库 (/var/opt/robot/data/maps)</span>
            <button class="btn btn-ghost" style="padding:4px 10px;font-size:12px;" onclick="pollStatus()">刷新</button>
          </h3>
          <div style="overflow:auto;flex:1;">
            <table>
              <thead>
                <tr><th>地图目录</th><th>分辨率/尺寸</th><th>操作</th></tr>
              </thead>
              <tbody id="mapTableBody">
                <tr><td colspan="3">加载中...</td></tr>
              </tbody>
            </table>
          </div>
        </div>
      </div>
    </div>

    <!-- TAB 2: 原厂地图预览、设航点与实机导航 -->
    <div class="panel active" id="panel2">
      <div class="nav-layout">
        <div class="map-stage">
          <div class="map-toolbar">
            <button class="tool-btn active" id="toolWp" onclick="setTool('wp')">📍 点击加航点</button>
            <button class="tool-btn" id="toolReloc" onclick="setTool('reloc')" style="border-color:#0284c7;color:#0369a1;">🎯 重定位 (设初始位姿)</button>
            <button class="tool-btn" id="toolPan" onclick="setTool('pan')">✋ 拖动画布</button>
            <button class="tool-btn" onclick="rotateMap(-2)">↺ 逆时针2°</button>
            <span id="rotLabel" style="font-size:12px;font-weight:700;color:#334155;min-width:34px;text-align:center;">0°</span>
            <button class="tool-btn" onclick="rotateMap(2)">↻ 顺时针2°</button>
            <button class="tool-btn" onclick="fitView()">⛶ 适配视角</button>
            <button class="tool-btn" onclick="clearTrail()">🧹 清轨迹</button>
          </div>
          <div class="coord-pill" id="coordPill">鼠标: --</div>
          <canvas id="mapCanvas"></canvas>
          <div class="done-pill" id="donePill">✓ 巡检完成</div>
          <div class="map-legend">
            <span><i class="lg-dot" style="background:#1d4ed8;"></i>原厂障碍栅格</span>
            <span><i class="lg-dot" style="background:#10b981;"></i>机器狗 & 轨迹</span>
            <span><i class="lg-dot" style="background:#f97316;"></i>A* 规划路径</span>
            <span><i class="lg-dot" style="background:#0ea5e9;"></i>途经点(不停车)</span>
            <span><i class="lg-dot" style="background:#ef4444;"></i>检查点(停车)</span>
          </div>
        </div>

        <div class="sidebar">
          <div class="side-card">
            <div class="side-title"><span>1. 原厂地图与服务切换</span></div>
            <div class="row" style="margin-bottom:8px;">
              <select id="navMapSel" style="flex:1;min-width:0;"></select>
            </div>
            <button class="btn btn-primary" style="width:100%;" id="btnActivateNav" onclick="activateFactoryNav()">
              🚀 切换地图并启用原厂导航模式
            </button>
            <div style="font-size:11.5px;color:#64748b;margin-top:6px;">
              自动停止我方 GOS 导航、应用所选地图，并启动 NOS 原厂定位与规划服务。实车前请确认遥控器已切 <b>导航模式</b>。
            </div>
          </div>

          <div class="side-card">
            <div class="side-title">
              <span>🎯 手动重定位 (Relocalization)</span>
              <span id="locStatusChip" style="font-size:11px;font-weight:700;color:#64748b;">--</span>
            </div>
            <div class="row" style="margin-bottom:6px;">
              <button class="btn btn-primary" style="flex:1;padding:6px 8px;font-size:12.5px;" id="btnRelocTool" onclick="setTool(toolMode==='reloc'?'wp':'reloc')">
                🎯 地图按住拖拽设位置与朝向
              </button>
            </div>
            <div class="row" style="margin-bottom:6px;gap:6px;">
              <input type="number" id="relocX" placeholder="X" step="0.1" value="0.0" style="width:68px;padding:4px 6px;font-size:12px;" />
              <input type="number" id="relocY" placeholder="Y" step="0.1" value="0.0" style="width:68px;padding:4px 6px;font-size:12px;" />
              <input type="number" id="relocYawDeg" placeholder="朝向°" step="5" value="0" style="width:68px;padding:4px 6px;font-size:12px;" />
              <button class="btn btn-green" style="flex:1;padding:5px 8px;font-size:12px;" onclick="sendManualReloc()">下发</button>
            </div>
            <div class="row" style="margin-bottom:0;gap:6px;">
              <button class="btn btn-ghost" style="flex:1;padding:4px 8px;font-size:11.5px;" onclick="sendReloc(0, 0, 0)">重定位到原点 (0,0,0°)</button>
              <button class="btn btn-ghost" style="padding:4px 8px;font-size:11.5px;" onclick="restartLoc()">重启定位</button>
            </div>
            <div style="font-size:11px;color:#64748b;margin-top:5px;">
              建图/切图后若绿狗飘到奇怪位置：点上方按钮，在地图上<b>按住机器狗实际位置并往车头方向拖拽松手</b>即可通过 <code>/initialpose</code> 强制重定位。
            </div>
          </div>

          <div class="side-card">
            <div class="side-title"><span>2. 原厂导航执行</span></div>
            <div class="row" style="margin-bottom:8px;">
              <label>行进模式</label>
              <select id="plannerModeSel" style="flex:1;">
                <option value="1">自主避障导航 (/planner_mode=1, 推荐)</option>
                <option value="0">直线导航 (/planner_mode=0)</option>
              </select>
            </div>
            <div class="row" style="margin-bottom:6px;">
              <button class="btn btn-green" style="flex:1;" id="btnStartNav" onclick="startNav(0)">▶ 开始执行航点</button>
            </div>
            <div class="row" style="margin-bottom:4px;">
              <button class="btn btn-amber" style="flex:1;" onclick="resumeNav()">↻ 从当前航点继续</button>
              <button class="btn btn-red" style="flex:1;" onclick="cancelNav()">■ 取消/停车</button>
            </div>
            <div class="mission-box" id="missionBox">待机：点击左侧地图添加 1 个或多个航点</div>
          </div>

          <div class="side-card">
            <div class="side-title">
              <span>3. 航点编辑 (<span id="wpCount">0</span>)</span>
              <div style="display:flex;gap:4px;">
                <button class="btn btn-ghost" style="padding:2px 6px;font-size:11px;" onclick="setAllWpType('via')" title="中间点全部设为不停车途经点，末点停车">全途经</button>
                <button class="btn btn-ghost" style="padding:2px 6px;font-size:11px;" onclick="setAllWpType('stop')" title="全部设为停车检查点">全停车</button>
                <button class="btn btn-ghost" style="padding:2px 6px;font-size:11px;" onclick="undoWp()">撤回</button>
                <button class="btn btn-ghost" style="padding:2px 6px;font-size:11px;" onclick="clearWps()">清空</button>
              </div>
            </div>
            <div class="row" style="margin-bottom:6px;gap:6px;">
              <label style="font-size:11.5px;">新增点默认:</label>
              <select id="newWpTypeSel" style="flex:1;padding:3px 6px;font-size:12px;">
                <option value="via">→ 途经点（不停车连贯通过）</option>
                <option value="stop">● 检查点（到点停稳对齐）</option>
              </select>
            </div>
            <div class="wp-list" id="wpList" style="max-height:240px;">
              <div style="font-size:12px;color:#94a3b8;text-align:center;padding:12px 0;">点击地图任意位置添加航点（无需额外过渡点）</div>
            </div>
            <div class="row" style="margin:8px 0 0;">
              <input type="text" id="routeNameInput" placeholder="路线名" style="flex:1;min-width:0;" />
              <button class="btn btn-ghost" style="padding:5px 9px;font-size:12px;" onclick="saveRoute()">保存</button>
            </div>
            <div class="row" style="margin:6px 0 0;">
              <select id="savedRoutesSel" style="flex:1;min-width:0;"><option value="">（无已存路线）</option></select>
              <button class="btn btn-ghost" style="padding:5px 9px;font-size:12px;" onclick="loadRoute()">载入</button>
            </div>
          </div>
        </div>
      </div>
    </div>
  </div>

<script>
let currentTab = 2;
let toolMode = "wp"; // wp | reloc | pan
let relocDrag = null; // {startSx, startSy, curSx, curSy, wx, wy, yaw}
let mapMeta = null;
let mapImg = null;
let loadedMapName = "";
let lastMapsKey = "";
let lastTelemetry = null;
let lastMission = null;
let prevBusy = false;

// 视图变换（以地图图像像素中心为旋转中心）
let viewScale = 1.0;
let viewPanX = 0.0;
let viewPanY = 0.0;
let rotDeg = 0;
let isDragging = false;
let dragStartX = 0, dragStartY = 0, panStartX = 0, panStartY = 0;

let waypoints = [];

const canvas = document.getElementById("mapCanvas");
const ctx = canvas.getContext("2d");

function resizeCanvas() {
  const rect = canvas.parentElement.getBoundingClientRect();
  if (rect.width > 10 && rect.height > 10) {
    canvas.width = Math.floor(rect.width * window.devicePixelRatio);
    canvas.height = Math.floor(rect.height * window.devicePixelRatio);
    ctx.setTransform(window.devicePixelRatio, 0, 0, window.devicePixelRatio, 0, 0);
    drawMap();
  }
}
window.addEventListener("resize", resizeCanvas);

function switchTab(n) {
  currentTab = n;
  document.getElementById("tab1").classList.toggle("active", n === 1);
  document.getElementById("tab2").classList.toggle("active", n === 2);
  document.getElementById("panel1").classList.toggle("active", n === 1);
  document.getElementById("panel2").classList.toggle("active", n === 2);
  if (n === 2) {
    setTimeout(resizeCanvas, 40);
  }
}

function setTool(t) {
  toolMode = t;
  relocDrag = null;
  document.getElementById("toolWp").classList.toggle("active", t === "wp");
  document.getElementById("toolReloc").classList.toggle("active", t === "reloc");
  document.getElementById("toolPan").classList.toggle("active", t === "pan");
  const br = document.getElementById("btnRelocTool");
  if (br) {
    br.textContent = (t === "reloc") ? "✅ 正在重定位模式（请在地图按住拖拽）" : "🎯 地图按住拖拽设位置与朝向";
    br.className = (t === "reloc") ? "btn btn-amber" : "btn btn-primary";
  }
  canvas.style.cursor = (t === "pan") ? "grab" : "";
  if (t === "reloc") {
    showNotice("🎯 重定位模式已开启：请在地图上按住机器狗当前大致位置，向车头朝向拖拽后松手（单点也可，松手即下发 /initialpose）。", "warn");
  }
  drawMap();
}

function showNotice(msg, kind="") {
  const el = document.getElementById("globalNotice");
  el.textContent = msg;
  el.className = "notice" + (kind ? " " + kind : "");
  el.style.display = "block";
}

async function postJson(url, body) {
  const r = await fetch(url, {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body || {}),
  });
  return await r.json();
}

// 世界坐标 <-> 图像像素坐标 (ROS map_server 约定)
function worldToImg(wx, wy) {
  if (!mapMeta) return {px: 0, py: 0};
  const px = (wx - mapMeta.origin_x) / mapMeta.resolution;
  const py = (mapMeta.height - 1) - (wy - mapMeta.origin_y) / mapMeta.resolution;
  return {px, py};
}
function imgToWorld(px, py) {
  if (!mapMeta) return {wx: 0, wy: 0};
  const wx = mapMeta.origin_x + px * mapMeta.resolution;
  const wy = mapMeta.origin_y + ((mapMeta.height - 1) - py) * mapMeta.resolution;
  return {wx, wy};
}

// 图像像素 <-> 屏幕画布 CSS 像素
function imgToScreen(px, py) {
  const cw = canvas.clientWidth, ch = canvas.clientHeight;
  const cx = mapMeta ? mapMeta.width * 0.5 : 0;
  const cy = mapMeta ? mapMeta.height * 0.5 : 0;
  const rad = rotDeg * Math.PI / 180;
  const dx = (px - cx) * viewScale;
  const dy = (py - cy) * viewScale;
  const rx = dx * Math.cos(rad) - dy * Math.sin(rad);
  const ry = dx * Math.sin(rad) + dy * Math.cos(rad);
  return {sx: cw * 0.5 + viewPanX + rx, sy: ch * 0.5 + viewPanY + ry};
}
function screenToImg(sx, sy) {
  const cw = canvas.clientWidth, ch = canvas.clientHeight;
  const cx = mapMeta ? mapMeta.width * 0.5 : 0;
  const cy = mapMeta ? mapMeta.height * 0.5 : 0;
  const rad = -rotDeg * Math.PI / 180;
  const dx = sx - (cw * 0.5 + viewPanX);
  const dy = sy - (ch * 0.5 + viewPanY);
  const rx = dx * Math.cos(rad) - dy * Math.sin(rad);
  const ry = dx * Math.sin(rad) + dy * Math.cos(rad);
  return {px: cx + rx / viewScale, py: cy + ry / viewScale};
}
function worldToScreen(wx, wy) {
  const {px, py} = worldToImg(wx, wy);
  return imgToScreen(px, py);
}

function fitView() {
  if (!mapMeta || !canvas.clientWidth || !canvas.clientHeight) return;
  const pad = 40;
  const sx = (canvas.clientWidth - pad) / Math.max(1, mapMeta.width);
  const sy = (canvas.clientHeight - pad) / Math.max(1, mapMeta.height);
  viewScale = Math.min(sx, sy);
  viewPanX = 0;
  viewPanY = 0;
  drawMap();
}

function rotateMap(delta) {
  rotDeg = (rotDeg + delta + 360) % 360;
  document.getElementById("rotLabel").textContent = rotDeg + "°";
  drawMap();
}

function loadMapImage(name) {
  if (!name || name === loadedMapName) return;
  loadedMapName = name;
  const img = new Image();
  img.onload = () => {
    mapImg = img;
    fitView();
  };
  img.src = `/api/v0/map_image?map=${encodeURIComponent(name)}&_t=${Date.now()}`;
}

function drawMap() {
  const cw = canvas.clientWidth, ch = canvas.clientHeight;
  if (!cw || !ch) return;
  ctx.clearRect(0, 0, cw, ch);
  ctx.fillStyle = "#f1f5f9";
  ctx.fillRect(0, 0, cw, ch);

  if (!mapImg || !mapMeta) {
    ctx.fillStyle = "#64748b";
    ctx.font = "14px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("等待加载原厂栅格地图 (/var/opt/robot/data/maps/active)...", cw * 0.5, ch * 0.5);
    return;
  }

  // 1. 绘制旋转缩放后的 2D 栅格图
  ctx.save();
  ctx.translate(cw * 0.5 + viewPanX, ch * 0.5 + viewPanY);
  ctx.rotate(rotDeg * Math.PI / 180);
  ctx.scale(viewScale, viewScale);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(mapImg, -mapMeta.width * 0.5, -mapMeta.height * 0.5);
  ctx.restore();

  // 2. 绘制机器狗历史轨迹（绿线）
  if (lastTelemetry && lastTelemetry.trail && lastTelemetry.trail.length > 1) {
    ctx.save();
    ctx.strokeStyle = "#10b981";
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    lastTelemetry.trail.forEach((pt, i) => {
      const s = worldToScreen(pt[0], pt[1]);
      if (i === 0) ctx.moveTo(s.sx, s.sy);
      else ctx.lineTo(s.sx, s.sy);
    });
    ctx.stroke();
    ctx.restore();
  }

  // 3. 绘制原厂 /path_Astar 全局规划路径（橙线）
  if (lastTelemetry && lastTelemetry.astar_path && lastTelemetry.astar_path.length > 1) {
    ctx.save();
    ctx.strokeStyle = "#f97316";
    ctx.lineWidth = 3.0;
    ctx.setLineDash([7, 4]);
    ctx.beginPath();
    lastTelemetry.astar_path.forEach((pt, i) => {
      const s = worldToScreen(pt[0], pt[1]);
      if (i === 0) ctx.moveTo(s.sx, s.sy);
      else ctx.lineTo(s.sx, s.sy);
    });
    ctx.stroke();
    ctx.restore();
  }

  // 4. 绘制用户设置的航点连线与标号
  if (waypoints.length > 0) {
    ctx.save();
    ctx.strokeStyle = "rgba(239,68,68,0.65)";
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    const od = lastTelemetry && lastTelemetry.odom;
    if (od && od.valid) {
      const s0 = worldToScreen(od.x, od.y);
      ctx.moveTo(s0.sx, s0.sy);
      const s1 = worldToScreen(waypoints[0].x, waypoints[0].y);
      ctx.lineTo(s1.sx, s1.sy);
    }
    waypoints.forEach((wp, i) => {
      const s = worldToScreen(wp.x, wp.y);
      if (i === 0 && !(od && od.valid)) ctx.moveTo(s.sx, s.sy);
      else ctx.lineTo(s.sx, s.sy);
    });
    ctx.stroke();
    ctx.setLineDash([]);

    const curIdx = (lastMission && lastMission.state === "RUNNING") ? lastMission.idx : -1;
    waypoints.forEach((wp, i) => {
      const s = worldToScreen(wp.x, wp.y);
      const isActive = (i === curIdx);
      const isDone = (curIdx > i) || (lastMission && lastMission.state === "REACHED");
      const isLast = (i === waypoints.length - 1);
      const isVia = (wp.type === "via") && !isLast;
      ctx.beginPath();
      ctx.arc(s.sx, s.sy, isActive ? 8.5 : (isVia ? 6 : 7.5), 0, Math.PI * 2);
      ctx.fillStyle = isDone ? "#10b981" : (isActive ? "#2563eb" : (isVia ? "#0ea5e9" : "#ef4444"));
      ctx.fill();
      ctx.lineWidth = isVia ? 2.5 : 2;
      ctx.strokeStyle = "#ffffff";
      ctx.stroke();

      const tag = isVia ? "途" : "停";
      const label = `WP-${i + 1}[${tag}]`;
      ctx.font = "bold 11px sans-serif";
      const tw = ctx.measureText(label).width;
      ctx.fillStyle = "rgba(255,255,255,0.92)";
      ctx.fillRect(s.sx - tw / 2 - 4, s.sy - 24, tw + 8, 15);
      ctx.strokeStyle = isVia ? "#38bdf8" : "#fca5a5";
      ctx.lineWidth = 1;
      ctx.strokeRect(s.sx - tw / 2 - 4, s.sy - 24, tw + 8, 15);
      ctx.fillStyle = "#0f172a";
      ctx.textAlign = "center";
      ctx.fillText(label, s.sx, s.sy - 13);
    });
    ctx.restore();
  }

  // 5. 绘制实时机器狗位置与朝向箭头
  if (lastTelemetry && lastTelemetry.odom && lastTelemetry.odom.valid) {
    const od = lastTelemetry.odom;
    const s = worldToScreen(od.x, od.y);
    const sAhead = worldToScreen(od.x + Math.cos(od.yaw) * 0.8, od.y + Math.sin(od.yaw) * 0.8);
    const ang = Math.atan2(sAhead.sy - s.sy, sAhead.sx - s.sx);
    ctx.save();
    ctx.translate(s.sx, s.sy);
    ctx.rotate(ang);
    ctx.fillStyle = "#ffffff";
    ctx.strokeStyle = "#059669";
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    ctx.roundRect(-12, -8, 24, 16, 4);
    ctx.fill();
    ctx.stroke();
    // 车头朝向箭头
    ctx.beginPath();
    ctx.moveTo(12, 0);
    ctx.lineTo(22, 0);
    ctx.lineTo(17, -4.5);
    ctx.moveTo(22, 0);
    ctx.lineTo(17, 4.5);
    ctx.strokeStyle = "#10b981";
    ctx.lineWidth = 2.4;
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(3, 0, 3, 0, Math.PI * 2);
    ctx.fillStyle = "#0f172a";
    ctx.fill();
    ctx.restore();
  }

  // 6. 绘制正在拖拽的重定位初值箭头预览 (RViz 2D Pose Estimate 风格)
  if (relocDrag) {
    const s = worldToScreen(relocDrag.wx, relocDrag.wy);
    const sAhead = worldToScreen(
      relocDrag.wx + Math.cos(relocDrag.yaw) * 1.4,
      relocDrag.wy + Math.sin(relocDrag.yaw) * 1.4
    );
    const ang = Math.atan2(sAhead.sy - s.sy, sAhead.sx - s.sx);
    const len = Math.max(38, Math.hypot(relocDrag.curSx - relocDrag.startSx, relocDrag.curSy - relocDrag.startSy));
    ctx.save();
    ctx.translate(s.sx, s.sy);
    ctx.beginPath();
    ctx.arc(0, 0, 14, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(2, 132, 199, 0.22)";
    ctx.fill();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = "#0284c7";
    ctx.stroke();

    ctx.rotate(ang);
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(len, 0);
    ctx.lineTo(len - 11, -7);
    ctx.moveTo(len, 0);
    ctx.lineTo(len - 11, 7);
    ctx.strokeStyle = "#0284c7";
    ctx.lineWidth = 3.2;
    ctx.stroke();
    ctx.restore();

    const deg = (relocDrag.yaw * 180 / Math.PI).toFixed(0);
    const txt = `重定位 (${relocDrag.wx.toFixed(2)}, ${relocDrag.wy.toFixed(2)}, ${deg}°)`;
    ctx.save();
    ctx.font = "bold 12px sans-serif";
    const tw = ctx.measureText(txt).width;
    ctx.fillStyle = "rgba(15,23,42,0.88)";
    ctx.fillRect(s.sx - tw / 2 - 6, s.sy - 36, tw + 12, 20);
    ctx.fillStyle = "#38bdf8";
    ctx.textAlign = "center";
    ctx.fillText(txt, s.sx, s.sy - 22);
    ctx.restore();
  }
}

// 鼠标交互
canvas.addEventListener("contextmenu", e => e.preventDefault());
canvas.addEventListener("wheel", e => {
  e.preventDefault();
  if (!mapMeta) return;
  const rect = canvas.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  const before = screenToImg(sx, sy);
  const factor = e.deltaY < 0 ? 1.15 : (1 / 1.15);
  viewScale = Math.max(0.15, Math.min(20, viewScale * factor));
  const after = imgToScreen(before.px, before.py);
  viewPanX += (sx - after.sx);
  viewPanY += (sy - after.sy);
  drawMap();
}, {passive: false});

canvas.addEventListener("mousedown", e => {
  const rect = canvas.getBoundingClientRect();
  const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
  if (e.button === 1 || e.button === 2 || toolMode === "pan") {
    isDragging = true;
    dragStartX = e.clientX; dragStartY = e.clientY;
    panStartX = viewPanX; panStartY = viewPanY;
    return;
  }
  if (e.button === 0 && toolMode === "reloc" && mapMeta) {
    const {px, py} = screenToImg(sx, sy);
    const {wx, wy} = imgToWorld(px, py);
    const defaultYaw = (Number(document.getElementById("relocYawDeg").value) || 0) * Math.PI / 180;
    relocDrag = {startSx: sx, startSy: sy, curSx: sx, curSy: sy, wx, wy, yaw: defaultYaw};
    drawMap();
    return;
  }
  if (e.button === 0 && toolMode === "wp" && mapMeta) {
    const {px, py} = screenToImg(sx, sy);
    const {wx, wy} = imgToWorld(px, py);
    const defType = document.getElementById("newWpTypeSel").value || "via";
    const defMode = Number(document.getElementById("plannerModeSel").value);
    waypoints.push({x: Number(wx.toFixed(2)), y: Number(wy.toFixed(2)), type: defType, mode: defMode});
    renderWpList();
    drawMap();
  }
});

window.addEventListener("mousemove", e => {
  if (isDragging) {
    viewPanX = panStartX + (e.clientX - dragStartX);
    viewPanY = panStartY + (e.clientY - dragStartY);
    drawMap();
    return;
  }
  if (relocDrag && mapMeta) {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
    relocDrag.curSx = sx;
    relocDrag.curSy = sy;
    if (Math.hypot(sx - relocDrag.startSx, sy - relocDrag.startSy) >= 8) {
      const {px, py} = screenToImg(sx, sy);
      const {wx, wy} = imgToWorld(px, py);
      relocDrag.yaw = Math.atan2(wy - relocDrag.wy, wx - relocDrag.wx);
    }
    drawMap();
    return;
  }
  if (mapMeta && currentTab === 2) {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
    if (sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height) {
      const {px, py} = screenToImg(sx, sy);
      const {wx, wy} = imgToWorld(px, py);
      document.getElementById("coordPill").textContent = `鼠标: (${wx.toFixed(2)}, ${wy.toFixed(2)}) m`;
    }
  }
});

window.addEventListener("mouseup", () => {
  isDragging = false;
  if (relocDrag) {
    const {wx, wy, yaw} = relocDrag;
    relocDrag = null;
    document.getElementById("relocX").value = wx.toFixed(2);
    document.getElementById("relocY").value = wy.toFixed(2);
    document.getElementById("relocYawDeg").value = (yaw * 180 / Math.PI).toFixed(0);
    setTool("wp");
    sendReloc(wx, wy, yaw);
  }
});

function renderWpList() {
  document.getElementById("wpCount").textContent = waypoints.length;
  const el = document.getElementById("wpList");
  if (!waypoints.length) {
    el.innerHTML = `<div style="font-size:12px;color:#94a3b8;text-align:center;padding:12px 0;">点击地图任意位置添加航点（无需额外过渡点）</div>`;
    return;
  }
  const curIdx = (lastMission && lastMission.state === "RUNNING") ? lastMission.idx : -1;
  el.innerHTML = waypoints.map((wp, i) => {
    const isLast = (i === waypoints.length - 1);
    const isVia = (wp.type === "via") && !isLast;
    const wpMode = (wp.mode === 0 || wp.mode === 1) ? wp.mode : Number(document.getElementById("plannerModeSel").value);
    const cls = (lastMission && lastMission.state === "REACHED") || (curIdx > i)
      ? "wp-item done"
      : (curIdx === i ? "wp-item active" : "wp-item");
    const typeBtnStyle = isVia
      ? "background:#e0f2fe;color:#0369a1;border:1px solid #7dd3fc;"
      : "background:#fee2e2;color:#b91c1c;border:1px solid #fca5a5;";
    const typeLabel = isLast ? "● 终点停" : (isVia ? "→ 途经不停车" : "● 检查点停车");
    const modeLabel = wpMode === 1 ? "避障" : "直线";
    return `<div class="${cls}" style="flex-direction:column;align-items:stretch;gap:4px;">
      <div style="display:flex;align-items:center;justify-content:space-between;gap:4px;">
        <span style="font-weight:700;">WP-${i + 1}</span>
        <div style="display:flex;gap:3px;align-items:center;">
          <button class="btn" style="padding:1px 6px;font-size:10.5px;${typeBtnStyle}" ${isLast ? "disabled" : ""} onclick="toggleWpType(${i})" title="点击切换：途经点(不停车) / 检查点(停车)">${typeLabel}</button>
          <button class="btn btn-ghost" style="padding:1px 5px;font-size:10.5px;" onclick="toggleWpMode(${i})" title="点击切换本段：自主避障 / 直线">${modeLabel}</button>
          <button class="btn btn-ghost" style="padding:1px 5px;font-size:10.5px;" onclick="moveWp(${i},-1)" title="上移">↑</button>
          <button class="btn btn-ghost" style="padding:1px 5px;font-size:10.5px;" onclick="moveWp(${i},1)" title="下移">↓</button>
          <button class="btn btn-ghost" style="padding:1px 5px;font-size:10.5px;" onclick="removeWp(${i})" title="删除">×</button>
        </div>
      </div>
      <div style="display:flex;gap:4px;align-items:center;font-size:11px;color:#475569;">
        <span>X</span><input type="number" step="0.1" value="${wp.x.toFixed(2)}" onchange="editWpCoord(${i},'x',this.value)" style="width:62px;padding:1px 4px;font-size:11px;" />
        <span>Y</span><input type="number" step="0.1" value="${wp.y.toFixed(2)}" onchange="editWpCoord(${i},'y',this.value)" style="width:62px;padding:1px 4px;font-size:11px;" />
        <span>角°</span><input type="number" step="5" placeholder="自动" value="${wp.yaw !== undefined && wp.yaw !== null ? (wp.yaw*180/Math.PI).toFixed(0) : ''}" onchange="editWpYaw(${i},this.value)" style="width:52px;padding:1px 4px;font-size:11px;" />
      </div>
    </div>`;
  }).join("");
}

let lastWpRenderKey = "";
function maybeRenderWpList() {
  const listEl = document.getElementById("wpList");
  if (listEl && document.activeElement && listEl.contains(document.activeElement)) return;
  const key = `${waypoints.length}|${lastMission ? lastMission.state : ''}|${lastMission ? lastMission.idx : -1}`;
  if (key !== lastWpRenderKey) {
    lastWpRenderKey = key;
    renderWpList();
  }
}

function toggleWpType(i) {
  if (!waypoints[i]) return;
  waypoints[i].type = (waypoints[i].type === "via") ? "stop" : "via";
  renderWpList(); drawMap();
}
function toggleWpMode(i) {
  if (!waypoints[i]) return;
  const cur = (waypoints[i].mode === 0 || waypoints[i].mode === 1) ? waypoints[i].mode : Number(document.getElementById("plannerModeSel").value);
  waypoints[i].mode = cur === 1 ? 0 : 1;
  renderWpList();
}
function setAllWpType(t) {
  waypoints.forEach((wp, i) => { wp.type = (i === waypoints.length - 1) ? "stop" : t; });
  renderWpList(); drawMap();
}
function editWpCoord(i, k, v) {
  const n = Number(v);
  if (Number.isFinite(n) && waypoints[i]) { waypoints[i][k] = Number(n.toFixed(2)); drawMap(); }
}
function editWpYaw(i, v) {
  if (!waypoints[i]) return;
  if (String(v).trim() === "") { delete waypoints[i].yaw; }
  else { const n = Number(v); if (Number.isFinite(n)) waypoints[i].yaw = Number((n * Math.PI / 180).toFixed(3)); }
}
function moveWp(i, delta) {
  const j = i + delta;
  if (j < 0 || j >= waypoints.length) return;
  const tmp = waypoints[i]; waypoints[i] = waypoints[j]; waypoints[j] = tmp;
  renderWpList(); drawMap();
}
function removeWp(i) { waypoints.splice(i, 1); renderWpList(); drawMap(); }
function undoWp() { waypoints.pop(); renderWpList(); drawMap(); }
function clearWps() { waypoints = []; renderWpList(); drawMap(); }

async function sendReloc(x, y, yawRad) {
  showNotice(`正在下发原厂重定位初值 (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yawRad * 180 / Math.PI).toFixed(0)}°)...`, "warn");
  const res = await postJson("/api/v0/relocalize", {x, y, yaw: yawRad});
  if (res.ok) {
    if (lastTelemetry) lastTelemetry.trail = [];
    showNotice(`✅ ${res.msg} — 请等待 1~2 秒观察绿色机器狗图标对齐地图。`, "ok");
  } else {
    showNotice(res.error || "重定位下发失败", "err");
  }
}

async function sendManualReloc() {
  const x = Number(document.getElementById("relocX").value) || 0;
  const y = Number(document.getElementById("relocY").value) || 0;
  const deg = Number(document.getElementById("relocYawDeg").value) || 0;
  await sendReloc(x, y, deg * Math.PI / 180);
}

async function restartLoc() {
  showNotice("正在重启 NOS 原厂定位服务 (localization.service)...", "warn");
  const res = await postJson("/api/v0/loc/restart", {});
  if (!res.ok) showNotice(res.error || "重启定位失败", "err");
}

async function clearTrail() {
  await postJson("/api/v0/clear_trail", {});
  if (lastTelemetry) lastTelemetry.trail = [];
  drawMap();
}

async function startMapping() {
  const mapName = document.getElementById("mapNameInput").value.trim();
  const sceneMode = document.getElementById("sceneModeSel").value;
  showNotice("正在停止我方 GOS 导航并启动原厂建图 (drmap mapping)...", "warn");
  const res = await postJson("/api/v0/mapping/start", {map_name: mapName, scene_mode: sceneMode});
  if (!res.ok) showNotice(res.error || "启动建图失败", "err");
}

async function stopMapping() {
  showNotice("正在结束原厂建图、生成栅格地图并自动应用（约 15–45 秒）...", "warn");
  const res = await postJson("/api/v0/mapping/stop", {});
  if (!res.ok) showNotice(res.error || "结束建图失败", "err");
}

async function activateFactoryNav(overrideMap) {
  const mapName = overrideMap || document.getElementById("navMapSel").value;
  showNotice(`正在切换到原厂导航模式（应用地图 ${mapName || 'active'} 并启动原厂服务）...`, "warn");
  const res = await postJson("/api/v0/nav/activate", {map_name: mapName});
  if (!res.ok) showNotice(res.error || "切换失败", "err");
}

function quickUseMap(name) {
  const sel = document.getElementById("navMapSel");
  if (sel) sel.value = name;
  switchTab(2);
  activateFactoryNav(name);
}

async function startNav(startIdx) {
  if (!waypoints.length) {
    showNotice("请先在左侧地图上点击添加至少一个航点！", "err");
    return;
  }
  const mode = Number(document.getElementById("plannerModeSel").value);
  document.getElementById("donePill").style.display = "none";
  const res = await postJson("/api/v0/nav/start", {
    waypoints,
    planner_mode: mode,
    start_index: startIdx || 0,
  });
  if (res.ok) showNotice(`已下发 ${waypoints.length} 个原厂航点（从 WP-${(startIdx || 0) + 1} 开始执行）`, "ok");
  else showNotice(res.error || "下发失败", "err");
}

async function resumeNav() {
  const idx = (lastMission && typeof lastMission.idx === "number") ? lastMission.idx : 0;
  await startNav(idx);
}

async function cancelNav() {
  const res = await postJson("/api/v0/nav/cancel", {});
  showNotice(res.ok ? "已发送原厂取消导航指令 (/CANCEL_NAV_GLOBAL + /CANCEL_NAV_PLANNER)" : ("取消指令反馈：" + JSON.stringify(res)), res.ok ? "warn" : "err");
}

async function refreshRoutes() {
  try {
    const r = await fetch("/api/v0/routes");
    const d = await r.json();
    const sel = document.getElementById("savedRoutesSel");
    const cur = sel.value;
    sel.innerHTML = (d.routes && d.routes.length)
      ? d.routes.map(n => `<option value="${n}">${n}</option>`).join("")
      : `<option value="">（无已存路线）</option>`;
    if (cur && d.routes && d.routes.includes(cur)) sel.value = cur;
  } catch (e) {}
}

async function saveRoute() {
  const name = document.getElementById("routeNameInput").value.trim();
  if (!name || !waypoints.length) { showNotice("请输入路线名并至少添加 1 个航点", "err"); return; }
  const res = await postJson("/api/v0/routes/save", {name, waypoints});
  if (res.ok) { showNotice(`已保存路线 ${name}`, "ok"); refreshRoutes(); }
  else showNotice(res.error || "保存失败", "err");
}

async function loadRoute() {
  const name = document.getElementById("savedRoutesSel").value;
  if (!name) return;
  const r = await fetch(`/api/v0/routes/load?name=${encodeURIComponent(name)}`);
  const d = await r.json();
  if (d.ok && Array.isArray(d.waypoints)) {
    waypoints = d.waypoints;
    renderWpList();
    drawMap();
    showNotice(`已载入路线 ${name}（${waypoints.length} 个航点）`, "ok");
  }
}

async function pollStatus() {
  try {
    const r = await fetch("/api/v0/status");
    const d = await r.json();
    if (!d.ok) return;

    const sv = d.services || {};
    const allOk = sv.localization === "active" && sv.global_planner === "active" && sv.planner === "active";
    const bdSvc = document.getElementById("bdSvc");
    bdSvc.textContent = allOk
      ? "原厂服务: 全部就绪"
      : `原厂服务: 定位:${sv.localization} 全局:${sv.global_planner} 局部:${sv.planner}`;
    bdSvc.className = "badge " + (allOk ? "green" : "amber");

    const bdMap = document.getElementById("bdMap");
    bdMap.textContent = "地图: " + (d.active_map || "无");
    bdMap.className = "badge " + (d.active_map ? "blue" : "");

    lastTelemetry = d.telemetry || {};
    const od = lastTelemetry.odom || {};
    const bdPose = document.getElementById("bdPose");
    if (od.valid) {
      const deg = (od.yaw * 180 / Math.PI).toFixed(0);
      bdPose.textContent = `位姿: (${od.x.toFixed(2)}, ${od.y.toFixed(2)}, ${deg}°)`;
      bdPose.className = "badge green";
    } else if (od.unlocalized) {
      bdPose.textContent = "位姿: 未重定位 (请建图或应用当前场地地图)";
      bdPose.className = "badge amber";
    } else {
      bdPose.textContent = "位姿: 等待 /ODOM";
      bdPose.className = "badge amber";
    }

    const locChip = document.getElementById("locStatusChip");
    if (locChip) {
      const ls = lastTelemetry.loc_status;
      if (ls === 0) { locChip.textContent = "● 定位正常 (0)"; locChip.style.color = "#059669"; }
      else if (ls === null || ls === undefined) { locChip.textContent = "● 等待状态"; locChip.style.color = "#64748b"; }
      else { locChip.textContent = `● 定位异常/漂移 (${ls}) 请重定位`; locChip.style.color = "#dc2626"; }
    }

    const bdBat = document.getElementById("bdBat");
    if (lastTelemetry.battery_pct !== null && lastTelemetry.battery_pct !== undefined) {
      bdBat.textContent = `电量: ${lastTelemetry.battery_pct}% (${lastTelemetry.battery_v}V)`;
      bdBat.className = "badge " + (lastTelemetry.battery_pct > 25 ? "green" : "red");
    }

    lastMission = d.mission || {};
    const bdMission = document.getElementById("bdMission");
    const stMap = {
      IDLE: ["状态: 待机", "badge"],
      RUNNING: ["状态: 导航中", "badge blue"],
      REACHED: ["状态: 巡检完成", "badge green"],
      CANCELLED: ["状态: 已取消", "badge amber"],
      FAILED: ["状态: 异常", "badge red"],
    };
    const [mTxt, mCls] = stMap[lastMission.state] || ["状态: 待机", "badge"];
    bdMission.textContent = mTxt;
    bdMission.className = mCls;
    document.getElementById("missionBox").textContent = lastMission.msg || "待机";
    document.getElementById("donePill").style.display = (lastMission.state === "REACHED") ? "flex" : "none";

    const bdBusy = document.getElementById("bdBusy");
    bdBusy.style.display = d.busy ? "inline-block" : "none";
    bdBusy.textContent = "⏳ " + (d.busy_msg || "处理中...");
    for (const id of ["btnMapStart", "btnMapStop", "btnActivateNav"]) {
      const b = document.getElementById(id);
      if (b) b.disabled = !!d.busy;
    }

    if (prevBusy && !d.busy && d.last_action) {
      const msg = `${d.last_ok ? "✅ 完成" : "❌ 异常"} [${d.last_action}]：${(d.last_output || "").split("\n").slice(-3).join(" | ")}`;
      const extra = (d.last_ok && (d.last_action.includes("启用原厂导航") || d.last_action.includes("结束原厂建图")))
        ? " 💡 若绿狗位置偏离，请点「🎯 重定位」在地图上按住拖拽标出机器狗当前大致位置与朝向。"
        : "";
      showNotice(msg + extra, d.last_ok ? "ok" : "err");
      if (d.last_ok && d.active_map) {
        loadedMapName = "";
        loadMapImage(d.active_map);
      }
    }
    prevBusy = !!d.busy;

    // 建图提示横幅
    const mb = document.getElementById("mapBanner");
    if (d.busy && (d.busy_msg || "").includes("结束原厂建图")) {
      mb.className = "banner warn";
      mb.innerHTML = "⏳ 正在结束建图、生成 occ_grid 栅格图并自动应用，请稍候...";
    } else if (d.mapping_active) {
      mb.className = d.mapping_ready ? "banner ok" : "banner warn";
      mb.innerHTML = d.mapping_ready
        ? `✅ <b>原厂建图进行中 (${d.mapping_name || 'mapping'})！</b> 现在可遥控机器狗慢走建图；走完停稳后点击「结束建图并保存应用」。`
        : `⏳ 正在初始化原厂建图 (${d.mapping_name || 'mapping'})，请稍候...`;
    } else if ((d.last_action || "").includes("结束原厂建图") && d.last_ok) {
      mb.className = "banner ok";
      mb.innerHTML = `✅ <b>原厂地图已保存并应用（${d.active_map}）！</b> 请前往 <b>「② 原厂地图预览、设航点与实机导航」</b> 选点起跑。 <button class="btn btn-primary" style="margin-left:8px;padding:4px 10px;font-size:12px;" onclick="switchTab(2)">前往选点导航 →</button>`;
    }
    document.getElementById("mappingLog").textContent = d.mapping_log || "（暂无建图日志）";

    // 更新地图列表与当前地图元数据
    if (d.active_meta) {
      mapMeta = d.active_meta;
      if (d.active_map && d.active_map !== loadedMapName) {
        loadMapImage(d.active_map);
      }
    }

    const maps = d.maps || [];
    const mKey = maps.map(m => m.name + ":" + m.mtime + ":" + m.is_active).join("|");
    if (mKey !== lastMapsKey) {
      lastMapsKey = mKey;
      const sel = document.getElementById("navMapSel");
      const prevSel = sel.value;
      sel.innerHTML = maps.map(m =>
        `<option value="${m.name}">${m.name}${m.is_active ? " [当前应用]" : ""}</option>`
      ).join("");
      if (prevSel && maps.some(m => m.name === prevSel)) sel.value = prevSel;
      else if (d.active_map) sel.value = d.active_map;

      const tb = document.getElementById("mapTableBody");
      tb.innerHTML = maps.length ? maps.map(m =>
        `<tr>
          <td><b>${m.name}</b> ${m.is_active ? '<span class="badge green" style="padding:1px 6px;font-size:10.5px;">当前</span>' : ''}</td>
          <td>${m.resolution}m · ${m.width}×${m.height}</td>
          <td><button class="btn btn-ghost" style="padding:3px 8px;font-size:11.5px;" onclick="quickUseMap('${m.name}')">应用并导航</button></td>
        </tr>`
      ).join("") : `<tr><td colspan="3">暂无原厂地图</td></tr>`;
    }

    maybeRenderWpList();
    drawMap();
  } catch (e) {}
}

resizeCanvas();
refreshRoutes();
pollStatus();
setInterval(pollStatus, 800);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send_json(self, obj, code=HTTPStatus.OK):
        raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        return json.loads(self.rfile.read(length).decode("utf-8"))

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        qs = parse_qs(parsed.query)

        if path in ("/", "/index.html"):
            raw = HTML_PAGE.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return

        if path == "/api/v0/ping":
            self._send_json({"ok": True, "service": "m20_v0_factory_console", "port": PORT})
            return

        if path == "/api/v0/status":
            self._send_json(CTRL.status_snapshot())
            return

        if path == "/api/v0/maps":
            self._send_json({"ok": True, "active": get_active_map_name(), "maps": list_factory_maps()})
            return

        if path == "/api/v0/map_image":
            map_name = (qs.get("map") or ["active"])[0]
            png = render_map_png(map_name)
            if png is None:
                self._send_json({"ok": False, "error": "map image not found"}, HTTPStatus.NOT_FOUND)
                return
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(png)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(png)
            return

        if path == "/api/v0/routes":
            names = sorted(p.stem for p in ROUTES_DIR.glob("*.json"))
            self._send_json({"ok": True, "routes": names})
            return

        if path == "/api/v0/routes/load":
            name = re.sub(r"[^A-Za-z0-9_-]", "_", (qs.get("name") or [""])[0])
            fp = ROUTES_DIR / f"{name}.json"
            if not fp.is_file():
                self._send_json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)
                return
            self._send_json({"ok": True, "name": name, "waypoints": json.loads(fp.read_text(encoding="utf-8"))})
            return

        self._send_json({"ok": False, "error": "not found"}, HTTPStatus.NOT_FOUND)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._read_json()
        except Exception:
            body = {}

        if path == "/api/v0/mapping/start":
            ok, msg = CTRL.start_mapping(body.get("map_name", ""), body.get("scene_mode", "indoor"))
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/mapping/stop":
            ok, msg = CTRL.stop_mapping()
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/nav/activate":
            ok, msg = CTRL.activate_factory_nav(body.get("map_name", ""))
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/nav/start":
            ok, msg = CTRL.start_mission(
                body.get("waypoints") or [],
                planner_mode=body.get("planner_mode", 1),
                start_index=body.get("start_index", 0),
            )
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/nav/cancel":
            ok, res = CTRL.cancel_mission(silent=False)
            self._send_json({"ok": ok, "result": res})
            return

        if path == "/api/v0/relocalize":
            try:
                x = float(body.get("x", 0.0))
                y = float(body.get("y", 0.0))
                yaw = float(body.get("yaw", 0.0))
            except Exception:
                self._send_json({"ok": False, "error": "x/y/yaw 参数无效"})
                return
            ok, msg = CTRL.relocalize(x, y, yaw)
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/loc/restart":
            ok, msg = CTRL.restart_localization()
            self._send_json({"ok": ok, "msg": msg, "error": "" if ok else msg})
            return

        if path == "/api/v0/clear_trail":
            TELEMETRY.clear_trail()
            self._send_json({"ok": True})
            return

        if path == "/api/v0/routes/save":
            name = re.sub(r"[^A-Za-z0-9_-]", "_", str(body.get("name", "")).strip())
            wps = body.get("waypoints") or []
            if not name or not wps:
                self._send_json({"ok": False, "error": "invalid name or waypoints"})
                return
            (ROUTES_DIR / f"{name}.json").write_text(json.dumps(wps, ensure_ascii=False, indent=2), encoding="utf-8")
            self._send_json({"ok": True, "name": name})
            return

        self._send_json({"ok": False, "error": "unknown endpoint"}, HTTPStatus.NOT_FOUND)


def main():
    start_ros_telemetry(TELEMETRY)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"[m20_v0_factory_console] listening on http://0.0.0.0:{PORT}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
