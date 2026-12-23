#!/usr/bin/env python3
"""山猫 M20 Pro 自动回充、原厂反光柱对准进桩、离桩站立与导航模式自动切换状态机。

核心职责：
  1. 后台实时轮询 AOS basic_server (10.21.31.103:30001)：获取导航/常规模式、电池电量、充电状态、站立/趴下状态。
  2. 一键切导航模式：自动把遥控器/底盘从常规模式 (0) 切入导航模式 (1)，无需人工拨动遥控器。
  3. 出发前自动就绪 (`prepare_for_patrol`)：
       - 若在充电桩上（充电中/在桩未充）-> 让出控制权 (/m20/charge_yield=True) -> 切导航模式 -> 调用原厂 Charge=0 退桩站立 -> 等待离桩并进入 RL(17)；
       - 若未在桩上但趴下/待机 -> 自动站立 + 进 RL(17)；
       - 自动确保处于导航模式 (ControlUsageMode=1) 并解除 charge_yield，随后沿路径巡检。
  4. 一键自动回充 (`start_auto_charge`) 与 巡检结束后自动回充：
       - 若距充电桩预备点 (默认 8.49, -4.16) > 0.85m -> 先由 Mode 3 避障导航经前置对正点开回桩前；
       - 抵达桩前（或一键原地对准）-> 停规划器 + 开启 /m20/charge_yield=True + 确保导航模式 -> 调用原厂 Charge=1 触发 charge_manager 反光柱精对准进桩趴下充电！
  5. 充电桩位姿持久化 (`dock_pose.json`)，支持在网页微调或一键设为当前位置。
"""

import json
import math
import os
import threading
import time

from m20_basic_client import M20BasicClient

DEFAULT_DOCK_POSE = {
    "x": 8.505,
    "y": -4.176,
    "z": 0.199,
    "yaw": 1.2531,  # +71.8 deg，用户实机标定的充电桩正前方对准方向
}

DEFAULT_INIT_POSE = {
    "x": 8.50,
    "y": -3.90,
    "z": 0.20,
    "yaw": 1.2531,  # +71.8 deg，与充电桩对准方向完全一致
}


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ChargeMissionManager:
    def __init__(
        self,
        get_live_state_fn,
        plan_and_publish_fn,
        stop_nav_fn=None,
        publish_charge_yield_fn=None,
        publish_manual_override_fn=None,
        publish_reverse_return_fn=None,
        publish_fire_hold_fn=None,
        publish_dock_align_fn=None,
        publish_initialpose_fn=None,
        on_manual_pause_fn=None,
        on_manual_resume_fn=None,
        is_fire_active_fn=None,
        config_path="",
        aos_host="10.21.31.103",
        aos_port=30001,
        log_fn=None,
    ):
        self._get_live_state = get_live_state_fn
        self._plan_and_publish = plan_and_publish_fn
        self._stop_nav = stop_nav_fn
        self._publish_charge_yield = publish_charge_yield_fn
        self._publish_manual_override = publish_manual_override_fn
        self._publish_reverse_return = publish_reverse_return_fn
        self._publish_fire_hold = publish_fire_hold_fn
        self._publish_dock_align = publish_dock_align_fn
        self._publish_initialpose = publish_initialpose_fn
        self._on_manual_pause = on_manual_pause_fn
        self._on_manual_resume = on_manual_resume_fn
        self._is_fire_active = is_fire_active_fn or (lambda: False)
        self._log = log_fn or (lambda msg: print(f"[charge_mission] {msg}", flush=True))

        self.config_path = str(config_path or "")
        self.client = M20BasicClient(host=aos_host, port=aos_port, timeout=2.5)

        self._lock = threading.Lock()
        self.dock_pose = dict(DEFAULT_DOCK_POSE)
        self.init_pose = dict(DEFAULT_INIT_POSE)
        self.auto_charge_after_patrol = True
        self._load_config()

        # 状态: IDLE | RETURNING_TO_DOCK | ALIGNING_YAW | DOCKING | CHARGING | UNDOCKING | ERROR
        self.state = "IDLE"
        self.message = "待机中（支持一键回充、出发自动离桩站立、自动切导航模式与桩前重定位）"
        self.aos_status = {"ok": False, "online": False}
        self.active_dock_path = []
        self._last_publish_ts = 0.0
        self._last_auto_reloc_ts = 0.0
        self._dock_retry_count = 0
        self._dock_cmd_ts = 0.0
        self._align_cancel_evt = threading.Event()
        self._patrol_armed = False
        self._patrol_armed_ts = 0.0
        self._patrol_goal_xy = None
        self._patrol_seen_tracking = False
        self._charge_yield = False
        self.manual_override_active = False
        self._prev_ctrl_mode = None
        self._paused_dock_return = False
        self._undock_done_ts = 0.0
        self._not_charging_streak = 0
        self._dock_idle_streak = 0
        self._dock_err_streak = 0
        self._stop_evt = threading.Event()

        self.client.start_stream()
        threading.Thread(target=self._poll_aos_loop, name="charge_aos_poll", daemon=True).start()
        threading.Thread(target=self._tick_loop, name="charge_mission_tick", daemon=True).start()

    def shutdown(self):
        self._stop_evt.set()
        if hasattr(self.client, "stop_stream"):
            self.client.stop_stream()

    # ------------------------------------------------------------------
    # 充电桩配置持久化
    # ------------------------------------------------------------------
    def _load_config(self):
        if not self.config_path or not os.path.isfile(self.config_path):
            return
        try:
            data = json.loads(open(self.config_path, "r", encoding="utf-8").read())
            if isinstance(data.get("dock_pose"), dict):
                dp = data["dock_pose"]
                self.dock_pose = {
                    "x": round(float(dp.get("x", DEFAULT_DOCK_POSE["x"])), 3),
                    "y": round(float(dp.get("y", DEFAULT_DOCK_POSE["y"])), 3),
                    "z": round(float(dp.get("z", DEFAULT_DOCK_POSE["z"])), 3),
                    "yaw": round(float(dp.get("yaw", DEFAULT_DOCK_POSE["yaw"])), 4),
                }
            if isinstance(data.get("init_pose"), dict):
                ip = data["init_pose"]
                self.init_pose = {
                    "x": round(float(ip.get("x", DEFAULT_INIT_POSE["x"])), 3),
                    "y": round(float(ip.get("y", DEFAULT_INIT_POSE["y"])), 3),
                    "z": round(float(ip.get("z", DEFAULT_INIT_POSE["z"])), 3),
                    "yaw": round(float(ip.get("yaw", self.dock_pose["yaw"])), 4),
                }
            if "auto_charge_after_patrol" in data:
                self.auto_charge_after_patrol = bool(data["auto_charge_after_patrol"])
        except Exception:
            pass

    def _save_config(self):
        if not self.config_path:
            return
        try:
            os.makedirs(os.path.dirname(os.path.abspath(self.config_path)), exist_ok=True)
            payload = {
                "dock_pose": dict(self.dock_pose),
                "init_pose": dict(self.init_pose),
                "auto_charge_after_patrol": bool(self.auto_charge_after_patrol),
                "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            tmp = self.config_path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=2)
            os.replace(tmp, self.config_path)
        except Exception as exc:
            self._log(f"Save dock config failed: {exc}")

    def update_config(self, cfg):
        with self._lock:
            if isinstance(cfg.get("dock_pose"), dict):
                dp = cfg["dock_pose"]
                self.dock_pose = {
                    "x": round(float(dp.get("x", self.dock_pose["x"])), 3),
                    "y": round(float(dp.get("y", self.dock_pose["y"])), 3),
                    "z": round(float(dp.get("z", self.dock_pose["z"])), 3),
                    "yaw": round(float(dp.get("yaw", self.dock_pose["yaw"])), 4),
                }
            else:
                if "x" in cfg:
                    self.dock_pose["x"] = round(float(cfg["x"]), 3)
                if "y" in cfg:
                    self.dock_pose["y"] = round(float(cfg["y"]), 3)
                if "z" in cfg:
                    self.dock_pose["z"] = round(float(cfg["z"]), 3)
                if "yaw" in cfg:
                    self.dock_pose["yaw"] = round(float(cfg["yaw"]), 4)
                elif "yaw_deg" in cfg:
                    self.dock_pose["yaw"] = round(math.radians(float(cfg["yaw_deg"])), 4)
            if "auto_charge_after_patrol" in cfg:
                self.auto_charge_after_patrol = bool(cfg["auto_charge_after_patrol"])
            # 同步将初始重定位位姿与方向对齐为最新的充电桩位姿（切新图记录新充电桩时不再残留旧图坐标）
            if isinstance(cfg.get("init_pose"), dict):
                ip_c = cfg["init_pose"]
                self.init_pose = {
                    "x": round(float(ip_c.get("x", self.dock_pose["x"])), 3),
                    "y": round(float(ip_c.get("y", self.dock_pose["y"])), 3),
                    "z": round(float(ip_c.get("z", max(0.05, self.dock_pose["z"]))), 3),
                    "yaw": round(float(ip_c.get("yaw", self.dock_pose["yaw"])), 4),
                }
            elif isinstance(cfg.get("dock_pose"), dict) or any(k in cfg for k in ("x", "y", "z")):
                self.init_pose = {
                    "x": self.dock_pose["x"],
                    "y": self.dock_pose["y"],
                    "z": self.dock_pose["z"],
                    "yaw": self.dock_pose["yaw"],
                }
            else:
                self.init_pose["yaw"] = self.dock_pose["yaw"]
        self._save_config()
        return {"ok": True, "charge_mission": self.snapshot()}

    def relocalize_at_dock(self, wait_sec: float = 0.0):
        """向 Super-LIO 发布充电桩初始位姿 (8.50, -3.90, yaw=71.8°)，解决从桩上站起偶发丢定位问题。"""
        if self._publish_initialpose is None:
            return {"ok": False, "error": "离线模式无法发布 /initialpose"}
        with self._lock:
            ip = dict(self.init_pose)
        subs = self._publish_initialpose(ip["x"], ip["y"], ip["z"], yaw=ip["yaw"])
        self._last_auto_reloc_ts = time.time()
        self._log(
            f"Published dock /initialpose ({ip['x']:.2f}, {ip['y']:.2f}, {ip['z']:.2f}, "
            f"yaw={math.degrees(ip['yaw']):.1f}deg) subs={subs}"
        )
        converged = False
        if wait_sec > 0:
            t0 = time.monotonic()
            while time.monotonic() - t0 < wait_sec:
                live = self._get_live_state() or {}
                if live.get("odom_alive") and live.get("robot_pose"):
                    converged = True
                    break
                time.sleep(0.25)
        return {"ok": True, "subscribers": subs, "init_pose": ip, "converged": converged}

    def set_dock_to_current_pose(self):
        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        if not rp:
            return {"ok": False, "error": "当前无有效 /lio/odom 位姿"}
        return self.update_config(
            {
                "dock_pose": {
                    "x": float(rp["x"]),
                    "y": float(rp["y"]),
                    "z": float(rp.get("z", 0.13)),
                    "yaw": float(rp.get("yaw", DEFAULT_DOCK_POSE["yaw"])),
                }
            }
        )

    # ------------------------------------------------------------------
    # 控制权让出 & 基础模式切换
    # ------------------------------------------------------------------
    def _set_charge_yield(self, active: bool):
        flag = bool(active)
        self._charge_yield = flag
        if self._publish_charge_yield is not None:
            try:
                self._publish_charge_yield(flag)
            except Exception:
                pass

    def _set_manual_override(self, active: bool):
        flag = bool(active)
        self.manual_override_active = flag
        if self._publish_manual_override is not None:
            try:
                self._publish_manual_override(flag)
            except Exception:
                pass

    def ensure_nav_mode(self, mode: int = 1):
        """确保底盘控制模式为指定模式（默认 1=导航模式，0=常规模式）。"""
        st = self.client.get_status(collect_sec=0.55)
        if st.get("ok") and st.get("control_mode") == int(mode):
            with self._lock:
                self.aos_status = st
            return {"ok": True, "already": True, "mode": int(mode), "aos_status": st}
        res = self.client.set_control_mode(int(mode))
        if not res.get("ok"):
            return {"ok": False, "error": res.get("error") or f"切换控制模式失败 (ErrorCode={res.get('error_code')})"}
        time.sleep(0.35)
        st2 = self.client.get_status(collect_sec=0.55)
        if st2.get("ok"):
            with self._lock:
                self.aos_status = st2
        return {"ok": True, "already": False, "mode": int(mode), "aos_status": st2}

    def on_patrol_started(self, goal_xy=None):
        """正常巡检发车后置位，待真正进入 TRACKING 并抵达最终巡检终点且勾选自动回充时才自动返回充电桩。"""
        gxy = None
        if goal_xy is not None and len(goal_xy) >= 2:
            gxy = (float(goal_xy[0]), float(goal_xy[1]))
        with self._lock:
            self._patrol_armed = True
            self._patrol_armed_ts = time.time()
            self._patrol_goal_xy = gxy
            self._patrol_seen_tracking = False
            self._paused_dock_return = False
            if self.state in ("CHARGING", "UNDOCKING", "ERROR"):
                self.state = "IDLE"
                self.active_dock_path = []
                self.message = "巡检执行中" + ("（结束后将自动回充）" if self.auto_charge_after_patrol else "")

    def disarm_patrol_auto_charge(self, reason=""):
        with self._lock:
            self._patrol_armed = False
            self._patrol_goal_xy = None
            self._patrol_seen_tracking = False
            if reason:
                self._log(f"Disarmed patrol auto-charge: {reason}")

    # ------------------------------------------------------------------
    # 出发前自动就绪：离桩站立 + 进 RL(17) + 切导航模式
    # ------------------------------------------------------------------
    def prepare_for_patrol(self, timeout_sec: float = 42.0):
        """点击「开始执行」或「离桩站立」前调用：
        1) 立即解除旧的“巡检结束自动回充”武装，杜绝退桩/转向期间被旧 REACHED 误触发反复回充！
        2) 若在充电桩上（充电中/在桩未充）-> 切导航模式 -> 调用原厂 Charge=0 退桩并站立；
        3) 若趴下/待机 -> 自动站立并进入 RL(17)；
        4) 自动切换至导航模式 (ControlUsageMode=1) 并恢复导航桥接控制权。
        """
        with self._lock:
            self._patrol_armed = False
            self._patrol_goal_xy = None
            self._patrol_seen_tracking = False
            self._paused_dock_return = False
        st = self.client.get_status(collect_sec=0.7)
        if not st.get("ok"):
            return {"ok": False, "error": f"无法连接底盘 AOS 控制接口: {st.get('error', 'unknown')}"}
        with self._lock:
            self.aos_status = st

        if st.get("hes") not in (0, None):
            return {"ok": False, "error": "硬件急停 (HES) 处于触发状态，请先旋开实体急停按钮"}

        switched_nav = False
        did_undock = False
        did_stand = False

        # 1. 确保先处于导航模式（原厂退桩/进桩与我方 /NAV_CMD 均依赖 ControlUsageMode=1）
        if not st.get("is_nav_mode"):
            nav_res = self.ensure_nav_mode(1)
            if not nav_res.get("ok"):
                return {"ok": False, "error": f"自动切入导航模式失败: {nav_res.get('error')}"}
            switched_nav = True
            st = nav_res.get("aos_status") or st
            self._log("Auto-switched ControlUsageMode -> 1 (导航模式).")

        chg = int(st.get("charge_state", 0))
        motion_st0 = int(st.get("motion_state", -1))
        live0 = self._get_live_state() or {}
        rp0 = live0.get("robot_pose")
        near_dock0 = (
            rp0 is not None
            and math.hypot(float(rp0["x"]) - self.dock_pose["x"], float(rp0["y"]) - self.dock_pose["y"]) <= 1.60
        )
        # 若在桩上且曾因单电池 0x1007 报 Charge=4 但仍趴在桩上，也必须走原厂 Charge=0 退桩而非原地站起！
        on_dock = bool(st.get("on_dock")) or (chg == 4 and (motion_st0 == 4 or near_dock0))

        # 2. 若正在进桩中，先拒绝避免冲突
        if chg == 1:
            return {"ok": False, "error": "机器狗正在对准进桩中，请先点击「取消充电」后再启动巡检"}

        # 3. 若在充电桩上（充电中=2 / 在桩未充=5 / 电池在充 / 正在退桩=3 / 桩上异常=4），调用原厂 Charge=0 自动退桩站立
        if on_dock or chg in (2, 3, 5):
            self._set_charge_yield(True)
            with self._lock:
                self.state = "UNDOCKING"
                self.message = "🔋 检测到机器狗在充电桩上，正在调用原厂指令自动站起并退出充电桩..."
            if chg != 3:
                r = self.client.send_charge(0)
                self._log(f"Triggered factory undock (Charge=0): {r}")
                if not r.get("ok"):
                    return {"ok": False, "error": f"原厂退桩指令发送失败: {r.get('error') or r.get('error_code')}"}
            did_undock = True
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout_sec:
                time.sleep(0.7)
                st = self.client.get_status(collect_sec=0.55)
                if not st.get("ok"):
                    continue
                with self._lock:
                    self.aos_status = st
                c_now = int(st.get("charge_state", 0))
                m_now = int(st.get("motion_state", -1))
                with self._lock:
                    self.message = f"🔋 正在退桩站立中... (充电状态={st.get('charge_state_name')}, 运动状态={st.get('motion_state_name')})"
                if c_now == 0 and not st.get("is_charging") and m_now == 17:
                    break
                if c_now == 4:
                    # 退桩异常时复位后检查是否已经站立
                    self.client.send_charge(2)
                    time.sleep(0.5)
                    st = self.client.get_status(collect_sec=0.55)
                    if st.get("motion_state") == 17 and not st.get("is_charging"):
                        break
                    with self._lock:
                        self.state = "ERROR"
                        self.message = "⚠️ 原厂退桩过程上报异常，请核实充电桩周边无阻挡"
                    return {"ok": False, "error": "原厂退桩过程上报异常，请确认充电桩前方无障碍物后重试"}
            else:
                with self._lock:
                    self.state = "ERROR"
                    self.message = "⚠️ 退桩站立超时，请检查底盘状态"
                return {"ok": False, "error": "退桩站立超时（>42s），请确认机器狗已离桩站稳"}

            # 关键：原厂 exitPile 结束瞬间 AOS 会闪切 ControlUsageMode=0 约 1.3s，等 1.6s 渡过闪切窗口再恢复导航模式与桥接！
            time.sleep(1.6)

        # 4. 若不在桩上，但当前处于充电异常(4)，先发 Charge=2 复位
        st = self.client.get_status(collect_sec=0.55)
        if st.get("ok") and int(st.get("charge_state", 0)) == 4:
            self.client.send_charge(2)
            time.sleep(0.4)
            st = self.client.get_status(collect_sec=0.55)

        # 5. 若仍未进入 RL(17) 站立状态（例如趴下=4 或 待机=0），自动站立并进 RL(17)
        if st.get("ok") and int(st.get("motion_state", -1)) != 17:
            self._set_charge_yield(True)
            did_stand = True
            with self._lock:
                self.state = "UNDOCKING"
                self.message = f"🧍 机器狗当前为 {st.get('motion_state_name')}，正在自动站立并切入 RL(17)..."
            self._log(f"Auto stand-up from motion_state={st.get('motion_state')}")
            self.client.send_motion(1)
            time.sleep(2.5)
            self.client.send_motion(17)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 16.0:
                time.sleep(0.6)
                st = self.client.get_status(collect_sec=0.55)
                if st.get("ok"):
                    with self._lock:
                        self.aos_status = st
                    if int(st.get("motion_state", -1)) == 17:
                        break
            if not st.get("ok") or int(st.get("motion_state", -1)) != 17:
                return {"ok": False, "error": f"自动站立/进入 RL(17) 超时，当前状态: {st.get('motion_state_name')}"}

        # 6. 再次确认导航模式 (1) —— 必须先将状态退出 UNDOCKING 再解除 charge_yield，
        #    防止后台 _poll_aos_loop 看到 UNDOCKING 又把 charge_yield 抢回 True！
        st = self.client.get_status(collect_sec=1.15)
        if not st.get("is_nav_mode"):
            self.ensure_nav_mode(1)
            switched_nav = True

        with self._lock:
            self._undock_done_ts = time.time()
            self.state = "IDLE"
            self.manual_override_active = False
            self._prev_ctrl_mode = 1
        self._set_manual_override(False)
        self._set_charge_yield(False)
        if self._publish_reverse_return is not None:
            try:
                self._publish_reverse_return(False)
            except Exception:
                pass
        if self._publish_fire_hold is not None:
            try:
                self._publish_fire_hold(False)
            except Exception:
                pass

        # 7. 等待 twist_to_nav_cmd_bridge 同步收到 RL(17)、charge_yield=False 且 manual_override=False；
        #    若离桩站立后发生丢定位 (odom_alive=False)，自动按充电桩位姿 (8.50, -3.90, 71.8°) 重新发布 /initialpose！
        t_wait = time.monotonic()
        reloc_sent = False
        while time.monotonic() - t_wait < 6.0:
            live = self._get_live_state() or {}
            bs = live.get("bridge_status") or {}
            odom_ok = bool(live.get("odom_alive") and live.get("robot_pose"))
            if not odom_ok and not reloc_sent and int(live.get("initpose_subscribers") or 0) > 0:
                self.relocalize_at_dock(wait_sec=0.0)
                reloc_sent = True
            if (
                bs.get("motion_state") == 17
                and not bs.get("charge_yield_active")
                and not bs.get("manual_override_active")
                and (odom_ok or not reloc_sent)
            ):
                break
            # 保险重发，防跨 RMW 单次丢包
            self._set_charge_yield(False)
            self._set_manual_override(False)
            time.sleep(0.25)

        with self._lock:
            self.state = "IDLE"
            self._undock_done_ts = time.time()
            notes = []
            if did_undock:
                notes.append("已自动离桩站立")
            elif did_stand:
                notes.append("已自动站立进 RL(17)")
            if switched_nav:
                notes.append("已自动切入导航模式")
            self.message = ("✅ " + "、".join(notes) + "，巡检就绪！") if notes else "✅ 已处于导航模式与 RL(17)，巡检就绪！"

        return {
            "ok": True,
            "did_undock": did_undock,
            "did_stand": did_stand,
            "switched_nav": switched_nav,
            "charge_mission": self.snapshot(),
        }

    # ------------------------------------------------------------------
    # 一键回充：导航至充电桩前 -> 原厂反光柱对准进桩充电
    # ------------------------------------------------------------------
    def start_auto_charge(self, direct: bool = False, trigger: str = "manual"):
        """启动自动回充：
        - direct=True 或当前已在充电桩前 <= 0.90m -> 直接调用原厂 Charge=1 反光柱对准进桩；
        - 否则 -> 先避障导航开回充电桩预备点 (8.49, -4.16)，到位后再自动调用原厂 Charge=1 进桩充电！
        """
        self.disarm_patrol_auto_charge(reason=f"start_auto_charge({trigger})")
        st = self.client.get_status(collect_sec=0.6)
        if not st.get("ok"):
            return {"ok": False, "error": f"无法连接底盘 AOS 控制接口: {st.get('error')}"}
        with self._lock:
            self.aos_status = st
            dp = dict(self.dock_pose)

        if st.get("hes") not in (0, None):
            return {"ok": False, "error": "硬件急停 (HES) 已按下，请先解除急停"}

        if int(st.get("charge_state", 0)) == 2 or st.get("is_charging"):
            self._set_charge_yield(True)
            with self._lock:
                self.state = "CHARGING"
                self.message = "⚡ 机器狗已在充电桩上充电中！"
            return {"ok": True, "already_charging": True, "charge_mission": self.snapshot()}

        # 若由巡检结束/返航/恢复自动触发回充，但遥控器此时在常规模式 (0)，绝不覆盖遥控器模式！等切回导航模式后再自动回充
        if not st.get("is_nav_mode"):
            if trigger in ("patrol_finished", "fire_return_dock", "manual_resume_dock"):
                with self._lock:
                    self._paused_dock_return = True
                    self.message = "🕹 遥控器当前在常规模式，已暂缓自动回充（切回导航模式后自动继续回充）"
                return {"ok": True, "deferred_manual": True, "charge_mission": self.snapshot()}
            nav_res = self.ensure_nav_mode(1)
            if not nav_res.get("ok"):
                return {"ok": False, "error": f"自动切入导航模式失败: {nav_res.get('error')}"}
            self._set_manual_override(False)

        live = self._get_live_state() or {}
        rp = live.get("robot_pose")
        dist = math.hypot(float(rp["x"]) - dp["x"], float(rp["y"]) - dp["y"]) if rp else 0.0

        if direct or (rp is None):
            return self._trigger_factory_dock_align(trigger=trigger)
        if dist <= 0.70:
            # 距桩很近但姿态可能偏了：若 yaw 偏差 > 10° 先原地转到目标朝向 (+71.8°) 再进桩！
            cur_yaw = float(rp.get("yaw", dp["yaw"]))
            if abs(_wrap_angle(dp["yaw"] - cur_yaw)) > math.radians(10.0) and self._publish_dock_align is not None:
                return self._start_yaw_align_then_dock(trigger=trigger)
            return self._trigger_factory_dock_align(trigger=trigger)

        # 需要先从远处导航回充电桩点：构造 [前置对正点(退后0.75m), 充电桩点]，确保车头正对反光柱！
        if int(st.get("motion_state", -1)) != 17:
            prep = self.prepare_for_patrol()
            if not prep.get("ok"):
                return prep

        self._set_charge_yield(False)
        if self._publish_reverse_return is not None:
            try:
                self._publish_reverse_return(False)
            except Exception:
                pass
        if self._publish_fire_hold is not None:
            try:
                self._publish_fire_hold(False)
            except Exception:
                pass
        time.sleep(0.08)

        targets = self._build_dock_approach_targets(rp, dp)
        ok, info = self._plan_and_publish(targets, reason="auto_charge_return")
        if not ok:
            with self._lock:
                self.state = "ERROR"
                self.message = f"⚠️ 回充路径规划失败：{info.get('error', 'unknown')}"
            return {"ok": False, "error": f"回充路径规划失败: {info.get('error', 'unknown')}", "charge_mission": self.snapshot()}

        with self._lock:
            self.state = "RETURNING_TO_DOCK"
            self._last_publish_ts = time.time()
            self._dock_retry_count = 0
            self.active_dock_path = info.get("waypoints") or []
            src_txt = "巡检完成自动触发" if trigger == "patrol_finished" else "人工一键触发"
            self.message = (
                f"🔋 {src_txt}回充：正避障导航前往充电桩 ({dp['x']:.2f}, {dp['y']:.2f}，距 {dist:.1f}m)，"
                f"到达后将自动触发原厂反光柱对准进桩！"
            )
        self._log(f"Started return-to-dock ({trigger}): dist={dist:.2f}m targets={targets}")
        return {"ok": True, "charge_mission": self.snapshot()}

    def _build_dock_approach_targets(self, rp, dp):
        """构造两段进场点 [前置0.85m对正点, 桩前预备点]，使机器狗抵达时车头自然朝向充电桩反光柱。"""
        dyaw = float(dp.get("yaw", DEFAULT_DOCK_POSE["yaw"]))
        pre_x = round(dp["x"] - 0.85 * math.cos(dyaw), 3)
        pre_y = round(dp["y"] - 0.85 * math.sin(dyaw), 3)
        targets = []
        if rp is not None and math.hypot(float(rp["x"]) - pre_x, float(rp["y"]) - pre_y) > 0.55:
            targets.append([pre_x, pre_y])
        targets.append([dp["x"], dp["y"]])
        return targets

    def align_yaw_in_place(self, target_yaw: float, tol_deg: float = 10.0, timeout_sec: float = 10.0, label: str = "首航点"):
        """同步原地闭环转向至 target_yaw（例如退桩后原地瞄准第一个巡检路径点，避免回到充电桩顶上）。"""
        if self._publish_dock_align is None:
            return {"ok": True, "skipped": True}
        self._align_cancel_evt.clear()
        self._set_charge_yield(False)
        if self._publish_reverse_return is not None:
            try:
                self._publish_reverse_return(False)
            except Exception:
                pass
        if self._publish_fire_hold is not None:
            try:
                self._publish_fire_hold(False)
            except Exception:
                pass
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        time.sleep(0.15)
        tol_rad = math.radians(float(tol_deg))
        settled_ticks = 0
        t0 = time.monotonic()
        with self._lock:
            prev_state = self.state
            self.state = "ALIGNING_YAW"
            self.message = f"🔄 退桩完成，正在原地转向瞄准{label} ({math.degrees(target_yaw):.1f}°)..."
        self._log(f"In-place yaw align toward {label} ({math.degrees(target_yaw):.1f} deg, tol={tol_deg} deg)...")
        aborted_reason = ""
        try:
            while not self._stop_evt.is_set() and not self._align_cancel_evt.is_set():
                if self.manual_override_active:
                    aborted_reason = "遥控器已切入常规模式，原地转向已中止"
                    break
                if time.monotonic() - t0 > float(timeout_sec):
                    self._log(f"In-place yaw align to {label} reached timeout ({timeout_sec}s); proceeding.")
                    break
                live = self._get_live_state() or {}
                if live.get("estop_active") or live.get("editor_estop"):
                    aborted_reason = "急停已触发，原地转向已中止"
                    break
                rp = live.get("robot_pose")
                if not rp or not live.get("odom_alive"):
                    break
                err = _wrap_angle(float(target_yaw) - float(rp.get("yaw", target_yaw)))
                if abs(err) <= tol_rad:
                    settled_ticks += 1
                    self._publish_dock_align(0.0)
                    if settled_ticks >= 2:
                        self._log(f"In-place yaw aligned to {label}! err={math.degrees(err):+.1f} deg")
                        break
                else:
                    settled_ticks = 0
                    vyaw = max(-0.52, min(0.52, 1.35 * err))
                    if abs(vyaw) < 0.16:
                        vyaw = math.copysign(0.16, err)
                    self._publish_dock_align(vyaw)
                    with self._lock:
                        self.message = (
                            f"🔄 退桩后原地转向瞄准{label}：当前 {math.degrees(float(rp['yaw'])):.1f}° -> "
                            f"目标 {math.degrees(target_yaw):.1f}°（差 {math.degrees(err):+.1f}°）"
                        )
                time.sleep(0.10)
        finally:
            for _ in range(3):
                try:
                    self._publish_dock_align(0.0)
                except Exception:
                    pass
                time.sleep(0.05)
            with self._lock:
                if self.state == "ALIGNING_YAW":
                    self.state = "IDLE" if prev_state == "UNDOCKING" else prev_state
                    if aborted_reason:
                        self.message = aborted_reason
                    else:
                        self.message = f"✅ 已原地瞄准{label}，直接出发巡检！"
        if aborted_reason:
            return {"ok": False, "error": aborted_reason}
        return {"ok": True}

    def _start_yaw_align_then_dock(self, trigger: str = "arrived_dock"):
        """抵达充电桩坐标后，先闭环原地转向精确对齐目标 yaw (+71.8° ±5°)，再交由原厂反光柱进桩！"""
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        self._align_cancel_evt.clear()
        with self._lock:
            self.state = "ALIGNING_YAW"
            self.active_dock_path = []
            target_deg = math.degrees(self.dock_pose["yaw"])
            self.message = f"🔄 已到达充电桩点，正在原地闭环对齐朝向至 {target_deg:.1f}°（正对充电桩）..."
        threading.Thread(target=self._yaw_align_worker, args=(trigger,), name="dock_yaw_align", daemon=True).start()
        return {"ok": True, "charge_mission": self.snapshot()}

    def _yaw_align_worker(self, trigger: str):
        self._set_charge_yield(False)
        time.sleep(0.35)
        with self._lock:
            target_yaw = float(self.dock_pose["yaw"])
        tol_rad = math.radians(5.5)
        settled_ticks = 0
        t0 = time.monotonic()
        self._log(f"Starting closed-loop yaw align toward {math.degrees(target_yaw):.1f} deg...")
        while not self._stop_evt.is_set() and not self._align_cancel_evt.is_set():
            if self.manual_override_active:
                if self._publish_dock_align:
                    self._publish_dock_align(0.0)
                with self._lock:
                    self._paused_dock_return = True
                    self.state = "IDLE"
                    self.message = "🕹 遥控器切入常规模式，已让出控制权（切回导航模式后自动继续对准充电）"
                return
            if time.monotonic() - t0 > 12.0:
                self._log("Yaw align timeout (12s); proceeding to factory dock align.")
                break
            live = self._get_live_state() or {}
            if live.get("estop_active") or live.get("editor_estop"):
                if self._publish_dock_align:
                    self._publish_dock_align(0.0)
                with self._lock:
                    self.state = "IDLE"
                    self.message = "⏹ 急停已触发，姿态对齐中止"
                return
            rp = live.get("robot_pose")
            if not rp or not live.get("odom_alive"):
                break
            err = _wrap_angle(target_yaw - float(rp.get("yaw", target_yaw)))
            if abs(err) <= tol_rad:
                settled_ticks += 1
                if self._publish_dock_align:
                    self._publish_dock_align(0.0)
                if settled_ticks >= 3:
                    self._log(f"Yaw aligned! err={math.degrees(err):+.1f} deg")
                    break
            else:
                settled_ticks = 0
                vyaw = max(-0.52, min(0.52, 1.35 * err))
                if abs(vyaw) < 0.14:
                    vyaw = math.copysign(0.14, err)
                if self._publish_dock_align:
                    self._publish_dock_align(vyaw)
                with self._lock:
                    self.message = (
                        f"🔄 正在原地对齐充电桩朝向：当前 {math.degrees(float(rp['yaw'])):.1f}° -> "
                        f"目标 {math.degrees(target_yaw):.1f}°（差 {math.degrees(err):+.1f}°）"
                    )
            time.sleep(0.10)

        if self._publish_dock_align:
            for _ in range(3):
                self._publish_dock_align(0.0)
                time.sleep(0.06)
        if self._align_cancel_evt.is_set() or self._stop_evt.is_set() or self.manual_override_active:
            return
        time.sleep(0.35)
        self._trigger_factory_dock_align(trigger=trigger)

    def _trigger_factory_dock_align(self, trigger: str = "manual"):
        """停掉我方规划器、彻底让出 /NAV_CMD & /GAIT 控制权、调用原厂 Charge=1 反光柱精对准进桩！"""
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        self._set_charge_yield(True)
        time.sleep(0.35)

        if trigger != "manual" and self.manual_override_active:
            self._set_charge_yield(False)
            with self._lock:
                self._paused_dock_return = True
                self.state = "IDLE"
                self.message = "🕹 遥控器在常规模式，已暂缓自动进桩（切回导航模式后自动继续）"
            return {"ok": True, "deferred_manual": True, "charge_mission": self.snapshot()}

        nav_res = self.ensure_nav_mode(1)
        if not nav_res.get("ok"):
            return {"ok": False, "error": f"进桩前切导航模式失败: {nav_res.get('error')}"}
        self._set_manual_override(False)

        # 若之前处于充电异常状态(4)，先发 Charge=2 清除旧异常再发起 Charge=1
        st0 = self.client.get_status(collect_sec=0.5)
        if st0.get("ok") and int(st0.get("charge_state", 0)) == 4:
            self.client.send_charge(2)
            time.sleep(0.45)

        res = self.client.send_charge(1)
        if not res.get("ok"):
            with self._lock:
                self.state = "ERROR"
                self.message = f"⚠️ 原厂进桩充电指令下发失败: {res.get('error') or res.get('error_code')}"
            return {"ok": False, "error": self.message, "charge_mission": self.snapshot()}

        with self._lock:
            self.state = "DOCKING"
            self._dock_cmd_ts = time.time()
            self.active_dock_path = []
            self.message = "⚡ 已下发原厂对准充电指令 (Charge=1)！charge_manager 正通过激光反光柱精对准进桩、趴下并开启充电..."
        self._log(f"Triggered factory auto-dock (Charge=1, trigger={trigger}): {res}")
        return {"ok": True, "charge_mission": self.snapshot()}

    def cancel_charge(self):
        """取消回充/进桩或复位异常：停规划器、发原厂 Charge=2 取消，并恢复待机。"""
        self._align_cancel_evt.set()
        if self._publish_dock_align:
            try:
                self._publish_dock_align(0.0)
            except Exception:
                pass
        self.disarm_patrol_auto_charge(reason="cancel_charge")
        if self._stop_nav is not None:
            try:
                self._stop_nav()
            except Exception:
                pass
        r = self.client.send_charge(2)
        time.sleep(0.3)
        st = self.client.get_status(collect_sec=0.55)
        still_on_dock = bool(st.get("ok") and (st.get("on_dock") or st.get("charge_state") in (2, 5)))
        self._set_charge_yield(still_on_dock)
        with self._lock:
            if st.get("ok"):
                self.aos_status = st
            self.state = "CHARGING" if still_on_dock else "IDLE"
            self.active_dock_path = []
            self.message = "⏹ 已取消回充/对准任务" + ("（当前仍在桩上）" if still_on_dock else "，已恢复待机")
        self._log(f"Charge canceled: {r}, still_on_dock={still_on_dock}")
        return {"ok": True, "charge_mission": self.snapshot()}

    def trigger_undock_only(self):
        """独立按钮：一键从充电桩站起离桩并切入导航模式。"""
        return self.prepare_for_patrol()

    # ------------------------------------------------------------------
    # 后台 AOS 状态轮询 + 回充状态机巡检线程
    # ------------------------------------------------------------------
    def _poll_aos_loop(self):
        while not self._stop_evt.is_set():
            try:
                st = self.client.get_status(collect_sec=1.15)
                if st.get("ok"):
                    chg = int(st.get("charge_state", 0))
                    motion_st = int(st.get("motion_state", -1))
                    is_chg = bool(st.get("is_charging"))
                    on_dock = bool(st.get("on_dock"))
                    ctrl_mode = int(st.get("control_mode", -1))
                    entered_manual = False
                    resumed_nav = False
                    resume_dock_after_manual = False
                    detected_charging_now = False

                    with self._lock:
                        prev_mode = self._prev_ctrl_mode
                        self._prev_ctrl_mode = ctrl_mode
                        self.aos_status = st

                        # 1. 遥控器切换常规模式 (0) 检测：绝不覆盖遥控器模式！立即让出控制权并暂停任务
                        #    但退桩期间 (UNDOCKING) 及退桩刚结束 3.5s 内，忽略 AOS exitPile 内部 1.3s 的瞬态 ControlUsageMode=0 闪切！
                        in_undock_grace = (self.state == "UNDOCKING") or ((time.time() - self._undock_done_ts) < 3.5)
                        if ctrl_mode == 0 and not in_undock_grace:
                            if not self.manual_override_active:
                                entered_manual = True
                                if self.state in ("RETURNING_TO_DOCK", "ALIGNING_YAW"):
                                    self._paused_dock_return = True
                                    self.state = "IDLE"
                                    self.active_dock_path = []
                                    self.message = "🕹 遥控器已切常规模式，回充已暂停（切回导航模式后自动继续）"
                        elif ctrl_mode == 1:
                            if (self.manual_override_active or (prev_mode == 0)) and not in_undock_grace:
                                resumed_nav = True
                                if self._paused_dock_return:
                                    self._paused_dock_return = False
                                    resume_dock_after_manual = True

                        # 2. 稳健充电状态识别（任意非退桩状态下只要 Charge==2 或 chargeLeft/Right==True 立即识别为 CHARGING，
                        #    并增加多帧防抖，彻底消除漏包/继电器吸合延迟导致的“充电状态闪烁/识别不到”）
                        if self.state != "UNDOCKING" and (chg == 2 or is_chg):
                            self._not_charging_streak = 0
                            self._dock_idle_streak = 0
                            self._dock_err_streak = 0
                            if self.state != "CHARGING":
                                detected_charging_now = True
                                was_docking = (self.state == "DOCKING")
                                self.state = "CHARGING"
                                self.active_dock_path = []
                                self._paused_dock_return = False
                                self._patrol_armed = False
                                self._patrol_goal_xy = None
                                self._patrol_seen_tracking = False
                                self.message = (
                                    "✅ 已精准对准入桩并开始充电！"
                                    if was_docking
                                    else "⚡ 机器狗正在充电桩上充电（点击「开始执行」可自动退桩转向出发）"
                                )
                        elif self.state in ("IDLE", "DOCKING", "ERROR") and chg == 5:
                            self._not_charging_streak = 0
                            self._dock_idle_streak = 0
                            self._dock_err_streak = 0
                            if self.state != "CHARGING":
                                detected_charging_now = True
                                self.state = "CHARGING"
                                self.active_dock_path = []
                                self.message = "🔋 机器狗已在充电桩上（在桩待充/握手，点击「开始执行」可自动退桩出发）"
                        elif self.state == "DOCKING":
                            if chg == 4:
                                self._dock_err_streak += 1
                                self._dock_idle_streak = 0
                                if self._dock_err_streak >= 2:
                                    self.state = "ERROR"
                                    self.message = "⚠️ 原厂对准进桩上报异常（请检查是否能看到充电桩反光柱或前方有障碍，可重试）"
                            elif chg == 0 and (time.time() - self._dock_cmd_ts) > 15.0 and motion_st != 4:
                                self._dock_err_streak = 0
                                self._dock_idle_streak += 1
                                if self._dock_idle_streak >= 5:
                                    self.state = "IDLE"
                                    self.message = "⚠️ 原厂充电未启动或已退出（可能未识别到充电桩反光柱，请微调车头朝向桩后重试）"
                            else:
                                self._dock_idle_streak = 0
                                self._dock_err_streak = 0
                        elif self.state == "CHARGING":
                            if chg == 0 and not on_dock:
                                self._not_charging_streak += 1
                                need_streak = 8 if motion_st == 4 else 5
                                if self._not_charging_streak >= need_streak:
                                    self.state = "IDLE"
                                    self._not_charging_streak = 0
                                    self.message = "待机中（已离开充电桩）"
                            else:
                                self._not_charging_streak = 0

                    if detected_charging_now:
                        self._align_cancel_evt.set()
                        self._set_charge_yield(True)
                        self._log(
                            f"Confirmed CHARGING/ON_DOCK (Charge={chg}, chargeL={st.get('charge_left')}, "
                            f"chargeR={st.get('charge_right')}, motion={motion_st})."
                        )

                    if entered_manual:
                        self._align_cancel_evt.set()
                        self._set_manual_override(True)
                        if self._stop_nav is not None:
                            try:
                                self._stop_nav()
                            except Exception:
                                pass
                        self._log("Detected remote switch -> 常规模式 (0): yielding bridge & pausing active task.")
                        if self._on_manual_pause is not None:
                            try:
                                self._on_manual_pause()
                            except Exception:
                                pass
                    elif resumed_nav:
                        self._set_manual_override(False)
                        self._log("Detected remote switch -> 导航模式 (1): releasing yield & checking paused task.")
                        if resume_dock_after_manual:
                            threading.Thread(
                                target=lambda: (time.sleep(0.6), self.start_auto_charge(direct=False, trigger="manual_resume_dock")),
                                daemon=True,
                            ).start()
                        elif self._on_manual_resume is not None:
                            threading.Thread(
                                target=lambda: (time.sleep(0.6), self._on_manual_resume()),
                                daemon=True,
                            ).start()
                    elif ctrl_mode == 0 and not self.manual_override_active and self.state != "UNDOCKING" and (time.time() - self._undock_done_ts) >= 3.5:
                        self._set_manual_override(True)
                    elif ctrl_mode == 1 and self.manual_override_active:
                        self._set_manual_override(False)

                    # 凡原厂 charge_manager 处于活动态/在桩态/充电态，强制让出桥接控制权防抢步态
                    if self.state in ("CHARGING", "DOCKING", "UNDOCKING") or chg in (1, 2, 3, 5) or on_dock:
                        if not self._charge_yield:
                            self._set_charge_yield(True)
                    elif self.state == "IDLE" and self._charge_yield:
                        self._set_charge_yield(False)
            except Exception:
                pass
            time.sleep(0.65)

    def _tick_loop(self):
        while not self._stop_evt.is_set():
            time.sleep(0.5)
            try:
                live = self._get_live_state() or {}
                rp = live.get("robot_pose")
                rs = str(live.get("route_status") or "")
                estop = bool(live.get("estop_active") or live.get("editor_estop"))
                now = time.time()

                if self.manual_override_active:
                    continue

                if estop:
                    self._align_cancel_evt.set()
                    self.disarm_patrol_auto_charge(reason="estop")
                    with self._lock:
                        if self.state in ("RETURNING_TO_DOCK", "ALIGNING_YAW"):
                            self.state = "IDLE"
                            self.active_dock_path = []
                            self.message = "⏹ 急停已触发，回充导航已中止"
                    continue

                # 若从充电桩站起或刚启动时 Super-LIO 丢定位且正在等 /initialpose，自动按充电桩位姿 (8.50,-3.90,71.8°) 重定位！
                if (
                    not live.get("odom_alive")
                    and int(live.get("initpose_subscribers") or 0) > 0
                    and (now - self._last_auto_reloc_ts) >= 6.0
                    and self.state in ("IDLE", "CHARGING")
                ):
                    self.relocalize_at_dock(wait_sec=0.0)

                trigger_patrol_charge = False
                trigger_dock_align = False
                retry_dock_targets = None

                with self._lock:
                    dp = dict(self.dock_pose)
                    if self._patrol_armed and rs == "TRACKING":
                        self._patrol_seen_tracking = True
                    near_patrol_goal = True
                    if self._patrol_goal_xy is not None:
                        if rp is None:
                            near_patrol_goal = False
                        else:
                            near_patrol_goal = (
                                math.hypot(
                                    float(rp["x"]) - self._patrol_goal_xy[0],
                                    float(rp["y"]) - self._patrol_goal_xy[1],
                                )
                                <= 1.50
                            )
                    if (
                        self._patrol_armed
                        and self._patrol_seen_tracking
                        and near_patrol_goal
                        and self.auto_charge_after_patrol
                        and self.state == "IDLE"
                        and not self._is_fire_active()
                        and (now - self._patrol_armed_ts) >= 5.0
                        and rs == "REACHED"
                    ):
                        self._patrol_armed = False
                        self._patrol_seen_tracking = False
                        trigger_patrol_charge = True
                    elif self.state == "RETURNING_TO_DOCK":
                        dist = math.hypot(float(rp["x"]) - dp["x"], float(rp["y"]) - dp["y"]) if rp else 999.0
                        el = now - self._last_publish_ts
                        if el >= 1.5 and (dist <= 0.55 or (rs == "REACHED" and dist <= 0.95)):
                            trigger_dock_align = True
                        elif (
                            el >= 3.0
                            and dist > 0.95
                            and rs in ("STALLED", "BLOCKED", "REACHED", "GOAL_MISSED")
                            and self._dock_retry_count < 3
                        ):
                            self._dock_retry_count += 1
                            retry_dock_targets = self._build_dock_approach_targets(rp, dp)

                if trigger_patrol_charge:
                    self._log("Patrol REACHED with auto_charge_after_patrol=True -> starting auto-charge!")
                    self.start_auto_charge(direct=False, trigger="patrol_finished")
                elif trigger_dock_align:
                    if self._publish_dock_align is not None and rp is not None:
                        self._log("Arrived at dock pre-point -> starting closed-loop yaw align to dock heading!")
                        self._start_yaw_align_then_dock(trigger="arrived_dock")
                    else:
                        self._log("Arrived at dock pre-point -> triggering factory dock alignment (Charge=1)!")
                        self._trigger_factory_dock_align(trigger="arrived_dock")
                elif retry_dock_targets is not None:
                    ok, info = self._plan_and_publish(retry_dock_targets, reason="auto_charge_retry")
                    with self._lock:
                        self._last_publish_ts = time.time()
                        if ok:
                            self.active_dock_path = info.get("waypoints") or []
                            self.message = f"🔄 回充途中遇短暂阻挡，自动重试第 {self._dock_retry_count} 次继续返回充电桩..."
                    self._log(f"Auto-charge nav retry #{self._dock_retry_count}: ok={ok}")
            except Exception:
                pass

    def snapshot(self):
        with self._lock:
            return {
                "state": self.state,
                "active": self.state in ("RETURNING_TO_DOCK", "ALIGNING_YAW", "DOCKING", "UNDOCKING"),
                "message": self.message,
                "dock_pose": dict(self.dock_pose),
                "init_pose": dict(self.init_pose),
                "auto_charge_after_patrol": bool(self.auto_charge_after_patrol),
                "patrol_armed": bool(self._patrol_armed),
                "charge_yield": bool(self._charge_yield),
                "manual_override": bool(self.manual_override_active),
                "paused_dock_return": bool(self._paused_dock_return),
                "active_dock_path": [list(p) for p in self.active_dock_path],
                "aos": dict(self.aos_status),
            }
