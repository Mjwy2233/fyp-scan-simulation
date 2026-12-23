#!/usr/bin/env python3
"""山猫 M20 Pro AOS basic_server (10.21.31.103:30001) 官方 TCP JSON 客户端。

基于实车验证的 M20 Pro 原厂协议（16 字节帧头 EB 90 EB 90 + uint16 len + uint16 seq + flags=1 JSON）：
  - HeartBeat       : Type=100,  Command=100, Items={}
  - GetInfo         : Type=1002, Command=2,   Items={}  (同步触发 BasicStatus/BatteryStatus 推送)
  - ControlUsageMode: Type=1101, Command=5,   Items={"Mode": 0|1|2}  (0=常规模式, 1=导航模式, 2=辅助避障)
  - Motion          : Type=2,    Command=22,  Items={"MotionParam": 1|4|17} (1=站立, 4=趴下, 17=RL)
  - Gait            : Type=2,    Command=23,  Items={"Gait": code}
  - Charge          : Type=2,    Command=24,  Items={"Charge": 0|1|2} (1=开始对准进桩充电, 0=退桩站立, 2=取消/复位)
  - Direction       : Type=1101, Command=4,   Items={"Direction": 0|1}
"""

import json
import os
import socket
import struct
import threading
import time

AOS_DEFAULT_HOST = os.environ.get("M20_AOS_HOST", "10.21.31.103")
AOS_DEFAULT_PORT = int(os.environ.get("M20_BASIC_SERVER_PORT", "30001"))

CONTROL_MODE_NAMES = {
    0: "常规模式",
    1: "导航模式",
    2: "辅助避障模式",
    3: "跟随模式",
}

CHARGE_STATE_NAMES = {
    0: "空闲 (未充电)",
    1: "对准进桩中",
    2: "充电中",
    3: "退桩离桩中",
    4: "充电异常",
    5: "在桩未充电",
}

MOTION_STATE_NAMES = {
    0: "待机 (IDLE)",
    1: "站立中 (STAND)",
    2: "软急停",
    3: "阻尼保护",
    4: "趴下 (LIE_DOWN)",
    17: "RL 运动控制 (17)",
}


def _pack_frame(type_id: int, command_id: int, items: dict, seq: int = 1) -> bytes:
    payload = {
        "PatrolDevice": {
            "Type": int(type_id),
            "Command": int(command_id),
            "Time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "Items": items if items is not None else {},
        }
    }
    body = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    hdr = struct.pack("<4BHHB7B", 0xEB, 0x90, 0xEB, 0x90, len(body), int(seq) & 0xFFFF, 1, 0, 0, 0, 0, 0, 0, 0)
    return hdr + body


def _parse_frames(buf: bytes):
    pkts = []
    i = 0
    n = len(buf)
    while n - i >= 16:
        magic = buf[i : i + 4]
        if magic not in (b"\xeb\x90\xeb\x90", b"\xeb\x91\xeb\x90"):
            i += 1
            continue
        plen = struct.unpack("<H", buf[i + 4 : i + 6])[0]
        if n - i < 16 + plen:
            break
        raw = buf[i + 16 : i + 16 + plen].decode("utf-8", "replace")
        try:
            pkts.append(json.loads(raw))
        except Exception:
            pkts.append({"_raw": raw})
        i += 16 + plen
    return pkts, buf[i:]


class M20BasicClient:
    """线程安全的 AOS basic_server (:30001) 控制与状态查询客户端。"""

    def __init__(self, host: str = AOS_DEFAULT_HOST, port: int = AOS_DEFAULT_PORT, timeout: float = 2.5):
        self.host = str(host)
        self.port = int(port)
        self.timeout = float(timeout)
        self._lock = threading.Lock()
        self._seq = 0
        self._last_status = {}
        self._last_status_ts = 0.0
        # 持久 TCP 长连接遥测流状态（解决 0.45s 短连接漏收 0.55s 周期 BatteryStatus 导致充电监测闪烁的问题）
        self._stream_lock = threading.Lock()
        self._stream_stop = threading.Event()
        self._stream_thread = None
        self._stream_basic = {}
        self._stream_basic_ts = 0.0
        self._stream_battery = {}
        self._stream_battery_list = []
        self._stream_battery_ts = 0.0
        self._stream_motion = {}
        self._stream_errors = []
        self._stream_connected = False

    def start_stream(self):
        """启动后台持久 TCP 长连接遥测线程，持续无损接收 AOS 1.8Hz BasicStatus + BatteryStatus。"""
        with self._stream_lock:
            if self._stream_thread is not None and self._stream_thread.is_alive():
                return
            self._stream_stop.clear()
            self._stream_thread = threading.Thread(
                target=self._stream_loop, name="aos_basic_stream", daemon=True
            )
            self._stream_thread.start()

    def stop_stream(self):
        self._stream_stop.set()

    def _build_status_dict(self, basic, battery, battery_list, motion, errors, ts_now=None):
        ctrl_mode = int(basic.get("ControlUsageMode", -1))
        charge_state = int(basic.get("Charge", -1))
        motion_state = int(basic.get("MotionState", -1))
        gait = int(basic.get("Gait", 0))
        bat_l = battery.get("BatteryLevelLeft")
        bat_r = battery.get("BatteryLevelRight")
        chg_l = bool(battery.get("chargeLeft", False))
        chg_r = bool(battery.get("chargeRight", False))
        chg_list = any(bool(item.get("charge", False)) for item in (battery_list or []) if isinstance(item, dict))
        is_charging = (charge_state == 2) or chg_l or chg_r or chg_list
        on_dock = (charge_state in (2, 5)) or is_charging
        return {
            "ok": True,
            "online": True,
            "ts": round(ts_now if ts_now is not None else time.time(), 3),
            "control_mode": ctrl_mode,
            "control_mode_name": CONTROL_MODE_NAMES.get(ctrl_mode, f"模式({ctrl_mode})"),
            "is_nav_mode": (ctrl_mode == 1),
            "charge_state": charge_state,
            "charge_state_name": CHARGE_STATE_NAMES.get(charge_state, f"状态({charge_state})"),
            "on_dock": on_dock,
            "is_charging": is_charging,
            "motion_state": motion_state,
            "motion_state_name": MOTION_STATE_NAMES.get(motion_state, f"STATE({motion_state})"),
            "gait": gait,
            "gait_hex": hex(gait),
            "hes": int(basic.get("HES", 0)),
            "direction": int(basic.get("Direction", 0)),
            "battery_left": bat_l,
            "battery_right": bat_r,
            "voltage_left": battery.get("VoltageLeft"),
            "voltage_right": battery.get("VoltageRight"),
            "charge_left": chg_l,
            "charge_right": chg_r,
            "height": round(float(motion.get("Height", 0.0)), 3) if motion else None,
            "error_list": list(errors or []),
            "raw_basic": dict(basic),
        }

    def _stream_loop(self):
        while not self._stream_stop.is_set():
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.5)
                sock.connect((self.host, self.port))
                sock.settimeout(0.8)
                sock.sendall(_pack_frame(100, 100, {}, seq=self._next_seq()))
                time.sleep(0.05)
                sock.sendall(_pack_frame(1002, 2, {}, seq=self._next_seq()))
                last_hb = time.monotonic()
                buf = b""
                with self._stream_lock:
                    self._stream_connected = True
                while not self._stream_stop.is_set():
                    now_m = time.monotonic()
                    if now_m - last_hb >= 2.0:
                        sock.sendall(_pack_frame(100, 100, {}, seq=self._next_seq()))
                        last_hb = now_m
                    try:
                        chunk = sock.recv(16384)
                    except socket.timeout:
                        # 超过 4 秒无任何 BasicStatus 推送则重连
                        with self._stream_lock:
                            age = time.time() - self._stream_basic_ts if self._stream_basic_ts > 0 else 0.0
                        if self._stream_basic_ts > 0 and age > 4.5:
                            break
                        continue
                    if not chunk:
                        break
                    buf += chunk
                    pkts, buf = _parse_frames(buf)
                    now_t = time.time()
                    for pkt in pkts:
                        pd = pkt.get("PatrolDevice") if isinstance(pkt, dict) else None
                        if not isinstance(pd, dict):
                            continue
                        t, c = pd.get("Type"), pd.get("Command")
                        it = pd.get("Items") or {}
                        with self._stream_lock:
                            if t == 1002 and c == 6 and isinstance(it.get("BasicStatus"), dict):
                                self._stream_basic = dict(it["BasicStatus"])
                                self._stream_basic_ts = now_t
                            elif t == 1002 and c == 5:
                                if isinstance(it.get("BatteryStatus"), dict):
                                    self._stream_battery = dict(it["BatteryStatus"])
                                    self._stream_battery_ts = now_t
                                if isinstance(it.get("BatteryList"), list):
                                    self._stream_battery_list = list(it["BatteryList"])
                            elif t == 1002 and c == 4 and isinstance(it.get("MotionStatus"), dict):
                                self._stream_motion = dict(it["MotionStatus"])
                            elif t == 1002 and c == 3 and isinstance(it.get("ErrorList"), list):
                                self._stream_errors = list(it["ErrorList"])
                            if self._stream_basic:
                                bat = self._stream_battery if (now_t - self._stream_battery_ts) <= 8.0 else {}
                                blist = self._stream_battery_list if (now_t - self._stream_battery_ts) <= 8.0 else []
                                st = self._build_status_dict(
                                    self._stream_basic, bat, blist, self._stream_motion, self._stream_errors, ts_now=now_t
                                )
                                self._last_status = st
                                self._last_status_ts = now_t
            except Exception:
                pass
            finally:
                with self._stream_lock:
                    self._stream_connected = False
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass
            if not self._stream_stop.is_set():
                time.sleep(0.8)

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def send_command(self, type_id: int, command_id: int, items: dict, timeout: float = None):
        """发送单条 TCP JSON 控制指令并等待应答。"""
        to = self.timeout if timeout is None else float(timeout)
        with self._lock:
            seq = self._next_seq()
            frame = _pack_frame(type_id, command_id, items, seq=seq)
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(to)
            try:
                sock.connect((self.host, self.port))
                sock.sendall(frame)
                buf = b""
                t0 = time.monotonic()
                while time.monotonic() - t0 < to:
                    try:
                        chunk = sock.recv(8192)
                    except socket.timeout:
                        break
                    if not chunk:
                        break
                    buf += chunk
                    pkts, buf = _parse_frames(buf)
                    for pkt in pkts:
                        pd = pkt.get("PatrolDevice") if isinstance(pkt, dict) else None
                        if isinstance(pd, dict) and pd.get("Type") == type_id and pd.get("Command") == command_id:
                            it = pd.get("Items") or {}
                            ec = it.get("ErrorCode", 0)
                            return {
                                "ok": (ec == 0),
                                "error_code": ec,
                                "items": it,
                                "raw": pkt,
                            }
                return {"ok": False, "error": f"AOS {self.host}:{self.port} 指令 ({type_id},{command_id}) 应答超时"}
            except Exception as exc:
                return {"ok": False, "error": f"连接 AOS {self.host}:{self.port} 失败: {exc}"}
            finally:
                try:
                    sock.close()
                except Exception:
                    pass

    def get_status(self, collect_sec: float = 1.15, use_cache_sec: float = 0.0):
        """优先读取持久长连接无损遥测流；若未建流则短连接采集 BasicStatus + BatteryStatus（覆盖 0.55s 推送周期）。"""
        now = time.time()
        with self._stream_lock:
            if self._stream_connected and self._last_status and (now - self._last_status_ts) <= 3.0:
                res = dict(self._last_status)
                res["stream_age_sec"] = round(now - self._last_status_ts, 3)
                return res

        if use_cache_sec > 0 and self._last_status and (now - self._last_status_ts) <= use_cache_sec:
            return dict(self._last_status)

        eff_collect = max(float(collect_sec), 1.15)
        with self._lock:
            seq1 = self._next_seq()
            seq2 = self._next_seq()
            f_hb = _pack_frame(100, 100, {}, seq=seq1)
            f_info = _pack_frame(1002, 2, {}, seq=seq2)
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(min(1.5, self.timeout))
            basic = {}
            battery = {}
            battery_list = []
            motion = {}
            errors = []
            try:
                sock.connect((self.host, self.port))
                sock.sendall(f_hb)
                time.sleep(0.05)
                sock.sendall(f_info)
                buf = b""
                t0 = time.monotonic()
                sock.settimeout(0.45)
                while time.monotonic() - t0 < eff_collect:
                    try:
                        chunk = sock.recv(16384)
                    except socket.timeout:
                        if basic and battery:
                            break
                        continue
                    if not chunk:
                        break
                    buf += chunk
                    pkts, buf = _parse_frames(buf)
                    for pkt in pkts:
                        pd = pkt.get("PatrolDevice") if isinstance(pkt, dict) else None
                        if not isinstance(pd, dict):
                            continue
                        t, c = pd.get("Type"), pd.get("Command")
                        it = pd.get("Items") or {}
                        if t == 1002 and c == 6 and isinstance(it.get("BasicStatus"), dict):
                            basic = it["BasicStatus"]
                        elif t == 1002 and c == 5:
                            if isinstance(it.get("BatteryStatus"), dict):
                                battery = it["BatteryStatus"]
                            if isinstance(it.get("BatteryList"), list):
                                battery_list = it["BatteryList"]
                        elif t == 1002 and c == 4 and isinstance(it.get("MotionStatus"), dict):
                            motion = it["MotionStatus"]
                        elif t == 1002 and c == 3 and isinstance(it.get("ErrorList"), list):
                            errors = it["ErrorList"]
                    if basic and battery:
                        break
            except Exception as exc:
                return {"ok": False, "online": False, "error": f"读取 AOS 状态失败: {exc}"}
            finally:
                try:
                    sock.close()
                except Exception:
                    pass

            if not basic:
                return {"ok": False, "online": False, "error": "未收到 AOS BasicStatus 遥测"}

            res = self._build_status_dict(basic, battery, battery_list, motion, errors)
            self._last_status = res
            self._last_status_ts = time.time()
            return dict(res)

    def set_control_mode(self, mode: int = 1):
        """切换控制模式：0=常规遥控模式, 1=导航模式, 2=辅助避障模式。"""
        return self.send_command(1101, 5, {"Mode": int(mode)})

    def send_charge(self, cmd: int):
        """原厂自主充电服务代理：1=开始对准进桩充电, 0=退桩站立退出充电, 2=取消/复位异常。"""
        return self.send_command(2, 24, {"Charge": int(cmd)}, timeout=3.5)

    def send_motion(self, motion_param: int):
        """原厂运动状态指令：1=站立(STAND), 4=趴下(LIE_DOWN), 17=RL 控制。"""
        return self.send_command(2, 22, {"MotionParam": int(motion_param)}, timeout=3.5)

    def send_gait(self, gait_code: int):
        return self.send_command(2, 23, {"Gait": int(gait_code)}, timeout=3.0)

    def set_direction(self, direction: int):
        """原厂车头/车尾方向切换：0=正向, 1=反向。"""
        return self.send_command(1101, 4, {"Direction": int(direction)}, timeout=3.0)


if __name__ == "__main__":
    import sys
    cli = M20BasicClient()
    arg = sys.argv[1] if len(sys.argv) > 1 else "status"
    if arg == "status":
        print(json.dumps(cli.get_status(), ensure_ascii=False, indent=2))
    elif arg == "nav":
        print(json.dumps(cli.set_control_mode(1), ensure_ascii=False))
    elif arg == "manual":
        print(json.dumps(cli.set_control_mode(0), ensure_ascii=False))
    elif arg == "charge":
        print(json.dumps(cli.send_charge(1), ensure_ascii=False))
    elif arg == "undock":
        print(json.dumps(cli.send_charge(0), ensure_ascii=False))
    elif arg == "cancel_charge":
        print(json.dumps(cli.send_charge(2), ensure_ascii=False))
    elif arg == "stand":
        print(json.dumps(cli.send_motion(1), ensure_ascii=False))
    elif arg == "rl":
        print(json.dumps(cli.send_motion(17), ensure_ascii=False))
    elif arg == "lie":
        print(json.dumps(cli.send_motion(4), ensure_ascii=False))
    else:
        print("Usage: m20_basic_client.py [status|nav|manual|charge|undock|cancel_charge|stand|rl|lie]")
