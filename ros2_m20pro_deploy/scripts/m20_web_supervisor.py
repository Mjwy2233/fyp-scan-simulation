#!/usr/bin/env python3
"""
山猫 M20 Pro 机载总控网页服务 (GOS 10.21.31.104:8090)
提供免命令行的双模式一键切换界面：
  - 模式 1：录制地图（自动停止我方导航、恢复原厂行动模式 + 启动 Super-LIO 建图与存图校验）
  - 模式 2：实机预览、规划与执行（自动停 NOS 原厂规划 + 启动定位/Mode 3 实车导航 + 内嵌 :8088 控制台）
"""

import json
import os
import re
import subprocess
import threading
import time
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

_SCRIPT_DIR = Path(__file__).resolve().parent
_DEFAULT_REPO = _SCRIPT_DIR.parent if _SCRIPT_DIR.name == "scripts" else (_SCRIPT_DIR / "SCAN-Planner-Ros2")
GOS_REPO = Path(os.environ.get("M20_GOS_REPO", str(_DEFAULT_REPO)))
GOS_WS = Path(os.environ.get("M20_GOS_WS", str(GOS_REPO.parent)))
GOS_DATA = GOS_WS / "data"
GOS_MAPS = GOS_DATA / "maps"
GOS_LOGS = GOS_DATA / "logs"
NOS_HOST = os.environ.get("M20_NOS_HOST", "10.21.31.106")
NOS_USER = os.environ.get("M20_NOS_USER", "user")
DEFAULT_PASS = "'"
PORT = int(os.environ.get("M20_SUPERVISOR_PORT", "8090"))

ASKPASS_PATH = Path("/tmp/m20_nos_askpass.sh")


def ensure_askpass():
    if not ASKPASS_PATH.exists():
        ASKPASS_PATH.write_text("#!/bin/sh\nprintf \"%s\\n\" \"'\"\n", encoding="utf-8")
        ASKPASS_PATH.chmod(0o700)


def run_cmd(cmd, timeout=120, env=None):
    merged_env = os.environ.copy()
    if env:
        merged_env.update(env)
    proc = subprocess.run(
        cmd,
        cwd=str(GOS_REPO),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
        env=merged_env,
    )
    return proc.returncode, proc.stdout


def run_gos(args, timeout=120):
    # user 已加入 docker 组，直接执行 m20_gos.sh；若不可用自动回退 sudo -S
    rc, _ = run_cmd(["docker", "info"], timeout=5)
    if rc == 0:
        return run_cmd(["./scripts/m20_gos.sh"] + list(args), timeout=timeout)
    cmd_str = " ".join(subprocess.list2cmdline([a]) if " " in a else a for a in args)
    return run_cmd(
        ["bash", "-c", f"printf \"'\\n\" | sudo -S ./scripts/m20_gos.sh {cmd_str}"],
        timeout=timeout,
    )


def run_nos(remote_cmd, timeout=20):
    ensure_askpass()
    env = {
        "SSH_ASKPASS": str(ASKPASS_PATH),
        "SSH_ASKPASS_REQUIRE": "force",
        "DISPLAY": "1",
    }
    return run_cmd(
        [
            "ssh",
            "-o", "StrictHostKeyChecking=accept-new",
            "-o", "ConnectTimeout=5",
            f"{NOS_USER}@{NOS_HOST}",
            remote_cmd,
        ],
        timeout=timeout,
        env=env,
    )


def nos_planner_status():
    rc, out = run_nos("systemctl is-active planner.service 2>&1 || true", timeout=8)
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    state = lines[-1] if lines else "unknown"
    if state in ("active", "inactive", "dead", "activating", "deactivating", "failed"):
        return state
    return f"unknown ({state[:40]})"


def nos_planner_set(action):
    assert action in ("start", "stop")
    rc, out = run_nos(
        f"printf \"'\\n\" | sudo -S systemctl {action} planner.service && (systemctl is-active planner.service || true)",
        timeout=15,
    )
    return rc, out


def check_editor_ready():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/api/state", timeout=1.5) as resp:
            return resp.status == 200
    except Exception:
        return False


def fetch_fire_mission_status():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/api/fire/status", timeout=1.0) as resp:
            if resp.status == 200:
                data = json.loads(resp.read().decode("utf-8"))
                return data.get("fire_mission") or {}
    except Exception:
        pass
    return {"state": "IDLE", "active": False, "alarm_flashing": False}


def _get_aos_basic_client():
    import sys
    scripts_dir = str(REPO_DIR / "src" / "planner" / "plan_manage" / "scripts")
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    from m20_basic_client import M20BasicClient
    return M20BasicClient()


_HUB_AOS_CLIENT = None
_HUB_AOS_CACHE = {"data": {"ok": False, "online": False}, "ts": 0.0}


def fetch_aos_status_cached(max_age=2.0):
    global _HUB_AOS_CLIENT
    now = time.time()
    if now - _HUB_AOS_CACHE["ts"] < max_age:
        return dict(_HUB_AOS_CACHE["data"])
    try:
        if _HUB_AOS_CLIENT is None:
            _HUB_AOS_CLIENT = _get_aos_basic_client()
            _HUB_AOS_CLIENT.start_stream()
        st = _HUB_AOS_CLIENT.get_status(collect_sec=1.15)
        if st.get("ok"):
            _HUB_AOS_CACHE["data"] = st
            _HUB_AOS_CACHE["ts"] = now
            return dict(st)
    except Exception:
        pass
    return dict(_HUB_AOS_CACHE["data"])


def fetch_charge_mission_status():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/api/charge/status", timeout=1.0) as resp:
            if resp.status == 200:
                data = json.loads(resp.read().decode("utf-8"))
                return data.get("charge_mission") or {}
    except Exception:
        pass
    return {"state": "IDLE", "active": False, "aos": fetch_aos_status_cached(2.5)}


def proxy_editor_post(endpoint, body=None):
    raw = json.dumps(body or {}, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        f"http://127.0.0.1:8088{endpoint}",
        data=raw,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=8.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        try:
            return exc.code, json.loads(exc.read().decode("utf-8"))
        except Exception:
            return exc.code, {"ok": False, "error": str(exc)}
    except Exception as exc:
        return 502, {"ok": False, "error": f"导航网页 :8088 未就绪: {exc}"}


def get_container_procs():
    rc, out = run_cmd(
        [
            "docker", "exec", "scan_planner_m20pro", "bash", "-c",
            "ps -eo comm=,args= | grep -E 'super_lio_node|relocation_node|scan_planner_node|twist_to_nav_cmd_bridge|map_route_editor|m20_imu_relay|ros2 bag|step1_navigation\\.launch\\.py' | grep -v grep || true",
        ],
        timeout=6,
    )
    if rc != 0:
        return []
    return [l.strip() for l in out.splitlines() if l.strip()]


def tail_log(filename, max_lines=35):
    p = GOS_LOGS / filename
    if not p.is_file():
        return ""
    try:
        text = p.read_text(encoding="utf-8", errors="replace")
    except Exception:
        return ""
    lines = [l for l in text.splitlines() if "ddsi_udp_conn_write" not in l]
    return "\n".join(lines[-max_lines:])


def list_maps():
    GOS_MAPS.mkdir(parents=True, exist_ok=True)
    items = []
    for f in sorted(GOS_MAPS.glob("*.pcd"), key=lambda x: x.stat().st_mtime, reverse=True):
        st = f.stat()
        items.append({
            "name": f.name,
            "stem": f.stem,
            "size_mb": round(st.st_size / (1024 * 1024), 2),
            "mtime": int(st.st_mtime),
        })
    return items


class HubState:
    def __init__(self):
        self.lock = threading.Lock()
        self.busy = False
        self.busy_msg = ""
        self.last_action = ""
        self.last_output = ""
        self.last_ok = True
        self.active_mode_hint = "idle"  # idle | mapping | nav_live | nav_dryrun
        self.nos_cache = {"state": "unknown", "ts": 0.0}

    def get_nos_state(self, force=False):
        now = time.time()
        if not force and (now - self.nos_cache["ts"] < 5.0):
            return self.nos_cache["state"]
        st = nos_planner_status()
        self.nos_cache = {"state": st, "ts": now}
        return st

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
                self.get_nos_state(force=True)

        threading.Thread(target=runner, daemon=True).start()
        return True, "started"

    def snapshot(self):
        procs = get_container_procs()
        joined = "\n".join(procs)
        has_map = "super_lio_node" in joined
        has_nav = "scan_planner_node" in joined or "relocation_node" in joined
        has_live = has_nav and ("bridge_dryrun:=false" in joined or self.active_mode_hint == "nav_live")
        if has_map:
            mode = "mapping"
        elif has_nav:
            mode = "nav_live" if has_live else "nav_dryrun"
        else:
            mode = "idle"

        step0_log = tail_log("step0_mapping.log", 40)
        map_init_done = "Map init done" in step0_log
        active_map = ""
        am_file = GOS_LOGS / ".active_map_name"
        if am_file.is_file():
            active_map = am_file.read_text(encoding="utf-8", errors="ignore").strip()

        with self.lock:
            busy = self.busy
            busy_msg = self.busy_msg
            last_action = self.last_action
            last_output = self.last_output
            last_ok = self.last_ok

        return {
            "ok": True,
            "mode": mode,
            "busy": busy,
            "busy_msg": busy_msg,
            "last_action": last_action,
            "last_ok": last_ok,
            "last_output": last_output[-3000:],
            "nos_planner": self.get_nos_state(),
            "editor_ready": check_editor_ready(),
            "map_init_done": map_init_done,
            "active_map": active_map or "lab_clean",
            "maps": list_maps(),
            "active_procs": procs,
            "step0_log": step0_log,
            "step1_log": tail_log("step1_nav.log", 35),
            "fire_mission": fetch_fire_mission_status(),
            "charge_mission": fetch_charge_mission_status(),
        }


HUB = HubState()

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>山猫 M20 Pro 一体化控制中心</title>
<style>
  :root {
    --bg: #f4f7fb; --card: #ffffff; --border: #dde5f0; --text: #152238; --muted: #5a6b84;
    --primary: #1a66ff; --green: #0f9d58; --amber: #e67e22; --red: #d93025;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: "Segoe UI","PingFang SC","Microsoft YaHei",sans-serif; background: var(--bg); color: var(--text); }
  .topbar {
    position: sticky; top: 0; z-index: 50;
    display: flex; align-items: center; justify-content: space-between; gap: 12px; flex-wrap: wrap;
    background: #0f1b2d; color: #fff; padding: 10px 18px; box-shadow: 0 2px 10px rgba(0,0,0,.18);
  }
  .brand { display: flex; align-items: center; gap: 10px; font-weight: 700; font-size: 16px; }
  .brand .dot { width: 10px; height: 10px; border-radius: 50%; background: #22c55e; box-shadow: 0 0 8px #22c55e; }
  .badges { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; background: rgba(255,255,255,.12); }
  .badge.green { background: rgba(34,197,94,.22); color: #86efac; }
  .badge.blue { background: rgba(59,130,246,.28); color: #93c5fd; }
  .badge.amber { background: rgba(245,158,11,.25); color: #fde68a; }
  .badge.red { background: rgba(239,68,68,.28); color: #fca5a5; }
  .btn {
    border: none; border-radius: 8px; padding: 8px 14px; font-size: 13px; font-weight: 600;
    cursor: pointer; transition: .15s; display: inline-flex; align-items: center; gap: 6px;
  }
  .btn:disabled { opacity: .5; cursor: not-allowed; }
  .btn-primary { background: var(--primary); color: #fff; }
  .btn-primary:hover:not(:disabled) { background: #1452cc; }
  .btn-green { background: var(--green); color: #fff; }
  .btn-green:hover:not(:disabled) { background: #0b7d45; }
  .btn-amber { background: var(--amber); color: #fff; }
  .btn-amber:hover:not(:disabled) { background: #c56817; }
  .btn-red { background: var(--red); color: #fff; }
  .btn-red:hover:not(:disabled) { background: #b2251c; }
  .btn-ghost { background: #eef3fa; color: var(--text); }
  .btn-ghost:hover:not(:disabled) { background: #e1eaf6; }

  .tabs { display: flex; gap: 10px; padding: 12px 18px 0; }
  .tab {
    padding: 10px 20px; border-radius: 10px 10px 0 0; font-weight: 700; font-size: 14px;
    background: #e3ebf6; color: var(--muted); cursor: pointer; border: 1px solid transparent;
  }
  .tab.active { background: var(--card); color: var(--primary); border-color: var(--border); border-bottom-color: var(--card); }

  .container { padding: 0 18px 18px; }
  .panel {
    background: var(--card); border: 1px solid var(--border); border-radius: 0 12px 12px 12px;
    padding: 16px; box-shadow: 0 2px 8px rgba(15,27,45,.05); display: none;
  }
  .panel.active { display: block; }
  .row { display: flex; align-items: center; gap: 12px; flex-wrap: wrap; margin-bottom: 12px; }
  label { font-size: 13px; color: var(--muted); font-weight: 600; }
  input[type=text], select {
    padding: 7px 10px; border: 1px solid var(--border); border-radius: 7px; font-size: 13px; color: var(--text); background: #fff;
  }
  .banner {
    padding: 10px 14px; border-radius: 9px; font-size: 13px; margin-bottom: 12px;
    background: #eef5ff; border: 1px solid #c9dfff; color: #19458f;
  }
  .banner.ok { background: #eafaf1; border-color: #b7ebd0; color: #0e6b3b; }
  .banner.warn { background: #fff7e6; border-color: #ffe0a3; color: #8a5200; }
  .banner.err { background: #fdecec; border-color: #f8c2c2; color: #9c1b1b; }
  .grid2 { display: grid; grid-template-columns: 1.4fr 1fr; gap: 14px; }
  @media (max-width: 960px) { .grid2 { grid-template-columns: 1fr; } }
  .subcard { border: 1px solid var(--border); border-radius: 10px; padding: 12px; background: #fafcff; }
  .subcard h4 { margin: 0 0 8px; font-size: 13px; color: var(--muted); }
  pre.logbox {
    margin: 0; background: #0f172a; color: #e2e8f0; border-radius: 8px; padding: 10px;
    font-size: 12px; line-height: 1.45; max-height: 290px; overflow: auto; white-space: pre-wrap; word-break: break-all;
  }
  table.maptbl { width: 100%; border-collapse: collapse; font-size: 12px; }
  table.maptbl th, table.maptbl td { text-align: left; padding: 6px 8px; border-bottom: 1px solid var(--border); }
  .iframe-wrap {
    margin-top: 10px; border: 1px solid var(--border); border-radius: 10px; overflow: hidden;
    height: calc(100vh - 235px); min-height: 600px; background: #fff; position: relative;
  }
  .iframe-wrap iframe { width: 100%; height: 100%; border: none; display: block; }
  .iframe-placeholder {
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    height: 100%; color: var(--muted); gap: 10px; font-size: 14px;
  }
  /* 🔥 火源发现红色闪烁报警模式 */
  @keyframes fireAlarmBg {
    0%, 100% { background-color: #7f1d1d; box-shadow: inset 0 0 36px rgba(239,68,68,0.95); }
    50%      { background-color: #ef4444; box-shadow: inset 0 0 60px rgba(127,29,29,0.95); }
  }
  @keyframes fireAlarmTopbar {
    0%, 100% { background: #991b1b; border-bottom: 3px solid #fde047; }
    50%      { background: #dc2626; border-bottom: 3px solid #ffffff; }
  }
  @keyframes fireBannerPulse {
    0%, 100% { background: #b91c1c; border-color: #fef08a; }
    50%      { background: #ef4444; border-color: #ffffff; }
  }
  body.fire-alarm {
    animation: fireAlarmBg 0.85s ease-in-out infinite;
  }
  body.fire-alarm .topbar {
    animation: fireAlarmTopbar 0.85s ease-in-out infinite;
  }
  body.fire-alarm .panel {
    border: 3px solid #ef4444;
    box-shadow: 0 0 24px rgba(239,68,68,0.65);
  }
  #fireAlarmBanner {
    display: none;
    margin: 10px 18px 0;
    padding: 12px 16px;
    border-radius: 12px;
    border: 2px solid #fef08a;
    color: #ffffff;
    font-weight: 700;
    font-size: 14px;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    flex-wrap: wrap;
    box-shadow: 0 6px 24px rgba(220,38,38,0.55);
    animation: fireBannerPulse 0.85s ease-in-out infinite;
  }
  body.fire-alarm #fireAlarmBanner { display: flex; }
</style>
</head>
<body>
  <div class="topbar">
    <div class="brand">
      <span class="dot"></span>
      <span>山猫 M20 Pro 一体化控制中心</span>
    </div>
    <div class="badges">
      <span class="badge blue" id="bdMode">模式: 检测中...</span>
      <span class="badge" id="bdNos">NOS 原厂规划: --</span>
      <span class="badge" id="bdEditor">导航网页 :8088: --</span>
      <span class="badge" id="bdChassisMode">底盘模式: --</span>
      <span class="badge green" id="bdBattery">🔋 --</span>
      <span class="badge amber" id="bdBusy" style="display:none;">处理中...</span>
    </div>
    <div style="display:flex;gap:8px;flex-wrap:wrap;">
      <button class="btn btn-primary" style="padding:7px 11px;font-size:12px;" onclick="hubSwitchNavMode()">🧭 切导航模式</button>
      <button class="btn btn-green" style="padding:7px 11px;font-size:12px;" onclick="hubAutoCharge()">⚡ 一键回充</button>
      <button class="btn btn-ghost" onclick="runDiag('sensor')">传感器体检</button>
      <button class="btn btn-ghost" onclick="runDiag('chassis')">底盘状态体检</button>
      <button class="btn btn-red" onclick="stopAll()">⏹ 停止任务并恢复原厂</button>
    </div>
  </div>

  <div id="fireAlarmBanner">
    <div style="display:flex;align-items:center;gap:10px;flex-wrap:wrap;">
      <span style="font-size:22px;">🔥</span>
      <div>
        <div id="fireAlarmTitle" style="font-size:16px;">紧急火警！检测到火源</div>
        <div id="fireAlarmDesc" style="font-size:12.5px;font-weight:500;opacity:0.95;">正在避障前往火源前 1.8m 灭火点...</div>
      </div>
    </div>
    <div style="display:flex;gap:8px;flex-wrap:wrap;">
      <button class="btn" style="background:#fde047;color:#7f1d1d;" onclick="hubFireReturn()">🔄 屁股变头返航充电(解除火警)</button>
      <button class="btn" style="background:#ffffff;color:#991b1b;" onclick="hubFireClear()">解除火警</button>
    </div>
  </div>

  <div class="tabs">
    <div class="tab active" id="tab1" onclick="switchTab(1)">① 录制地图（原厂行动 + 建图）</div>
    <div class="tab" id="tab2" onclick="switchTab(2)">② 实机预览、规划与执行（Mode 3 实车）</div>
  </div>

  <div class="container">
    <div id="globalNotice" class="banner" style="display:none;margin-top:10px;"></div>

    <!-- 模式 1：录制地图 -->
    <div class="panel active" id="panel1">
      <div class="banner" id="mapInitBanner">
        操作流程：先用遥控器让狗保持<b>站立（普通遥控模式）</b> → 点<b>开始录制地图</b> → 等上方提示 <b>Map init done</b> 后遥控慢走建图 → 走完停稳点<b>结束建图并保存</b>。（同名地图会自动覆盖）
      </div>
      <div class="row">
        <label>地图名称：</label>
        <input type="text" id="mapNameInput" value="lab_clean" style="width:180px;" />
        <label>录包档位：</label>
        <select id="bagModeSel">
          <option value="lite" selected>lite（默认，仅录 IMU+里程计）</option>
          <option value="off">off（不录包，最省空间）</option>
          <option value="raw">raw（加录原始点云，排查用）</option>
        </select>
        <button class="btn btn-green" id="btnMapStart" onclick="startMapping()">▶ 切换原厂模式并开始建图</button>
        <button class="btn btn-amber" id="btnMapStop" onclick="stopMapping()">■ 结束建图并保存校验</button>
      </div>
      <div class="grid2">
        <div class="subcard">
          <h4>建图实时日志（step0_mapping.log）</h4>
          <pre class="logbox" id="step0Log">（尚未启动建图）</pre>
        </div>
        <div class="subcard">
          <h4>GOS 已存先验地图（/ws/data/maps）</h4>
          <table class="maptbl">
            <thead><tr><th>地图文件</th><th>大小</th><th>快捷操作</th></tr></thead>
            <tbody id="mapListBody"><tr><td colspan="3">加载中...</td></tr></tbody>
          </table>
        </div>
      </div>
    </div>

    <!-- 模式 2：实机导航 -->
    <div class="panel" id="panel2">
      <div class="row">
        <label>先验地图：</label>
        <select id="navMapSel" style="min-width:200px;"></select>
        <label>步态：</label>
        <select id="navGaitSel">
          <option value="stair" selected>楼梯模式（agile_stair 0x3003，默认）</option>
          <option value="basic">普通模式（standard_basic 0x1001）</option>
          <option value="flat">敏捷平地（agile_flat 0x3002）</option>
        </select>
        <label>下发模式：</label>
        <select id="navLiveSel">
          <option value="true" selected>实车闭环（nav-live，自动停原厂规划）</option>
          <option value="false">空跑预览（nav-dryrun，不动车）</option>
        </select>
        <button class="btn btn-primary" id="btnNavStart" onclick="startNav()">🚀 切换定位与实车导航模式</button>
        <button class="btn btn-ghost" onclick="reloadNavIframe()">🔄 刷新下方地图控制台</button>
        <button class="btn btn-ghost" onclick="openNavNewTab()">↗ 新标签页全屏打开</button>
      </div>
      <div class="banner warn" style="margin-bottom:8px;padding:7px 12px;font-size:12px;">
        实车执行前请确认：遥控器已切至 <b>导航模式 + RL(17)</b>，且现场专人手握<b>实体急停</b>。下方界面默认开启 <b>机身切片 (0.40~0.60m)</b>，直接选点 → 一键联通 → 开始执行即可。
      </div>
      <div class="iframe-wrap" id="navFrameWrap">
        <div class="iframe-placeholder" id="navPlaceholder">
          <div>尚未启动模式 2 导航控制台（端口 :8088）</div>
          <div>选择地图后点击上方 <b>「🚀 切换定位与实车导航模式」</b>，启动后将自动在此展示规划与执行界面。</div>
        </div>
        <iframe id="navIframe" style="display:none;"></iframe>
      </div>
    </div>
  </div>

<script>
let currentTab = 1;
let iframeLoaded = false;
let lastEditorReady = false;
let lastMapsKey = "";

function navBaseUrl() {
  return `http://${window.location.hostname}:8088`;
}

function switchTab(n) {
  currentTab = n;
  document.getElementById("tab1").classList.toggle("active", n === 1);
  document.getElementById("tab2").classList.toggle("active", n === 2);
  document.getElementById("panel1").classList.toggle("active", n === 1);
  document.getElementById("panel2").classList.toggle("active", n === 2);
  if (n === 2 && lastEditorReady && !iframeLoaded) {
    reloadNavIframe();
  }
}

function reloadNavIframe() {
  const f = document.getElementById("navIframe");
  const ph = document.getElementById("navPlaceholder");
  f.src = navBaseUrl() + "/?_t=" + Date.now();
  f.style.display = "block";
  ph.style.display = "none";
  iframeLoaded = true;
}

function openNavNewTab() {
  window.open(navBaseUrl(), "_blank");
}

function showNotice(msg, kind="") {
  const el = document.getElementById("globalNotice");
  el.textContent = msg;
  el.className = "banner" + (kind ? " " + kind : "");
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

async function startMapping() {
  const mapName = document.getElementById("mapNameInput").value.trim() || "lab_clean";
  const bagMode = document.getElementById("bagModeSel").value;
  showNotice(`正在切换到模式 1（恢复原厂行动模式 + 启动建图 ${mapName}）...`, "warn");
  const res = await postJson("/api/hub/mode1/start", {map_name: mapName, bag_mode: bagMode});
  if (!res.ok) showNotice(res.error || "启动失败", "err");
}

async function stopMapping() {
  const mapName = document.getElementById("mapNameInput").value.trim();
  showNotice("正在优雅停止建图、合并分片并校验地图（约 5–15 秒）...", "warn");
  const res = await postJson("/api/hub/mode1/stop", {map_name: mapName});
  if (!res.ok) showNotice(res.error || "停止失败", "err");
}

async function startNav() {
  const pcd = document.getElementById("navMapSel").value;
  const gait = document.getElementById("navGaitSel").value;
  const live = document.getElementById("navLiveSel").value === "true";
  if (!pcd) { showNotice("请先选择一张地图！", "err"); return; }
  iframeLoaded = false;
  showNotice(`正在切换到模式 2（${live ? "停原厂规划 + 实车导航" : "空跑预览"}，地图 ${pcd}）...`, "warn");
  const res = await postJson("/api/hub/mode2/start", {pcd, gait, live});
  if (!res.ok) showNotice(res.error || "启动失败", "err");
}

async function stopAll() {
  showNotice("正在安全停机并恢复 NOS 原厂规划服务...", "warn");
  const res = await postJson("/api/hub/stop_all", {});
  iframeLoaded = false;
  if (!res.ok) showNotice(res.error || "操作失败", "err");
}

async function runDiag(kind) {
  showNotice(`正在运行 ${kind === "sensor" ? "S1 传感器体检 (5s)" : "底盘控制状态体检 (5s)"}...`, "warn");
  const res = await postJson("/api/hub/diag", {kind});
  if (!res.ok) showNotice(res.error || "体检启动失败", "err");
}

function quickUseMap(name) {
  document.getElementById("navMapSel").value = name;
  switchTab(2);
}

async function hubFireReturn() {
  showNotice("正在执行 M20 头尾切换并按原路返航 (WP4→WP1)...", "warn");
  const res = await postJson("/api/hub/fire/return", {});
  showNotice(res.ok ? `🔄 已触发返航：${res.flip_note || "返航路径已下发"}` : (`返航失败：${res.error || "未知"}`), res.ok ? "ok" : "err");
}

async function hubFireClear() {
  const res = await postJson("/api/hub/fire/clear", {});
  if (res.ok) showNotice("火警报警已解除", "ok");
}

async function hubSwitchNavMode() {
  showNotice("正在自动切换底盘至【导航模式】...", "info");
  const res = await postJson("/api/hub/nav_mode", { mode: 1 });
  showNotice(res.ok ? "✅ 已自动切入【导航模式】，无需手动改遥控器！" : ("❌ 切导航模式失败：" + (res.error || "")), res.ok ? "ok" : "err");
  pollStatus();
}

async function hubAutoCharge() {
  showNotice("正在启动一键自动回充...", "info");
  const res = await postJson("/api/hub/charge/start", { direct: false });
  showNotice(res.ok ? "⚡ 已启动一键自动回充（返回充电桩并调用原厂对准进桩）！" : ("❌ 一键回充失败：" + (res.error || "")), res.ok ? "ok" : "err");
  pollStatus();
}

let prevBusy = false;
async function pollStatus() {
  try {
    const r = await fetch("/api/hub/status");
    const d = await r.json();
    if (!d.ok) return;

    const modeMap = {
      idle: ["模式: 待机", "badge"],
      mapping: ["模式 1: 建图中", "badge green"],
      nav_live: ["模式 2: 实车导航 (LIVE)", "badge blue"],
      nav_dryrun: ["模式 2: 空跑预览 (DRYRUN)", "badge amber"],
    };
    const [mTxt, mCls] = modeMap[d.mode] || ["模式: 未知", "badge"];
    const bdMode = document.getElementById("bdMode");
    bdMode.textContent = mTxt; bdMode.className = mCls;

    const bdNos = document.getElementById("bdNos");
    bdNos.textContent = "NOS 原厂规划: " + (d.nos_planner === "active" ? "运行中 (原厂)" : d.nos_planner === "inactive" ? "已停止 (我方接管)" : d.nos_planner);
    bdNos.className = "badge " + (d.nos_planner === "active" ? "green" : d.nos_planner === "inactive" ? "blue" : "amber");

    const bdEd = document.getElementById("bdEditor");
    bdEd.textContent = "导航网页 :8088: " + (d.editor_ready ? "在线" : "未启动");
    bdEd.className = "badge " + (d.editor_ready ? "green" : "");
    lastEditorReady = !!d.editor_ready;

    // 🔋 同步底盘控制模式（导航/常规）与左右电池电量
    const cm = d.charge_mission || {};
    const aos = cm.aos || {};
    const bdCh = document.getElementById("bdChassisMode");
    const bdBat = document.getElementById("bdBattery");
    if (bdCh) {
      if (aos.online) {
        bdCh.textContent = `底盘: ${aos.control_mode_name || "--"} · ${aos.charge_state_name || ""}`;
        bdCh.className = "badge " + (aos.is_nav_mode ? "blue" : "amber");
      } else {
        bdCh.textContent = "底盘模式: --";
        bdCh.className = "badge";
      }
    }
    if (bdBat) {
      if (aos.online && (aos.battery_left != null || aos.battery_right != null)) {
        const bolt = aos.is_charging ? "⚡" : "🔋";
        bdBat.textContent = `${bolt} ${aos.battery_left ?? "--"}% / ${aos.battery_right ?? "--"}%`;
        const minB = Math.min(aos.battery_left ?? 100, aos.battery_right ?? 100);
        bdBat.className = "badge " + (minB <= 20 ? "red" : "green");
      } else {
        bdBat.textContent = "🔋 --";
      }
    }

    // 🔥 同步火源红色闪烁报警状态
    const fm = d.fire_mission || {};
    const alarmOn = !!fm.alarm_flashing;
    document.body.classList.toggle("fire-alarm", alarmOn);
    if (alarmOn) {
      const fw = fm.fire_world;
      const coordStr = fw ? `火源 (${fw.x.toFixed(2)}, ${fw.y.toFixed(2)})` : "火源定位中";
      const retStr = (fm.return_waypoints && fm.return_waypoints.length)
        ? ` · 返航点数: ${fm.return_waypoints.length}`
        : "";
      const stTitles = {
        COARSE_LOCKING: `🛑 紧急火警！已急停静止 ≥2s 进行火源粗定位...`,
        APPROACHING_FIRE: `🔥 紧急火警！正按静止锁定坐标避障赴火 (${coordStr})`,
        REFOCUSING: `🔍 紧急火警！已停稳 2.5m 静止 ≥2s 进行火源精定位 (${coordStr})`,
        ARRIVED_FIRE: `🔥 已抵达火源前 ${(fm.standoff_m || 1.2).toFixed(1)}m 灭火位！等待灭火喷射 (${coordStr})`,
        EXTINGUISHED_WAIT_RETURN: `✅ 灭火已结束！请点击右侧按钮「屁股变头并按原路返航」`,
      };
      document.getElementById("fireAlarmTitle").textContent = stTitles[fm.state] || `🔥 紧急火警 (${fm.state})`;
      document.getElementById("fireAlarmDesc").textContent = (fm.message || "") + retStr;
    }

    const bdBusy = document.getElementById("bdBusy");
    bdBusy.style.display = d.busy ? "inline-block" : "none";
    bdBusy.textContent = "⏳ " + (d.busy_msg || "处理中...");
    for (const id of ["btnMapStart","btnMapStop","btnNavStart"]) {
      const b = document.getElementById(id);
      if (b) b.disabled = !!d.busy;
    }

    // 任务刚结束时弹出结果
    if (prevBusy && !d.busy && d.last_action) {
      if (d.last_ok && d.last_action.includes("结束建图")) {
        const savedPcd = `${d.active_map || "lab_clean"}.pcd`;
        const sel = document.getElementById("navMapSel");
        if (sel && Array.from(sel.options).some(o => o.value === savedPcd)) sel.value = savedPcd;
        showNotice(`✅ 建图已结束并保存完成（${savedPcd}）！下一步请切换到「② 实机预览、规划与执行」检查地图并规划路径。`, "ok");
      } else {
        const snippet = (d.last_output || "").split("\n").slice(-6).join(" | ");
        showNotice(`${d.last_ok ? "✅ 完成" : "❌ 异常"} [${d.last_action}]：${snippet}`, d.last_ok ? "ok" : "err");
      }
      if (d.last_ok && d.mode.startsWith("nav_") && d.editor_ready) {
        switchTab(2);
        reloadNavIframe();
      }
    }
    prevBusy = !!d.busy;

    const mapBanner = document.getElementById("mapInitBanner");
    if (mapBanner) {
      const savedPcd = `${d.active_map || "lab_clean"}.pcd`;
      if (d.busy && (d.busy_msg || "").includes("结束建图")) {
        mapBanner.className = "banner warn";
        mapBanner.innerHTML = `⏳ 正在结束建图并合并校验 <b>${savedPcd}</b>，请稍候（约 5–15 秒）...`;
      } else if (d.mode === "mapping") {
        if (d.map_init_done) {
          mapBanner.className = "banner ok";
          mapBanner.innerHTML = `✅ <b>Map init done！</b> 正在录制地图 <b>${savedPcd}</b>，现在可以遥控慢走建图；走完停稳后点击「结束建图并保存校验」。`;
        } else {
          mapBanner.className = "banner warn";
          mapBanner.innerHTML = `⏳ 正在初始化建图 <b>${savedPcd}</b>，请让机器狗原地静止等待出现 Map init done...`;
        }
      } else if ((d.last_action || "").includes("结束建图")) {
        if (d.last_ok) {
          mapBanner.className = "banner ok";
          mapBanner.innerHTML = `✅ <b>建图已保存完成（${savedPcd}）！</b> 下一步请前往 <b>「② 实机预览、规划与执行」</b> 检查地图并规划路径。 <button class="btn btn-primary" style="margin-left:10px;padding:4px 12px;font-size:12px;" onclick="quickUseMap('${savedPcd}')">前往检查地图并规划路径 →</button>`;
        } else {
          mapBanner.className = "banner err";
          mapBanner.innerHTML = `❌ <b>建图保存出现异常</b>，请查看下方日志后重试或重新录制。`;
        }
      } else {
        mapBanner.className = "banner";
        mapBanner.innerHTML = `操作流程：先用遥控器让狗保持<b>站立（普通遥控模式）</b> → 点<b>开始录制地图</b> → 等上方提示 <b>Map init done</b> 后遥控慢走建图 → 走完停稳点<b>结束建图并保存</b>。（同名地图会自动覆盖）`;
      }
    }

    document.getElementById("step0Log").textContent = d.step0_log || "（暂无建图日志）";

    // 更新地图列表
    const maps = d.maps || [];
    const mKey = maps.map(m => m.name + ":" + m.size_mb + ":" + m.mtime).join("|");
    if (mKey !== lastMapsKey) {
      lastMapsKey = mKey;
      const sel = document.getElementById("navMapSel");
      const prevSel = sel.value;
      sel.innerHTML = "";
      maps.forEach(m => {
        const opt = document.createElement("option");
        opt.value = m.name;
        opt.textContent = `${m.name} (${m.size_mb} MB)`;
        sel.appendChild(opt);
      });
      if (prevSel && maps.some(m => m.name === prevSel)) sel.value = prevSel;
      else if (maps.some(m => m.name === "lab_clean.pcd")) sel.value = "lab_clean.pcd";

      const tb = document.getElementById("mapListBody");
      tb.innerHTML = maps.length ? maps.map(m =>
        `<tr><td><b>${m.name}</b></td><td>${m.size_mb} MB</td><td><button class="btn btn-ghost" style="padding:3px 8px;font-size:11px;" onclick="quickUseMap('${m.name}')">用此图导航</button></td></tr>`
      ).join("") : `<tr><td colspan="3">暂无地图</td></tr>`;
    }

    if (currentTab === 2 && d.editor_ready && !iframeLoaded) {
      reloadNavIframe();
    } else if (!d.editor_ready && iframeLoaded) {
      document.getElementById("navIframe").style.display = "none";
      document.getElementById("navPlaceholder").style.display = "flex";
      iframeLoaded = false;
    }
  } catch (e) {}
}

pollStatus();
setInterval(pollStatus, 2000);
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
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self):
        n = int(self.headers.get("Content-Length", "0") or "0")
        if n <= 0:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            raw = HTML_PAGE.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/api/hub/status":
            self._send_json(HUB.snapshot())
            return
        self._send_json({"ok": False, "error": f"Not found: {path}"}, HTTPStatus.NOT_FOUND)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._read_json()
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hub/fire/return":
            code, res = proxy_editor_post("/api/fire/return", body)
            self._send_json(res, HTTPStatus(code))
            return

        if path == "/api/hub/fire/clear":
            code, res = proxy_editor_post("/api/fire/clear", body)
            self._send_json(res, HTTPStatus(code))
            return

        if path == "/api/hub/fire/extinguish_done":
            code, res = proxy_editor_post("/api/fire/extinguish_done", body)
            self._send_json(res, HTTPStatus(code))
            return

        if path == "/api/hub/nav_mode":
            mode_val = int(body.get("mode", 1))
            if check_editor_ready():
                code, res = proxy_editor_post("/api/charge/nav_mode", {"mode": mode_val})
                self._send_json(res, HTTPStatus(code))
                return
            try:
                cli = _get_aos_basic_client()
                r = cli.set_control_mode(mode_val)
                _HUB_AOS_CACHE["ts"] = 0.0
                self._send_json(r, HTTPStatus.OK if r.get("ok") else HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hub/charge/start":
            if check_editor_ready():
                code, res = proxy_editor_post("/api/charge/start", body)
                self._send_json(res, HTTPStatus(code))
                return
            try:
                cli = _get_aos_basic_client()
                cli.set_control_mode(1)
                r = cli.send_charge(1)
                _HUB_AOS_CACHE["ts"] = 0.0
                self._send_json(r, HTTPStatus.OK if r.get("ok") else HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hub/charge/undock":
            if check_editor_ready():
                code, res = proxy_editor_post("/api/charge/undock", body)
                self._send_json(res, HTTPStatus(code))
                return
            try:
                cli = _get_aos_basic_client()
                cli.set_control_mode(1)
                r = cli.send_charge(0)
                _HUB_AOS_CACHE["ts"] = 0.0
                self._send_json(r, HTTPStatus.OK if r.get("ok") else HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hub/charge/cancel":
            if check_editor_ready():
                code, res = proxy_editor_post("/api/charge/cancel", body)
                self._send_json(res, HTTPStatus(code))
                return
            try:
                cli = _get_aos_basic_client()
                r = cli.send_charge(2)
                _HUB_AOS_CACHE["ts"] = 0.0
                self._send_json(r, HTTPStatus.OK if r.get("ok") else HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hub/mode1/start":
            map_name = str(body.get("map_name") or "lab_clean").strip()
            map_name = re.sub(r"\.pcd$", "", map_name)
            if not re.match(r"^[A-Za-z0-9_-][A-Za-z0-9_.-]*$", map_name):
                self._send_json({"ok": False, "error": "地图名仅允许字母、数字、下划线或连字符"})
                return
            bag_mode = str(body.get("bag_mode") or "lite")
            if bag_mode not in ("lite", "off", "raw"):
                bag_mode = "lite"

            def job():
                logs = []
                HUB.active_mode_hint = "mapping"
                rc0, out0 = run_gos(["stop"], timeout=45)
                logs.append("[GOS stop]\n" + out0)
                rc1, out1 = nos_planner_set("start")
                logs.append("[NOS restore normal]\n" + out1)
                rc2, out2 = run_gos(["map-start", map_name, "--bag", bag_mode], timeout=60)
                logs.append("[GOS map-start]\n" + out2)
                return rc2 == 0, "\n".join(logs)

            ok, msg = HUB.start_job(f"模式 1：开始建图 ({map_name})", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/mode1/stop":
            map_name = re.sub(r"\.pcd$", "", str(body.get("map_name") or "").strip())

            def job():
                args = ["map-stop"] + ([map_name] if map_name else [])
                rc, out = run_gos(args, timeout=90)
                HUB.active_mode_hint = "idle"
                return rc == 0, out

            ok, msg = HUB.start_job("模式 1：结束建图并保存校验", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/mode2/start":
            pcd = str(body.get("pcd") or "").strip()
            gait = str(body.get("gait") or "stair").strip()
            live = bool(body.get("live", True))
            if not pcd:
                self._send_json({"ok": False, "error": "请选择地图文件"})
                return
            if gait not in ("basic", "flat", "stair"):
                gait = "stair"

            def job():
                logs = []
                if live:
                    rc_n, out_n = nos_planner_set("stop")
                    logs.append("[NOS stop planner.service]\n" + out_n)
                    st = nos_planner_status()
                    if st not in ("inactive", "dead"):
                        return False, f"无法确认 NOS 原厂 planner.service 已停止（当前状态: {st}），已中止实车启动！\n" + "\n".join(logs)
                sub = "nav-live" if live else "nav-dryrun"
                HUB.active_mode_hint = "nav_live" if live else "nav_dryrun"
                # 自动读取已保存的充电桩初始位姿（默认 8.50,-3.90,0.20,0,0,71.8），防止从桩上站起丢定位
                init_pose_arg = "8.50,-3.90,0.20,0,0,71.8"
                dock_cfg = GOS_WS / "data" / "routes" / "dock_pose.json"
                if dock_cfg.is_file():
                    try:
                        import math as _math
                        _dc = json.loads(dock_cfg.read_text(encoding="utf-8"))
                        _ip = _dc.get("init_pose") or {}
                        _dp = _dc.get("dock_pose") or {}
                        _ix = float(_ip.get("x", 8.50))
                        _iy = float(_ip.get("y", -3.90))
                        _iz = float(_ip.get("z", 0.20))
                        _iyaw = _math.degrees(float(_ip.get("yaw", _dp.get("yaw", 1.2531))))
                        init_pose_arg = f"{_ix:.3f},{_iy:.3f},{_iz:.3f},0,0,{_iyaw:.1f}"
                    except Exception:
                        pass
                rc_g, out_g = run_gos(
                    [sub, "--pcd", pcd, "--gait", gait, "--init-pose", init_pose_arg, "--port", "8088"],
                    timeout=90,
                )
                logs.append(f"[GOS {sub}]\n" + out_g)
                if rc_g != 0:
                    return False, "\n".join(logs)
                # 等待 :8088 网页就绪（最多 20s）
                for _ in range(20):
                    if check_editor_ready():
                        break
                    time.sleep(1)
                # 实车模式下自动将底盘从常规模式切入【导航模式】，无需手动操作遥控器
                if live:
                    try:
                        cli = _get_aos_basic_client()
                        r_nav = cli.set_control_mode(1)
                        _HUB_AOS_CACHE["ts"] = 0.0
                        logs.append(f"[AOS Auto NavMode] {r_nav}")
                    except Exception as exc:
                        logs.append(f"[AOS Auto NavMode warn] {exc}")
                return True, "\n".join(logs)

            ok, msg = HUB.start_job(f"模式 2：启动{'实车' if live else '空跑'}导航 ({pcd})", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/stop_all":
            def job():
                rc0, out0 = run_gos(["stop"], timeout=45)
                rc1, out1 = nos_planner_set("start")
                HUB.active_mode_hint = "idle"
                return (rc0 == 0), f"[GOS stop]\n{out0}\n[NOS start]\n{out1}"

            ok, msg = HUB.start_job("停止全部任务并恢复原厂模式", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        if path == "/api/hub/diag":
            kind = str(body.get("kind") or "sensor")
            def job():
                if kind == "chassis":
                    rc, out = run_gos(["check-chassis", "5"], timeout=30)
                    return rc == 0, out
                rc, out = run_gos(["check", "5"], timeout=30)
                return rc == 0, out
            ok, msg = HUB.start_job("底盘状态体检" if kind == "chassis" else "S1 传感器体检", job)
            self._send_json({"ok": ok, "message": msg} if ok else {"ok": False, "error": msg})
            return

        self._send_json({"ok": False, "error": f"Not found: {path}"}, HTTPStatus.NOT_FOUND)


def main():
    ensure_askpass()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"[M20 Hub] Listening on http://0.0.0.0:{PORT}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
