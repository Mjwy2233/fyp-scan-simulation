#!/usr/bin/env bash
# ==============================================================================
# 山猫 M20 Pro 机载 GOS (10.21.31.104) 一键防断网总控脚本 (scripts/m20_gos.sh)
#
# 设计目标 / Purpose:
#   - 全部核心逻辑直接运行在机器狗 GOS (RK3588 ARM64) 的持久化 Docker 容器内，
#     电脑仅作 SSH 遥控终端，方便导师/同伴直接连狗复现，无需本地算力。
#   - 自动使用持久后台容器（无 --rm）+ nohup 后台运行建图/重定位/导航/录包，
#     彻底避免混凝土楼梯间 WiFi 闪断导致建图丢数据或进程被杀。
#   - 内置真机实测验证的跨版本 DDS 方案：
#       * 主栈 (Super-LIO / 规划器 / 录包): rmw_cyclonedds_cpp + docker/cyclonedds_m20.xml
#       * IMU 转发 (m20_imu_relay.py): rmw_fastrtps_cpp (/IMU -> /m20/imu, ~200 Hz)
#       * 底盘桥接 (twist_to_nav_cmd_bridge.py): rmw_fastrtps_cpp (对接 AOS /NAV_CMD)
#   - 同时兼容在 GOS 宿主机直接执行（自动通过 docker exec 进容器）或在容器内直接执行。
#
# 常用命令 / Quick Usage (在 GOS 10.21.31.104 仓库根目录执行):
#   ./scripts/m20_gos.sh up                                  # 启动持久容器 + /m20/imu 转发
#   ./scripts/m20_gos.sh build                               # 在 GOS 隔离编译 10 个真机包
#   ./scripts/m20_gos.sh check                               # S1 传感器门禁体检 (~10Hz / ~200Hz)
#   ./scripts/m20_gos.sh map-start [building_1f_2f]          # Step 0 后台防断网建图 + rosbag2
#   ./scripts/m20_gos.sh map-stop  [building_1f_2f]          # 优雅 SIGINT 存图并自动校验
#   ./scripts/m20_gos.sh reloc-start [building_1f_2f.pcd]    # 后台启动 Super-LIO 重定位
#   ./scripts/m20_gos.sh route-record [route_1f_2f]          # 前台示教录 Mode 3 路线 + 自动反向校验
#   ./scripts/m20_gos.sh nav-dryrun [--pcd ...] [--route ...] # S1b 空跑 (仅发 /cmd_vel_dryrun)
#   ./scripts/m20_gos.sh nav-live   [--pcd ...] [--route ...] [--gait stair|flat]
#   ./scripts/m20_gos.sh stop                                # 优雅停止所有导航/建图/重定位节点
#   ./scripts/m20_gos.sh status                              # 查看容器、进程、地图、路线与日志
#   ./scripts/m20_gos.sh logs [step0|step1|reloc|imu|bag]    # 查看过滤后的实时/历史日志
#   ./scripts/m20_gos.sh shell                               # 进入已加载 ROS 环境的容器交互终端
# ==============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_HOST_DIR="${M20_WS_HOST_DIR:-$(cd "${REPO_DIR}/.." && pwd)}"

CONTAINER_NAME="${M20_CONTAINER_NAME:-scan_planner_m20pro}"
IMAGE_NAME="${M20_DOCKER_IMAGE:-m20-scan-planner:humble-arm64}"
CPUSET="${M20_CPUSET:-4-7}"
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
DEFAULT_PCD="/ws/data/maps/building_1f_2f.pcd"
DEFAULT_ROUTE="/ws/data/routes/route_1f_2f.yaml"
DEFAULT_BODY_HEIGHT="0.45"

IN_CONTAINER=false
if [[ -f "/.dockerenv" ]] || [[ "${REPO_DIR}" == "/ws/"* ]]; then
  IN_CONTAINER=true
fi

DOCKER_CMD=()
detect_docker() {
  if [[ ${#DOCKER_CMD[@]} -gt 0 ]]; then
    return 0
  fi
  if docker info >/dev/null 2>&1; then
    DOCKER_CMD=(docker)
  elif sudo -n docker info >/dev/null 2>&1; then
    DOCKER_CMD=(sudo docker)
  else
    DOCKER_CMD=(sudo docker)
  fi
}

print_help() {
  cat <<'EOF'
山猫 M20 Pro 机载 GOS (10.21.31.104) 一键总控脚本

用法: ./scripts/m20_gos.sh <command> [args...]

核心流程命令:
  up                                  启动/确保 GOS 持久容器 (CPUs 4-7) 与 /IMU->/m20/imu 转发
  build                               容器内编译 10 个真机包 (./deploy.sh --mode real --build --build-only)
  check [seconds]                     S1 传感器体检 (核查 /LIDAR/POINTS ~10Hz 与 /m20/imu ~200Hz, 默认 5s)

  map-start [map_name]                Step 0 后台防断网建图 + rosbag2 (默认 map_name=building_1f_2f)
  map-stop  [map_name]                发送 SIGINT 等待 Super-LIO 合并落盘，并自动执行 validate_map.py

  reloc-start [pcd_path]              后台启动 Super-LIO 重定位 + world->base_link TF (录路线前运行)
  route-record [route_name] [pcd] [--auto-dist M]
                                      前台示教录制 Mode 3 路线 (每点自动落盘防断网，退出自动反向并校验)
  editor [pcd_path] [port]            后台启动独立 Web 地图选点编辑器 (http://10.21.31.104:8088)

  nav-dryrun [--pcd P] [--route R] [--gait stair|flat] [--port 8088] [--stair-skeleton S]
                                      S1b 后台空跑导航 (仅发 /cmd_vel_dryrun；不传 --route 时由 Web 编辑器交互选点发车)
  nav-live   [--pcd P] [--route R] [--gait stair|flat] [--port 8088] [--stair-skeleton S]
                                      S2-S5 后台实车闭环导航 (默认敏捷-楼梯 0x3003；需先停 NOS planner.service)

运维与观测命令:
  stop                                优雅停止当前建图/重定位/导航/编辑器/录包进程 (保留容器与 IMU 转发)
  down [--rm-container]               停止全部节点与 IMU 转发 (加 --rm-container 一并移除容器)
  status                              查看容器、活跃进程、已存地图/路线/rosbag 与日志路径
  logs [step0|step1|reloc|editor|imu|bag]
                                      查看最近日志 (自动过滤 CycloneDDS 33网段刷屏)
  shell                               进入已 source 环境的容器交互终端

环境变量覆盖 (可选):
  M20_WS_HOST_DIR=/var/opt/robot/data/fyp_nav_ws   M20_CONTAINER_NAME=scan_planner_m20pro
  M20_DOCKER_IMAGE=m20-scan-planner:humble-arm64   M20_CPUSET=4-7   ROS_DOMAIN_ID=0
EOF
}

ensure_container() {
  if [[ "${IN_CONTAINER}" == "true" ]]; then
    mkdir -p /ws/data/maps /ws/data/bags /ws/data/routes /ws/data/logs
    return 0
  fi

  detect_docker
  mkdir -p "${WS_HOST_DIR}/data/maps" "${WS_HOST_DIR}/data/bags" \
           "${WS_HOST_DIR}/data/routes" "${WS_HOST_DIR}/data/logs"

  local state
  state="$("${DOCKER_CMD[@]}" inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || echo "missing")"
  if [[ "${state}" == "true" ]]; then
    return 0
  elif [[ "${state}" == "false" ]]; then
    echo "[GOS] Starting existing persistent container '${CONTAINER_NAME}'..."
    "${DOCKER_CMD[@]}" start "${CONTAINER_NAME}" >/dev/null
    return 0
  fi

  if ! "${DOCKER_CMD[@]}" image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "[ERROR] Docker image '${IMAGE_NAME}' not found on GOS." >&2
    echo "        Load it first: sudo docker load < /path/to/m20-scan-planner-arm64.tar.gz" >&2
    exit 1
  fi

  echo "[GOS] Creating persistent detached container '${CONTAINER_NAME}' (cpuset=${CPUSET})..."
  "${DOCKER_CMD[@]}" run -dit \
    --name "${CONTAINER_NAME}" \
    --restart unless-stopped \
    --cpuset-cpus="${CPUSET}" \
    --network host \
    --ipc host \
    -e "ROS_DOMAIN_ID=${DOMAIN_ID}" \
    -e "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" \
    -e "CYCLONEDDS_URI=file:///ws/SCAN-Planner-Ros2/docker/cyclonedds_m20.xml" \
    -v "${WS_HOST_DIR}:/ws" \
    -w /ws/SCAN-Planner-Ros2 \
    "${IMAGE_NAME}" bash >/dev/null
  echo "[OK] Container '${CONTAINER_NAME}' is up (survives SSH/WiFi disconnects)."
}

run_in_container() {
  local cmd="$1"
  local full_cmd="set -eo pipefail
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f /ws/SCAN-Planner-Ros2/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file:///ws/SCAN-Planner-Ros2/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f /ws/SCAN-Planner-Ros2/install/local_setup.bash ]]; then
  source /ws/SCAN-Planner-Ros2/install/local_setup.bash
fi
cd /ws/SCAN-Planner-Ros2
mkdir -p /ws/data/maps /ws/data/bags /ws/data/routes /ws/data/logs
${cmd}"

  if [[ "${IN_CONTAINER}" == "true" ]]; then
    bash -c "${full_cmd}"
  else
    ensure_container
    "${DOCKER_CMD[@]}" exec "${CONTAINER_NAME}" bash -c "${full_cmd}"
  fi
}

run_in_container_tty() {
  local cmd="$1"
  local full_cmd="set -eo pipefail
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f /ws/SCAN-Planner-Ros2/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file:///ws/SCAN-Planner-Ros2/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f /ws/SCAN-Planner-Ros2/install/local_setup.bash ]]; then
  source /ws/SCAN-Planner-Ros2/install/local_setup.bash
fi
cd /ws/SCAN-Planner-Ros2
${cmd}"

  if [[ "${IN_CONTAINER}" == "true" ]]; then
    bash -c "${full_cmd}"
  else
    ensure_container
    "${DOCKER_CMD[@]}" exec -it "${CONTAINER_NAME}" bash -c "${full_cmd}"
  fi
}

ensure_imu_relay() {
  run_in_container '
if ps -eo comm=,args= | awk '\''$1 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {ok=1} END{exit !ok}'\''; then
  echo "[OK] IMU FastDDS relay (/IMU -> /m20/imu) already running."
else
  echo "[GOS] Starting background FastDDS IMU relay (/IMU -> /m20/imu)..."
  nohup env -u FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/m20_imu_relay.py \
      --input /IMU --output /m20/imu \
    </dev/null >/ws/data/logs/imu_relay.log 2>&1 &
  sleep 2
  if ps -eo comm=,args= | awk '\''$1 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {ok=1} END{exit !ok}'\''; then
    echo "[OK] IMU relay started (log: /ws/data/logs/imu_relay.log)."
  else
    echo "[ERROR] IMU relay failed to start; recent log:" >&2
    tail -n 20 /ws/data/logs/imu_relay.log >&2 || true
    exit 1
  fi
fi
'
}

stop_workloads() {
  run_in_container '
echo "[GOS] Sending graceful SIGINT to running mapping/reloc/navigation/bag processes..."
PIDS=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(twist_to_nav_cmd_bridge\.py|map_route_editor\.py|scan_planner_node|closed_loop_controller|reference_path_publisher\.py|base_link_cloud_filter_node|odom_to_tf\.py|map_pub|relocation_node|super_lio_node|ros2 bag record|ros2 launch (scan_planner|super_lio))/ {print $1}'\'')
if [[ -n "${PIDS}" ]]; then
  echo "${PIDS}" | xargs -r kill -INT 2>/dev/null || true
fi

for _ in $(seq 1 30); do
  LEFT=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(super_lio_node|relocation_node|scan_planner_node|twist_to_nav_cmd_bridge\.py|map_route_editor\.py|ros2 bag record)/ {print $1}'\'')
  if [[ -z "${LEFT}" ]]; then
    echo "[OK] All workload processes stopped cleanly."
    exit 0
  fi
  sleep 1
done

echo "[WARN] Some processes did not exit after 30s; sending SIGTERM..."
echo "${LEFT}" | xargs -r kill -TERM 2>/dev/null || true
sleep 1
echo "[OK] Stop sequence finished."
'
}

cmd_up() {
  ensure_container
  ensure_imu_relay
}

cmd_build() {
  ensure_container
  run_in_container '
echo "[GOS] Normalizing file timestamps (protects offline RK3588 clock against make skew)..."
find /ws/SCAN-Planner-Ros2/src -type f -exec touch {} + 2>/dev/null || true
./deploy.sh --mode real --build --build-only
'
}

cmd_check() {
  local duration="${1:-5}"
  ensure_container
  ensure_imu_relay
  run_in_container "
python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/m20_sensor_check.py \
  --lidar /LIDAR/POINTS --imu /m20/imu --duration ${duration} \
  2> >(grep -v 'ddsi_udp_conn_write' >&2)
"
}

cmd_map_start() {
  local raw_name="${1:-building_1f_2f}"
  local map_stem="${raw_name%.pcd}"
  local map_file="${map_stem}.pcd"

  ensure_container
  ensure_imu_relay
  stop_workloads

  run_in_container "
rm -f /ws/data/maps/PCD/scans_*.pcd 2>/dev/null || true
STAMP=\$(date +%Y%m%d_%H%M%S)
BAG_PATH=\"/ws/data/bags/${map_stem}_\${STAMP}\"

if [[ -x /ws/SCAN-Planner-Ros2/install/scan_planner/lib/scan_planner/odom_to_tf.py ]] || \
   [[ -f /ws/SCAN-Planner-Ros2/install/scan_planner/share/scan_planner/launch/step0_mapping.launch.py ]]; then
  echo \"[GOS] Launching Step 0 mapping pipeline via step0_mapping.launch.py (map=${map_file})...\"
  nohup ros2 launch scan_planner step0_mapping.launch.py \
    mode:=real enable_rviz:=false enable_imu_relay:=false \
    map_dir:=/ws/data/maps map_name:=${map_stem} \
    bag_dir:=/ws/data/bags record_bag:=true \
    </dev/null >/ws/data/logs/step0_mapping.log 2>&1 &
else
  echo \"[GOS] scan_planner not built yet; launching Super-LIO mapping + rosbag2 directly...\"
  nohup ros2 launch super_lio m20_mapping.launch.py \
    imu_topic:=/m20/imu save_map:=true save_map_dir:=/ws/data/maps map_name:=${map_file} rviz:=false \
    </dev/null >/ws/data/logs/step0_mapping.log 2>&1 &
  nohup ros2 bag record -o \"\${BAG_PATH}\" /LIDAR/POINTS /m20/imu /lio/odom /tf /tf_static \
    </dev/null >/ws/data/logs/step0_bag.log 2>&1 &
fi

sleep 4
echo '--- Recent Step 0 log (filtered) ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step0_mapping.log | tail -n 20 || true
echo '------------------------------------'
echo \"[OK] Step 0 mapping running in background (survives WiFi drop).\"
echo \"     1) Keep robot stationary 5s for gravity init, then teleop slowly along 1F -> stairs -> 2F.\"
echo \"     2) When done, run: ./scripts/m20_gos.sh map-stop ${map_stem}\"
"
}

cmd_map_stop() {
  local raw_name="${1:-building_1f_2f}"
  local map_stem="${raw_name%.pcd}"
  local map_path="/ws/data/maps/${map_stem}.pcd"

  ensure_container
  run_in_container "
echo '[GOS] Stopping Super-LIO & rosbag2 with graceful SIGINT (merging fragments)...'
PIDS=\$(ps -eo pid=,comm=,args= | awk '\$2 != \"bash\" && \$2 != \"sh\" && \$2 != \"awk\" && \$0 ~ /(super_lio_node|ros2 bag record|odom_to_tf\.py|ros2 launch (scan_planner|super_lio))/ {print \$1}')
if [[ -n \"\${PIDS}\" ]]; then
  echo \"\${PIDS}\" | xargs -r kill -INT 2>/dev/null || true
fi

for i in \$(seq 1 45); do
  if ! ps -eo comm=,args= | awk '\$1 != \"bash\" && \$1 != \"sh\" && \$1 != \"awk\" && \$0 ~ /super_lio_node/ {ok=1} END{exit !ok}'; then
    echo \"[OK] super_lio_node exited cleanly after \${i}s.\"
    break
  fi
  sleep 1
done

echo '--- Super-LIO save & timing summary ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step0_mapping.log | tail -n 25 || true
echo '---------------------------------------'

python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/save_map.py --pcd \"${map_path}\"
"
}

cmd_reloc_start() {
  local pcd_arg="${1:-${DEFAULT_PCD}}"
  if [[ "${pcd_arg}" != /* ]]; then
    pcd_arg="/ws/data/maps/${pcd_arg}"
  fi
  local map_dir map_name
  map_dir="$(dirname "${pcd_arg}")"
  map_name="$(basename "${pcd_arg}")"

  ensure_container
  ensure_imu_relay
  stop_workloads

  run_in_container "
if [[ ! -f \"${pcd_arg}\" ]]; then
  echo '[ERROR] Prior PCD map not found: ${pcd_arg}' >&2
  exit 1
fi
echo '[GOS] Launching background Super-LIO relocalization on ${pcd_arg}...'
nohup ros2 launch super_lio m20_relocation.launch.py \
  imu_topic:=/m20/imu save_map_dir:=${map_dir} map_name:=${map_name} rviz:=false \
  </dev/null >/ws/data/logs/reloc.log 2>&1 &
if [[ -f /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/odom_to_tf.py ]]; then
  nohup python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/odom_to_tf.py \
    --ros-args -p odom_topic:=/lio/odom -p parent_frame:=world -p child_frame:=base_link \
    </dev/null >/ws/data/logs/odom_to_tf.log 2>&1 &
fi
sleep 4
grep -v 'ddsi_udp_conn_write' /ws/data/logs/reloc.log | tail -n 20 || true
echo '[OK] Relocalization running in background. Check /lio/odom or run ./scripts/m20_gos.sh route-record'
"
}

cmd_route_record() {
  local raw_name="route_1f_2f"
  local pcd_arg="${DEFAULT_PCD}"
  local auto_dist="0.0"
  local positional=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --auto-dist) auto_dist="$2"; shift 2 ;;
      --pcd)       pcd_arg="$2"; shift 2 ;;
      *)           positional+=("$1"); shift ;;
    esac
  done
  [[ ${#positional[@]} -ge 1 ]] && raw_name="${positional[0]}"
  [[ ${#positional[@]} -ge 2 ]] && pcd_arg="${positional[1]}"
  if [[ "${pcd_arg}" != /* ]]; then
    pcd_arg="/ws/data/maps/${pcd_arg}"
  fi

  local stem="${raw_name%.yaml}"
  local out_yaml="/ws/data/routes/${stem}.yaml"
  local rev_yaml
  if [[ "${stem}" == "route_1f_2f" ]]; then
    rev_yaml="/ws/data/routes/route_2f_1f.yaml"
  else
    rev_yaml="/ws/data/routes/${stem}_rev.yaml"
  fi

  ensure_container
  run_in_container_tty "
if ! ps -eo comm=,args= | awk '\$1 != \"bash\" && \$1 != \"sh\" && \$1 != \"awk\" && \$0 ~ /(relocation_node|super_lio_node)/ {ok=1} END{exit !ok}'; then
  echo '[WARN] No Super-LIO node running yet. Start relocalization first:'
  echo '       ./scripts/m20_gos.sh reloc-start ${pcd_arg}'
  exit 1
fi
python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/route_recorder.py \
  --odom /lio/odom --body-height ${DEFAULT_BODY_HEIGHT} --frame-id world \
  --auto-dist ${auto_dist} --output \"${out_yaml}\"

if [[ -f \"${out_yaml}\" ]]; then
  echo '[GOS] Generating reversed return route: ${rev_yaml}'
  python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/route_recorder.py \
    --reverse-from \"${out_yaml}\" --output \"${rev_yaml}\"
  echo '[GOS] Validating forward route...'
  if [[ -f \"${pcd_arg}\" ]]; then
    python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/validate_route.py \
      --route \"${out_yaml}\" --pcd \"${pcd_arg}\"
  else
    python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/validate_route.py \
      --route \"${out_yaml}\"
  fi
fi
"
}

cmd_editor() {
  local pcd_arg="${1:-${DEFAULT_PCD}}"
  local port="${2:-8088}"
  if [[ "${pcd_arg}" != /* ]]; then
    pcd_arg="/ws/data/maps/${pcd_arg}"
  fi
  ensure_container
  run_in_container "
ps -eo pid=,comm=,args= | awk '\$2 != \"bash\" && \$2 != \"sh\" && \$2 != \"awk\" && \$0 ~ /map_route_editor\.py/ {print \$1}' | xargs -r kill -INT 2>/dev/null || true
sleep 1
echo \"[GOS] Starting Web Map Route Editor on port ${port} (pcd=${pcd_arg})...\"
nohup python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/map_route_editor.py \
  --pcd \"${pcd_arg}\" --maps-dir /ws/data/maps --routes-dir /ws/data/routes \
  --body-height ${DEFAULT_BODY_HEIGHT} --frame-id world --odom /lio/odom --port \"${port}\" \
  </dev/null >/ws/data/logs/editor.log 2>&1 &
sleep 2
tail -n 15 /ws/data/logs/editor.log || true
echo \"[OK] Open in browser: http://10.21.31.104:${port}\"
"
}

cmd_nav() {
  local mode_kind="$1"
  shift
  local pcd="${DEFAULT_PCD}"
  local route=""
  local gait="stair"
  local body_height="${DEFAULT_BODY_HEIGHT}"
  local editor_port="8088"
  local no_editor=false
  local auto_gait="true"
  local stair_skeleton=""

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)            pcd="$2"; shift 2 ;;
      --route)          route="$2"; shift 2 ;;
      --gait)           gait="$2"; shift 2 ;;
      --body-height)    body_height="$2"; shift 2 ;;
      --port)           editor_port="$2"; shift 2 ;;
      --no-editor)      no_editor=true; shift ;;
      --auto-gait)      auto_gait="$2"; shift 2 ;;
      --stair-skeleton) stair_skeleton="$2"; shift 2 ;;
      *)
        echo "[ERROR] Unknown nav argument: $1" >&2
        exit 2
        ;;
    esac
  done

  if [[ "${pcd}" != /* ]]; then
    pcd="/ws/data/maps/${pcd}"
  fi
  if [[ -n "${route}" && "${route}" != /* ]]; then
    route="/ws/data/routes/${route}"
  fi
  if [[ -n "${stair_skeleton}" && "${stair_skeleton}" != /* ]]; then
    stair_skeleton="/ws/data/routes/${stair_skeleton}"
  fi

  local bridge_flag="--dryrun"
  if [[ "${mode_kind}" == "live" ]]; then
    bridge_flag="--live-chassis"
    echo "========================================================================"
    echo " [LIVE CHASSIS MODE] Will publish /GAIT (${gait}, auto=${auto_gait}) and /NAV_CMD!"
    echo " Conservative limits: vx 0.15~0.45 m/s | vy 0.30~0.40 m/s | vyaw 0.40~0.65 rad/s"
    echo " Verify BEFORE robot moves:"
    echo "   1. NOS (10.21.31.106) original planner.service is STOPPED."
    echo "   2. Robot is in Navigation Mode + RL(17) and stationary for gait switch."
    echo "   3. Safety spotter holds remote controller & E-stop at all times."
    echo "   4. Emergency stop anytime: Web red E-STOP / remote E-stop / ./scripts/m20_gos.sh stop"
    echo "========================================================================"
  fi

  local extra_flags=()
  [[ -n "${route}" ]] && extra_flags+=(--route "${route}")
  [[ "${no_editor}" == "true" ]] && extra_flags+=(--no-editor)
  [[ -n "${editor_port}" ]] && extra_flags+=(--editor-port "${editor_port}")
  [[ -n "${auto_gait}" ]] && extra_flags+=(--auto-gait "${auto_gait}")
  [[ -n "${stair_skeleton}" ]] && extra_flags+=(--stair-skeleton "${stair_skeleton}")

  ensure_container
  ensure_imu_relay
  stop_workloads

  run_in_container "
if [[ ! -x /ws/SCAN-Planner-Ros2/install/scan_planner/lib/scan_planner/scan_planner_node ]]; then
  echo '[ERROR] scan_planner_node is not built yet. Run ./scripts/m20_gos.sh build first.' >&2
  exit 1
fi
if [[ ! -f \"${pcd}\" ]]; then
  echo '[ERROR] Prior PCD map not found: ${pcd}' >&2
  exit 1
fi
if [[ -n \"${route}\" ]]; then
  if [[ ! -f \"${route}\" ]]; then
    echo '[ERROR] Mode 3 route YAML not found: ${route}' >&2
    exit 1
  fi
  echo '[GOS] Validating preloaded route before launch...'
  python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/validate_route.py \
    --route \"${route}\" --pcd \"${pcd}\"
else
  echo '[GOS] Interactive Web Editor mode: robot will hold in WAIT_TARGET until you send a goal/path from browser.'
fi

echo \"[GOS] Launching Step 1 Mode 3 navigation (${mode_kind}, gait=${gait}, auto_gait=${auto_gait}) in background...\"
nohup ./deploy.sh --mode real --step step1 --skip-build --no-rviz --no-imu-relay \
  --pcd \"${pcd}\" --body-height \"${body_height}\" \
  --gait \"${gait}\" ${bridge_flag} ${extra_flags[*]} --real-confirm \
  </dev/null >/ws/data/logs/step1_nav.log 2>&1 &

sleep 4
echo '--- Recent Step 1 log (filtered) ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step1_nav.log | tail -n 25 || true
echo '------------------------------------'
echo '[OK] Step 1 navigation running in background (survives WiFi drop).'
if [[ \"${no_editor}\" != \"true\" ]]; then
  echo \"     Web Map Editor : http://10.21.31.104:${editor_port}\"
fi
echo '     Inspect: ./scripts/m20_gos.sh logs step1   |   Stop: ./scripts/m20_gos.sh stop'
"
}

cmd_status() {
  if [[ "${IN_CONTAINER}" != "true" ]]; then
    detect_docker
    echo "=== GOS Container ==="
    "${DOCKER_CMD[@]}" ps -a --filter "name=^/${CONTAINER_NAME}$" \
      --format "table {{.Names}}\t{{.Status}}\t{{.Image}}"
  fi
  ensure_container
  run_in_container '
echo "=== Active ROS 2 Processes ==="
PROCS=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(m20_imu_relay\.py|super_lio_node|relocation_node|scan_planner_node|closed_loop_controller|twist_to_nav_cmd_bridge\.py|map_route_editor\.py|base_link_cloud_filter_node|odom_to_tf\.py|reference_path_publisher\.py|map_pub|ros2 bag record)/'\'')
if [[ -n "${PROCS}" ]]; then
  echo "${PROCS}"
else
  echo "(none)"
fi
echo "=== Saved Prior Maps (/ws/data/maps) ==="
ls -lh /ws/data/maps/*.pcd 2>/dev/null || echo "(none)"
echo "=== Saved Mode 3 Routes (/ws/data/routes) ==="
ls -lh /ws/data/routes/*.yaml 2>/dev/null || echo "(none)"
echo "=== Saved Rosbags (/ws/data/bags) ==="
ls -ld /ws/data/bags/* 2>/dev/null || echo "(none)"
echo "=== Logs (/ws/data/logs) ==="
ls -lh /ws/data/logs/*.log 2>/dev/null || echo "(none)"
'
}

cmd_logs() {
  local target="${1:-step1}"
  local logfile="/ws/data/logs/step1_nav.log"
  case "${target}" in
    step0|map)   logfile="/ws/data/logs/step0_mapping.log" ;;
    step1|nav)   logfile="/ws/data/logs/step1_nav.log" ;;
    reloc)       logfile="/ws/data/logs/reloc.log" ;;
    editor)      logfile="/ws/data/logs/editor.log" ;;
    imu)         logfile="/ws/data/logs/imu_relay.log" ;;
    bag)         logfile="/ws/data/logs/step0_bag.log" ;;
    *)
      echo "[ERROR] Unknown log target '${target}' (choose: step0, step1, reloc, editor, imu, bag)" >&2
      exit 2
      ;;
  esac
  ensure_container
  run_in_container "
if [[ ! -f \"${logfile}\" ]]; then
  echo '(log file not created yet: ${logfile})'
  exit 0
fi
grep -v 'ddsi_udp_conn_write' \"${logfile}\" | tail -n 50
"
}

cmd_down() {
  local rm_container=false
  if [[ "${1:-}" == "--rm-container" ]]; then
    rm_container=true
  fi
  stop_workloads || true
  run_in_container 'ps -eo pid=,comm=,args= | awk '\''$2 ~ /^python/ && $0 ~ /m20_imu_relay\.py/ {print $1}'\'' | xargs -r kill -INT 2>/dev/null || true' || true
  if [[ "${rm_container}" == "true" && "${IN_CONTAINER}" != "true" ]]; then
    detect_docker
    "${DOCKER_CMD[@]}" rm -f "${CONTAINER_NAME}" 2>/dev/null || true
    echo "[OK] Removed container '${CONTAINER_NAME}' (persistent data in ${WS_HOST_DIR}/data preserved)."
  else
    echo "[OK] Stopped all nodes and IMU relay."
  fi
}

cmd_shell() {
  run_in_container_tty "exec bash"
}

SUBCMD="${1:-help}"
shift || true

case "${SUBCMD}" in
  up)           cmd_up "$@" ;;
  build)        cmd_build "$@" ;;
  check)        cmd_check "$@" ;;
  map-start)    cmd_map_start "$@" ;;
  map-stop)     cmd_map_stop "$@" ;;
  reloc-start)  cmd_reloc_start "$@" ;;
  route-record) cmd_route_record "$@" ;;
  editor)       cmd_editor "$@" ;;
  nav-dryrun)   cmd_nav "dryrun" "$@" ;;
  nav-live)     cmd_nav "live" "$@" ;;
  stop)         stop_workloads ;;
  down)         cmd_down "$@" ;;
  status)       cmd_status ;;
  logs)         cmd_logs "$@" ;;
  shell)        cmd_shell ;;
  -h|--help|help) print_help ;;
  *)
    echo "[ERROR] Unknown command: ${SUBCMD}" >&2
    print_help
    exit 2
    ;;
esac
