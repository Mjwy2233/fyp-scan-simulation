#!/usr/bin/env bash
# ==============================================================================
# 山猫 M20 Pro 机载 GOS (10.21.31.104) 一键防断网总控脚本 (scripts/m20_gos.sh)
#
# 设计目标 / Purpose:
#   - 全部核心逻辑直接运行在机器狗 GOS (RK3588 ARM64) 的持久化 Docker 容器内，
#     电脑仅作 SSH 遥控终端，方便导师/同伴直接连狗复现，无需本地算力。
#   - 自动使用持久后台容器（无 --rm）+ nohup 后台运行建图/重定位/导航/录包，
#     SSH 断开后进程仍在运行，停机需明确执行相应命令。
#   - 内置真机实测验证的跨版本 DDS 方案：
#       * 主栈 (Super-LIO / 规划器 / 录包): rmw_cyclonedds_cpp + docker/cyclonedds_m20.xml
#       * IMU 转发 (m20_imu_relay.py): rmw_fastrtps_cpp (/IMU -> /m20/imu, ~200 Hz)
#       * 底盘桥接 (twist_to_nav_cmd_bridge.py): rmw_fastrtps_cpp (对接 AOS /NAV_CMD)
#   - 同时兼容在 GOS 宿主机直接执行（自动通过 docker exec 进容器）或在容器内直接执行。
#
# 常用命令 / Quick Usage (在 GOS 10.21.31.104 仓库根目录执行):
#   ./scripts/m20_gos.sh up                                     # 启动持久容器 + /m20/imu 转发
#   ./scripts/m20_gos.sh build [--fast]                         # 容器内编译 (全量 10 包 / --fast 仅 scan_planner)
#   ./scripts/m20_gos.sh check                                  # S1 传感器门禁体检 (~10Hz / ~200Hz)
#   ./scripts/m20_gos.sh map-start <你的地图名>                 # Step 0 后台建图，默认仅录 IMU 与里程计
#   ./scripts/m20_gos.sh map-stop  [<你的地图名>]               # 优雅 SIGINT 存图并自动校验
#   ./scripts/m20_gos.sh reloc-start <你的地图.pcd>             # 后台启动 Super-LIO 重定位
#   ./scripts/m20_gos.sh route-record <你的路线名> <你的地图.pcd> # 前台示教录 Mode 3 路线 + 自动反向校验
#   ./scripts/m20_gos.sh editor <你的地图.pcd> 8088             # 后台启动独立 Web 控制台
#   ./scripts/m20_gos.sh nav-dryrun --pcd <你的地图.pcd> ...    # S1b 空跑 (仅发 /cmd_vel_dryrun)
#   ./scripts/m20_gos.sh nav-live   --pcd <你的地图.pcd> ...    # 实车闭环导航 (--gait flat|stair)
#   ./scripts/m20_gos.sh stop                                   # 优雅停止所有导航/建图/重定位节点
#   ./scripts/m20_gos.sh status                                 # 查看容器、进程、地图、路线与日志
#   ./scripts/m20_gos.sh logs [step0|step1|reloc|editor|imu|bag] [-f]
#   ./scripts/m20_gos.sh shell                                  # 进入已加载 ROS 环境的容器交互终端
# ==============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_HOST_DIR="${M20_WS_HOST_DIR:-$(cd "${REPO_DIR}/.." && pwd)}"
DATA_HOST_DIR="${M20_DATA_HOST_DIR:-${WS_HOST_DIR}/data}"

GOS_HOST="${M20_GOS_HOST:-10.21.31.104}"
CONTAINER_NAME="${M20_CONTAINER_NAME:-scan_planner_m20pro}"
IMAGE_NAME="${M20_DOCKER_IMAGE:-m20-scan-planner:humble-arm64}"
CPUSET="${M20_CPUSET:-4-7}"
CPU_PROFILE="${M20_CPU_PROFILE:-split}"
case "${CPU_PROFILE}" in
  split|shared|off) ;;
  *) echo "[WARN] Invalid M20_CPU_PROFILE. Using shared." >&2; CPU_PROFILE=shared ;;
esac
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
DEFAULT_PCD="/ws/data/maps/stair_new2_204719.pcd"
DEFAULT_BODY_HEIGHT="0.50"

IN_CONTAINER=false
CONTAINER_REPO_DIR="/ws/SCAN-Planner-Ros2"
if [[ -f "/.dockerenv" ]] || [[ "${REPO_DIR}" == "/ws/"* ]]; then
  IN_CONTAINER=true
  CONTAINER_REPO_DIR="${REPO_DIR}"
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
  build [--fast]                      容器内编译真机包 (默认全量 10 包; 加 --fast 仅增量编 scan_planner)
  check [seconds]                     S1 传感器体检 (核查 /LIDAR/POINTS ~10Hz 与 /m20/imu ~200Hz, 默认 5s)
  check-chassis [seconds]             底盘控制前提体检 (FastDDS 核查 /MOTION_INFO RL=17、步态、高度、/HES_STATUS)
  check-plan [seconds] [--require-bspline]
                                      实地规划/楼梯间自规划活检 (核查 /lio/odom、过滤点云、/planning/bspline、/cmd_vel)

  map-start [地图名] [--bag lite|off|raw]  后台建图，缺省名 site_日期_时间
                                      lite 默认仅录 IMU 和里程计，off 不录包，raw 加录原始合并点云
  map-stop  [<你的地图名>]            发送 SIGINT 等待 Super-LIO 落盘与 rosbag2 完整收尾，自动校验地图
                                      (不传地图名时自动读取上次 map-start 记录的地图名)

  reloc-start [<你的地图.pcd>|--pcd <你的地图.pcd>] [--init-pose x,y,z,r,p,yaw_deg]
                                      后台启动 Super-LIO 重定位 + world->base_link TF
  route-record [<你的路线名>] [<你的地图.pcd>] [--auto-dist M]
                                      前台示教录制 Mode 3 路线 (每点自动落盘防断网，退出自动反向并校验)
  editor [<你的地图.pcd>|--pcd <你的地图.pcd>] [port|--port N]
                                      后台启动独立 Web 控制台 (默认 http://10.21.31.104:8088)

  nav-dryrun [--pcd <你的地图.pcd>] [--route <你的路线.yaml>] [--gait stair|flat] [--init-pose x,y,z,r,p,yaw] [--port 8088]
                                      S1b 空跑预演 (仅发 /cmd_vel_dryrun；不传 --route 时由网页交互选点发车)
  nav-live   --pcd <你的地图.pcd> [--route <你的路线.yaml>] [--gait stair|flat] [--init-pose x,y,z,r,p,yaw] [--port 8088]
                                      实车闭环导航 (默认 flat，已标定楼梯区切 stair，--gait stair 设置全程楼梯)
  --stair-up-vx 0.70                  nav-dryrun / nav-live 可选直梯上行目标，默认不提速，须实机验证

运维与观测命令:
  stop                                优雅停止当前建图/重定位/导航/编辑器/录包进程 (保留容器与 IMU 转发)
  down [--rm-container]               停止全部节点与 IMU 转发 (加 --rm-container 一并移除容器)
  cpu                                 查看可用核、分组计划及在跑进程的线程亲和性和 CPU 占用
  status                              查看容器、活跃进程、已存地图/路线/rosbag 与日志路径
  logs [step0|step1|reloc|editor|imu|bag] [-f|--follow]
                                      查看最近日志 (自动过滤 CycloneDDS 33网段刷屏；加 -f 实时跟踪)
  shell                               进入已 source 环境的容器交互终端

环境变量覆盖 (可选):
  M20_GOS_HOST=10.21.31.104                        M20_WS_HOST_DIR=/var/opt/robot/data/fyp_nav_ws
  M20_DATA_HOST_DIR=/var/opt/robot/data/fyp_nav_ws/data
  M20_CONTAINER_NAME=scan_planner_m20pro           M20_DOCKER_IMAGE=m20-scan-planner:humble-arm64
  M20_CPUSET=4-7 (仅新容器)                        ROS_DOMAIN_ID=0
  M20_CPU_PROFILE=split|shared|off (默认 split)
EOF
}

resolve_gos_pcd() {
  local raw="${1:-}"
  if [[ -z "${raw}" ]]; then
    echo "${DEFAULT_PCD}"
    return 0
  fi
  if [[ "${raw}" != *.pcd ]]; then
    raw="${raw}.pcd"
  fi
  if [[ "${raw}" != /* ]]; then
    raw="/ws/data/maps/${raw}"
  fi
  echo "${raw}"
}

resolve_gos_route() {
  local raw="${1:-}"
  if [[ -z "${raw}" ]]; then
    echo ""
    return 0
  fi
  if [[ "${raw}" != *.yaml && "${raw}" != *.yml ]]; then
    raw="${raw}.yaml"
  fi
  if [[ "${raw}" != /* ]]; then
    raw="/ws/data/routes/${raw}"
  fi
  echo "${raw}"
}

sync_repo_data() {
  # 自动将仓库内与宿主机 /ws/data 下的 PCD 与路线/楼梯间配置做非破坏性增量同步（仅补齐缺失文件，现场同名文件优先）
  local repo_maps="${CONTAINER_REPO_DIR}/data/maps"
  local repo_routes="${CONTAINER_REPO_DIR}/data/routes"
  local ws_maps="/ws/data/maps"
  local ws_routes="/ws/data/routes"
  if [[ "${IN_CONTAINER}" != "true" ]]; then
    repo_maps="${REPO_DIR}/data/maps"
    repo_routes="${REPO_DIR}/data/routes"
    ws_maps="${DATA_HOST_DIR}/maps"
    ws_routes="${DATA_HOST_DIR}/routes"
  fi
  mkdir -p "${ws_maps}" "${ws_routes}"
  if [[ -d "${repo_maps}" ]]; then
    for f in "${repo_maps}"/*.pcd; do
      if [[ -f "$f" && ! -e "${ws_maps}/${f##*/}" ]]; then
        cp -n "$f" "${ws_maps}/" || echo "[WARN] Could not seed $f" >&2
      fi
    done
  fi
  if [[ -d "${repo_routes}" ]]; then
    for f in "${repo_routes}"/*.stairwell_zones.json "${repo_routes}"/*.yaml; do
      if [[ -f "$f" && ! -e "${ws_routes}/${f##*/}" ]]; then
        cp -n "$f" "${ws_routes}/" || echo "[WARN] Could not seed $f" >&2
      fi
    done
  fi
}

ensure_container() {
  if [[ "${IN_CONTAINER}" == "true" ]]; then
    mkdir -p /ws/data/maps /ws/data/bags /ws/data/routes /ws/data/logs
    sync_repo_data
    return 0
  fi

  detect_docker
  mkdir -p "${DATA_HOST_DIR}/maps" "${DATA_HOST_DIR}/bags" \
           "${DATA_HOST_DIR}/routes" "${DATA_HOST_DIR}/logs"
  sync_repo_data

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
  # 分别挂载当前仓库目录与持久化数据目录，兼容任意 GitHub clone 目录名 (如 fyp-scan-simulation / ros2_m20pro_deploy / SCAN-Planner-Ros2)
  "${DOCKER_CMD[@]}" run -dit \
    --name "${CONTAINER_NAME}" \
    --restart unless-stopped \
    --cpuset-cpus="${CPUSET}" \
    --network host \
    --ipc host \
    -e "ROS_DOMAIN_ID=${DOMAIN_ID}" \
    -e "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" \
    -e "CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/docker/cyclonedds_m20.xml" \
    -v "${REPO_DIR}:${CONTAINER_REPO_DIR}" \
    -v "${DATA_HOST_DIR}:/ws/data" \
    -w "${CONTAINER_REPO_DIR}" \
    "${IMAGE_NAME}" bash >/dev/null
  echo "[OK] Container '${CONTAINER_NAME}' is up (survives SSH/WiFi disconnects)."
}

run_in_container() {
  local cmd="$1"
  local full_cmd="set -eo pipefail
export M20_CPU_PROFILE=${CPU_PROFILE}
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f ${CONTAINER_REPO_DIR}/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f ${CONTAINER_REPO_DIR}/install/local_setup.bash ]]; then
  source ${CONTAINER_REPO_DIR}/install/local_setup.bash
fi
cd ${CONTAINER_REPO_DIR}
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
export M20_CPU_PROFILE=${CPU_PROFILE}
export ROS_DOMAIN_ID=${DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -f ${CONTAINER_REPO_DIR}/docker/cyclonedds_m20.xml ]]; then
  export CYCLONEDDS_URI=file://${CONTAINER_REPO_DIR}/docker/cyclonedds_m20.xml
fi
source /opt/ros/humble/setup.bash
if [[ -f ${CONTAINER_REPO_DIR}/install/local_setup.bash ]]; then
  source ${CONTAINER_REPO_DIR}/install/local_setup.bash
fi
cd ${CONTAINER_REPO_DIR}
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
    python3 scripts/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/m20_imu_relay.py \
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
  LEFT=$(ps -eo pid=,comm=,args= | awk '\''$2 != "bash" && $2 != "sh" && $2 != "awk" && $0 ~ /(super_lio_node|relocation_node|scan_planner_node|closed_loop_controller|base_link_cloud_filter_node|twist_to_nav_cmd_bridge\.py|map_route_editor\.py|ros2 bag record)/ {print $1}'\'')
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
  local fast_mode=false
  if [[ "${1:-}" == "--fast" || "${1:-}" == "fast" ]]; then
    fast_mode=true
  fi
  ensure_container
  if [[ "${fast_mode}" == "true" ]]; then
    run_in_container '
echo "[GOS] Fast incremental build (scan_planner only)..."
find /ws/SCAN-Planner-Ros2/src/planner/plan_manage -type f -exec touch {} + 2>/dev/null || true
./deploy.sh --mode real --fast-build --build-only
'
  else
    run_in_container '
echo "[GOS] Normalizing file timestamps (protects offline RK3588 clock against make skew)..."
find /ws/SCAN-Planner-Ros2/src -type f -exec touch {} + 2>/dev/null || true
./deploy.sh --mode real --build --build-only
'
  fi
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

cmd_check_chassis() {
  local duration="${1:-5}"
  ensure_container
  run_in_container "
env -u FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/m20_field_diag.py \
    --mode chassis --duration ${duration}
"
}

cmd_check_plan() {
  local duration="5"
  local req_flag=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --require-bspline) req_flag="--require-bspline"; shift ;;
      *)                 duration="$1"; shift ;;
    esac
  done
  ensure_container
  run_in_container "
python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/m20_field_diag.py \
  --mode plan --duration ${duration} ${req_flag} \
  2> >(grep -v 'ddsi_udp_conn_write' >&2)
"
}

cmd_map_start() {
  local raw_name="" bag_mode=lite
  while (( $# )); do
    case "$1" in
      --bag)
        [[ $# -ge 2 ]] || { echo "[ERROR] --bag requires lite, off or raw." >&2; exit 2; }
        bag_mode="$2"; shift 2 ;;
      -*) echo "[ERROR] Unknown map-start option: $1" >&2; exit 2 ;;
      *) [[ -z "$raw_name" ]] || { echo "[ERROR] Only one map name is allowed." >&2; exit 2; }
         raw_name="$1"; shift ;;
    esac
  done
  case "$bag_mode" in
    lite|off|raw) ;;
    *) echo "[ERROR] --bag requires lite, off or raw." >&2; exit 2 ;;
  esac
  raw_name="${raw_name:-site_$(date +%Y%m%d_%H%M%S)}"
  local map_stem="${raw_name%.pcd}"
  local map_file="${map_stem}.pcd"
  if [[ ! "${map_stem}" =~ ^[[:alnum:]_-][[:alnum:]_.-]*$ ]]; then
    echo "[ERROR] Use a simple map name without spaces or directories." >&2
    exit 2
  fi

  ensure_container
  ensure_imu_relay
  stop_workloads
  run_in_container "
if [[ -e /ws/data/maps/${map_file} ]]; then
  echo '[GOS] Removing existing map /ws/data/maps/${map_file} and stale floor/zone cache so this run overwrites cleanly.'
  rm -f /ws/data/maps/${map_file} /ws/data/routes/${map_stem}.stairwell_zones.json
fi
# Super-LIO reuses PCD/ for fragments. Clear previous fragments cleanly for the new run.
if [[ -d /ws/data/maps/PCD ]]; then
  rm -rf /ws/data/maps/PCD
fi
printf '%s\n' '${map_stem}' > /ws/data/logs/.active_map_name
# One explicit recorder for both launch paths, even with an older installed Step 0.
BAG_PATH=''
if [[ '${bag_mode}' != off ]]; then
  BAG_PATH=\"/ws/data/bags/${map_stem}_\$(date +%Y%m%d_%H%M%S)_${bag_mode}\"
  if [[ -e \"\$BAG_PATH\" ]]; then
    echo '[ERROR] Bag path already exists. Use a different map name.' >&2
    exit 1
  fi
fi
printf '%s\n' \"\$BAG_PATH\" > /ws/data/logs/.active_bag_path
echo '[GOS] Step 0 bag mode: ${bag_mode}'

if [[ -x /ws/SCAN-Planner-Ros2/install/scan_planner/lib/scan_planner/odom_to_tf.py ]] || \
   [[ -f /ws/SCAN-Planner-Ros2/install/scan_planner/share/scan_planner/launch/step0_mapping.launch.py ]]; then
  echo \"[GOS] Launching Step 0 mapping pipeline via step0_mapping.launch.py (map=${map_file})...\"
  nohup ros2 launch scan_planner step0_mapping.launch.py \"launch-prefix:=python3 scripts/m20_cpu.py\" \
    mode:=real enable_rviz:=false enable_imu_relay:=false \
    map_dir:=/ws/data/maps map_name:=${map_stem} \
    record_bag:=false \
    </dev/null >/ws/data/logs/step0_mapping.log 2>&1 &
else
  echo \"[GOS] scan_planner not built yet; launching Super-LIO mapping directly...\"
  nohup ros2 launch super_lio m20_mapping.launch.py \"launch-prefix:=python3 scripts/m20_cpu.py\" \
    imu_topic:=/m20/imu save_map:=true save_map_dir:=/ws/data/maps map_name:=${map_file} rviz:=false \
    </dev/null >/ws/data/logs/step0_mapping.log 2>&1 &
fi
LAUNCH_PID=\$!
if [[ -n \"\$BAG_PATH\" ]]; then
  TOPICS=(/m20/imu /lio/odom)
  if [[ '${bag_mode}' == raw ]]; then
    TOPICS+=(/LIDAR/POINTS)
    echo '[WARN] Recording full-rate merged LiDAR. Monitor available storage.'
  fi
  nohup python3 scripts/m20_cpu.py ros2 bag record -o \"\$BAG_PATH\" \"\${TOPICS[@]}\" \
    </dev/null >/ws/data/logs/step0_bag.log 2>&1 &
  BAG_PID=\$!
  echo \"[GOS] \$BAG_PATH: \${TOPICS[*]}\"
else
  echo '[GOS] Recording disabled. PCD output remains enabled.' > /ws/data/logs/step0_bag.log
fi
sleep 4
if [[ -n \"\$BAG_PATH\" ]] && ! kill -0 \"\$BAG_PID\" 2>/dev/null; then
  echo '[ERROR] Recording failed. Check logs bag. Use map-stop to finish mapping.' >&2
  exit 1
fi
echo '--- Recent Step 0 log (filtered) ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step0_mapping.log | tail -n 20 || true
echo '------------------------------------'
if ! kill -0 \"\$LAUNCH_PID\" 2>/dev/null || grep -Eq 'process has died|Caught exception in launch|executable .* not found' /ws/data/logs/step0_mapping.log; then
  if [[ -n \"\$BAG_PATH\" ]]; then
    kill -INT \"\$BAG_PID\" 2>/dev/null || true
  fi
  echo '[ERROR] Startup failed. Check step0_mapping.log and stop remaining workloads.' >&2
  exit 1
fi
echo 'Step 0 launch started. Verify active processes with status.'
echo \"     1) Stay still until the log shows Map init done, then teleoperate slowly.\"
echo \"     2) When done, run: ./scripts/m20_gos.sh map-stop ${map_stem}\"
"
}

cmd_map_stop() {
  local raw_name="${1:-}"
  ensure_container
  if [[ -z "${raw_name}" ]]; then
    raw_name="$(run_in_container 'cat /ws/data/logs/.active_map_name 2>/dev/null || true' | tr -d '\r\n')"
  fi
  raw_name="${raw_name:-building_1f_2f}"
  local map_stem="${raw_name%.pcd}"
  if [[ ! "${map_stem}" =~ ^[[:alnum:]_-][[:alnum:]_.-]*$ ]]; then
    echo "[ERROR] Use a simple map name without spaces or directories." >&2
    exit 2
  fi
  local map_path="/ws/data/maps/${map_stem}.pcd"

  run_in_container "
echo '[GOS] Stopping Super-LIO & rosbag2 with graceful SIGINT (merging fragments & flushing bag)...'
PIDS=\$(ps -eo pid=,comm=,args= | awk '\$2 != \"bash\" && \$2 != \"sh\" && \$2 != \"awk\" && \$0 ~ /(super_lio_node|ros2 bag record|odom_to_tf\.py|ros2 launch (scan_planner|super_lio))/ {print \$1}')
if [[ -n \"\${PIDS}\" ]]; then
  echo \"\${PIDS}\" | xargs -r kill -INT 2>/dev/null || true
fi

for i in \$(seq 1 45); do
  ALIVE=\$(ps -eo comm=,args= | awk '\$1 != \"bash\" && \$1 != \"sh\" && \$1 != \"awk\" && \$0 ~ /(super_lio_node|ros2 bag record)/ {print \$0}')
  if [[ -z \"\${ALIVE}\" ]]; then
    echo \"[OK] super_lio_node & ros2 bag record exited cleanly after \${i}s.\"
    break
  fi
  sleep 1
done

if [[ -n \"\${ALIVE}\" ]]; then
  echo '[ERROR] Merge or recording is still active. Check status before reading the map.' >&2
  exit 1
fi

echo '--- Super-LIO save & timing summary ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step0_mapping.log | tail -n 25 || true
echo '---------------------------------------'

python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/save_map.py --pcd \"${map_path}\"
echo ''
echo '[DONE] Saved artifacts on GOS:'
echo \"  PCD    : ${map_path}\"
echo \"    ./scripts/m20_pc.sh pull-map ${map_stem}.pcd\"
if [[ -f /ws/data/logs/.active_bag_path && \$(cat /ws/data/logs/.active_map_name) == '${map_stem}' ]]; then
  BAG_PATH=\$(cat /ws/data/logs/.active_bag_path)
  if [[ -z \"\$BAG_PATH\" ]]; then
    echo '  Rosbag : disabled'
  elif [[ -s \"\$BAG_PATH/metadata.yaml\" ]]; then
    du -sh \"\$BAG_PATH\"
    echo \"    ./scripts/m20_pc.sh pull-bag \$(basename \"\$BAG_PATH\")\"
  else
    echo '[WARN] Bag metadata missing. Check logs bag before using this recording.' >&2
  fi
else
  echo '[WARN] No matching recording session. Check status for saved bags.' >&2
fi
"
}

cmd_reloc_start() {
  local pcd_arg=""
  local init_pose=""
  local positional=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)       [[ $# -ge 2 ]] || { echo "[ERROR] --pcd requires a value" >&2; exit 2; }; pcd_arg="$2"; shift 2 ;;
      --init-pose) [[ $# -ge 2 ]] || { echo "[ERROR] --init-pose requires a value" >&2; exit 2; }; init_pose="$2"; shift 2 ;;
      *)           positional+=("$1"); shift ;;
    esac
  done
  [[ -z "${pcd_arg}" && ${#positional[@]} -ge 1 ]] && pcd_arg="${positional[0]}"
  pcd_arg="$(resolve_gos_pcd "${pcd_arg}")"
  local map_dir map_name init_arg=""
  map_dir="$(dirname "${pcd_arg}")"
  map_name="$(basename "${pcd_arg}")"
  [[ -n "${init_pose}" ]] && init_arg="init_pose:=${init_pose}"

  ensure_container
  ensure_imu_relay
  stop_workloads

  run_in_container "
if [[ ! -f \"${pcd_arg}\" ]]; then
  echo '[ERROR] Prior PCD map not found: ${pcd_arg}' >&2
  echo '        Available maps in /ws/data/maps/:' >&2
  ls -1 /ws/data/maps/*.pcd 2>/dev/null || echo '        (none)' >&2
  exit 1
fi
echo '[GOS] Launching background Super-LIO relocalization on ${pcd_arg} (init_pose=${init_pose:-0,0,0,0,0,0})...'
nohup ros2 launch super_lio m20_relocation.launch.py \"launch-prefix:=python3 scripts/m20_cpu.py\" \
  imu_topic:=/m20/imu save_map_dir:=${map_dir} map_name:=${map_name} ${init_arg} rviz:=false \
  </dev/null >/ws/data/logs/reloc.log 2>&1 &
LAUNCH_PID=\$!
if [[ -f /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/odom_to_tf.py ]]; then
  nohup python3 scripts/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/odom_to_tf.py \
    --ros-args -p odom_topic:=/lio/odom -p parent_frame:=world -p child_frame:=base_link \
    </dev/null >/ws/data/logs/odom_to_tf.log 2>&1 &
fi
sleep 4
grep -v 'ddsi_udp_conn_write' /ws/data/logs/reloc.log | tail -n 20 || true
if ! kill -0 \"\$LAUNCH_PID\" 2>/dev/null || grep -Eq 'process has died|Caught exception in launch|executable .* not found' /ws/data/logs/reloc.log; then
  echo '[ERROR] Startup failed. Check reloc.log and stop remaining workloads.' >&2
  exit 1
fi
echo 'Relocalization launch started. Check /lio/odom and pose alignment.'
"
}

cmd_route_record() {
  local raw_name="route_1f_2f"
  local pcd_arg=""
  local auto_dist="0.0"
  local positional=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --auto-dist) [[ $# -ge 2 ]] || { echo "[ERROR] --auto-dist requires a value" >&2; exit 2; }; auto_dist="$2"; shift 2 ;;
      --pcd)       [[ $# -ge 2 ]] || { echo "[ERROR] --pcd requires a value" >&2; exit 2; }; pcd_arg="$2"; shift 2 ;;
      *)           positional+=("$1"); shift ;;
    esac
  done
  [[ ${#positional[@]} -ge 1 ]] && raw_name="${positional[0]}"
  [[ -z "${pcd_arg}" && ${#positional[@]} -ge 2 ]] && pcd_arg="${positional[1]}"
  pcd_arg="$(resolve_gos_pcd "${pcd_arg}")"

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
python3 scripts/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/route_recorder.py \
  --odom /lio/odom --body-height ${DEFAULT_BODY_HEIGHT} --frame-id world \
  --auto-dist ${auto_dist} --output \"${out_yaml}\"

if [[ -f \"${out_yaml}\" ]]; then
  echo '[GOS] Generating reversed return route: ${rev_yaml}'
  python3 scripts/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/route_recorder.py \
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
  local pcd_arg=""
  local port="8088"
  local positional=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)  [[ $# -ge 2 ]] || { echo "[ERROR] --pcd requires a value" >&2; exit 2; }; pcd_arg="$2"; shift 2 ;;
      --port) [[ $# -ge 2 ]] || { echo "[ERROR] --port requires a value" >&2; exit 2; }; port="$2"; shift 2 ;;
      *)      positional+=("$1"); shift ;;
    esac
  done
  [[ -z "${pcd_arg}" && ${#positional[@]} -ge 1 ]] && pcd_arg="${positional[0]}"
  [[ ${#positional[@]} -ge 2 ]] && port="${positional[1]}"
  pcd_arg="$(resolve_gos_pcd "${pcd_arg}")"
  ensure_container
  run_in_container "
if [[ ! -f \"${pcd_arg}\" ]]; then
  echo '[ERROR] Prior PCD map not found: ${pcd_arg}' >&2
  echo '        Available maps in /ws/data/maps/:' >&2
  ls -1 /ws/data/maps/*.pcd 2>/dev/null || echo '        (none)' >&2
  exit 1
fi
ps -eo pid=,comm=,args= | awk '\$2 != \"bash\" && \$2 != \"sh\" && \$2 != \"awk\" && \$0 ~ /map_route_editor\.py/ {print \$1}' | xargs -r kill -INT 2>/dev/null || true
sleep 1
ps -eo pid=,comm=,args= | awk '\$2 != \"bash\" && \$2 != \"sh\" && \$2 != \"awk\" && \$0 ~ /map_route_editor\.py/ {print \$1}' | xargs -r kill -TERM 2>/dev/null || true
sleep 1
echo \"[GOS] Starting Web Map Route Editor on port ${port} (pcd=${pcd_arg})...\"
nohup python3 scripts/m20_cpu.py python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/map_route_editor.py \
  --pcd \"${pcd_arg}\" --maps-dir /ws/data/maps --routes-dir /ws/data/routes \
  --body-height ${DEFAULT_BODY_HEIGHT} --frame-id world --odom /lio/odom --port \"${port}\" \
  </dev/null >/ws/data/logs/editor.log 2>&1 &
LAUNCH_PID=\$!
sleep 2
tail -n 15 /ws/data/logs/editor.log || true
if ! kill -0 \"\$LAUNCH_PID\" 2>/dev/null || grep -Eq 'process has died|Caught exception in launch|executable .* not found' /ws/data/logs/editor.log; then
  echo '[ERROR] Startup failed. Check editor.log and stop remaining workloads.' >&2
  exit 1
fi
echo 'Open in browser: http://${GOS_HOST}:${port}'
"
}

cmd_nav() {
  local mode_kind="$1"
  shift
  local pcd=""
  local route=""
  local gait="basic"
  local body_height="${DEFAULT_BODY_HEIGHT}"
  local editor_port="8088"
  local no_editor=false
  local auto_gait="true"
  local stair_up_vx="0.0"
  local stair_skeleton=""
  local init_pose=""
  local zones_file=""
  local positional=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)            [[ $# -ge 2 ]] || { echo "[ERROR] --pcd requires a value" >&2; exit 2; }; pcd="$2"; shift 2 ;;
      --route)          [[ $# -ge 2 ]] || { echo "[ERROR] --route requires a value" >&2; exit 2; }; route="$2"; shift 2 ;;
      --gait)           [[ $# -ge 2 ]] || { echo "[ERROR] --gait requires a value" >&2; exit 2; }; gait="$2"; shift 2 ;;
      --body-height)    [[ $# -ge 2 ]] || { echo "[ERROR] --body-height requires a value" >&2; exit 2; }; body_height="$2"; shift 2 ;;
      --port)           [[ $# -ge 2 ]] || { echo "[ERROR] --port requires a value" >&2; exit 2; }; editor_port="$2"; shift 2 ;;
      --no-editor)      no_editor=true; shift ;;
      --auto-gait)      [[ $# -ge 2 ]] || { echo "[ERROR] --auto-gait requires a value" >&2; exit 2; }; auto_gait="$2"; shift 2 ;;
      --stair-up-vx)
        if [[ $# -lt 2 || ! "${2:-}" =~ ^(0([.]0+)?|0?[.](1[5-9]|[2-6][0-9]?|70?))$ ]]; then
          echo "[ERROR] --stair-up-vx expects 0 or 0.15..0.70 m/s" >&2
          exit 2
        fi
        stair_up_vx="$2"; shift 2 ;;
      --stair-skeleton) [[ $# -ge 2 ]] || { echo "[ERROR] --stair-skeleton requires a value" >&2; exit 2; }; stair_skeleton="$2"; shift 2 ;;
      --init-pose)      [[ $# -ge 2 ]] || { echo "[ERROR] --init-pose requires a value" >&2; exit 2; }; init_pose="$2"; shift 2 ;;
      --zones)          [[ $# -ge 2 ]] || { echo "[ERROR] --zones requires a value" >&2; exit 2; }; zones_file="$2"; shift 2 ;;
      --*)
        echo "[ERROR] Unknown nav argument: $1" >&2
        exit 2
        ;;
      *)
        positional+=("$1"); shift ;;
    esac
  done

  [[ -z "${pcd}" && ${#positional[@]} -ge 1 ]] && pcd="${positional[0]}"
  [[ -z "${route}" && ${#positional[@]} -ge 2 ]] && route="${positional[1]}"

  if [[ "${mode_kind}" == "live" && -z "${pcd}" ]]; then
    echo "[ERROR] nav-live requires an explicit field map (--pcd). No example map will be selected." >&2
    exit 2
  fi
  pcd="$(resolve_gos_pcd "${pcd}")"
  route="$(resolve_gos_route "${route}")"
  if [[ -n "${stair_skeleton}" && "${stair_skeleton}" != /* ]]; then
    stair_skeleton="/ws/data/routes/${stair_skeleton}"
  fi
  if [[ -n "${zones_file}" && "${zones_file}" != /* ]]; then
    zones_file="/ws/data/routes/${zones_file}"
  fi

  local bridge_flag="--dryrun"
  if [[ "${mode_kind}" == "live" ]]; then
    bridge_flag="--live-chassis"
    echo "========================================================================"
    echo " [LIVE CHASSIS MODE] Will publish /GAIT (${gait}, auto=${auto_gait}) and /NAV_CMD!"
    echo " Flat vx <= 0.55 m/s | stair fallback 0.15 m/s | vy <= 0.35 m/s | vyaw <= 0.55 rad/s"
    echo " Verify BEFORE robot moves:"
    echo "   1. NOS (10.21.31.106) original planner.service is STOPPED."
    echo "   2. Robot is in Navigation Mode + RL(17) and stationary for gait switch."
    echo "   3. Safety spotter holds remote controller & E-stop at all times."
    echo "   4. Use the physical E-stop for emergencies. Web and SSH depend on the network."
    echo "========================================================================"
  fi

  echo "[NAV] straight stair ascent target ${stair_up_vx} m/s (0 disables boost)"
  local extra_flags=(--stair-up-vx "${stair_up_vx}")
  [[ -n "${route}" ]] && extra_flags+=(--route "${route}")
  [[ "${no_editor}" == "true" ]] && extra_flags+=(--no-editor)
  [[ -n "${editor_port}" ]] && extra_flags+=(--editor-port "${editor_port}")
  [[ -n "${auto_gait}" ]] && extra_flags+=(--auto-gait "${auto_gait}")
  [[ -n "${stair_skeleton}" ]] && extra_flags+=(--stair-skeleton "${stair_skeleton}")
  [[ -n "${init_pose}" ]] && extra_flags+=(--init-pose "${init_pose}")
  [[ -n "${zones_file}" ]] && extra_flags+=(--zones "${zones_file}")

  local extra_flags_escaped=""
  local flag_item
  for flag_item in "${extra_flags[@]}"; do
    extra_flags_escaped+=" $(printf '%q' "${flag_item}")"
  done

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
  echo '        Available maps in /ws/data/maps/:' >&2
  ls -1 /ws/data/maps/*.pcd 2>/dev/null || echo '        (none)' >&2
  exit 1
fi
if [[ -n \"${route}\" ]]; then
  if [[ ! -f \"${route}\" ]]; then
    echo '[ERROR] Mode 3 route YAML not found: ${route}' >&2
    echo '        Available routes in /ws/data/routes/:' >&2
    ls -1 /ws/data/routes/*.yaml 2>/dev/null || echo '        (none)' >&2
    exit 1
  fi
  echo '[GOS] Validating preloaded route before launch...'
  python3 /ws/SCAN-Planner-Ros2/src/planner/plan_manage/scripts/validate_route.py --check-corridor \
    --route \"${route}\" --pcd \"${pcd}\"
else
  echo '[GOS] Interactive Web Editor mode: robot will hold in WAIT_TARGET until you send a goal/path from browser.'
fi

echo \"[GOS] Launching Step 1 Mode 3 navigation (${mode_kind}, gait=${gait}, auto_gait=${auto_gait}) in background...\"
nohup ./deploy.sh --mode real --step step1 --skip-build --no-rviz --no-imu-relay \
  --pcd \"${pcd}\" --body-height \"${body_height}\" \
  --gait \"${gait}\" ${bridge_flag}${extra_flags_escaped} --real-confirm \
  </dev/null >/ws/data/logs/step1_nav.log 2>&1 &

LAUNCH_PID=\$!
sleep 4
echo '--- Recent Step 1 log (filtered) ---'
grep -v 'ddsi_udp_conn_write' /ws/data/logs/step1_nav.log | tail -n 25 || true
echo '------------------------------------'
if ! kill -0 \"\$LAUNCH_PID\" 2>/dev/null || grep -Eq 'process has died|Caught exception in launch|executable .* not found' /ws/data/logs/step1_nav.log; then
  echo '[ERROR] Startup failed. Check step1_nav.log and stop remaining workloads.' >&2
  exit 1
fi
echo 'Step 1 launch started. Verify localization, bridge and check-plan before execution.'
if [[ \"${no_editor}\" != \"true\" ]]; then
  echo \"     Web Map Editor : http://${GOS_HOST}:${editor_port}\"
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
  local target="step1"
  local follow=false
  while [[ $# -gt 0 ]]; do
    case "$1" in
      -f|--follow) follow=true; shift ;;
      *)           target="$1"; shift ;;
    esac
  done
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
  if [[ "${follow}" == "true" ]]; then
    run_in_container_tty "
if [[ ! -f \"${logfile}\" ]]; then
  echo '(log file not created yet: ${logfile})'
  exit 0
fi
tail -n 40 -f \"${logfile}\" | grep --line-buffered -v 'ddsi_udp_conn_write'
"
  else
    run_in_container "
if [[ ! -f \"${logfile}\" ]]; then
  echo '(log file not created yet: ${logfile})'
  exit 0
fi
grep -v 'ddsi_udp_conn_write' \"${logfile}\" | tail -n 50
"
  fi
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

cmd_hub() {
  local action="${1:-status}"
  local hub_py="${REPO_DIR}/scripts/m20_web_supervisor.py"
  local log_file="${DATA_HOST_DIR}/logs/hub_8090.log"
  mkdir -p "${DATA_HOST_DIR}/logs"
  case "${action}" in
    start)
      pkill -f 'm20_web_supervisor\.py' 2>/dev/null || true
      sleep 1
      nohup python3 "${hub_py}" </dev/null >"${log_file}" 2>&1 &
      sleep 1
      if curl -sf http://127.0.0.1:8090/api/hub/status >/dev/null 2>&1; then
        echo "[OK] M20 Web Control Hub running at http://10.21.31.104:8090 (log: ${log_file})"
      else
        echo "[ERROR] Failed to start M20 Web Control Hub. Check ${log_file}" >&2
        exit 1
      fi
      ;;
    stop)
      pkill -f 'm20_web_supervisor\.py' 2>/dev/null || true
      echo "[OK] Stopped M20 Web Control Hub (:8090)."
      ;;
    status)
      if pgrep -fa 'm20_web_supervisor\.py' >/dev/null 2>&1; then
        echo "[OK] M20 Web Control Hub (:8090) is running."
        curl -s http://127.0.0.1:8090/api/hub/status | head -c 300; echo ""
      else
        echo "[INFO] M20 Web Control Hub (:8090) is not running. Start with: ./scripts/m20_gos.sh hub-start"
      fi
      ;;
  esac
}

SUBCMD="${1:-help}"
shift || true

case "${SUBCMD}" in
  up)           cmd_up "$@" ;;
  build)        cmd_build "$@" ;;
  check)        cmd_check "$@" ;;
  check-chassis) cmd_check_chassis "$@" ;;
  check-plan)   cmd_check_plan "$@" ;;
  map-start)    cmd_map_start "$@" ;;
  map-stop)     cmd_map_stop "$@" ;;
  reloc-start)  cmd_reloc_start "$@" ;;
  route-record) cmd_route_record "$@" ;;
  editor)       cmd_editor "$@" ;;
  nav-dryrun)   cmd_nav "dryrun" "$@" ;;
  nav-live)     cmd_nav "live" "$@" ;;
  stop)         stop_workloads ;;
  down)         cmd_down "$@" ;;
  cpu)          run_in_container 'python3 scripts/m20_cpu.py --report' ;;
  status)       cmd_status ;;
  logs)         cmd_logs "$@" ;;
  hub-start)    cmd_hub "start" ;;
  hub-stop)     cmd_hub "stop" ;;
  hub-status)   cmd_hub "status" ;;
  shell)        cmd_shell ;;
  -h|--help|help) print_help ;;
  *)
    echo "[ERROR] Unknown command: ${SUBCMD}" >&2
    print_help
    exit 2
    ;;
esac
