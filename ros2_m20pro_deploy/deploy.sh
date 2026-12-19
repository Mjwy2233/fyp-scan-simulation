#!/usr/bin/env bash
# ==============================================================================
# SCAN-Planner ROS 2 环境隔离一键构建与启动部署脚本 (deploy.sh)
# 适配实车：云深处 山猫 M20 Pro + Super-LIO (已集成于 src/localization/) + Mode 3 全程 3D 路线
#
# 功能说明 / Purpose:
#   - 严格保持环境隔离：仅在当前独立 ROS 2 工作空间内执行 `colcon build` 与局部 `source`，
#     绝不修改宿主机 `/opt/ros/*`、全局 Python 环境或 `~/.bashrc`。
#   - 支持 `--mode sim`（电脑端仿真链路演练）与 `--mode real`（山猫 M20 Pro 真机部署）。
#   - 真机全程统一使用 Mode 3（网页或 YAML 发布连续 3D 参考路径）+ Super-LIO 重定位 + base_link 过滤 +
#     `Twist -> /NAV_CMD` 桥接（默认 `--dryrun` 空跑，需显式 `--live-chassis` 才发 `/NAV_CMD`）。
#
# 常用运行示例 / Usage Examples:
#   1. 电脑端一键编译并运行跨层 3D 演示 (Mode 3 + map.pcd + RViz):
#        ./deploy.sh --mode sim --step demo3d
#   2. 在 GOS (10.21.31.104) 容器内（docker run --cpuset-cpus=4-7 ...）全量编译:
#        ./deploy.sh --mode real --build --build-only
#   3. 真机 Step 0 建图 (Super-LIO + rosbag2，结束后 Ctrl+C 自动落盘，再跑 save_map.py 校验):
#        ./deploy.sh --mode real --step step0 --no-rviz --real-confirm
#   4. 真机 Step 1 S1b 静态重定位 + 空跑 (/cmd_vel_dryrun，不发 /NAV_CMD):
#        ./deploy.sh --mode real --step step1 \
#          --pcd /ws/data/maps/building_1f_2f.pcd \
#          --route /ws/data/routes/route_1f_2f.yaml \
#          --dryrun --no-rviz --real-confirm
#   5. 真机 Step 1 闭环下发 /NAV_CMD（确认 S1b 通过、已停 NOS planner.service、已切导航模式+RL控制）:
#        ./deploy.sh --mode real --step step1 \
#          --pcd /ws/data/maps/building_1f_2f.pcd \
#          --route /ws/data/routes/route_1f_2f.yaml \
#          --gait stair --live-chassis --no-rviz --real-confirm
# ==============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="${SCRIPT_DIR}"

MODE="sim"
STEP="step1"
BUILD_POLICY="auto"       # auto | all | fast | skip
BUILD_ONLY=false
CHECK_ENV_ONLY=false
ENABLE_RVIZ=true
PCD_FILE=""
ROUTE_FILE=""
NAVI_MODE=""
BODY_HEIGHT=""
CONTROLLER_MODE=""
CMD_VEL_TOPIC=""
SLAM_BACKEND=""
ENABLE_FUSION=""
BRIDGE_DRYRUN=""          # "" -> follow YAML (real default: true); true | false
DEFAULT_GAIT=""
AUTO_SET_GAIT=""
ENABLE_MAP_EDITOR=""
EDITOR_PORT=""
STAIR_UP_VX="0.0"
STAIR_SKELETON=""
INIT_POSE=""
ZONES_FILE=""
ENABLE_IMU_RELAY=""       # "" -> follow YAML (real default: true); false when managed by m20_gos.sh
IMU_TOPIC=""
BAG_MODE=""
REAL_CONFIRM=false
ROS_DISTRO_PREF="${ROS_DISTRO:-humble}"
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
RMW_IMPL_USER="${RMW_IMPLEMENTATION:-}"

print_help() {
  cat <<'EOF'
Usage: ./deploy.sh [OPTIONS]

Options:
  --mode <sim|real>           运行模式 (默认: sim)
  --step <step0|step1|demo3d> 启动流水线 (默认: step1)
                                step0  = Super-LIO 建图 + world->base_link TF + rosbag2 录制
                                step1  = Super-LIO 重定位 + Mode 3 3D 路线导航 + /NAV_CMD 桥接
                                demo3d = 仿真跨层 3D 坡道演示 (Mode 3 + map.pcd)
  --build                     全量构建工作空间 (含 drdds, basic, super_lio, scan_planner)
  --fast-build                仅增量构建 scan_planner 主包
  --skip-build                跳过构建直接启动
  --build-only                仅完成隔离构建后退出，不拉起节点
  --check-env                 仅执行只读环境与依赖自检
  --no-rviz                   不启动 RViz2 (RK3588 真机建议启用以降低 CPU 占用)
  --pcd <path>                指定先验 PCD 地图绝对路径 (重定位、网页与可选 RViz)
  --route <path>              指定 Mode 3 连续 3D 地面路线 YAML 路径 (同 --reference-path)
  --reference-path <path>     同 --route，透传至 reference_path_file
  --body-height <m>           覆盖机身原点离地高度 (M20 默认 0.50，需与路线录制一致)
  --init-pose <x,y,z,r,p,y>   Super-LIO 重定位初值 'x,y,z,roll_deg,pitch_deg,yaw_deg' (非原点起跑如楼梯口时用)
  --zones <path>              楼梯间范围 JSON 路径 (默认自动匹配 <routes_dir>/<pcd_stem>.stairwell_zones.json)
  --navi-mode <1|3>           覆盖导航模式 (真机主线默认 3)
  --controller <closed_loop|open_loop>  覆盖仿真控制器模式 (真机固定 closed_loop)
  --cmd-vel <topic>           覆盖控制器输出话题 (默认 /cmd_vel)
  --dryrun                    强制桥接空跑模式 (仅发 /cmd_vel_dryrun，不发 /NAV_CMD)
  --live-chassis              关闭空跑，允许桥接向 /NAV_CMD 下发速度 (需先通过 S1b 验收)
  --gait <flat|stair>         桥接目标与默认步态 (stair=0x3003 / flat=0x3002，默认 flat，已标定楼梯区自动切 stair)
  --auto-gait <true|false>    实车 RL 静止时是否自动发 /GAIT 切至目标步态 (默认 true)
  --no-editor                 关闭机载 Web 地图选点编辑器
  --editor-port <port>        Web 地图选点编辑器监听端口 (默认 8088)
  --stair-up-vx <m/s>         直线上楼巡航目标（0 关闭，或 0.15..0.70）
  --stair-skeleton <path>     跨楼层单点目标使用的楼梯中轴骨架 YAML 路径
  --slam-backend <name>       覆盖定位后端 (默认 super_lio；可选 external)
  --enable-fusion <true|false> 覆盖双雷达融合开关 (GOS 直连 /LIDAR/POINTS 默认 false)
  --bag <lite|off|raw>        step0 录包，默认只录 IMU 与里程计，off 关闭，raw 加录点云
  --no-imu-relay              不自动拉起 FastDDS /IMU->/m20/imu 转发 (外部已由 m20_gos.sh 启动时用)
  --imu-topic <topic>         覆盖 Super-LIO 订阅的 IMU 话题 (真机默认 /m20/imu)
  --domain-id <int>           局部设置 ROS_DOMAIN_ID (山猫 M20 Pro 默认 0)
  --real-confirm              真机启动确认参数
  -h, --help                  显示本帮助信息
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)                   MODE="$2"; shift 2 ;;
    --step)                   STEP="$2"; shift 2 ;;
    --build|--rebuild)        BUILD_POLICY="all"; shift ;;
    --fast-build)             BUILD_POLICY="fast"; shift ;;
    --skip-build)             BUILD_POLICY="skip"; shift ;;
    --build-only)             BUILD_ONLY=true; shift ;;
    --check-env)              CHECK_ENV_ONLY=true; shift ;;
    --no-rviz)                ENABLE_RVIZ=false; shift ;;
    --pcd)                    PCD_FILE="$2"; shift 2 ;;
    --route|--reference-path) ROUTE_FILE="$2"; shift 2 ;;
    --body-height)            BODY_HEIGHT="$2"; shift 2 ;;
    --navi-mode)              NAVI_MODE="$2"; shift 2 ;;
    --controller)             CONTROLLER_MODE="$2"; shift 2 ;;
    --cmd-vel)                CMD_VEL_TOPIC="$2"; shift 2 ;;
    --dryrun)                 BRIDGE_DRYRUN="true"; shift ;;
    --live-chassis)           BRIDGE_DRYRUN="false"; shift ;;
    --gait)                   DEFAULT_GAIT="$2"; shift 2 ;;
    --auto-gait)              AUTO_SET_GAIT="$2"; shift 2 ;;
    --no-editor)              ENABLE_MAP_EDITOR="false"; shift ;;
    --editor-port)            EDITOR_PORT="$2"; shift 2 ;;
    --stair-up-vx)            STAIR_UP_VX="$2"; shift 2 ;;
    --stair-skeleton)         STAIR_SKELETON="$2"; shift 2 ;;
    --init-pose)              INIT_POSE="$2"; shift 2 ;;
    --zones)                  ZONES_FILE="$2"; shift 2 ;;
    --slam-backend)           SLAM_BACKEND="$2"; shift 2 ;;
    --enable-fusion)          ENABLE_FUSION="$2"; shift 2 ;;
    --no-imu-relay)           ENABLE_IMU_RELAY="false"; shift ;;
    --bag)
      case "${2:-}" in
        lite|off|raw) BAG_MODE="$2"; shift 2 ;;
        *) echo "[ERROR] --bag requires lite, off or raw." >&2; exit 2 ;;
      esac ;;
    --imu-topic)              IMU_TOPIC="$2"; shift 2 ;;
    --domain-id)              DOMAIN_ID="$2"; shift 2 ;;
    --real-confirm)           REAL_CONFIRM=true; shift ;;
    -h|--help)                print_help; exit 0 ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      print_help
      exit 2
      ;;
  esac
done

if [[ "${MODE}" != "sim" && "${MODE}" != "real" ]]; then
  echo "[ERROR] --mode must be 'sim' or 'real' (got '${MODE}')" >&2
  exit 2
fi
if [[ -n "${BAG_MODE}" && "${STEP}" != "step0" ]]; then
  echo "[ERROR] --bag applies only to step0 mapping." >&2
  exit 2
fi
if [[ "${STEP}" != "step0" && "${STEP}" != "step1" && "${STEP}" != "demo3d" ]]; then
  echo "[ERROR] --step must be 'step0', 'step1', or 'demo3d' (got '${STEP}')" >&2
  exit 2
fi

# ------------------------------------------------------------------------------
# 1. 局部加载系统 ROS 2 Underlay
# ------------------------------------------------------------------------------
ROS_SETUP="/opt/ros/${ROS_DISTRO_PREF}/setup.bash"
if [[ ! -f "${ROS_SETUP}" ]]; then
  for distro in humble foxy jazzy iron; do
    if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
      ROS_DISTRO_PREF="${distro}"
      ROS_SETUP="/opt/ros/${distro}/setup.bash"
      break
    fi
  done
fi

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "[ERROR] No ROS 2 installation found under /opt/ros/." >&2
  exit 1
fi

export ROS_DOMAIN_ID="${DOMAIN_ID}"
if [[ -n "${RMW_IMPL_USER}" ]]; then
  export RMW_IMPLEMENTATION="${RMW_IMPL_USER}"
elif [[ "${MODE}" == "real" ]]; then
  # GOS 真机主线默认 CycloneDDS (实测直收宿主机 DrDDS /LIDAR/POINTS 10Hz + 转发 /m20/imu 200Hz)
  if [[ -d "/opt/ros/${ROS_DISTRO_PREF}/share/rmw_cyclonedds_cpp" ]]; then
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    if [[ -z "${CYCLONEDDS_URI:-}" && -f "${WS_ROOT}/docker/cyclonedds_m20.xml" ]]; then
      export CYCLONEDDS_URI="file://${WS_ROOT}/docker/cyclonedds_m20.xml"
    fi
  elif [[ "${BUILD_ONLY}" == "true" || "${CHECK_ENV_ONLY}" == "true" ]]; then
    echo "[WARN] ros-${ROS_DISTRO_PREF}-rmw-cyclonedds-cpp not installed on this host; falling back to rmw_fastrtps_cpp for build/check." >&2
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
  else
    echo "[ERROR] Real-robot mode requires ros-${ROS_DISTRO_PREF}-rmw-cyclonedds-cpp." >&2
    echo "        Install via './scripts/setup_env.sh --real' or run inside the GOS Docker container ('./scripts/m20_gos.sh up')." >&2
    exit 1
  fi
else
  export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
fi
export COLCON_LOG_PATH="${WS_ROOT}/log"

# shellcheck disable=SC1090
source "${ROS_SETUP}"

echo "========================================================================"
echo " SCAN-Planner Isolated Deployment (Lynx M20 Pro + Super-LIO + Mode 3)"
echo "   Workspace         : ${WS_ROOT}"
echo "   ROS 2 Distro      : ${ROS_DISTRO_PREF}"
echo "   RMW / Domain ID   : ${RMW_IMPLEMENTATION} / ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "   Mode / Step       : mode=${MODE} | step=${STEP} | rviz=${ENABLE_RVIZ}"
echo "========================================================================"

check_cmd() {
  if ! command -v "$1" >/dev/null 2>&1; then
    echo "[ERROR] Required command '$1' is not available in PATH." >&2
    return 1
  fi
}

check_cmd ros2
check_cmd colcon
check_cmd python3

if [[ "${CHECK_ENV_ONLY}" == "true" ]]; then
  echo "[OK] ROS 2 underlay, colcon, and python3 verified."
  if [[ -f "${WS_ROOT}/install/local_setup.bash" ]]; then
    echo "[OK] Isolated workspace overlay exists: ${WS_ROOT}/install"
  else
    echo "[INFO] Workspace not built yet; run ./deploy.sh --build --build-only first."
  fi
  exit 0
fi

# ------------------------------------------------------------------------------
# 2. 独立工作空间编译
# ------------------------------------------------------------------------------
build_workspace() {
  local scope="$1"
  local symlink_flag="--symlink-install"

  if ln -s "${WS_ROOT}/README.md" "${WS_ROOT}/.symlink_check_tmp" 2>/dev/null; then
    rm -f "${WS_ROOT}/.symlink_check_tmp"
  else
    echo "[WARN] Filesystem does not support symlinks; falling back to standard install."
    symlink_flag=""
  fi

  # Ensure all Python node scripts & shell entrypoints are executable (protects against zip downloads + --symlink-install)
  chmod +x "${WS_ROOT}/deploy.sh" "${WS_ROOT}/scripts"/*.sh \
    "${WS_ROOT}/src/planner/plan_manage/scripts"/*.py 2>/dev/null || true

  cd "${WS_ROOT}"
  # Do not let each real-robot package start an independent full CPU build.
  local build_args=()
  if [[ "${MODE}" == "real" ]]; then
    build_args+=(--executor sequential)
    export MAKEFLAGS="${MAKEFLAGS:--j2}"
    export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
  fi
  if [[ "${scope}" == "fast" ]]; then
    echo "[BUILD] Incrementally building package 'scan_planner'..."
    local test_flag="-DBUILD_TESTING=ON"
    [[ "${MODE}" == "real" ]] && test_flag="-DBUILD_TESTING=OFF"
    # shellcheck disable=SC2086
    colcon build ${symlink_flag} "${build_args[@]}" \
      --packages-select scan_planner \
      --cmake-args -DCMAKE_BUILD_TYPE=Release "${test_flag}" "-DRMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
  elif [[ "${MODE}" == "real" ]]; then
    echo "[BUILD] Building real-robot packages (drdds, basic, super_lio, planner, map_generator)..."
    # shellcheck disable=SC2086
    colcon build ${symlink_flag} "${build_args[@]}" \
      --packages-select drdds basic super_lio scan_planner_msgs plan_env \
        path_searching bspline_opt traj_utils scan_planner map_generator \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "-DRMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
  else
    echo "[BUILD] Building full isolated workspace (drdds, basic, super_lio, planner, simulator)..."
    # shellcheck disable=SC2086
    colcon build ${symlink_flag} "${build_args[@]}" \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "-DRMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
  fi
}

if [[ "${BUILD_POLICY}" == "all" ]]; then
  build_workspace "all"
elif [[ "${BUILD_POLICY}" == "fast" ]]; then
  build_workspace "fast"
elif [[ "${BUILD_POLICY}" == "auto" ]]; then
  if [[ ! -f "${WS_ROOT}/install/local_setup.bash" ]] || \
     [[ ! -x "${WS_ROOT}/install/super_lio/lib/super_lio/super_lio_node" ]]; then
    build_workspace "all"
  elif [[ ! -x "${WS_ROOT}/install/scan_planner/lib/scan_planner/base_link_cloud_filter_node" ]]; then
    build_workspace "fast"
  else
    echo "[INFO] Isolated workspace already built (use --fast-build or --build to recompile)."
  fi
fi

# shellcheck disable=SC1091
source "${WS_ROOT}/install/local_setup.bash"

if [[ "${BUILD_ONLY}" == "true" ]]; then
  echo "[OK] Isolated build completed."
  exit 0
fi

# ------------------------------------------------------------------------------
# 3. 真机启动前精简核对
# ------------------------------------------------------------------------------
if [[ "${MODE}" == "real" ]]; then
  if [[ "${REAL_CONFIRM}" != "true" ]]; then
    cat <<'EOF'
[REAL-ROBOT CONFIRM REQUIRED] Pass '--real-confirm' to launch on Lynx M20 Pro hardware.
Quick checklist:
  1. Running ONLY on GOS (10.21.31.104, docker --cpuset-cpus=4-7) or external 10.21.31.x Humble host (never AOS/NOS).
  2. multicast-relay.service enabled on NOS (10.21.31.106) and rsdriver.service on GOS (10.21.31.104); keep send_separately=false.
  3. First run defaults to bridge_dryrun=true (/cmd_vel_dryrun); pass --live-chassis only after S1b passes
     and NOS planner.service is stopped.
EOF
    exit 3
  fi

  if pgrep -fa "scan_planner_node|super_lio_node|relocation_node|twist_to_nav_cmd_bridge" >/dev/null 2>&1; then
    echo "[WARN] Detected existing navigation/LIO processes running; make sure no stale nodes conflict." >&2
  fi
fi

if [[ "${ENABLE_RVIZ}" == "true" && -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo "[WARN] Neither DISPLAY nor WAYLAND_DISPLAY is set; disabling RViz2 automatically."
  ENABLE_RVIZ=false
fi

# ------------------------------------------------------------------------------
# 4. 启动对应流水线
# ------------------------------------------------------------------------------
launch_step() {
  local launch_file="$1"
  if [[ "${MODE}" == "real" && "${STEP}" != "demo3d" && -n "${M20_CPU_PROFILE:-}" ]]; then
    cd "${WS_ROOT}"
    LAUNCH_ARGS+=("launch-prefix:=python3 scripts/m20_cpu.py")
  fi
  echo "[LAUNCH] ros2 launch scan_planner ${launch_file} ${LAUNCH_ARGS[*]}"
  exec ros2 launch scan_planner "${launch_file}" "${LAUNCH_ARGS[@]}"
}

if [[ "${STEP}" == "step0" ]]; then
  LAUNCH_ARGS=(
    "mode:=${MODE}"
    "enable_rviz:=${ENABLE_RVIZ}"
  )
  [[ -n "${SLAM_BACKEND}" ]] && LAUNCH_ARGS+=("slam_backend:=${SLAM_BACKEND}")
  [[ -n "${ENABLE_FUSION}" ]] && LAUNCH_ARGS+=("enable_dual_lidar_fusion:=${ENABLE_FUSION}")
  [[ -n "${ENABLE_IMU_RELAY}" ]] && LAUNCH_ARGS+=("enable_imu_relay:=${ENABLE_IMU_RELAY}")
  [[ -n "${IMU_TOPIC}" ]] && LAUNCH_ARGS+=("imu_topic:=${IMU_TOPIC}")
  [[ -n "${PCD_FILE}" ]] && LAUNCH_ARGS+=("sim_pcd_file:=${PCD_FILE}")
  if ! grep -q 'DeclareLaunchArgument("bag_mode"' "${WS_ROOT}/install/scan_planner/share/scan_planner/launch/step0_mapping.launch.py"; then
    echo "[ERROR] Rebuild scan_planner before mapping. The installed launch file lacks bag mode support." >&2
    exit 1
  fi
  [[ -n "${BAG_MODE}" ]] && LAUNCH_ARGS+=("bag_mode:=${BAG_MODE}")
  launch_step step0_mapping.launch.py

elif [[ "${STEP}" == "demo3d" ]]; then
  DEMO_PCD="${PCD_FILE:-${WS_ROOT}/map.pcd}"
  DEMO_REF="${ROUTE_FILE:-${WS_ROOT}/src/planner/plan_manage/config/reference_path.map.yaml}"
  LAUNCH_ARGS=(
    "mode:=sim"
    "navi_mode:=3"
    "controller_mode:=open_loop"
    "pcd_map_file:=${DEMO_PCD}"
    "reference_path_file:=${DEMO_REF}"
    "enable_dual_lidar_fusion:=true"
    "enable_rviz:=${ENABLE_RVIZ}"
  )
  launch_step step1_navigation.launch.py

else
  LAUNCH_ARGS=(
    "mode:=${MODE}"
    "enable_rviz:=${ENABLE_RVIZ}"
  )
  [[ -n "${PCD_FILE}" ]] && LAUNCH_ARGS+=("pcd_map_file:=${PCD_FILE}")
  [[ -n "${ROUTE_FILE}" ]] && LAUNCH_ARGS+=("reference_path_file:=${ROUTE_FILE}")
  [[ -n "${BODY_HEIGHT}" ]] && LAUNCH_ARGS+=("body_height:=${BODY_HEIGHT}")
  [[ -n "${NAVI_MODE}" ]] && LAUNCH_ARGS+=("navi_mode:=${NAVI_MODE}")
  [[ -n "${CONTROLLER_MODE}" ]] && LAUNCH_ARGS+=("controller_mode:=${CONTROLLER_MODE}")
  [[ -n "${CMD_VEL_TOPIC}" ]] && LAUNCH_ARGS+=("cmd_vel_topic:=${CMD_VEL_TOPIC}")
  [[ -n "${SLAM_BACKEND}" ]] && LAUNCH_ARGS+=("localization_backend:=${SLAM_BACKEND}")
  [[ -n "${ENABLE_FUSION}" ]] && LAUNCH_ARGS+=("enable_dual_lidar_fusion:=${ENABLE_FUSION}")
  [[ -n "${ENABLE_IMU_RELAY}" ]] && LAUNCH_ARGS+=("enable_imu_relay:=${ENABLE_IMU_RELAY}")
  [[ -n "${IMU_TOPIC}" ]] && LAUNCH_ARGS+=("imu_topic:=${IMU_TOPIC}")
  [[ -n "${BRIDGE_DRYRUN}" ]] && LAUNCH_ARGS+=("bridge_dryrun:=${BRIDGE_DRYRUN}")
  [[ -n "${DEFAULT_GAIT}" ]] && LAUNCH_ARGS+=("default_gait:=${DEFAULT_GAIT}")
  [[ -n "${AUTO_SET_GAIT}" ]] && LAUNCH_ARGS+=("auto_set_gait:=${AUTO_SET_GAIT}")
  [[ -n "${ENABLE_MAP_EDITOR}" ]] && LAUNCH_ARGS+=("enable_map_editor:=${ENABLE_MAP_EDITOR}")
  [[ -n "${EDITOR_PORT}" ]] && LAUNCH_ARGS+=("editor_port:=${EDITOR_PORT}")
  LAUNCH_ARGS+=("stair_up_vx:=${STAIR_UP_VX}")
  [[ -n "${STAIR_SKELETON}" ]] && LAUNCH_ARGS+=("stair_skeleton_file:=${STAIR_SKELETON}")
  [[ -n "${INIT_POSE}" ]] && LAUNCH_ARGS+=("init_pose:=${INIT_POSE}")
  [[ -n "${ZONES_FILE}" ]] && LAUNCH_ARGS+=("stairwell_zones_file:=${ZONES_FILE}")
  launch_step step1_navigation.launch.py
fi
