#!/usr/bin/env bash
# ==============================================================================
# 山猫 M20 Pro 电脑端 / WSL 工作站统一总控脚本 (scripts/m20_pc.sh)
#
# 设计目标 / Purpose:
#   - 零硬编码个人路径：任意用户从 GitHub clone 后即可在 Ubuntu 22.04 / WSL2 直接运行。
#   - 与机载总控脚本 scripts/m20_gos.sh 对称分工：
#       * scripts/m20_pc.sh  -> 电脑端运行（环境配置、编译、测试、离线控制台、仿真、拉取/推送数据、NOS 切换）
#       * scripts/m20_gos.sh -> 机器狗 GOS (10.21.31.104) 运行（容器、建图、重定位、在线控制台、实车导航）
#
# 常用命令 / Quick Usage (在 PC/WSL 仓库根目录执行):
#   ./scripts/m20_pc.sh setup --check                  # 环境依赖自检 (或去掉 --check 自动安装)
#   ./scripts/m20_pc.sh build sim                      # 编译完整 PC 仿真+核心栈 (16 包)
#   ./scripts/m20_pc.sh test                           # 运行全部 Python 单元测试 (加 --colcon 含 C++ 测试)
#   ./scripts/m20_pc.sh editor <你的地图.pcd> 8088     # 启动电脑端离线 Web 控制台 (http://127.0.0.1:8088)
#   ./scripts/m20_pc.sh sim-route --pcd <你的地图.pcd> --route <你的路线.yaml>
#   ./scripts/m20_pc.sh sim-demo3d                     # 运行 3D 坡道 RViz 仿真演示
#   ./scripts/m20_pc.sh gos-list                       # 查看机载 GOS 已录地图、rosbag 与路线
#   ./scripts/m20_pc.sh pull-map [name|--latest|--all] # 从 GOS 拉取录好的 PCD 地图并自动校验
#   ./scripts/m20_pc.sh pull-bag [name|--latest|--all] # 从 GOS 拉取录好的 rosbag2 数据包
#   ./scripts/m20_pc.sh push-routes [file|--all]       # 将本地选好的路线 YAML & 楼梯框推送到 GOS
#   ./scripts/m20_pc.sh sync-code                      # 将本仓库代码增量同步至 GOS
#   ./scripts/m20_pc.sh nos-planner stop|start|status  # 停/启 NOS (10.21.31.106) 原厂 planner.service
#   ./scripts/m20_pc.sh gos <subcommand...>            # 远程转发调用 GOS 上的 ./scripts/m20_gos.sh
# ==============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

GOS_USER="${M20_GOS_USER:-user}"
GOS_HOST="${M20_GOS_HOST:-10.21.31.104}"
NOS_USER="${M20_NOS_USER:-user}"
NOS_HOST="${M20_NOS_HOST:-10.21.31.106}"
GOS_WS="${M20_GOS_WS:-/var/opt/robot/data/fyp_nav_ws}"
GOS_REPO_NAME="${M20_GOS_REPO_NAME:-SCAN-Planner-Ros2}"
GOS_REPO_DIR="${GOS_WS}/${GOS_REPO_NAME}"
GOS_DATA_DIR="${GOS_WS}/data"

LOCAL_MAPS_DIR="${REPO_DIR}/data/maps"
LOCAL_ROUTES_DIR="${REPO_DIR}/data/routes"
LOCAL_BAGS_DIR="${REPO_DIR}/data/bags"
LOCAL_SIM_DIR="${REPO_DIR}/data/sim_outputs"
DEFAULT_PCD="${LOCAL_MAPS_DIR}/stair_new2_204719.pcd"
DEFAULT_ROUTE="${LOCAL_ROUTES_DIR}/stage3_1f_to_2f_full.yaml"
DEFAULT_BODY_HEIGHT="0.50"

print_help() {
  cat <<EOF
山猫 M20 Pro 电脑端 / WSL 工作站统一总控脚本 (scripts/m20_pc.sh)

用法: ./scripts/m20_pc.sh <command> [args...]

【1. 环境准备、编译与测试】
  setup [--sim|--real|--gpu|--check]         检查或安装 Ubuntu 22.04 + ROS 2 Humble 依赖
  build [sim|real|fast]                      编译本工作空间 (sim=16包完整栈, real=10核心包, fast=仅scan_planner)
  test [--colcon]                            运行全部 Python 单元测试 (加 --colcon 同时跑 C++/Launch 测试)

【2. 控制台网页 (电脑端离线模式，无需 ROS 2)】
  editor [<你的地图.pcd>] [port]             启动离线 Web 控制台 (默认 http://127.0.0.1:8088)
    也支持参数形式: editor --pcd <你的地图.pcd> --port 8088 [--maps-dir D] [--routes-dir D] [--open-browser]

【3. 离线校验与仿真验证】
  validate-map <你的地图.pcd>                校验 PCD 点云地图完整性、点数、NaN 与跨楼层高差
  validate-route <你的路线.yaml> [<你的地图.pcd>] 校验 Mode 3 路线 YAML 坐标系、间距、坡度与地图包围盒
  sim-route [--pcd <你的地图.pcd>] [--route <你的路线.yaml>] [--gif G] [--png N] [--json J] [extra...]
                                             运行真实 C++ Mode 3 规划器 + 闭环质点仿真并可选导出 GIF/PNG
  sim-demo3d [--no-rviz]                     运行仓库自带 map.pcd 跨层 3D 坡道演示 (RViz + open_loop)
  sim-2d [--no-rviz]                         运行 Mode 1 二维随机地图避障闭环仿真 (RViz + closed_loop)

【4. 与机器狗 GOS (${GOS_USER}@${GOS_HOST}) 同步与拉取数据】
  gos-list                                   列出 GOS 上已保存的地图 (.pcd)、rosbag 与路线
  pull-map [map_name|--latest|--all] [dest]  从 GOS 拉取录好的 PCD 地图至 data/maps/ 并自动校验
  pull-bag [bag_name|--latest|--all] [dest]  从 GOS 拉取录好的 rosbag2 目录至 data/bags/
  pull-routes [dest]                         从 GOS 拉取路线 YAML 与楼梯间 JSON 至 data/routes/
  push-routes [file|--all]                   将本地路线 YAML 与楼梯间 JSON 推送到 GOS
  push-map <pcd_name_or_path>                将本地 PCD 地图推送到 GOS
  sync-code                                  将本仓库源码与配置增量同步到 GOS (${GOS_REPO_DIR})

【5. 离线 ARM64 Docker 镜像与实机远程辅助】
  build-arm64-image [out.tar.gz]             构建并导出 GOS (RK3588 ARM64) 离线 Docker 镜像包
  push-arm64-image [in.tar.gz]               上传 ARM64 镜像包至 GOS (${GOS_WS}/)
  nos-planner <stop|start|status|is-active>            停止/恢复/查询 NOS (${NOS_HOST}) 原厂 planner.service
  gos <m20_gos_subcommand...>                通过 SSH 直接远程调用 GOS 上的 ./scripts/m20_gos.sh

环境变量覆盖 (可选):
  M20_GOS_HOST=${GOS_HOST}  M20_GOS_USER=${GOS_USER}  M20_NOS_HOST=${NOS_HOST}  M20_GOS_WS=${GOS_WS}
EOF
}

source_ros_workspace() {
  local distro="${ROS_DISTRO:-humble}"
  if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${distro}/setup.bash"
  else
    echo "[ERROR] /opt/ros/${distro}/setup.bash not found. Install ROS 2 Humble first." >&2
    exit 1
  fi
  if [[ -f "${REPO_DIR}/install/local_setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${REPO_DIR}/install/local_setup.bash"
  fi
}

resolve_local_pcd() {
  local arg="$1"
  if [[ -z "${arg}" ]]; then
    echo "${DEFAULT_PCD}"
    return 0
  fi
  if [[ -f "${arg}" ]]; then
    realpath "${arg}" 2>/dev/null || echo "${arg}"
    return 0
  fi
  local stem="${arg%.pcd}"
  for cand in "${LOCAL_MAPS_DIR}/${arg}" "${LOCAL_MAPS_DIR}/${stem}.pcd" "${REPO_DIR}/${arg}"; do
    if [[ -f "${cand}" ]]; then
      realpath "${cand}" 2>/dev/null || echo "${cand}"
      return 0
    fi
  done
  echo "${arg}"
}

resolve_local_route() {
  local arg="$1"
  if [[ -z "${arg}" ]]; then
    echo "${DEFAULT_ROUTE}"
    return 0
  fi
  if [[ -f "${arg}" ]]; then
    realpath "${arg}" 2>/dev/null || echo "${arg}"
    return 0
  fi
  local stem="${arg%.yaml}"
  for cand in "${LOCAL_ROUTES_DIR}/${arg}" "${LOCAL_ROUTES_DIR}/${stem}.yaml" \
              "${REPO_DIR}/src/planner/plan_manage/config/${arg}"; do
    if [[ -f "${cand}" ]]; then
      realpath "${cand}" 2>/dev/null || echo "${cand}"
      return 0
    fi
  done
  echo "${arg}"
}

cmd_setup() {
  bash "${SCRIPT_DIR}/setup_env.sh" "$@"
}

cmd_build() {
  local target="${1:-sim}"
  cd "${REPO_DIR}"
  case "${target}" in
    sim)
      ./deploy.sh --mode sim --build --build-only
      ;;
    real)
      ./deploy.sh --mode real --build --build-only
      ;;
    fast)
      ./deploy.sh --mode sim --fast-build --build-only
      ;;
    *)
      echo "[ERROR] Unknown build target '${target}' (expected: sim | real | fast)" >&2
      exit 2
      ;;
  esac
}

cmd_test() {
  local run_colcon=false
  [[ "${1:-}" == "--colcon" ]] && run_colcon=true
  source_ros_workspace
  cd "${REPO_DIR}"
  echo "[TEST] Running Python unit tests..."
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -v \
    scripts/test_m20_cpu.py scripts/test_m20_mapping.py \
    src/planner/plan_manage/test/test_m20_pipeline_unit.py \
    src/planner/plan_manage/test/test_reference_path_publisher_unit.py
  if [[ "${run_colcon}" == "true" ]]; then
    echo "[TEST] Running full colcon test suite for scan_planner and super_lio (gtest + pytest + launch_testing)..."
    colcon test --packages-select scan_planner super_lio --event-handlers console_direct+
    colcon test-result --verbose
  fi
}

cmd_editor() {
  local pcd_arg=""
  local port="8088"
  local maps_dir="${LOCAL_MAPS_DIR}"
  local routes_dir="${LOCAL_ROUTES_DIR}"
  local body_height="${DEFAULT_BODY_HEIGHT}"
  local open_browser=""
  local extra_args=()
  local positional=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)          pcd_arg="$2"; shift 2 ;;
      --port)         port="$2"; shift 2 ;;
      --maps-dir)     maps_dir="$2"; shift 2 ;;
      --routes-dir)   routes_dir="$2"; shift 2 ;;
      --body-height)  body_height="$2"; shift 2 ;;
      --open-browser) open_browser="--open-browser"; shift ;;
      --*)            extra_args+=("$1"); shift ;;
      *)              positional+=("$1"); shift ;;
    esac
  done

  [[ -z "${pcd_arg}" && ${#positional[@]} -ge 1 ]] && pcd_arg="${positional[0]}"
  [[ ${#positional[@]} -ge 2 ]] && port="${positional[1]}"

  local pcd_path
  pcd_path="$(resolve_local_pcd "${pcd_arg}")"
  mkdir -p "${maps_dir}" "${routes_dir}"
  if [[ -n "${pcd_arg}" && ! -f "${pcd_path}" ]]; then
    echo "[ERROR] Local PCD map not found: ${pcd_arg}" >&2
    echo "        Available maps in ${maps_dir}:" >&2
    ls -1 "${maps_dir}"/*.pcd 2>/dev/null || echo "        (none)" >&2
    exit 1
  fi

  local cmd=(
    python3 "${REPO_DIR}/src/planner/plan_manage/scripts/map_route_editor.py"
    --maps-dir "${maps_dir}"
    --routes-dir "${routes_dir}"
    --body-height "${body_height}"
    --port "${port}"
    --offline
  )
  [[ -f "${pcd_path}" ]] && cmd+=(--pcd "${pcd_path}")
  [[ -n "${open_browser}" ]] && cmd+=(--open-browser)
  [[ ${#extra_args[@]} -gt 0 ]] && cmd+=("${extra_args[@]}")

  echo "[PC] Starting offline Web Map Route Editor -> http://127.0.0.1:${port}"
  exec "${cmd[@]}"
}

cmd_validate_map() {
  local pcd_arg="${1:-}"
  if [[ -z "${pcd_arg}" ]]; then
    echo "[ERROR] Usage: ./scripts/m20_pc.sh validate-map <pcd_name_or_path>" >&2
    exit 2
  fi
  shift
  local pcd_path
  pcd_path="$(resolve_local_pcd "${pcd_arg}")"
  python3 "${REPO_DIR}/src/planner/plan_manage/scripts/validate_map.py" --pcd "${pcd_path}" "$@"
}

cmd_validate_route() {
  local route_arg="${1:-}"
  if [[ -z "${route_arg}" ]]; then
    echo "[ERROR] Usage: ./scripts/m20_pc.sh validate-route <route.yaml> [pcd_path]" >&2
    exit 2
  fi
  shift
  local pcd_arg=""
  if [[ $# -ge 1 && "$1" != --* ]]; then
    pcd_arg="$1"
    shift
  fi
  local route_path
  route_path="$(resolve_local_route "${route_arg}")"
  local cmd=(
    python3 "${REPO_DIR}/src/planner/plan_manage/scripts/validate_route.py"
    --route "${route_path}" --expected-frame world
  )
  if [[ -n "${pcd_arg}" ]]; then
    cmd+=(--pcd "$(resolve_local_pcd "${pcd_arg}")")
  fi
  "${cmd[@]}" "$@"
}

cmd_sim_route() {
  local pcd_arg=""
  local route_arg=""
  local out_gif=""
  local out_png=""
  local out_json=""
  local extra_args=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --pcd)          pcd_arg="$2"; shift 2 ;;
      --route)        route_arg="$2"; shift 2 ;;
      --gif|--output-gif)   out_gif="$2"; shift 2 ;;
      --png|--output-png)   out_png="$2"; shift 2 ;;
      --json|--output-json) out_json="$2"; shift 2 ;;
      *)              extra_args+=("$1"); shift ;;
    esac
  done

  source_ros_workspace
  if [[ ! -x "${REPO_DIR}/install/scan_planner/lib/scan_planner/scan_planner_node" ]]; then
    echo "[ERROR] scan_planner_node is not built yet. Run: ./scripts/m20_pc.sh build sim" >&2
    exit 1
  fi

  local pcd_path route_path
  pcd_path="$(resolve_local_pcd "${pcd_arg}")"
  route_path="$(resolve_local_route "${route_arg}")"
  if [[ ! -f "${pcd_path}" ]]; then
    echo "[ERROR] Local PCD map not found: ${pcd_path}" >&2
    echo "        Available maps in ${LOCAL_MAPS_DIR}:" >&2
    ls -1 "${LOCAL_MAPS_DIR}"/*.pcd 2>/dev/null || echo "        (none)" >&2
    exit 1
  fi
  if [[ ! -f "${route_path}" ]]; then
    echo "[ERROR] Local Mode 3 route YAML not found: ${route_path}" >&2
    echo "        Available routes in ${LOCAL_ROUTES_DIR}:" >&2
    ls -1 "${LOCAL_ROUTES_DIR}"/*.yaml 2>/dev/null || echo "        (none)" >&2
    exit 1
  fi
  mkdir -p "${LOCAL_SIM_DIR}"

  local stem
  stem="$(basename "${route_path}" .yaml)"
  local cmd=(
    python3 "${REPO_DIR}/src/planner/plan_manage/scripts/sim_mode3_route.py"
    --pcd "${pcd_path}"
    --route "${route_path}"
    --body-height "${DEFAULT_BODY_HEIGHT}"
  )
  if [[ -n "${out_gif}" ]]; then
    [[ "${out_gif}" != */* ]] && out_gif="${LOCAL_SIM_DIR}/${out_gif}"
    cmd+=(--output-gif "${out_gif}")
  fi
  if [[ -n "${out_png}" ]]; then
    [[ "${out_png}" != */* ]] && out_png="${LOCAL_SIM_DIR}/${out_png}"
    cmd+=(--output-png "${out_png}")
  fi
  if [[ -n "${out_json}" ]]; then
    [[ "${out_json}" != */* ]] && out_json="${LOCAL_SIM_DIR}/${out_json}"
    cmd+=(--output-json "${out_json}")
  elif [[ -z "${out_gif}" && -z "${out_png}" ]]; then
    cmd+=(--output-json "${LOCAL_SIM_DIR}/${stem}_metrics.json")
  fi
  [[ ${#extra_args[@]} -gt 0 ]] && cmd+=("${extra_args[@]}")

  echo "[PC] Running real C++ Mode 3 closed-loop simulation..."
  echo "     PCD   : ${pcd_path}"
  echo "     Route : ${route_path}"
  exec "${cmd[@]}"
}

cmd_sim_demo3d() {
  cd "${REPO_DIR}"
  exec ./deploy.sh --mode sim --step demo3d "$@"
}

cmd_sim_2d() {
  local no_rviz=false
  [[ "${1:-}" == "--no-rviz" ]] && no_rviz=true
  source_ros_workspace
  if [[ "${no_rviz}" == "false" && ( -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ) ]]; then
    ros2 launch scan_planner rviz.launch.py rviz_config:=default.rviz &
    local rviz_pid=$!
    # The local variable no longer exists when the EXIT trap runs.
    # shellcheck disable=SC2064
    trap "kill ${rviz_pid} 2>/dev/null || true" EXIT INT TERM
  fi
  ros2 launch scan_planner run.launch.py \
    is_real_world:=false navi_mode:=1 sensor_type:=lidar \
    controller_mode:=closed_loop use_gpu:=false
}

cmd_gos_list() {
  echo "[PC] Querying saved maps, rosbags, and routes on ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR} ..."
  ssh "${GOS_USER}@${GOS_HOST}" "
echo '=== Maps (${GOS_DATA_DIR}/maps) ==='
ls -lht ${GOS_DATA_DIR}/maps/*.pcd 2>/dev/null || echo '(none)'
echo '=== Rosbags (${GOS_DATA_DIR}/bags) ==='
du -sh ${GOS_DATA_DIR}/bags/* 2>/dev/null | sort -hr || echo '(none)'
echo '=== Routes & Stairwell Zones (${GOS_DATA_DIR}/routes) ==='
ls -lht ${GOS_DATA_DIR}/routes/*.yaml ${GOS_DATA_DIR}/routes/*.stairwell_zones.json 2>/dev/null || echo '(none)'
"
}

cmd_pull_map() {
  local target="${1:---latest}"
  local dest="${2:-${LOCAL_MAPS_DIR}}"
  mkdir -p "${dest}"

  if [[ "${target}" == "--all" ]]; then
    echo "[PC] Pulling ALL .pcd maps from ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/ -> ${dest}/"
    if command -v rsync >/dev/null 2>&1; then
      rsync -avP --include='*.pcd' --exclude='*' "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/" "${dest}/"
    else
      scp "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/*.pcd" "${dest}/"
    fi
    echo "[OK] Maps pulled to ${dest}"
    return 0
  fi

  local remote_name="${target}"
  if [[ "${target}" == "--latest" ]]; then
    remote_name="$(ssh "${GOS_USER}@${GOS_HOST}" "ls -1t ${GOS_DATA_DIR}/maps/*.pcd 2>/dev/null | head -n 1 | xargs -r basename")"
    if [[ -z "${remote_name}" ]]; then
      echo "[ERROR] No .pcd maps found in ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/" >&2
      exit 1
    fi
    echo "[PC] Latest map on GOS: ${remote_name}"
  else
    [[ "${remote_name}" != *.pcd ]] && remote_name="${remote_name}.pcd"
  fi

  local local_file="${dest}/${remote_name}"
  echo "[PC] Pulling ${remote_name} -> ${local_file}"
  if command -v rsync >/dev/null 2>&1; then
    rsync -avP "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/${remote_name}" "${local_file}"
  else
    scp "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/${remote_name}" "${local_file}"
  fi
  python3 "${REPO_DIR}/src/planner/plan_manage/scripts/validate_map.py" --pcd "${local_file}"
  echo "[OK] Map saved and verified: ${local_file}"
  echo "     Open in Web Console: ./scripts/m20_pc.sh editor ${remote_name}"
}

cmd_pull_bag() {
  local target="${1:---latest}"
  local dest="${2:-${LOCAL_BAGS_DIR}}"
  mkdir -p "${dest}"

  if [[ "${target}" == "--all" ]]; then
    echo "[PC] Pulling ALL rosbag2 directories from ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/ -> ${dest}/"
    if command -v rsync >/dev/null 2>&1; then
      rsync -avP "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/" "${dest}/"
    else
      scp -r "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/*" "${dest}/"
    fi
    echo "[OK] Rosbags pulled to ${dest}"
    return 0
  fi

  local remote_bag="${target%/}"
  if [[ "${target}" == "--latest" ]]; then
    remote_bag="$(ssh "${GOS_USER}@${GOS_HOST}" "ls -1dt ${GOS_DATA_DIR}/bags/*/ 2>/dev/null | head -n 1 | xargs -r basename")"
    if [[ -z "${remote_bag}" ]]; then
      echo "[ERROR] No rosbag2 directories found in ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/" >&2
      exit 1
    fi
    echo "[PC] Latest rosbag on GOS: ${remote_bag}"
  fi

  echo "[PC] Pulling rosbag '${remote_bag}' -> ${dest}/${remote_bag}"
  if command -v rsync >/dev/null 2>&1; then
    rsync -avP "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/${remote_bag}" "${dest}/"
  else
    scp -r "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/bags/${remote_bag}" "${dest}/"
  fi
  echo "[OK] Rosbag saved: ${dest}/${remote_bag}"
  echo "     Inspect bag: ros2 bag info ${dest}/${remote_bag}"
}

cmd_pull_routes() {
  local dest="${1:-${LOCAL_ROUTES_DIR}}"
  mkdir -p "${dest}"
  echo "[PC] Pulling routes & stairwell zones from GOS -> ${dest}/"
  if command -v rsync >/dev/null 2>&1; then
    rsync -avP "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/" "${dest}/"
  else
    scp "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/*" "${dest}/"
  fi
  echo "[OK] Routes pulled to ${dest}"
}

cmd_push_routes() {
  local target="${1:---all}"
  ssh "${GOS_USER}@${GOS_HOST}" "mkdir -p ${GOS_DATA_DIR}/routes"
  if [[ "${target}" == "--all" ]]; then
    echo "[PC] Pushing ALL routes & stairwell zones from ${LOCAL_ROUTES_DIR}/ -> GOS..."
    if command -v rsync >/dev/null 2>&1; then
      rsync -avP "${LOCAL_ROUTES_DIR}/" "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/"
    else
      local files=()
      shopt -s nullglob
      files=("${LOCAL_ROUTES_DIR}"/*.yaml "${LOCAL_ROUTES_DIR}"/*.stairwell_zones.json)
      shopt -u nullglob
      if [[ ${#files[@]} -eq 0 ]]; then
        echo "[WARN] No route YAML or stairwell zone files found in ${LOCAL_ROUTES_DIR}/" >&2
        return 0
      fi
      scp "${files[@]}" "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/"
    fi
  else
    local route_path
    route_path="$(resolve_local_route "${target}")"
    if [[ ! -f "${route_path}" ]]; then
      echo "[ERROR] Local route file not found: ${route_path}" >&2
      exit 1
    fi
    echo "[PC] Pushing ${route_path} -> ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/"
    scp "${route_path}" "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/routes/"
  fi
  echo "[OK] Route push completed."
}

cmd_push_map() {
  local pcd_arg="${1:-}"
  if [[ -z "${pcd_arg}" ]]; then
    echo "[ERROR] Usage: ./scripts/m20_pc.sh push-map <pcd_name_or_path>" >&2
    exit 2
  fi
  local pcd_path
  pcd_path="$(resolve_local_pcd "${pcd_arg}")"
  if [[ ! -f "${pcd_path}" ]]; then
    echo "[ERROR] Local PCD map not found: ${pcd_path}" >&2
    exit 1
  fi
  ssh "${GOS_USER}@${GOS_HOST}" "mkdir -p ${GOS_DATA_DIR}/maps"
  echo "[PC] Pushing ${pcd_path} -> ${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/"
  if command -v rsync >/dev/null 2>&1; then
    rsync -avP "${pcd_path}" "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/"
  else
    scp "${pcd_path}" "${GOS_USER}@${GOS_HOST}:${GOS_DATA_DIR}/maps/"
  fi
  echo "[OK] Map push completed."
}

cmd_sync_code() {
  if ! command -v rsync >/dev/null 2>&1; then
    echo "[ERROR] 'rsync' is required for sync-code (install: sudo apt install rsync)" >&2
    exit 1
  fi
  ssh "${GOS_USER}@${GOS_HOST}" "mkdir -p ${GOS_REPO_DIR} ${GOS_DATA_DIR}/maps ${GOS_DATA_DIR}/routes ${GOS_DATA_DIR}/bags ${GOS_DATA_DIR}/logs"
  echo "[PC] Syncing repository -> ${GOS_USER}@${GOS_HOST}:${GOS_REPO_DIR}/"
  rsync -avz \
    --exclude '.git' \
    --exclude 'build' \
    --exclude 'install' \
    --exclude 'log' \
    --exclude '.pytest_cache' \
    --exclude '__pycache__' \
    --exclude 'tutorial_video' \
    --exclude 'data/bags' \
    --exclude 'data/logs' \
    --exclude 'data/sim_outputs' \
    --exclude '*.tar.gz' \
    "${REPO_DIR}/" "${GOS_USER}@${GOS_HOST}:${GOS_REPO_DIR}/"
  echo "[OK] Repository synced. Next on GOS (${GOS_USER}@${GOS_HOST}):"
  echo "     ssh ${GOS_USER}@${GOS_HOST}"
  echo "     cd ${GOS_REPO_DIR}"
  echo "     ./scripts/m20_gos.sh build --fast   # 仅限 scan_planner 包改动"
  echo "     ./scripts/m20_gos.sh build          # 首次部署或改动 plan_env、Super-LIO、drdds 等包时全量编译"
}

cmd_build_arm64_image() {
  local out_tar="${1:-${REPO_DIR}/m20-scan-planner-arm64.tar.gz}"
  local image_tag="${M20_DOCKER_IMAGE:-m20-scan-planner:humble-arm64}"
  if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] 'docker' not found. Install Docker Desktop (Windows/WSL2) or docker.io + buildx first." >&2
    exit 1
  fi
  if ! docker buildx version >/dev/null 2>&1; then
    echo "[ERROR] 'docker buildx' is required to cross-build linux/arm64 images on x86_64 hosts." >&2
    exit 1
  fi
  cd "${REPO_DIR}"
  echo "[PC] Building ARM64 Docker image '${image_tag}'..."
  docker buildx build --platform linux/arm64 \
    -f docker/Dockerfile.m20_humble \
    -t "${image_tag}" --load .
  echo "[PC] Exporting compressed tarball -> ${out_tar}"
  docker save "${image_tag}" | gzip > "${out_tar}"
  ls -lh "${out_tar}"
  echo "[OK] Ready to upload: ./scripts/m20_pc.sh push-arm64-image \"${out_tar}\""
}

cmd_push_arm64_image() {
  local in_tar="${1:-${REPO_DIR}/m20-scan-planner-arm64.tar.gz}"
  if [[ ! -f "${in_tar}" ]]; then
    echo "[ERROR] ARM64 image tarball not found: ${in_tar}" >&2
    echo "        Build it first: ./scripts/m20_pc.sh build-arm64-image" >&2
    exit 1
  fi
  local bname
  bname="$(basename "${in_tar}")"
  ssh "${GOS_USER}@${GOS_HOST}" "mkdir -p ${GOS_WS}"
  echo "[PC] Uploading ${in_tar} -> ${GOS_USER}@${GOS_HOST}:${GOS_WS}/${bname}"
  if command -v rsync >/dev/null 2>&1; then
    rsync -avP "${in_tar}" "${GOS_USER}@${GOS_HOST}:${GOS_WS}/${bname}"
  else
    scp "${in_tar}" "${GOS_USER}@${GOS_HOST}:${GOS_WS}/${bname}"
  fi
  echo "[OK] Upload complete. Load on GOS with:"
  echo "     ssh ${GOS_USER}@${GOS_HOST} \"sudo docker load < ${GOS_WS}/${bname}\""
}

cmd_nos_planner() {
  local action="${1:-status}"
  case "${action}" in
    stop|start)
      echo "[PC] Running 'sudo systemctl ${action} planner.service' on NOS (${NOS_USER}@${NOS_HOST})..."
      ssh -t "${NOS_USER}@${NOS_HOST}" "sudo systemctl ${action} planner.service"
      ;;
    is-active)
      echo "[PC] Checking NOS (${NOS_USER}@${NOS_HOST}) planner.service state..."
      local state
      state="$(ssh "${NOS_USER}@${NOS_HOST}" "systemctl is-active planner.service || true" | tr -d '\r\n')"
      echo "[NOS] planner.service = ${state:-unknown}"
      if [[ "${state}" == "inactive" || "${state}" == "dead" ]]; then
        echo "      [OK] 原厂规划已停止。仍需核对重定位、RL(17)、急停与空跑结果。"
      elif [[ "${state}" == "active" ]]; then
        echo "      [WARN] 原厂规划正在运行，实车 nav-live 前请先执行: ./scripts/m20_pc.sh nos-planner stop"
        return 1
      else
        echo "[ERROR] 无法确认原厂规划已停止，请检查 SSH 和服务状态。" >&2
        return 1
      fi
      ;;
    status)
      echo "[PC] Querying NOS (${NOS_USER}@${NOS_HOST}) planner.service status..."
      ssh -t "${NOS_USER}@${NOS_HOST}" "systemctl status planner.service --no-pager || true"
      ;;
    *)
      echo "[ERROR] Usage: ./scripts/m20_pc.sh nos-planner <stop|start|status|is-active>" >&2
      exit 2
      ;;
  esac
}

cmd_gos_passthrough() {
  if [[ $# -eq 0 ]]; then
    ssh -t "${GOS_USER}@${GOS_HOST}" "cd ${GOS_REPO_DIR} && ./scripts/m20_gos.sh help"
    return 0
  fi
  local qargs=""
  local a
  for a in "$@"; do
    qargs+=" $(printf '%q' "$a")"
  done
  ssh -t "${GOS_USER}@${GOS_HOST}" "cd ${GOS_REPO_DIR} && ./scripts/m20_gos.sh${qargs}"
}

SUBCMD="${1:-help}"
shift || true

case "${SUBCMD}" in
  setup|env-check)  cmd_setup "$@" ;;
  build)            cmd_build "$@" ;;
  test)             cmd_test "$@" ;;
  editor)           cmd_editor "$@" ;;
  validate-map)     cmd_validate_map "$@" ;;
  validate-route)   cmd_validate_route "$@" ;;
  sim-route)        cmd_sim_route "$@" ;;
  sim-demo3d)       cmd_sim_demo3d "$@" ;;
  sim-2d)           cmd_sim_2d "$@" ;;
  gos-list)         cmd_gos_list "$@" ;;
  pull-map)         cmd_pull_map "$@" ;;
  pull-bag)         cmd_pull_bag "$@" ;;
  pull-routes)      cmd_pull_routes "$@" ;;
  push-routes)      cmd_push_routes "$@" ;;
  push-map)         cmd_push_map "$@" ;;
  sync-code)        cmd_sync_code "$@" ;;
  build-arm64-image) cmd_build_arm64_image "$@" ;;
  push-arm64-image)  cmd_push_arm64_image "$@" ;;
  nos-planner)      cmd_nos_planner "$@" ;;
  gos)              cmd_gos_passthrough "$@" ;;
  -h|--help|help)   print_help ;;
  *)
    echo "[ERROR] Unknown command: ${SUBCMD}" >&2
    print_help
    exit 2
    ;;
esac
