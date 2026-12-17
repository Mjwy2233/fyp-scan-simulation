#!/usr/bin/env bash
# ==============================================================================
# 新环境一键依赖检查与安装脚本 (scripts/setup_env.sh)
# Fresh-environment dependency checker & installer for Ubuntu 22.04 + ROS 2 Humble
#
# 用法 / Usage:
#   ./scripts/setup_env.sh --check          # 只读自检：列出缺失的系统/Python/ROS 依赖
#   ./scripts/setup_env.sh --sim            # PC 完整环境 (含仿真器、RViz、Web 控制台、GIF 渲染)
#   ./scripts/setup_env.sh --real           # 真机/纯核心栈精简依赖 (10 个核心包 + CycloneDDS)
#   ./scripts/setup_env.sh --sim --gpu      # PC 完整环境 + OpenGL GPU 仿真依赖 (GLEW/GLFW)
# ==============================================================================

set -eo pipefail

PROFILE="sim"
WITH_GPU=false
CHECK_ONLY=false
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"

print_help() {
  cat <<'EOF'
Usage: ./scripts/setup_env.sh [OPTIONS]

Options:
  --sim          安装 PC 完整开发/仿真/Web 控制台/真机编译所需的全部依赖 (默认)
  --real         仅安装 10 个核心真机包所需依赖 (不含 RViz/Armadillo/GLM 仿真包)
  --gpu          额外安装 OpenGL GPU 渲染依赖 (libglew-dev, libglfw3-dev, OpenGL)
  --check        仅执行只读环境自检，不执行 apt-get install
  -h, --help     显示帮助信息
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim)      PROFILE="sim"; shift ;;
    --real)     PROFILE="real"; shift ;;
    --gpu)      WITH_GPU=true; shift ;;
    --check)    CHECK_ONLY=true; shift ;;
    -h|--help)  print_help; exit 0 ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      print_help
      exit 2
      ;;
  esac
done

CORE_APT_PKGS=(
  build-essential
  cmake
  git
  pkg-config
  rsync
  openssh-client
  libeigen3-dev
  libpcl-dev
  libtbb-dev
  libgoogle-glog-dev
  libgflags-dev
  python3-colcon-common-extensions
  python3-numpy
  python3-pytest
  python3-yaml
  "ros-${ROS_DISTRO_NAME}-ament-cmake-gtest"
  "ros-${ROS_DISTRO_NAME}-ament-cmake-pytest"
  "ros-${ROS_DISTRO_NAME}-cv-bridge"
  "ros-${ROS_DISTRO_NAME}-launch-testing-ament-cmake"
  "ros-${ROS_DISTRO_NAME}-message-filters"
  "ros-${ROS_DISTRO_NAME}-pcl-conversions"
  "ros-${ROS_DISTRO_NAME}-rmw-cyclonedds-cpp"
  "ros-${ROS_DISTRO_NAME}-rmw-fastrtps-cpp"
  "ros-${ROS_DISTRO_NAME}-rosbag2"
  "ros-${ROS_DISTRO_NAME}-rosbag2-storage-default-plugins"
  "ros-${ROS_DISTRO_NAME}-tf2-eigen"
  "ros-${ROS_DISTRO_NAME}-tf2-geometry-msgs"
  "ros-${ROS_DISTRO_NAME}-tf2-ros"
  "ros-${ROS_DISTRO_NAME}-visualization-msgs"
)

SIM_EXTRA_APT_PKGS=(
  libarmadillo-dev
  libboost-all-dev
  libglm-dev
  libopencv-dev
  python3-matplotlib
  python3-pil
  "ros-${ROS_DISTRO_NAME}-robot-state-publisher"
  "ros-${ROS_DISTRO_NAME}-rviz2"
  "ros-${ROS_DISTRO_NAME}-xacro"
)

GPU_EXTRA_APT_PKGS=(
  libglew-dev
  libglfw3-dev
  libgl1-mesa-dev
  libglu1-mesa-dev
)

TARGET_PKGS=("${CORE_APT_PKGS[@]}")
if [[ "${PROFILE}" == "sim" ]]; then
  TARGET_PKGS+=("${SIM_EXTRA_APT_PKGS[@]}")
fi
if [[ "${WITH_GPU}" == "true" ]]; then
  TARGET_PKGS+=("${GPU_EXTRA_APT_PKGS[@]}")
fi

echo "========================================================================"
echo " SCAN-Planner + Lynx M20 Pro Environment Setup / Check"
echo "   Profile    : ${PROFILE} (gpu=${WITH_GPU}, check_only=${CHECK_ONLY})"
echo "   ROS Distro : ${ROS_DISTRO_NAME}"
echo "========================================================================"

if [[ ! -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]]; then
  echo "[ERROR] /opt/ros/${ROS_DISTRO_NAME}/setup.bash not found." >&2
  echo "        Please install ROS 2 Humble on Ubuntu 22.04 first:" >&2
  echo "        https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
  exit 1
fi

MISSING_PKGS=()
for pkg in "${TARGET_PKGS[@]}"; do
  if ! dpkg-query -W -f='${Status}' "${pkg}" 2>/dev/null | grep -q "install ok installed"; then
    MISSING_PKGS+=("${pkg}")
  fi
done

echo "[CHECK] ROS 2 underlay : /opt/ros/${ROS_DISTRO_NAME}/setup.bash (OK)"
echo "[CHECK] Total packages : ${#TARGET_PKGS[@]} | Missing: ${#MISSING_PKGS[@]}"

if [[ "${CHECK_ONLY}" == "true" ]]; then
  if [[ ${#MISSING_PKGS[@]} -eq 0 ]]; then
    echo "[OK] All required apt packages for profile '${PROFILE}' are installed."
    exit 0
  else
    echo "[MISSING] The following apt packages are not installed:"
    printf '  - %s\n' "${MISSING_PKGS[@]}"
    echo ""
    echo "Run to install them automatically:"
    echo "  ./scripts/setup_env.sh --${PROFILE}$( [[ "${WITH_GPU}" == "true" ]] && echo " --gpu" )"
    exit 1
  fi
fi

if [[ ${#MISSING_PKGS[@]} -eq 0 ]]; then
  echo "[OK] All required packages are already installed."
  exit 0
fi

SUDO_PREFIX=()
if [[ "$(id -u)" -ne 0 ]]; then
  SUDO_PREFIX=(sudo)
fi

echo "[INSTALL] Installing ${#MISSING_PKGS[@]} missing package(s)..."
"${SUDO_PREFIX[@]}" apt-get update
"${SUDO_PREFIX[@]}" apt-get install -y --no-install-recommends "${MISSING_PKGS[@]}"
echo "[OK] Environment setup complete. Next step:"
echo "     ./scripts/m20_pc.sh build ${PROFILE}"
