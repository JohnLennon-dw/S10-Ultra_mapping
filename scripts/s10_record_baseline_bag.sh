#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: $0 <g1|g2|g3|g4> <scene_tag>" >&2
  echo "Example: $0 g1 static" >&2
  exit 1
fi

GROUP="$1"
SCENE="$2"
STAMP="$(date +%Y%m%d_%H%M%S)"
ROOT_DIR="/home/johnlennon/bags/s10_v1"

case "${GROUP}" in
  g1|g2|g3|g4)
    ;;
  *)
    echo "Unsupported group: ${GROUP}" >&2
    echo "Use one of: g1 | g2 | g3 | g4" >&2
    exit 1
    ;;
esac

case "${SCENE}" in
  static|normal|longrun|occlusion|corridor|room|lab)
    ;;
  *)
    echo "Unsupported scene tag: ${SCENE}" >&2
    echo "Use one of: static | normal | longrun | occlusion | corridor | room | lab" >&2
    exit 1
    ;;
esac

BAG_NAME="s10_v1_${GROUP}_${SCENE}_${STAMP}"
BAG_PATH="${ROOT_DIR}/${BAG_NAME}"

mkdir -p "${ROOT_DIR}"

# ROS 生成的 setup 脚本里会直接读取一些跟踪变量。
# 这里临时关闭 nounset，避免 source 时因为未定义变量直接退出。
set +u
source /home/johnlennon/fast_ws/install/setup.bash
set -u

echo "Recording bag to: ${BAG_PATH}"
echo "Topics:"
echo "  /lx_camera_node/LxCamera_LidarCloud"
echo "  /lx_camera_node/LxCamera_Imu"
echo "  /lx_camera_node/LxCamera_Rgb"
echo "  /lx_camera_node/LxCamera_RgbInfo"

ros2 bag record \
  -o "${BAG_PATH}" \
  /lx_camera_node/LxCamera_LidarCloud \
  /lx_camera_node/LxCamera_Imu \
  /lx_camera_node/LxCamera_Rgb \
  /lx_camera_node/LxCamera_RgbInfo
