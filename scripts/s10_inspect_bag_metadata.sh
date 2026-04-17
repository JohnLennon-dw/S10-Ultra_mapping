#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 <bag_directory>" >&2
  exit 1
fi

BAG_DIR="$1"
META_FILE="${BAG_DIR}/metadata.yaml"

if [[ ! -f "${META_FILE}" ]]; then
  echo "metadata.yaml not found: ${META_FILE}" >&2
  exit 1
fi

echo "Bag directory: ${BAG_DIR}"

DURATION_NS="$(awk '
  /^  duration:$/ {capture=1; next}
  capture && /nanoseconds:/ {print $2; exit}
' "${META_FILE}")"
if [[ -n "${DURATION_NS:-}" ]]; then
  awk -v ns="${DURATION_NS}" 'BEGIN { printf("Duration: %.2f s\n", ns / 1000000000.0) }'
fi

LIDAR_COUNT="$(awk '
  /name: \/lx_camera_node\/LxCamera_LidarCloud/ {flag=1; next}
  flag && /message_count:/ {print $2; exit}
' "${META_FILE}")"
IMU_COUNT="$(awk '
  /name: \/lx_camera_node\/LxCamera_Imu/ {flag=1; next}
  flag && /message_count:/ {print $2; exit}
' "${META_FILE}")"
RGB_COUNT="$(awk '
  /name: \/lx_camera_node\/LxCamera_Rgb$/ {flag=1; next}
  flag && /message_count:/ {print $2; exit}
' "${META_FILE}")"

echo "LiDAR count: ${LIDAR_COUNT:-0}"
echo "IMU count: ${IMU_COUNT:-0}"
echo "RGB count: ${RGB_COUNT:-0}"

echo
echo "Topic summary:"
awk '
  /^        name:/ {name=$2; next}
  /^      message_count:/ && name != "" {print "  " name " -> " $2; name=""}
' "${META_FILE}"

echo
echo "M0 row template:"
awk -v bag="${BAG_DIR}" -v lidar="${LIDAR_COUNT:-0}" -v imu="${IMU_COUNT:-0}" -v rgb="${RGB_COUNT:-0}" -v ns="${DURATION_NS:-0}" '
BEGIN {
  dur = ns / 1000000000.0;
  printf("| BAG-S10-XXXX-V1 | `%s` | `%.2f s` | `%s / %s / %s` | `<usage>` | `<remark>` |\n", bag, dur, lidar, imu, rgb);
}'
