#!/usr/bin/env bash
set -euo pipefail

source /home/johnlennon/fast_ws/install/setup.bash

BAG_KEY="${1:-normal}"

case "${BAG_KEY}" in
  short)
    BAG_PATH="/home/johnlennon/my_rosbags/mrdvs_fastlivo_data"
    ;;
  normal)
    BAG_PATH="/home/johnlennon/bags/s10/s10_livo_test02"
    ;;
  medium)
    BAG_PATH="/home/johnlennon/mrdvs_fastlivo_data"
    ;;
  *)
    echo "Unsupported bag key: ${BAG_KEY}" >&2
    echo "Use one of: short | normal | medium" >&2
    exit 1
    ;;
esac

if [[ ! -f "${BAG_PATH}/metadata.yaml" ]]; then
  echo "Bag metadata not found: ${BAG_PATH}/metadata.yaml" >&2
  exit 1
fi

ros2 bag play "${BAG_PATH}" --clock
