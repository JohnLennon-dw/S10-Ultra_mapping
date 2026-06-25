#!/usr/bin/env bash
set -euo pipefail

set +u
source /home/johnlennon/fast_ws/install/setup.bash
set -u
ros2 launch fast_livo s10u_livo_stable.launch.py rviz:=true
