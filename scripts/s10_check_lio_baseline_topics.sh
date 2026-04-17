#!/usr/bin/env bash
set -euo pipefail

source /home/johnlennon/fast_ws/install/setup.bash

echo "[1/3] /lx_camera_node/LxCamera_LidarCloud"
timeout 10 ros2 topic hz /lx_camera_node/LxCamera_LidarCloud || true

echo "[2/3] /lx_camera_node/LxCamera_Imu"
timeout 10 ros2 topic hz /lx_camera_node/LxCamera_Imu || true

echo "[3/3] /cloud_registered"
timeout 10 ros2 topic hz /cloud_registered || true
