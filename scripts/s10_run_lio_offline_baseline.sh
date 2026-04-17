#!/usr/bin/env bash
set -euo pipefail

set +u
source /home/johnlennon/fast_ws/install/setup.bash
set -u

ros2 launch fast_livo s10u_mapping.launch.py \
  use_sim_time:=true \
  load_camera_params:=false \
  img_en:=0 \
  dense_map_en:=false \
  map_sliding_en:=false \
  half_map_size:=100 \
  sliding_thresh:=8.0 \
  point_filter_num:=3 \
  filter_size_surf:=0.1 \
  blind:=0.5 \
  lio_voxel_size:=0.5 \
  lio_max_iterations:=10 \
  lio_min_eigen_value:=0.0025 \
  lio_max_points_num:=50 \
  pub_scan_num:=2 \
  feature_stats:=false \
  rviz:=true
