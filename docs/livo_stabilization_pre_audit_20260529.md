# LIVO Stabilization Pre-Audit (Task 0.1)

- Repository: `/home/johnlennon/fast_ws/src/FAST-LIVO2`
- Audit timestamp (local): `2026-05-29T15:18:54`
- Scope: read-only git/worktree state capture before S10 LIVO preflight script work.
- Protection note: no commit, reset, clean, checkout, or driver/FAST-LIVO runtime action was performed for this audit.

## Current branch

`s10-baseline-20260417`

## `git status --short --branch`

```text
## s10-baseline-20260417...myorigin/main
 M CMakeLists.txt
 M config/s10u_pointcloud2_ros2.yaml
 M include/LIVMapper.h
 M include/common_lib.h
 M include/preprocess.h
 M include/voxel_map.h
 M launch/s10u_bringup.launch.py
 M launch/s10u_lio_only.launch.py
 M launch/s10u_mapping.launch.py
 M src/LIVMapper.cpp
 M src/preprocess.cpp
 M src/voxel_map.cpp
 M test/pointcloud2_test_utils.h
?? .claude/
?? Log/pcd/archive_before_run02_20260514_135845/
?? Log/pcd/lidar_poses.txt
?? config/camera_s10u_gazebo.yaml
?? docs/s10_lio_live_sensor_notes_20260424.md
?? include/dual_exposure_metadata.h
?? include/dual_exposure_processor.h
?? include/fast_livo/place/
?? include/fast_livo/submap/
?? src/dual_exposure_processor.cpp
?? src/place/
?? src/submap/
?? test/test_archive_supervisor.cpp
?? test/test_dual_exposure_stage_d1_helpers.cpp
?? test/test_keyframe_selector.cpp
?? test/test_place_retrieval_engine.cpp
?? test/test_place_verification.cpp
?? test/test_preprocess_mrdvs_range_filter.cpp
?? test/test_scan_context_descriptor.cpp
?? test/test_submap_manager.cpp
```

## `git diff --stat`

```text
 CMakeLists.txt                    |   97 +-
 config/s10u_pointcloud2_ros2.yaml |   99 +-
 include/LIVMapper.h               |   23 +
 include/common_lib.h              |    7 +-
 include/preprocess.h              |   56 +
 include/voxel_map.h               |   83 +-
 launch/s10u_bringup.launch.py     |   24 +
 launch/s10u_lio_only.launch.py    |   32 +-
 launch/s10u_mapping.launch.py     |  133 +++
 src/LIVMapper.cpp                 | 2127 ++++++++++++++++++++++++++++++++++---
 src/preprocess.cpp                |  313 +++++-
 src/voxel_map.cpp                 |  940 ++++++++++++++--
 test/pointcloud2_test_utils.h     |   23 +-
 13 files changed, 3707 insertions(+), 250 deletions(-)
```

## Untracked file summary

- Count: 45
- Paths:

- `.claude/worktrees/agent-a7a84a039dce84b4c/`
- `Log/pcd/archive_before_run02_20260514_135845/all_raw_points.pcd`
- `Log/pcd/archive_before_run02_20260514_135845/lidar_poses.txt`
- `Log/pcd/lidar_poses.txt`
- `config/camera_s10u_gazebo.yaml`
- `docs/s10_lio_live_sensor_notes_20260424.md`
- `include/dual_exposure_metadata.h`
- `include/dual_exposure_processor.h`
- `include/fast_livo/place/place_candidate_submap_builder.h`
- `include/fast_livo/place/place_geometric_verifier.h`
- `include/fast_livo/place/place_retrieval_database.h`
- `include/fast_livo/place/place_retrieval_engine.h`
- `include/fast_livo/place/place_retrieval_offline_runner.h`
- `include/fast_livo/place/place_retrieval_types.h`
- `include/fast_livo/place/place_verification_offline_runner.h`
- `include/fast_livo/place/place_verification_types.h`
- `include/fast_livo/submap/archive_supervisor.h`
- `include/fast_livo/submap/keyframe_manager.h`
- `include/fast_livo/submap/keyframe_selector.h`
- `include/fast_livo/submap/keyframe_types.h`
- `include/fast_livo/submap/scan_context_descriptor.h`
- `include/fast_livo/submap/submap_manager.h`
- `src/dual_exposure_processor.cpp`
- `src/place/place_candidate_submap_builder.cpp`
- `src/place/place_geometric_verifier.cpp`
- `src/place/place_retrieval_database.cpp`
- `src/place/place_retrieval_engine.cpp`
- `src/place/place_retrieval_offline_runner.cpp`
- `src/place/place_retrieval_types.cpp`
- `src/place/place_verification_offline_runner.cpp`
- `src/place/place_verification_types.cpp`
- `src/submap/archive_supervisor.cpp`
- `src/submap/keyframe_manager.cpp`
- `src/submap/keyframe_selector.cpp`
- `src/submap/keyframe_types.cpp`
- `src/submap/scan_context_descriptor.cpp`
- `src/submap/submap_manager.cpp`
- `test/test_archive_supervisor.cpp`
- `test/test_dual_exposure_stage_d1_helpers.cpp`
- `test/test_keyframe_selector.cpp`
- `test/test_place_retrieval_engine.cpp`
- `test/test_place_verification.cpp`
- `test/test_preprocess_mrdvs_range_filter.cpp`
- `test/test_scan_context_descriptor.cpp`
- `test/test_submap_manager.cpp`

## Current sensor / LIVO related key files

### Tracked key files

- `config/camera_MARS_LVIG.yaml`
- `config/camera_NTU_VIRAL.yaml`
- `config/camera_fisheye_HILTI22.yaml`
- `config/camera_pinhole.yaml`
- `config/camera_s10u.yaml`
- `config/s10u_pointcloud2_ros2.yaml`
- `include/IMU_Processing.h`
- `include/LIVMapper.h`
- `include/fast_livo/data_contract/frame_convention.h`
- `include/fast_livo/data_contract/imu_packet.h`
- `include/fast_livo/data_contract/lidar_frame.h`
- `include/fast_livo/data_contract/timestamps.h`
- `include/fast_livo/diagnostics/runtime_state_diagnostics.h`
- `include/fast_livo/runtime/runtime_state.h`
- `include/fast_livo/runtime/runtime_state_machine.h`
- `include/fast_livo/runtime/sync_decision.h`
- `include/fast_livo/sensor_bridge/ros_input_adapter.h`
- `include/livox_ros_driver/CustomMsg.h`
- `include/livox_ros_driver/CustomPoint.h`
- `include/preprocess.h`
- `launch/mapping_avia_marslvig.launch.py`
- `launch/mapping_aviz.launch.py`
- `launch/mapping_hesaixt32_hilti22.launch`
- `launch/mapping_ouster_ntu.launch.py`
- `launch/s10u_bringup.launch.py`
- `launch/s10u_lio_only.launch.py`
- `launch/s10u_livo_lio_dominant.launch.py`
- `launch/s10u_mapping.launch.py`
- `launch/s10u_rgb_preview.launch.py`
- `scripts/s10_check_lio_baseline_topics.sh`
- `scripts/s10_inspect_bag_metadata.sh`
- `scripts/s10_play_offline_baseline_bag.sh`
- `scripts/s10_record_baseline_bag.sh`
- `scripts/s10_run_lio_baseline.sh`
- `scripts/s10_run_lio_offline_baseline.sh`
- `src/IMU_Processing.cpp`
- `src/LIVMapper.cpp`
- `src/data_contract/imu_packet.cpp`
- `src/data_contract/lidar_frame.cpp`
- `src/preprocess.cpp`

### Untracked key files visible before this task

- `config/camera_s10u_gazebo.yaml`
- `docs/s10_lio_live_sensor_notes_20260424.md`
- `include/dual_exposure_metadata.h`
- `include/dual_exposure_processor.h`
- `include/fast_livo/place/place_candidate_submap_builder.h`
- `include/fast_livo/place/place_geometric_verifier.h`
- `include/fast_livo/place/place_retrieval_database.h`
- `include/fast_livo/place/place_retrieval_engine.h`
- `include/fast_livo/place/place_retrieval_offline_runner.h`
- `include/fast_livo/place/place_retrieval_types.h`
- `include/fast_livo/place/place_verification_offline_runner.h`
- `include/fast_livo/place/place_verification_types.h`
- `include/fast_livo/submap/archive_supervisor.h`
- `include/fast_livo/submap/keyframe_manager.h`
- `include/fast_livo/submap/keyframe_selector.h`
- `include/fast_livo/submap/keyframe_types.h`
- `include/fast_livo/submap/scan_context_descriptor.h`
- `include/fast_livo/submap/submap_manager.h`
- `src/dual_exposure_processor.cpp`
- `src/place/place_candidate_submap_builder.cpp`
- `src/place/place_geometric_verifier.cpp`
- `src/place/place_retrieval_database.cpp`
- `src/place/place_retrieval_engine.cpp`
- `src/place/place_retrieval_offline_runner.cpp`
- `src/place/place_retrieval_types.cpp`
- `src/place/place_verification_offline_runner.cpp`
- `src/place/place_verification_types.cpp`
- `src/submap/archive_supervisor.cpp`
- `src/submap/keyframe_manager.cpp`
- `src/submap/keyframe_selector.cpp`
- `src/submap/keyframe_types.cpp`
- `src/submap/scan_context_descriptor.cpp`
- `src/submap/submap_manager.cpp`
- `test/test_dual_exposure_stage_d1_helpers.cpp`
- `test/test_keyframe_selector.cpp`
- `test/test_place_retrieval_engine.cpp`
- `test/test_place_verification.cpp`
- `test/test_preprocess_mrdvs_range_filter.cpp`
- `test/test_scan_context_descriptor.cpp`
- `test/test_submap_manager.cpp`

## Notes for reviewer

- Existing tracked modifications were present before Task 1.1 implementation; this task did not attempt to revert or normalize them.
- The repository already contained S10-specific launch/config/script files and untracked LIVO/S10-related experiments/tests.
- The new preflight script should remain read-only: it subscribes/queries ROS graph/TF only and must not start or stop drivers or FAST-LIVO nodes.
