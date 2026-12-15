# MID-360 ROS2 candidate (not validated)
Base: S10-Ultra_mapping d235b965e3b7cc23c64ee51fd41dc3f54e356766. This is a sensor-port branch, NOT a clean upstream FAST-LIVO2 port or a proven equivalent of stage4 F03/F04/F05. S10 main is untouched.

- 101: Livox CustomMsg with four lines. Uses header plus native offset_time (ns). No ROI, fixed frame length, nominal time regeneration, or tag filter beyond the upstream direct-point behavior.
- 102: audited dataset PointCloud2 (float32 xyz/intensity, uint8 tag/line, float64 absolute ns). Reconstructs the actual represented timestamps, using min(header, earliest point) as base, preserving order and rejecting incompatible layouts. Other driver layouts require an explicit adapter; no generic claim.
- Both routes retain native thinning and blind filtering, then stable-sort retained point offsets (ms). The inherited estimator uses the final retained point as the scan end, not the unfiltered maximum. The retained/raw endpoint difference, inter-scan overlap, IMU grouping and any timestamp jump repair still need comparison with the ROS1 reference.
- LIO-only launch requires explicit config. Example M2TD/Driving calibration from stage4 data audit; Driving calibration is nominal. YAML numerical settings originate from the existing Avia config with explicit candidate settings; NOT verified to equal stage4 effective configs. Extra S10 state-machine / occlusion gates are disabled in these example configs, but other mathematical differences in the inherited estimator remain to be audited.

## Build and test
Use an isolated Humble workspace, with ROS2 vikit_common, vikit_ros and livox_ros_driver2 from the existing verified environment.
```bash
colcon build --packages-up-to fast_livo --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select fast_livo
colcon test-result --verbose
ros2 launch fast_livo mid360_lio.launch.py params_file:="$(ros2 pkg prefix fast_livo)/share/fast_livo/config/mid360_m2td_lio.yaml" rviz:=true
```
Use M2TD replay topics /livox/mid360 and /livox/imu_mid or explicit remaps. For Driving choose mid360_driving_lio.yaml. Slippage must use the audited topics, identity rotation/zero translation and actual reference configuration, not M2TD or Driving calibration.

Before use in a thesis comparison: freeze and compare the stage4 ROS1 baseline, effective parameters, physical input and scan/IMU windows; compare initialization, deskew, residuals, state/covariance, map, outputs at native timestamps. Test short and full sequences, including out-of-order points, scan overlap and queue drain. No alignment/tuning to conceal port discrepancies. The new GTests are source-level test additions; no compilation or replay has been performed by the remote editing session.
