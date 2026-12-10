# FAST-LIVO2 ROS2 Humble for MRDVS S10 Ultra

This repository is a ROS2 Humble port of FAST-LIVO2, with an additional integration path for the MRDVS S10 Ultra RGB + ToF + IMU sensor.

The current target is practical bring-up on real hardware:

- stable one-command startup
- visible map output in RViz2
- S10 PointCloud2 field auto-detection and configurable parsing
- optional VIO path with RGB enabled

## 1. Current status

On the current S10 Ultra hardware, the following path is verified:

- `lx_camera_ros` publishes RGB, PointCloud2, IMU, and `mrdvs_tof -> mrdvs_rgb` TF
- `fast_livo` starts from a single launch file
- LIO runs continuously and publishes `/cloud_registered`
- VIO can initialize and run when `common.img_en: 1`

Known runtime caveats:

- `lx_camera_ros` may abort on `Ctrl-C`; this is a driver shutdown issue
- if TF is unavailable at startup, `fast_livo` falls back to YAML `Rcl/Pcl`
- drift is still under tuning; use the parameter section below instead of assuming the current config is final

## 2. Camera model note

### 2.1 Was fisheye considered?

Partially, but not as a dedicated fisheye model in the active S10 config.

The current S10 configuration file is [`config/camera_s10u.yaml`](config/camera_s10u.yaml), and it uses:

- `cam_model: Pinhole`
- vendor RGB intrinsics
- radial-tangential distortion coefficients from the S10 device

This matches the calibration format currently exposed by the device interface: the RGB camera is being treated as a distorted pinhole camera, not as an `EquidistantCamera` or `Ocam` model.

That is deliberate for now, because the vendor-provided RGB calibration currently behaves like a standard pinhole + distortion calibration in this pipeline, and this is the path that has been tested with the current FAST-LIVO2 VIO flow.

### 2.2 Important fix already applied

The `vikit` ROS camera loader previously ignored `cam_d4` on the `Pinhole` path, so only 4 distortion coefficients were actually used even though the S10 config provided 5.

This repository now uses all 5 `cam_d0` .. `cam_d4` coefficients for `Pinhole`.

That matters because an incomplete distortion model can introduce reprojection bias, especially toward the image edge, which can directly show up as VIO drift.

### 2.3 If the RGB camera is truly fisheye

The underlying `vikit` loader supports multiple camera models:

- `Pinhole`
- `EquidistantCamera`
- `Ocam`
- `PolynomialCamera`
- `ATAN`

However, do not switch the S10 camera to `EquidistantCamera` just because the image looks wide-angle.

Only switch if:

- you have a calibration solved in that model
- the distortion parameters are in the matching format (`k1..k4` for `EquidistantCamera`)
- you re-validate VIO after the change

The current practical recommendation is:

- keep `Pinhole` for now
- use the full 5-parameter distortion
- tune time sync and extrinsics first
- only revisit the camera model if drift remains high after those are stable

## 3. Workspace requirements

Validated environment:

- Ubuntu 22.04
- ROS2 Humble
- OpenCV 4.x
- PCL 1.8+
- Eigen 3.3+
- Sophus (`ros-$ROS_DISTRO-sophus` is acceptable)

Required workspace packages:

- `fast_livo`
- `vikit_common`
- `vikit_ros`
- `lx_camera_ros`

This workspace also keeps `livox_ros_driver2` support because FAST-LIVO2 still builds code paths for Livox message types.

## 4. Build

From the workspace root:

```bash
cd ~/fast_ws
colcon build --symlink-install --packages-select vikit_common vikit_ros fast_livo
source ~/fast_ws/install/setup.bash
```

If you changed only FAST-LIVO2 config or launch files, rebuilding just `fast_livo` is usually enough:

```bash
cd ~/fast_ws
colcon build --packages-select fast_livo
source ~/fast_ws/install/setup.bash
```

## 5. Reproducible S10 Ultra bring-up

### 5.1 Hardware assumptions

This flow assumes:

- the S10 Ultra is reachable at `192.168.100.82`
- the host NIC is on the same subnet (for example `192.168.100.99`)
- `lx_camera_ros` can open the device directly by IP

If the sensor IP changes, override it at launch time with `camera_ip:=...`.

### 5.2 One-command launch

Use the integrated bring-up entrypoint:

```bash
source ~/fast_ws/install/setup.bash
ros2 launch fast_livo s10u_bringup.launch.py
```

This launch file does the following:

- starts `lx_camera_ros`
- enables RGB, ToF point cloud, and IMU
- waits 6 seconds for device startup and data stream stabilization
- starts `fastlivo_mapping`
- starts RViz2 with the S10-ready config

Main launch file:

- [`launch/s10u_bringup.launch.py`](launch/s10u_bringup.launch.py)

### 5.3 What you should see

In the terminal:

- `Loaded LiDAR-to-camera extrinsic from tf2` or a YAML fallback warning
- `First S10 PointCloud2 at time: ...`
- repeated `[ LIO ] Update Voxel Map`
- repeated VIO logs such as `Retrieve ... visual sparse map` and `Append ... visual map points` when `img_en: 1`

In RViz2:

- `Global Options -> Fixed Frame` should be `camera_init`
- `mapping -> currPoints` should be enabled
- the main point cloud display should show `/cloud_registered`

The default RViz view in [`rviz_cfg/fast_livo2.rviz`](rviz_cfg/fast_livo2.rviz) is already adjusted for the current short-range S10 setup.

### 5.4 Useful launch overrides

Disable RViz:

```bash
ros2 launch fast_livo s10u_bringup.launch.py rviz:=false
```

Use a different device IP:

```bash
ros2 launch fast_livo s10u_bringup.launch.py camera_ip:=192.168.100.100
```

If the driver is already running separately:

```bash
ros2 launch fast_livo s10u_bringup.launch.py launch_driver:=false
```

Override the startup delay if needed:

```bash
ros2 launch fast_livo s10u_bringup.launch.py mapping_start_delay:=8.0
```

## 6. Quick runtime checks

Check that raw topics are alive:

```bash
ros2 topic hz /lx_camera_node/LxCamera_LidarCloud
ros2 topic hz /lx_camera_node/LxCamera_Rgb
ros2 topic hz /lx_camera_node/LxCamera_Imu
```

Check the first registered map cloud:

```bash
ros2 topic echo /cloud_registered --once
```

Expected:

- `header.frame_id: camera_init`

Check that the RGB/ToF extrinsic TF is present:

```bash
ros2 run tf2_ros tf2_echo mrdvs_tof mrdvs_rgb
```

If TF is not available, the system will fall back to `extrin_calib.Rcl` and `extrin_calib.Pcl` from the YAML file.

## 7. Main config files

S10 runtime config:

- [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

S10 camera intrinsics:

- [`config/camera_s10u.yaml`](config/camera_s10u.yaml)

Primary launch files:

- [`launch/s10u_bringup.launch.py`](launch/s10u_bringup.launch.py)
- [`launch/s10u_mapping.launch.py`](launch/s10u_mapping.launch.py)

RViz config:

- [`rviz_cfg/fast_livo2.rviz`](rviz_cfg/fast_livo2.rviz)

## 8. Parameters you will most likely tune

The current config runs, but drift should be expected until timing, noise, and extrinsics are tuned for your exact device and motion pattern.

The most important parameters are below.

### 8.1 Time alignment

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `time_offset.img_time_offset`
  - shifts RGB timestamps before synchronization
  - useful when the image consistently arrives earlier or later than the LiDAR update time

- `time_offset.image_sync_slack`
  - normal steady-state tolerance for minor image/LIO timestamp mismatch
  - if too small, you may see extra `Data Cut`
  - if too large, bad pairings may slip through

- `time_offset.startup_image_sync_slack`
  - wider startup-only tolerance to absorb first-frame jitter
  - this reduces startup image drops without loosening normal runtime matching too much

- `time_offset.lidar_time_offset`
  - shifts LiDAR message header time
  - keep this at `0.0` unless you have measured a real bias

- `time_offset.imu_time_offset`
  - shifts IMU timestamps
  - adjust only if you have measured IMU lead/lag

- `time_offset.exposure_time_init`
  - exposure midpoint compensation
  - usually leave at `0.0` first, then tune after basic sync is stable

### 8.2 Point cloud preprocessing

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `preprocess.blind`
  - minimum usable range
  - very important on S10 Ultra at short range
  - if set too high, all close points may be filtered and mapping will appear empty

- `preprocess.filter_size_surf`
  - voxel downsample leaf size before registration
  - smaller values preserve detail but increase compute and may amplify noise

- `preprocess.point_filter_num`
  - point thinning ratio in preprocessing
  - increasing it reduces compute, but can weaken constraints

- `preprocess.pointcloud2.*`
  - field names and timestamp interpretation for MRDVS PointCloud2
  - only change these if the driver layout changes

Useful fields:

- `x_field`
- `y_field`
- `z_field`
- `intensity_field`
- `timestamp_field`
- `timestamp_unit`
- `timestamp_scale_to_ms`
- `timestamp_is_relative`

### 8.3 IMU noise and initialization

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `imu.acc_cov`
  - accelerometer measurement covariance
  - too small can over-trust noisy accel data

- `imu.gyr_cov`
  - gyro measurement covariance
  - too small can over-trust angular rate noise

- `imu.b_acc_cov`
  - accelerometer bias random walk covariance

- `imu.b_gyr_cov`
  - gyro bias random walk covariance

- `imu.imu_int_frame`
  - IMU integration batch size

- `uav.gravity_align_en`
  - keep enabled unless you intentionally disable gravity alignment for debugging

If the trajectory drifts even when standing still, start by checking these parameters and the IMU data quality.

### 8.4 LIO backend

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `lio.max_iterations`
  - ICP / state estimation iteration budget
  - higher is slower but can improve convergence in difficult scenes

- `lio.dept_err`
  - depth residual noise model

- `lio.beam_err`
  - beam angular / geometric error model

- `lio.min_eigen_value`
  - degeneracy threshold
  - increasing it makes acceptance stricter

- `lio.voxel_size`
  - map voxel size
  - too large blurs geometry, too small increases noise and compute

- `lio.max_layer`
- `lio.max_points_num`
- `lio.layer_init_num`
  - voxel map structure density and growth behavior

### 8.5 VIO frontend

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `vio.max_iterations`
  - visual update iteration count

- `vio.outlier_threshold`
  - photometric / tracking outlier rejection threshold
  - if too tight, you lose visual constraints
  - if too loose, bad image constraints can add drift

- `vio.img_point_cov`
  - visual point covariance

- `vio.patch_size`
  - patch size for direct image alignment

- `vio.patch_pyrimid_level`
  - image pyramid depth

- `vio.raycast_en`
  - additional raycast path; keep off unless you are explicitly testing it

- `vio.inverse_composition_en`
  - direct alignment variant

- `vio.exposure_estimate_en`
  - exposure compensation during direct alignment

- `vio.inv_expo_cov`
  - inverse exposure covariance

If drift grows mainly during texture-poor or motion-blurred sequences, tune these after time sync and extrinsics are already reasonable.

### 8.6 Extrinsics

File: [`config/s10u_pointcloud2_ros2.yaml`](config/s10u_pointcloud2_ros2.yaml)

- `extrin_calib.extrinsic_T`
- `extrin_calib.extrinsic_R`
  - LiDAR to IMU extrinsic used by the estimator

- `extrin_calib.use_tf_camera_extrinsic`
  - if `true`, the system tries to read `mrdvs_tof -> mrdvs_rgb` from TF at startup

- `extrin_calib.camera_tf_parent`
- `extrin_calib.camera_tf_child`
- `extrin_calib.camera_tf_timeout_sec`
  - TF lookup source and timeout

- `extrin_calib.Rcl`
- `extrin_calib.Pcl`
  - fallback LiDAR-to-camera extrinsic used if TF is unavailable

Incorrect extrinsics are one of the fastest ways to create consistent drift.

### 8.7 Camera intrinsics

File: [`config/camera_s10u.yaml`](config/camera_s10u.yaml)

- `cam_model`
- `cam_fx`
- `cam_fy`
- `cam_cx`
- `cam_cy`
- `cam_d0` .. `cam_d4`
- `scale`

Important:

- `scale` changes the internal image resolution used by VIO
- it is not an optical calibration value
- reducing `scale` lowers compute but can weaken tracking

## 9. Recommended tuning order for drift

Do not tune everything at once. Use this order:

1. Confirm the map is visible in RViz and `/cloud_registered` is stable.
2. Confirm raw RGB, LiDAR, and IMU rates are stable.
3. Confirm `mrdvs_tof -> mrdvs_rgb` TF matches the device and is being loaded.
4. Tune time alignment:
   `img_time_offset`, `image_sync_slack`, `startup_image_sync_slack`
5. Tune close-range LiDAR preprocessing:
   `preprocess.blind`, `filter_size_surf`
6. Tune IMU covariances:
   `acc_cov`, `gyr_cov`, `b_acc_cov`, `b_gyr_cov`
7. Tune LIO map parameters:
   `voxel_size`, `max_iterations`, `min_eigen_value`
8. Tune VIO thresholds only after the above are stable.
9. Revisit the camera model only if drift still suggests projection model mismatch.

## 10. Recommended logging workflow while tuning

For parameter tuning, use:

```bash
ros2 launch fast_livo s10u_bringup.launch.py rviz:=false
```

Watch these log patterns:

- `Dropping empty point cloud after preprocessing`
  - usually means `preprocess.blind` is too large for the current range

- `[ Data Cut ] Dropping stale image frame`
  - usually means time sync is still off

- `[ Data Cut ] Clamping minor image lag`
  - small startup jitter was absorbed; this is usually acceptable

- repeated `[ LIO ] Update Voxel Map`
  - LIO is alive

- repeated VIO `Retrieve`, `Append`, `computeJacobianAndUpdateEKF`
  - visual updates are alive

## 11. Upstream references

This work is based on the FAST-LIVO2 project from HKU MARS Lab.

Useful references:

- FAST-LIVO2 paper: https://arxiv.org/pdf/2408.14035
- FAST-LIVO paper: https://arxiv.org/pdf/2203.00893
- FAST-Calib: https://www.arxiv.org/pdf/2507.17210

## 12. License

The original FAST-LIVO2 source is released under GPLv2.

## Optimized branch

See [optimization notes and verification limits](docs/OPTIMIZATION_REVIEW.md) for the time-chain and LIO numerical changes. The original research branch remains unchanged.
