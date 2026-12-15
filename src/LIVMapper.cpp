/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "LIVMapper.h"
#include "fast_livo/sensor_bridge/mid360_pointcloud2.h"
#include "fast_livo/data_contract/frame_convention.h"
#include "fast_livo/runtime/sync_decision.h"
#include "fast_livo/sensor_bridge/ros_input_adapter.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <thread>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vikit/camera_loader.h>

namespace
{
using fast_livo::data_contract::FrameConvention;
using fast_livo::data_contract::FrameSemantic;
using fast_livo::data_contract::ImuContinuityReport;
using fast_livo::data_contract::ImuPacket;
using fast_livo::data_contract::TimestampUnit;
using fast_livo::sensor_bridge::PointCloud2ContractConfig;
using fast_livo::sensor_bridge::PointTimeAssessment;
using fast_livo::runtime::RuntimeState;
using fast_livo::runtime::RuntimeStateInputs;
using fast_livo::runtime::RuntimeStateMachineConfig;

constexpr int kMrdvsPointCloud2LidarType = 100;
constexpr char kLidarImuExtrinsicSourceParameterValue[] = "parameter_value";
constexpr char kCameraExtrinsicSourceFixedYamlTfDisabled[] = "fixed_yaml_tf_disabled";
constexpr char kCameraExtrinsicSourceStartupTf2[] = "startup_tf2";
constexpr char kCameraExtrinsicSourceYamlAfterTfLookupFailure[] = "yaml_after_tf_lookup_failure";
constexpr char kCameraExtrinsicSourceYamlAfterInvalidTfConfig[] = "yaml_after_invalid_tf_config";
constexpr char kCameraExtrinsicSourceYamlVioDisabled[] = "yaml_vio_disabled";

bool hasExpectedSize(const std::vector<double> &values, std::size_t expected_size)
{
  return values.size() == expected_size;
}

std::vector<double> rotationMatrixToRowMajor(const tf2::Matrix3x3 &rotation)
{
  return {
      rotation[0][0], rotation[0][1], rotation[0][2],
      rotation[1][0], rotation[1][1], rotation[1][2],
      rotation[2][0], rotation[2][1], rotation[2][2]};
}

std::string boolToText(const bool value)
{
  return value ? "true" : "false";
}

std::string formatDoubleVector(const std::vector<double> &values, const int precision = 9)
{
  std::ostringstream oss;
  oss << '[' << std::fixed << std::setprecision(precision);
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    if (i != 0)
    {
      oss << ", ";
    }
    oss << values[i];
  }
  oss << ']';
  return oss.str();
}

std::string formatRowMajorMatrix3x3(const std::vector<double> &values, const int precision = 9)
{
  if (values.size() != 9)
  {
    return formatDoubleVector(values, precision);
  }

  std::ostringstream oss;
  oss << '[' << std::fixed << std::setprecision(precision);
  for (int row = 0; row < 3; ++row)
  {
    if (row != 0)
    {
      oss << ", ";
    }
    oss << '['
        << values[row * 3 + 0] << ", "
        << values[row * 3 + 1] << ", "
        << values[row * 3 + 2] << ']';
  }
  oss << ']';
  return oss.str();
}

PointCloud2ContractConfig makePointCloud2ContractConfig(const Preprocess &preprocess)
{
  PointCloud2ContractConfig config;
  config.x_field = preprocess.pointcloud2_x_field;
  config.y_field = preprocess.pointcloud2_y_field;
  config.z_field = preprocess.pointcloud2_z_field;
  config.intensity_field = preprocess.pointcloud2_intensity_field;
  config.timestamp_field = preprocess.pointcloud2_timestamp_field;
  config.roi_field = preprocess.pointcloud2_roi_field;
  config.row_field = preprocess.pointcloud2_row_field;
  config.col_field = preprocess.pointcloud2_col_field;
  config.timestamp_scale_to_ms = preprocess.pointcloud2_timestamp_scale_to_ms;
  config.timestamp_is_relative = preprocess.pointcloud2_timestamp_is_relative;
  config.point_filter_num = static_cast<std::size_t>(preprocess.point_filter_num > 0 ? preprocess.point_filter_num : 1);
  config.blind_range_squared = preprocess.blind_sqr;
  return config;
}
} // namespace

using namespace Sophus;
LIVMapper::LIVMapper(rclcpp::Node::SharedPtr &node, std::string node_name)
    : node(std::make_shared<rclcpp::Node>(node_name)),
      extT(0, 0, 0),
      extR(M3D::Identity())
{
  node = this->node;
  extrinT.assign(3, 0.0);
  extrinR.assign(9, 0.0);
  cameraextrinT.assign(3, 0.0);
  cameraextrinR.assign(9, 0.0);
  
  p_pre.reset(new Preprocess());
  p_imu.reset(new ImuProcess());

  readParameters(this->node);
  VoxelMapConfig voxel_config;
  loadVoxelConfig(this->node, voxel_config);

  visual_sub_map.reset(new PointCloudXYZI());
  feats_undistort.reset(new PointCloudXYZI());
  feats_down_body.reset(new PointCloudXYZI());
  feats_down_world.reset(new PointCloudXYZI());
  pcl_w_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_save.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity.reset(new PointCloudXYZI());
  voxelmap_manager.reset(new VoxelMapManager(voxel_config, voxel_map));
  vio_manager.reset(new VIOManager());
  root_dir = ROOT_DIR;
  initializeFiles();
  initializeComponents(this->node);          // initialize components errors
  path.header.stamp = sec2Stamp(0.0);
  path.header.frame_id = "camera_init";
}

LIVMapper::~LIVMapper()
{
  beginShutdown();
  closeOutputFiles();
}

bool LIVMapper::canUseRos() const
{
  if (shutdown_requested_.load(std::memory_order_relaxed) || !node)
  {
    return false;
  }
  const auto node_base = node->get_node_base_interface();
  if (!node_base)
  {
    return false;
  }
  const auto context = node_base->get_context();
  return context && context->is_valid();
}

void LIVMapper::beginShutdown()
{
  const bool already_requested = shutdown_requested_.exchange(true, std::memory_order_relaxed);
  if (already_requested)
  {
    return;
  }

  imu_prop_enable = false;
  new_imu = false;
  sig_buffer.notify_all();

  if (imu_prop_timer)
  {
    imu_prop_timer->cancel();
    imu_prop_timer.reset();
  }
}

void LIVMapper::closeOutputFiles()
{
  auto flush_and_close = [](std::ofstream &stream) {
    if (!stream.is_open())
    {
      return;
    }
    stream.flush();
    stream.close();
  };

  flush_and_close(fout_pre);
  flush_and_close(fout_out);
  flush_and_close(fout_visual_pos);
  flush_and_close(fout_lidar_pos);
  flush_and_close(fout_points);
}

void LIVMapper::readParameters(rclcpp::Node::SharedPtr &node)
{
  // declare parameters
  this->node->declare_parameter<std::string>("common.lid_topic", "/livox/lidar");
  this->node->declare_parameter<std::string>("common.imu_topic", "/livox/imu");
  this->node->declare_parameter<bool>("common.ros_driver_bug_fix", false);
  this->node->declare_parameter<int>("common.img_en", 1);
  this->node->declare_parameter<int>("common.lidar_en", 1);
  this->node->declare_parameter<std::string>("common.img_topic", "/left_camera/image");
  this->node->declare_parameter<int>("common.sensor_qos_depth", 100);
  this->node->declare_parameter<int>("runtime.buffer_limits.lidar", 120);
  this->node->declare_parameter<int>("runtime.buffer_limits.imu", 4000);
  this->node->declare_parameter<int>("runtime.buffer_limits.image", 120);
  this->node->declare_parameter<int>("runtime.buffer_limits.imu_propagate", 4000);

  this->node->declare_parameter<bool>("vio.normal_en", true);
  this->node->declare_parameter<bool>("vio.inverse_composition_en", false);
  this->node->declare_parameter<int>("vio.max_iterations", 5);
  this->node->declare_parameter<int>("vio.img_point_cov", 100);
  this->node->declare_parameter<bool>("vio.raycast_en", false);
  this->node->declare_parameter<bool>("vio.exposure_estimate_en", true);
  this->node->declare_parameter<double>("vio.inv_expo_cov", 0.1);
  this->node->declare_parameter<int>("vio.grid_size", 5);
  this->node->declare_parameter<int>("vio.grid_n_height", 17);
  this->node->declare_parameter<int>("vio.patch_pyrimid_level", 4);
  this->node->declare_parameter<int>("vio.patch_size", 8);
  this->node->declare_parameter<int>("vio.outlier_threshold", 100);
  this->node->declare_parameter<double>("time_offset.exposure_time_init", 0.0);
  this->node->declare_parameter<double>("time_offset.img_time_offset", 0.0);
  this->node->declare_parameter<double>("time_offset.image_sync_slack", 0.0);
  this->node->declare_parameter<double>("time_offset.startup_image_sync_slack", 0.0);
  this->node->declare_parameter<double>("time_offset.imu_time_offset", 0.0);
  this->node->declare_parameter<double>("time_offset.lidar_time_offset", 0.0);
  this->node->declare_parameter<double>("time_offset.lid_time_interval", 0.0);
  this->node->declare_parameter<bool>("uav.imu_rate_odom", false);
  this->node->declare_parameter<bool>("uav.gravity_align_en", false);

  this->node->declare_parameter<std::string>("evo.seq_name", "01");
  this->node->declare_parameter<bool>("evo.pose_output_en", false);
  this->node->declare_parameter<double>("imu.gyr_cov", 1.0);
  this->node->declare_parameter<double>("imu.acc_cov", 1.0);
  this->node->declare_parameter<double>("imu.b_gyr_cov", 0.0001);
  this->node->declare_parameter<double>("imu.b_acc_cov", 0.0001);
  this->node->declare_parameter<int>("imu.imu_int_frame", 30);
  this->node->declare_parameter<bool>("imu.imu_en", true);
  this->node->declare_parameter<bool>("imu.gravity_est_en", true);
  this->node->declare_parameter<bool>("imu.ba_bg_est_en", true);

  this->node->declare_parameter<double>("preprocess.blind", 0.01);
  this->node->declare_parameter<bool>("preprocess.hilti_en", false);
  this->node->declare_parameter<double>("preprocess.filter_size_surf", 0.5);
  this->node->declare_parameter<int>("preprocess.lidar_type", AVIA);
  this->node->declare_parameter<int>("preprocess.scan_line",6);
  this->node->declare_parameter<int>("preprocess.point_filter_num", 3);
  this->node->declare_parameter<bool>("preprocess.feature_extract_enabled", false);
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.x_field", "x");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.y_field", "y");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.z_field", "z");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.intensity_field", "intensity");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.timestamp_field", "timestamp");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.roi_field", "roi_index");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.row_field", "row_pos");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.col_field", "col_pos");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.timestamp_unit", "us");
  this->node->declare_parameter<double>("preprocess.pointcloud2.timestamp_scale_to_ms", 0.0);
  this->node->declare_parameter<bool>("preprocess.pointcloud2.timestamp_is_relative", false);
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.sort_mode", "");
  this->node->declare_parameter<std::string>("preprocess.pointcloud2.normalization_mode", "");
  this->node->declare_parameter<bool>("preprocess.pointcloud2.force_sort", false);
  this->node->declare_parameter<double>("preprocess.pointcloud2.frame_duration_sec", 0.0);

  this->node->declare_parameter<int>("pcd_save.interval", -1);
  this->node->declare_parameter<bool>("pcd_save.pcd_save_en", false);
  this->node->declare_parameter<bool>("image_save.img_save_en", false);
  this->node->declare_parameter<int>("image_save.interval", 1);

  this->node->declare_parameter<int>("pcd_save.type", 0);
  this->node->declare_parameter<bool>("pcd_save.colmap_output_en", false);
  this->node->declare_parameter<double>("pcd_save.filter_size_pcd", 0.5);
  this->node->declare_parameter<vector<double>>("extrin_calib.extrinsic_T", vector<double>{0.0, 0.0, 0.0});
  this->node->declare_parameter<vector<double>>("extrin_calib.extrinsic_R", vector<double>{1.0, 0.0, 0.0,
                                                                                            0.0, 1.0, 0.0,
                                                                                            0.0, 0.0, 1.0});
  this->node->declare_parameter<vector<double>>("extrin_calib.Pcl", vector<double>{0.0, 0.0, 0.0});
  this->node->declare_parameter<vector<double>>("extrin_calib.Rcl", vector<double>{1.0, 0.0, 0.0,
                                                                                    0.0, 1.0, 0.0,
                                                                                    0.0, 0.0, 1.0});
  this->node->declare_parameter<bool>("extrin_calib.use_tf_camera_extrinsic", true);
  this->node->declare_parameter<std::string>("extrin_calib.camera_tf_parent", "mrdvs_tof");
  this->node->declare_parameter<std::string>("extrin_calib.camera_tf_child", "mrdvs_rgb");
  this->node->declare_parameter<double>("extrin_calib.camera_tf_timeout_sec", 0.5);
  this->node->declare_parameter<double>("debug.plot_time", -10);
  this->node->declare_parameter<int>("debug.frame_cnt", 6);
  this->node->declare_parameter<int>("runtime.path_max_poses", static_cast<int>(path_max_poses));
  this->node->declare_parameter<bool>("runtime.logging.sensor_timestamps", log_sensor_timestamps);
  this->node->declare_parameter<bool>("runtime.logging.timing_tables", log_timing_tables);
  this->node->declare_parameter<int>("runtime.logging.timing_table_interval", timing_table_log_interval);
  this->node->declare_parameter<bool>("runtime.logging.feature_stats", log_feature_stats);
  this->node->declare_parameter<int>("runtime.logging.feature_stats_interval", feature_stats_log_interval);
  this->node->declare_parameter<bool>("runtime.logging.startup_status", log_startup_status);
  this->node->declare_parameter<bool>("runtime.logging.undistort_diagnostics", log_undistort_diagnostics);
  this->node->declare_parameter<int>("runtime.logging.undistort_diagnostic_log_interval_ms", undistort_diagnostic_log_interval_ms);
  this->node->declare_parameter<double>("runtime.logging.undistort_trigger_rotation_deg", undistort_trigger_rotation_deg);
  this->node->declare_parameter<double>("runtime.logging.undistort_trigger_point_offset_m", undistort_trigger_point_offset_m);
  this->node->declare_parameter<bool>("runtime.input_validation.enabled", input_validation_enabled);
  this->node->declare_parameter<bool>("runtime.input_validation.log_valid_samples", input_validation_log_valid_samples);
  this->node->declare_parameter<int>("runtime.input_validation.lidar_sample_stride", input_validation_lidar_sample_stride);
  this->node->declare_parameter<int>("runtime.input_validation.log_interval_ms", input_validation_log_interval_ms);
  this->node->declare_parameter<double>("runtime.input_validation.imu_gap_threshold_ms", input_validation_imu_gap_threshold_ms);
  this->node->declare_parameter<bool>("runtime.state_machine.enabled", runtime_state_machine_enabled);
  this->node->declare_parameter<bool>("runtime.state_machine.log_transitions", runtime_state_log_transitions);
  this->node->declare_parameter<bool>("runtime.diagnostics.enabled", runtime_diagnostics_enabled);
  this->node->declare_parameter<std::string>("runtime.diagnostics.topic", runtime_diagnostics_topic);
  this->node->declare_parameter<bool>("runtime.diagnostics.summary_enabled", runtime_state_summary_enabled);
  this->node->declare_parameter<std::string>("runtime.diagnostics.summary_topic", runtime_state_summary_topic);
  this->node->declare_parameter<bool>("runtime.control.suppress_cloud_on_unstable_state", runtime_control_suppress_cloud_on_unstable_state);
  this->node->declare_parameter<bool>("runtime.control.suppress_path_on_unstable_state", runtime_control_suppress_path_on_unstable_state);
  this->node->declare_parameter<bool>("runtime.control.suppress_pose_on_lost", runtime_control_suppress_pose_on_lost);
  this->node->declare_parameter<int>("runtime.state_machine.lost_after_degraded_frames", runtime_state_lost_after_degraded_frames);
  this->node->declare_parameter<int>("runtime.state_machine.lost_after_frozen_frames", runtime_state_lost_after_frozen_frames);
  this->node->declare_parameter<int>("runtime.state_machine.recover_after_tracking_frames", runtime_state_recover_after_tracking_frames);
  this->node->declare_parameter<int>("runtime.state_machine.recovery_hold_map_frames", runtime_state_recovery_hold_map_frames);
  this->node->declare_parameter<double>("runtime.sync_guard.imu_timestamp_jump_recovery_sec", imu_timestamp_jump_recovery_sec);
  this->node->declare_parameter<int>("runtime.sync_guard.imu_recovery_warning_interval_ms", imu_timestamp_recovery_warning_interval_ms);
  this->node->declare_parameter<double>("runtime.logging.sync_warning_grace_sec", sync_warning_grace_sec);
  this->node->declare_parameter<int>("runtime.logging.sync_warning_interval_ms", sync_warning_interval_ms);

  this->node->declare_parameter<double>("publish.blind_rgb_points", 0.01);
  this->node->declare_parameter<int>("publish.pub_scan_num", 1);
  this->node->declare_parameter<bool>("publish.pub_effect_point_en", false);
  this->node->declare_parameter<bool>("publish.dense_map_en", false);

  // get parameter
  this->node->get_parameter("common.lid_topic", lid_topic);
  this->node->get_parameter("common.imu_topic", imu_topic);
  this->node->get_parameter("common.ros_driver_bug_fix", ros_driver_fix_en);
  this->node->get_parameter("common.img_en", img_en);
  this->node->get_parameter("common.lidar_en", lidar_en);
  this->node->get_parameter("common.img_topic", img_topic);
  this->node->get_parameter("common.sensor_qos_depth", sensor_qos_depth);

  int lidar_buffer_max = static_cast<int>(lidar_buffer_max_size);
  int imu_buffer_max = static_cast<int>(imu_buffer_max_size);
  int image_buffer_max = static_cast<int>(img_buffer_max_size);
  int imu_prop_buffer_max = static_cast<int>(imu_prop_buffer_max_size);
  int path_pose_limit = static_cast<int>(path_max_poses);
  this->node->get_parameter("runtime.buffer_limits.lidar", lidar_buffer_max);
  this->node->get_parameter("runtime.buffer_limits.imu", imu_buffer_max);
  this->node->get_parameter("runtime.buffer_limits.image", image_buffer_max);
  this->node->get_parameter("runtime.buffer_limits.imu_propagate", imu_prop_buffer_max);
  this->node->get_parameter("runtime.path_max_poses", path_pose_limit);
  this->node->get_parameter("runtime.logging.sensor_timestamps", log_sensor_timestamps);
  this->node->get_parameter("runtime.logging.timing_tables", log_timing_tables);
  this->node->get_parameter("runtime.logging.timing_table_interval", timing_table_log_interval);
  this->node->get_parameter("runtime.logging.feature_stats", log_feature_stats);
  this->node->get_parameter("runtime.logging.feature_stats_interval", feature_stats_log_interval);
  this->node->get_parameter("runtime.logging.startup_status", log_startup_status);
  this->node->get_parameter("runtime.logging.undistort_diagnostics", log_undistort_diagnostics);
  this->node->get_parameter("runtime.logging.undistort_diagnostic_log_interval_ms", undistort_diagnostic_log_interval_ms);
  this->node->get_parameter("runtime.logging.undistort_trigger_rotation_deg", undistort_trigger_rotation_deg);
  this->node->get_parameter("runtime.logging.undistort_trigger_point_offset_m", undistort_trigger_point_offset_m);
  this->node->get_parameter("runtime.input_validation.enabled", input_validation_enabled);
  this->node->get_parameter("runtime.input_validation.log_valid_samples", input_validation_log_valid_samples);
  this->node->get_parameter("runtime.input_validation.lidar_sample_stride", input_validation_lidar_sample_stride);
  this->node->get_parameter("runtime.input_validation.log_interval_ms", input_validation_log_interval_ms);
  this->node->get_parameter("runtime.input_validation.imu_gap_threshold_ms", input_validation_imu_gap_threshold_ms);
  this->node->get_parameter("runtime.state_machine.enabled", runtime_state_machine_enabled);
  this->node->get_parameter("runtime.state_machine.log_transitions", runtime_state_log_transitions);
  this->node->get_parameter("runtime.diagnostics.enabled", runtime_diagnostics_enabled);
  this->node->get_parameter("runtime.diagnostics.topic", runtime_diagnostics_topic);
  this->node->get_parameter("runtime.diagnostics.summary_enabled", runtime_state_summary_enabled);
  this->node->get_parameter("runtime.diagnostics.summary_topic", runtime_state_summary_topic);
  this->node->get_parameter("runtime.control.suppress_cloud_on_unstable_state", runtime_control_suppress_cloud_on_unstable_state);
  this->node->get_parameter("runtime.control.suppress_path_on_unstable_state", runtime_control_suppress_path_on_unstable_state);
  this->node->get_parameter("runtime.control.suppress_pose_on_lost", runtime_control_suppress_pose_on_lost);
  this->node->get_parameter("runtime.state_machine.lost_after_degraded_frames", runtime_state_lost_after_degraded_frames);
  this->node->get_parameter("runtime.state_machine.lost_after_frozen_frames", runtime_state_lost_after_frozen_frames);
  this->node->get_parameter("runtime.state_machine.recover_after_tracking_frames", runtime_state_recover_after_tracking_frames);
  this->node->get_parameter("runtime.state_machine.recovery_hold_map_frames", runtime_state_recovery_hold_map_frames);
  this->node->get_parameter("runtime.sync_guard.imu_timestamp_jump_recovery_sec", imu_timestamp_jump_recovery_sec);
  this->node->get_parameter("runtime.sync_guard.imu_recovery_warning_interval_ms", imu_timestamp_recovery_warning_interval_ms);
  this->node->get_parameter("runtime.logging.sync_warning_grace_sec", sync_warning_grace_sec);
  this->node->get_parameter("runtime.logging.sync_warning_interval_ms", sync_warning_interval_ms);
  if (sensor_qos_depth < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "common.sensor_qos_depth must be >= 1. Clamping %d to 1.",
                sensor_qos_depth);
    sensor_qos_depth = 1;
  }
  if (lidar_buffer_max < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.buffer_limits.lidar must be >= 1. Clamping %d to 1.",
                lidar_buffer_max);
    lidar_buffer_max = 1;
  }
  if (imu_buffer_max < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.buffer_limits.imu must be >= 1. Clamping %d to 1.",
                imu_buffer_max);
    imu_buffer_max = 1;
  }
  if (image_buffer_max < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.buffer_limits.image must be >= 1. Clamping %d to 1.",
                image_buffer_max);
    image_buffer_max = 1;
  }
  if (imu_prop_buffer_max < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.buffer_limits.imu_propagate must be >= 1. Clamping %d to 1.",
                imu_prop_buffer_max);
    imu_prop_buffer_max = 1;
  }
  if (path_pose_limit < 0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.path_max_poses must be >= 0. Clamping %d to 0.",
                path_pose_limit);
    path_pose_limit = 0;
  }
  if (sync_warning_grace_sec < 0.0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.logging.sync_warning_grace_sec must be >= 0. Clamping %.3f to 0.",
                sync_warning_grace_sec);
    sync_warning_grace_sec = 0.0;
  }
  if (imu_timestamp_jump_recovery_sec <= 0.0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.sync_guard.imu_timestamp_jump_recovery_sec must be > 0. Clamping %.3f to 0.2.",
                imu_timestamp_jump_recovery_sec);
    imu_timestamp_jump_recovery_sec = 0.2;
  }
  if (imu_timestamp_recovery_warning_interval_ms < 0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.sync_guard.imu_recovery_warning_interval_ms must be >= 0. Clamping %d to 0.",
                imu_timestamp_recovery_warning_interval_ms);
    imu_timestamp_recovery_warning_interval_ms = 0;
  }
  if (sync_warning_interval_ms < 0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.logging.sync_warning_interval_ms must be >= 0. Clamping %d to 0.",
                sync_warning_interval_ms);
    sync_warning_interval_ms = 0;
  }
  if (timing_table_log_interval < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.logging.timing_table_interval must be >= 1. Clamping %d to 1.",
                timing_table_log_interval);
    timing_table_log_interval = 1;
  }
  if (feature_stats_log_interval < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.logging.feature_stats_interval must be >= 1. Clamping %d to 1.",
                feature_stats_log_interval);
    feature_stats_log_interval = 1;
  }
  if (input_validation_lidar_sample_stride < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.input_validation.lidar_sample_stride must be >= 1. Clamping %d to 1.",
                input_validation_lidar_sample_stride);
    input_validation_lidar_sample_stride = 1;
  }
  if (input_validation_log_interval_ms < 0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.input_validation.log_interval_ms must be >= 0. Clamping %d to 0.",
                input_validation_log_interval_ms);
    input_validation_log_interval_ms = 0;
  }
  if (input_validation_imu_gap_threshold_ms <= 0.0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.input_validation.imu_gap_threshold_ms must be > 0. Clamping %.3f to 50.0.",
                input_validation_imu_gap_threshold_ms);
    input_validation_imu_gap_threshold_ms = 50.0;
  }
  if (runtime_state_lost_after_degraded_frames < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.state_machine.lost_after_degraded_frames must be >= 1. Clamping %d to 1.",
                runtime_state_lost_after_degraded_frames);
    runtime_state_lost_after_degraded_frames = 1;
  }
  if (runtime_state_lost_after_frozen_frames < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.state_machine.lost_after_frozen_frames must be >= 1. Clamping %d to 1.",
                runtime_state_lost_after_frozen_frames);
    runtime_state_lost_after_frozen_frames = 1;
  }
  if (runtime_state_recover_after_tracking_frames < 1)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.state_machine.recover_after_tracking_frames must be >= 1. Clamping %d to 1.",
                runtime_state_recover_after_tracking_frames);
    runtime_state_recover_after_tracking_frames = 1;
  }
  if (runtime_state_recovery_hold_map_frames < 0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "runtime.state_machine.recovery_hold_map_frames must be >= 0. Clamping %d to 0.",
                runtime_state_recovery_hold_map_frames);
    runtime_state_recovery_hold_map_frames = 0;
  }
  lidar_buffer_max_size = static_cast<std::size_t>(lidar_buffer_max);
  imu_buffer_max_size = static_cast<std::size_t>(imu_buffer_max);
  img_buffer_max_size = static_cast<std::size_t>(image_buffer_max);
  imu_prop_buffer_max_size = static_cast<std::size_t>(imu_prop_buffer_max);
  path_max_poses = static_cast<std::size_t>(path_pose_limit);
  RuntimeStateMachineConfig runtime_state_config;
  runtime_state_config.lost_after_degraded_frames = runtime_state_lost_after_degraded_frames;
  runtime_state_config.lost_after_frozen_frames = runtime_state_lost_after_frozen_frames;
  runtime_state_config.recover_after_healthy_tracking_frames = runtime_state_recover_after_tracking_frames;
  runtime_state_config.recovery_hold_map_frames = runtime_state_recovery_hold_map_frames;
  runtime_state_machine.Configure(runtime_state_config);

  this->node->get_parameter("vio.normal_en", normal_en);
  this->node->get_parameter("vio.inverse_composition_en", inverse_composition_en);
  this->node->get_parameter("vio.max_iterations", max_iterations);
  this->node->get_parameter("vio.img_point_cov", IMG_POINT_COV);
  this->node->get_parameter("vio.raycast_en", raycast_en);
  this->node->get_parameter("vio.exposure_estimate_en", exposure_estimate_en);
  this->node->get_parameter("vio.inv_expo_cov", inv_expo_cov);
  this->node->get_parameter("vio.grid_size", grid_size);
  this->node->get_parameter("vio.grid_n_height", grid_n_height);
  this->node->get_parameter("vio.patch_pyrimid_level", patch_pyrimid_level);
  this->node->get_parameter("vio.patch_size", patch_size);
  this->node->get_parameter("vio.outlier_threshold", outlier_threshold);
  this->node->get_parameter("time_offset.exposure_time_init", exposure_time_init);
  this->node->get_parameter("time_offset.img_time_offset", img_time_offset);
  this->node->get_parameter("time_offset.image_sync_slack", image_sync_slack);
  this->node->get_parameter("time_offset.startup_image_sync_slack", startup_image_sync_slack);
  this->node->get_parameter("time_offset.imu_time_offset", imu_time_offset);
  this->node->get_parameter("time_offset.lidar_time_offset", lidar_time_offset);
  if (image_sync_slack < 0.0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "time_offset.image_sync_slack must be non-negative. Clamping %.6f to 0.0.",
                image_sync_slack);
    image_sync_slack = 0.0;
  }
  if (startup_image_sync_slack < 0.0)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "time_offset.startup_image_sync_slack must be non-negative. Clamping %.6f to 0.0.",
                startup_image_sync_slack);
    startup_image_sync_slack = 0.0;
  }
  double legacy_lidar_time_offset = 0.0;
  this->node->get_parameter("time_offset.lid_time_interval", legacy_lidar_time_offset);
  if (std::abs(lidar_time_offset) < 1e-9 && std::abs(legacy_lidar_time_offset) > 1e-9)
  {
    lidar_time_offset = legacy_lidar_time_offset;
    RCLCPP_WARN(this->node->get_logger(),
                "time_offset.lid_time_interval is deprecated. Use time_offset.lidar_time_offset instead.");
  }
  this->node->get_parameter("uav.imu_rate_odom", imu_prop_enable);
  this->node->get_parameter("uav.gravity_align_en", gravity_align_en);

  this->node->get_parameter("evo.seq_name", seq_name);
  this->node->get_parameter("evo.pose_output_en", pose_output_en);
  this->node->get_parameter("imu.gyr_cov", gyr_cov);
  this->node->get_parameter("imu.acc_cov", acc_cov);
  this->node->get_parameter("imu.b_gyr_cov", b_gyr_cov);
  this->node->get_parameter("imu.b_acc_cov", b_acc_cov);
  this->node->get_parameter("imu.imu_int_frame", imu_int_frame);
  this->node->get_parameter("imu.imu_en", imu_en);
  this->node->get_parameter("imu.gravity_est_en", gravity_est_en);
  this->node->get_parameter("imu.ba_bg_est_en", ba_bg_est_en);

  this->node->get_parameter("preprocess.blind", p_pre->blind);
  this->node->get_parameter("preprocess.filter_size_surf", filter_size_surf_min);
  this->node->get_parameter("preprocess.lidar_type", p_pre->lidar_type);
  this->node->get_parameter("preprocess.scan_line", p_pre->N_SCANS);
  this->node->get_parameter("preprocess.point_filter_num", p_pre->point_filter_num);
  this->node->get_parameter("preprocess.feature_extract_enabled", p_pre->feature_enabled);
  this->node->get_parameter("preprocess.hilti_en", hilti_en);
  p_pre->set(p_pre->feature_enabled, p_pre->lidar_type, p_pre->blind, p_pre->point_filter_num);

  std::string pc2_x_field;
  std::string pc2_y_field;
  std::string pc2_z_field;
  std::string pc2_intensity_field;
  std::string pc2_timestamp_field;
  std::string pc2_roi_field;
  std::string pc2_row_field;
  std::string pc2_col_field;
  std::string pc2_timestamp_unit;
  std::string pc2_sort_mode_name;
  std::string pc2_normalization_mode_name;
  double pc2_timestamp_scale_to_ms = 0.0;
  bool pc2_timestamp_is_relative = false;
  bool pc2_force_sort = false;
  this->node->get_parameter("preprocess.pointcloud2.x_field", pc2_x_field);
  this->node->get_parameter("preprocess.pointcloud2.y_field", pc2_y_field);
  this->node->get_parameter("preprocess.pointcloud2.z_field", pc2_z_field);
  this->node->get_parameter("preprocess.pointcloud2.intensity_field", pc2_intensity_field);
  this->node->get_parameter("preprocess.pointcloud2.timestamp_field", pc2_timestamp_field);
  this->node->get_parameter("preprocess.pointcloud2.roi_field", pc2_roi_field);
  this->node->get_parameter("preprocess.pointcloud2.row_field", pc2_row_field);
  this->node->get_parameter("preprocess.pointcloud2.col_field", pc2_col_field);
  this->node->get_parameter("preprocess.pointcloud2.timestamp_unit", pc2_timestamp_unit);
  this->node->get_parameter("preprocess.pointcloud2.timestamp_scale_to_ms", pc2_timestamp_scale_to_ms);
  this->node->get_parameter("preprocess.pointcloud2.timestamp_is_relative", pc2_timestamp_is_relative);
  this->node->get_parameter("preprocess.pointcloud2.sort_mode", pc2_sort_mode_name);
  this->node->get_parameter("preprocess.pointcloud2.normalization_mode", pc2_normalization_mode_name);
  this->node->get_parameter("preprocess.pointcloud2.force_sort", pc2_force_sort);
  this->node->get_parameter("preprocess.pointcloud2.frame_duration_sec", pointcloud2_frame_duration_sec);

  double effective_timestamp_scale_to_ms = pc2_timestamp_scale_to_ms;
  pointcloud2_contract_timestamp_unit = fast_livo::sensor_bridge::ParseTimestampUnitName(pc2_timestamp_unit);
  if (effective_timestamp_scale_to_ms <= 0.0)
  {
    effective_timestamp_scale_to_ms = fast_livo::sensor_bridge::TimestampUnitToMsScale(pc2_timestamp_unit);
    if (effective_timestamp_scale_to_ms <= 0.0)
    {
      effective_timestamp_scale_to_ms = p_pre->pointcloud2_timestamp_scale_to_ms;
      RCLCPP_WARN(this->node->get_logger(),
                  "Unsupported preprocess.pointcloud2.timestamp_unit='%s'. Falling back to %.9f ms per unit.",
                  pc2_timestamp_unit.c_str(),
                  effective_timestamp_scale_to_ms);
    }
  }
  if (pointcloud2_contract_timestamp_unit == TimestampUnit::kUnknown)
  {
    pointcloud2_contract_timestamp_unit = fast_livo::sensor_bridge::TimestampUnitFromMsScale(effective_timestamp_scale_to_ms);
  }

  const auto normalize_mode_name = [](std::string mode_name) {
    std::transform(mode_name.begin(), mode_name.end(), mode_name.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    return mode_name;
  };

  PointTimeSortMode effective_sort_mode = PointTimeSortMode::kAuto;
  const std::string normalized_sort_mode = normalize_mode_name(pc2_sort_mode_name);
  if (normalized_sort_mode.empty())
  {
    effective_sort_mode = pc2_force_sort ? PointTimeSortMode::kAlways : PointTimeSortMode::kAuto;
    if (pc2_force_sort)
    {
      RCLCPP_WARN(this->node->get_logger(),
                  "preprocess.pointcloud2.force_sort is deprecated. Use preprocess.pointcloud2.sort_mode='always' instead.");
    }
  }
  else if (normalized_sort_mode == "auto")
  {
    effective_sort_mode = PointTimeSortMode::kAuto;
  }
  else if (normalized_sort_mode == "always")
  {
    effective_sort_mode = PointTimeSortMode::kAlways;
  }
  else
  {
    effective_sort_mode = pc2_force_sort ? PointTimeSortMode::kAlways : PointTimeSortMode::kAuto;
    RCLCPP_WARN(this->node->get_logger(),
                "Unsupported preprocess.pointcloud2.sort_mode='%s'. Falling back to %s.",
                pc2_sort_mode_name.c_str(),
                effective_sort_mode == PointTimeSortMode::kAlways ? "always" : "auto");
  }

  PointTimeNormalizationMode effective_normalization_mode = PointTimeNormalizationMode::kOff;
  const std::string normalized_normalization_mode = normalize_mode_name(pc2_normalization_mode_name);
  if (normalized_normalization_mode.empty())
  {
    effective_normalization_mode =
        pointcloud2_frame_duration_sec > 0.0 ? PointTimeNormalizationMode::kAlways : PointTimeNormalizationMode::kOff;
  }
  else if (normalized_normalization_mode == "off")
  {
    effective_normalization_mode = PointTimeNormalizationMode::kOff;
  }
  else if (normalized_normalization_mode == "always")
  {
    effective_normalization_mode = PointTimeNormalizationMode::kAlways;
  }
  else if (normalized_normalization_mode == "repair_only")
  {
    effective_normalization_mode = PointTimeNormalizationMode::kRepairOnly;
  }
  else
  {
    effective_normalization_mode =
        pointcloud2_frame_duration_sec > 0.0 ? PointTimeNormalizationMode::kAlways : PointTimeNormalizationMode::kOff;
    RCLCPP_WARN(this->node->get_logger(),
                "Unsupported preprocess.pointcloud2.normalization_mode='%s'. Falling back to %s.",
                pc2_normalization_mode_name.c_str(),
                effective_normalization_mode == PointTimeNormalizationMode::kOff
                    ? "off"
                    : (effective_normalization_mode == PointTimeNormalizationMode::kAlways ? "always" : "repair_only"));
  }

  p_pre->configurePointCloud2Layout(pc2_x_field,
                                    pc2_y_field,
                                    pc2_z_field,
                                    pc2_intensity_field,
                                    pc2_timestamp_field,
                                    pc2_roi_field,
                                    pc2_row_field,
                                    pc2_col_field,
                                    pointcloud2_contract_timestamp_unit,
                                    effective_timestamp_scale_to_ms,
                                    pc2_timestamp_is_relative,
                                    effective_sort_mode,
                                    effective_normalization_mode,
                                    pointcloud2_frame_duration_sec);

  this->node->get_parameter("pcd_save.interval", pcd_save_interval);
  this->node->get_parameter("pcd_save.pcd_save_en", pcd_save_en);
  this->node->get_parameter("pcd_save.colmap_output_en", colmap_output_en);
  this->node->get_parameter("pcd_save.filter_size_pcd", filter_size_pcd);
  this->node->get_parameter("extrin_calib.extrinsic_T", extrinT);
  this->node->get_parameter("extrin_calib.extrinsic_R", extrinR);
  this->node->get_parameter("extrin_calib.Pcl", cameraextrinT);
  this->node->get_parameter("extrin_calib.Rcl", cameraextrinR);
  this->node->get_parameter("extrin_calib.use_tf_camera_extrinsic", use_tf_camera_extrinsic);
  this->node->get_parameter("extrin_calib.camera_tf_parent", camera_tf_parent_frame);
  this->node->get_parameter("extrin_calib.camera_tf_child", camera_tf_child_frame);
  this->node->get_parameter("extrin_calib.camera_tf_timeout_sec", camera_tf_timeout_sec);
  updateCameraExtrinsicSourceFromConfig();
  this->node->get_parameter("debug.plot_time", plot_time);
  this->node->get_parameter("debug.frame_cnt", frame_cnt);

  this->node->get_parameter("publish.blind_rgb_points", blind_rgb_points);
  this->node->get_parameter("publish.pub_scan_num", pub_scan_num);
  this->node->get_parameter("publish.pub_effect_point_en", pub_effect_point_en);
  this->node->get_parameter("publish.dense_map_en", dense_map_en);
}

void LIVMapper::updateCameraExtrinsicSourceFromConfig()
{
  if (!use_tf_camera_extrinsic)
  {
    camera_extrinsic_source = kCameraExtrinsicSourceFixedYamlTfDisabled;
    return;
  }

  if (camera_tf_parent_frame.empty() || camera_tf_child_frame.empty())
  {
    camera_extrinsic_source = kCameraExtrinsicSourceYamlAfterInvalidTfConfig;
    return;
  }

  camera_extrinsic_source = kCameraExtrinsicSourceYamlVioDisabled;
}

bool LIVMapper::tryLoadCameraExtrinsicFromTf()
{
  if (camera_extrinsic_locked)
  {
    RCLCPP_INFO(this->node->get_logger(),
                "Camera extrinsic is already latched at startup. Reusing the fixed LiDAR-to-camera extrinsic for the rest of this run.");
    return camera_extrinsic_loaded_from_tf;
  }

  if (!use_tf_camera_extrinsic)
  {
    camera_extrinsic_source = kCameraExtrinsicSourceFixedYamlTfDisabled;
    return false;
  }

  if (camera_tf_parent_frame.empty() || camera_tf_child_frame.empty())
  {
    camera_extrinsic_source = kCameraExtrinsicSourceYamlAfterInvalidTfConfig;
    RCLCPP_WARN(this->node->get_logger(),
                "extrin_calib.camera_tf_parent/camera_tf_child is empty. Using YAML Rcl/Pcl fallback.");
    return false;
  }

  const std::string lookup_node_name = std::string(this->node->get_name()) + "_camera_tf_lookup";
  auto tf_lookup_node = std::make_shared<rclcpp::Node>(lookup_node_name);
  tf2_ros::Buffer tf_buffer(tf_lookup_node->get_clock());
  tf2_ros::TransformListener tf_listener(tf_buffer, tf_lookup_node, true);

  try
  {
    const auto transform = tf_buffer.lookupTransform(camera_tf_parent_frame,
                                                     camera_tf_child_frame,
                                                     tf2::TimePointZero,
                                                     tf2::durationFromSec(std::max(0.0, camera_tf_timeout_sec)));

    tf2::Quaternion quaternion(transform.transform.rotation.x,
                               transform.transform.rotation.y,
                               transform.transform.rotation.z,
                               transform.transform.rotation.w);

    if (quaternion.length2() < 1e-12)
    {
      camera_extrinsic_source = kCameraExtrinsicSourceYamlAfterTfLookupFailure;
      RCLCPP_WARN(this->node->get_logger(),
                  "Received an invalid zero-norm quaternion from tf2 for %s -> %s. Using YAML Rcl/Pcl fallback.",
                  camera_tf_parent_frame.c_str(),
                  camera_tf_child_frame.c_str());
      return false;
    }

    quaternion.normalize();
    const tf2::Matrix3x3 rotation(quaternion);

    cameraextrinT = {
        transform.transform.translation.x,
        transform.transform.translation.y,
        transform.transform.translation.z};
    cameraextrinR = rotationMatrixToRowMajor(rotation);
    camera_extrinsic_source = kCameraExtrinsicSourceStartupTf2;

    RCLCPP_INFO(this->node->get_logger(),
                "Loaded LiDAR-to-camera extrinsic from tf2: %s -> %s. Overriding YAML Rcl/Pcl for startup latching.",
                camera_tf_parent_frame.c_str(),
                camera_tf_child_frame.c_str());
    RCLCPP_INFO(this->node->get_logger(),
                "TF camera extrinsic Pcl = [%.9f, %.9f, %.9f]",
                cameraextrinT[0], cameraextrinT[1], cameraextrinT[2]);
    return true;
  }
  catch (const tf2::TransformException &ex)
  {
    camera_extrinsic_source = kCameraExtrinsicSourceYamlAfterTfLookupFailure;
    const char *log_message =
        "Failed to load LiDAR-to-camera extrinsic from tf2 (%s -> %s): %s. Using YAML Rcl/Pcl fallback.";
    if (img_en)
    {
      RCLCPP_WARN(this->node->get_logger(),
                  log_message,
                  camera_tf_parent_frame.c_str(),
                  camera_tf_child_frame.c_str(),
                  ex.what());
    }
    else
    {
      RCLCPP_INFO(this->node->get_logger(),
                  log_message,
                  camera_tf_parent_frame.c_str(),
                  camera_tf_child_frame.c_str(),
                  ex.what());
    }
    return false;
  }
}

void LIVMapper::lockCameraExtrinsicAtStartup()
{
  if (camera_extrinsic_locked)
  {
    return;
  }

  updateCameraExtrinsicSourceFromConfig();
  camera_extrinsic_loaded_from_tf = tryLoadCameraExtrinsicFromTf();

  if (!hasExpectedSize(cameraextrinT, 3) || !hasExpectedSize(cameraextrinR, 9))
  {
    throw std::runtime_error("extrin_calib.Pcl must have 3 elements and extrin_calib.Rcl must have 9 elements.");
  }

  camera_extrinsic_locked = true;

  RCLCPP_INFO(this->node->get_logger(),
              "Camera extrinsic latched at startup. source=%s, startup_fixed_for_runtime=true, Pcl=%s, Rcl=%s",
              camera_extrinsic_source.c_str(),
              formatDoubleVector(cameraextrinT).c_str(),
              formatRowMajorMatrix3x3(cameraextrinR).c_str());
}

void LIVMapper::logExtrinsicStartupSummary()
{
  RCLCPP_INFO(this->node->get_logger(),
              "Extrinsic startup summary: img_en=%d, use_tf_camera_extrinsic=%s, camera_extrinsic_applied_to_vio=%s",
              img_en,
              boolToText(use_tf_camera_extrinsic).c_str(),
              boolToText(camera_extrinsic_applied_to_vio).c_str());

  RCLCPP_INFO(this->node->get_logger(),
              "LiDAR-IMU extrinsic summary: source=%s, no_tf_override_path=true, T=%s, R=%s",
              kLidarImuExtrinsicSourceParameterValue,
              formatDoubleVector(extrinT).c_str(),
              formatRowMajorMatrix3x3(extrinR).c_str());

  RCLCPP_INFO(this->node->get_logger(),
              "Camera extrinsic summary: source=%s, applied_to_vio=%s, use_tf_camera_extrinsic=%s, Pcl=%s, Rcl=%s",
              camera_extrinsic_source.c_str(),
              boolToText(camera_extrinsic_applied_to_vio).c_str(),
              boolToText(use_tf_camera_extrinsic).c_str(),
              formatDoubleVector(cameraextrinT).c_str(),
              formatRowMajorMatrix3x3(cameraextrinR).c_str());

  if (!camera_extrinsic_applied_to_vio)
  {
    if (!img_en)
    {
      RCLCPP_INFO(this->node->get_logger(),
                  "Camera extrinsic configured but unused because VIO is disabled (img_en=0).");
    }
    else
    {
      RCLCPP_WARN(this->node->get_logger(),
                  "Camera extrinsic is configured but was not applied to VIO. Check image pipeline initialization.");
    }
  }
}

void LIVMapper::initializeComponents(rclcpp::Node::SharedPtr &node) 
{
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
  
  // extrinT.assign({0.04165, 0.02326, -0.0284});
  // extrinR.assign({1, 0, 0, 0, 1, 0, 0, 0, 1});
  // cameraextrinT.assign({0.0194384, 0.104689,-0.0251952});
  // cameraextrinR.assign({0.00610193,-0.999863,-0.0154172,-0.00615449,0.0153796,-0.999863,0.999962,0.00619598,-0.0060598});

  if (!hasExpectedSize(extrinT, 3) || !hasExpectedSize(extrinR, 9))
  {
    throw std::runtime_error("extrin_calib.extrinsic_T must have 3 elements and extrin_calib.extrinsic_R must have 9 elements.");
  }

  extT << VEC_FROM_ARRAY(extrinT);
  extR << MAT_FROM_ARRAY(extrinR);
  const double extR_identity_delta_deg = Log(extR).norm() * 180.0 / M_PI;
  const double extR_det = extR.determinant();
  const double extR_orthonormal_error = (extR.transpose() * extR - M3D::Identity()).norm();
  const std::string extrin_t_text = formatDoubleVector(extrinT);
  const std::string extrin_r_text = formatRowMajorMatrix3x3(extrinR);

  if (extR_identity_delta_deg < 1e-6)
  {
    RCLCPP_WARN(this->node->get_logger(),
                "LiDAR->IMU extrinsic is configured as identity rotation. source=%s, T=%s, R=%s, no_tf_override_path=true. "
                "The driver publishes raw IMU axes in frame 'mrdvs_imu' without any axis remap and does not publish a mrdvs_tof<->mrdvs_imu tf. "
                "So identity rotation is currently an external calibration assumption, not something validated by the code path. det(R)=%.6f, ortho_err=%.6e.",
                kLidarImuExtrinsicSourceParameterValue,
                extrin_t_text.c_str(),
                extrin_r_text.c_str(),
                extR_det,
                extR_orthonormal_error);
  }
  else
  {
    RCLCPP_INFO(this->node->get_logger(),
                "LiDAR->IMU extrinsic configured. source=%s, T=%s, R=%s, no_tf_override_path=true, rotation_from_identity=%.6f deg, det(R)=%.6f, ortho_err=%.6e.",
                kLidarImuExtrinsicSourceParameterValue,
                extrin_t_text.c_str(),
                extrin_r_text.c_str(),
                extR_identity_delta_deg,
                extR_det,
                extR_orthonormal_error);
  }

  voxelmap_manager->extT_ << VEC_FROM_ARRAY(extrinT);
  voxelmap_manager->extR_ << MAT_FROM_ARRAY(extrinR);

  vio_manager->setImuToLidarExtrinsic(extT, extR);
  camera_extrinsic_applied_to_vio = false;

  if (img_en)
  {
    if (!use_tf_camera_extrinsic)
    {
      RCLCPP_WARN(this->node->get_logger(),
                  "Camera startup tf2 lookup is disabled. VIO will use fixed YAML LiDAR-to-camera extrinsic values for this run.");
    }

    lockCameraExtrinsicAtStartup();

    const bool cam_ok = vk::camera_loader::loadFromRosNs(this->node, "parameter_blackboard", vio_manager->cam);
    if (!cam_ok) { throw std::runtime_error("Camera model not correctly specified."); }

    vio_manager->grid_size = grid_size;
    vio_manager->patch_size = patch_size;
    vio_manager->outlier_threshold = outlier_threshold;
    vio_manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT);
    vio_manager->state = &_state;
    vio_manager->state_propagat = &state_propagat;
    vio_manager->max_iterations = max_iterations;
    vio_manager->img_point_cov = IMG_POINT_COV;
    vio_manager->normal_en = normal_en;
    vio_manager->inverse_composition_en = inverse_composition_en;
    vio_manager->raycast_en = raycast_en;
    vio_manager->grid_n_width = grid_n_width;
    vio_manager->grid_n_height = grid_n_height;
    vio_manager->patch_pyrimid_level = patch_pyrimid_level;
    vio_manager->exposure_estimate_en = exposure_estimate_en;
    vio_manager->colmap_output_en = colmap_output_en;
    vio_manager->log_timing_table = log_timing_tables;
    vio_manager->timing_log_interval = timing_table_log_interval;
    vio_manager->log_feature_stats = log_feature_stats;
    vio_manager->feature_stats_log_interval = feature_stats_log_interval;
    camera_extrinsic_applied_to_vio = true;
    vio_manager->initializeVIO();
  }
  else
  {
    updateCameraExtrinsicSourceFromConfig();
    RCLCPP_INFO(this->node->get_logger(),
                "Image pipeline disabled. Running without VIO initialization. Camera extrinsic source=%s, use_tf_camera_extrinsic=%s, startup_tf_lookup_attempted=false, unused_for_run=true.",
                camera_extrinsic_source.c_str(),
                boolToText(use_tf_camera_extrinsic).c_str());
  }

  logExtrinsicStartupSummary();

  p_imu->set_extrinsic(extT, extR);
  p_imu->set_gyr_cov_scale(V3D(gyr_cov, gyr_cov, gyr_cov));
  p_imu->set_acc_cov_scale(V3D(acc_cov, acc_cov, acc_cov));
  p_imu->set_inv_expo_cov(inv_expo_cov);
  p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
  p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
  p_imu->set_imu_init_frame_num(imu_int_frame);
  p_imu->set_startup_logging(log_startup_status);
  p_imu->configure_undistort_diagnostics(log_undistort_diagnostics,
                                         undistort_diagnostic_log_interval_ms,
                                         undistort_trigger_rotation_deg,
                                         undistort_trigger_point_offset_m);

  if (!imu_en) p_imu->disable_imu();
  if (!gravity_est_en) p_imu->disable_gravity_est();
  if (!ba_bg_est_en) p_imu->disable_bias_est();
  if (!exposure_estimate_en) p_imu->disable_exposure_est();

  slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;
}

void LIVMapper::initializeFiles() 
{
  if (pcd_save_en && colmap_output_en)
  {
      const std::string folderPath = std::string(ROOT_DIR) + "/scripts/colmap_output.sh";
      
      std::string chmodCommand = "chmod +x " + folderPath;
      
      int chmodRet = system(chmodCommand.c_str());  
      if (chmodRet != 0) {
          std::cerr << "Failed to set execute permissions for the script." << std::endl;
          return;
      }

      int executionRet = system(folderPath.c_str());
      if (executionRet != 0) {
          std::cerr << "Failed to execute the script." << std::endl;
          return;
      }
  }
  if(colmap_output_en) fout_points.open(std::string(ROOT_DIR) + "Log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if(pcd_save_en) fout_lidar_pos.open(std::string(ROOT_DIR) + "Log/pcd/lidar_poses.txt", std::ios::out);
  if(img_save_en) fout_visual_pos.open(std::string(ROOT_DIR) + "Log/image/image_poses.txt", std::ios::out);
  fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
}

void LIVMapper::initializeSubscribersAndPublishers(rclcpp::Node::SharedPtr &node, image_transport::ImageTransport &it_)
{
  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(static_cast<std::size_t>(sensor_qos_depth));
  if (p_pre->lidar_type == MID360_POINTCLOUD2) {
    sub_pcl = this->node->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, sensor_qos, std::bind(&LIVMapper::mid360_pcl_cbk, this, std::placeholders::_1));
  } else if (p_pre->lidar_type == AVIA || p_pre->lidar_type == MID360_CUSTOM) {
    sub_pcl = this->node->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, sensor_qos, std::bind(&LIVMapper::livox_pcl_cbk, this, std::placeholders::_1));
  } else {
    sub_pcl = this->node->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, sensor_qos, std::bind(&LIVMapper::standard_pcl_cbk, this, std::placeholders::_1));
  }
  sub_imu = this->node->create_subscription<sensor_msgs::msg::Imu>(imu_topic, sensor_qos, std::bind(&LIVMapper::imu_cbk, this, std::placeholders::_1));
  if (img_en)
  {
    sub_img = this->node->create_subscription<sensor_msgs::msg::Image>(img_topic, sensor_qos, std::bind(&LIVMapper::img_cbk, this, std::placeholders::_1));
  }
  tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this->node);
  
  pubLaserCloudFullRes = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100);
  pubNormal = this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/visualization_marker", 100);
  pubSubVisualMap = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pubLaserCloudEffect = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 100);
  pubLaserCloudMap = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 100);
  pubOdomAftMapped = this->node->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
  pubPath = this->node->create_publisher<nav_msgs::msg::Path>("/path", 10);
  plane_pub = this->node->create_publisher<visualization_msgs::msg::Marker>("/planner_normal", 1);
  voxel_pub = this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/voxels", 1);
  pubLaserCloudDyn = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj", 100);
  pubLaserCloudDynRmed = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_removed", 100);
  pubLaserCloudDynDbg = this->node->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher = this->node->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 10);
  if (runtime_diagnostics_enabled)
  {
    pubRuntimeDiagnostics = this->node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(runtime_diagnostics_topic, 10);
  }
  if (runtime_state_summary_enabled)
  {
    pubRuntimeStateSummary = this->node->create_publisher<std_msgs::msg::String>(runtime_state_summary_topic, 10);
  }
  if (img_en) { pubImage = it_.advertise("/rgb_img", 1); }
  pubImuPropOdom = this->node->create_publisher<nav_msgs::msg::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer = this->node->create_wall_timer(0.004s, std::bind(&LIVMapper::imu_prop_callback, this));
  voxelmap_manager->voxel_map_pub_= this->node->create_publisher<visualization_msgs::msg::MarkerArray>("/planes", 10000);
}

void LIVMapper::handleFirstFrame() 
{
  if (!is_first_frame)
  {
    _first_lidar_time = LidarMeasures.last_lio_update_time;
    p_imu->first_lidar_time = _first_lidar_time; // Only for IMU data log
    is_first_frame = true;
    if (log_startup_status)
    {
      RCLCPP_INFO(this->node->get_logger(), "FIRST LIDAR FRAME!");
    }
  }
}

void LIVMapper::gravityAlignment() 
{
  if (!p_imu->imu_need_init && !gravity_align_finished) 
  {
    if (log_startup_status)
    {
      RCLCPP_INFO(this->node->get_logger(), "Gravity Alignment Starts");
    }
    V3D ez(0, 0, -1), gz(_state.gravity);
    Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    _state.pos_end = G_R_I0 * _state.pos_end;
    _state.rot_end = G_R_I0 * _state.rot_end;
    _state.vel_end = G_R_I0 * _state.vel_end;
    _state.gravity = G_R_I0 * _state.gravity;
    gravity_align_finished = true;
    if (log_startup_status)
    {
      RCLCPP_INFO(this->node->get_logger(), "Gravity Alignment Finished");
    }
  }
}

void LIVMapper::processImu() 
{
  // double t0 = omp_get_wtime();

  p_imu->Process2(LidarMeasures, _state, feats_undistort);

  if (gravity_align_en) gravityAlignment();

  state_propagat = _state;
  voxelmap_manager->state_ = _state;
  voxelmap_manager->feats_undistort_ = feats_undistort;

  // double t_prop = omp_get_wtime();

  // std::cout << "[ Mapping ] feats_undistort: " << feats_undistort->size() << std::endl;
  // std::cout << "[ Mapping ] predict cov: " << _state.cov.diagonal().transpose() << std::endl;
  // std::cout << "[ Mapping ] predict sta: " << state_propagat.pos_end.transpose() << state_propagat.vel_end.transpose() << std::endl;
}

void LIVMapper::stateEstimationAndMapping() 
{
  switch (LidarMeasures.lio_vio_flg) 
  {
    case VIO:
      handleVIO();
      break;
    case LIO:
    case LO:
      handleLIO();
      break;
  }
}

void LIVMapper::handleVIO() 
{
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << std::endl;
    
  if (pcl_w_wait_pub->empty() || (pcl_w_wait_pub == nullptr)) 
  {
    updateRuntimeState(false);
    if (log_feature_stats)
    {
      RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                           *this->node->get_clock(),
                           2000,
                           "[ VIO ] No point.");
    }
    return;
  }

  const int vio_feature_log_interval = feature_stats_log_interval > 0 ? feature_stats_log_interval : 1;
  const bool log_vio_feature_stats = log_feature_stats && (((vio_manager->frame_count + 1) % vio_feature_log_interval) == 0);
  if (log_vio_feature_stats)
  {
    std::cout << "[ VIO ] Raw feature num: " << pcl_w_wait_pub->points.size() << std::endl;
  }

  if (fabs((LidarMeasures.last_lio_update_time - _first_lidar_time) - plot_time) < (frame_cnt / 2 * 0.1)) 
  {
    vio_manager->plot_flag = true;
  } 
  else 
  {
    vio_manager->plot_flag = false;
  }

  vio_manager->processFrame(LidarMeasures.measures.back().img, _pv_list, voxelmap_manager->voxel_map_, LidarMeasures.last_lio_update_time - _first_lidar_time);

  if (imu_prop_enable) 
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  // int size_sub_map = vio_manager->visual_sub_map_cur.size();
  // visual_sub_map->reserve(size_sub_map);
  // for (int i = 0; i < size_sub_map; i++) 
  // {
  //   PointType temp_map;
  //   temp_map.x = vio_manager->visual_sub_map_cur[i]->pos_[0];
  //   temp_map.y = vio_manager->visual_sub_map_cur[i]->pos_[1];
  //   temp_map.z = vio_manager->visual_sub_map_cur[i]->pos_[2];
  //   temp_map.intensity = 0.;
  //   visual_sub_map->push_back(temp_map);
  // }

  const double vio_update_time = !LidarMeasures.measures.empty() ? LidarMeasures.measures.back().vio_time : LidarMeasures.last_lio_update_time;
  const rclcpp::Time vio_update_stamp = sec2Stamp(std::max(0.0, vio_update_time));
  publish_frame_world(pubLaserCloudFullRes, vio_manager, vio_update_stamp, vio_update_time);
  publish_img_rgb(pubImage, vio_manager, vio_update_stamp);
  updateRuntimeState(false);

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::handleLIO() 
{    
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << endl;
           
  if (feats_undistort->empty() || (feats_undistort == nullptr)) 
  {
    voxelmap_manager->last_measurement_reliable_ = false;
    voxelmap_manager->last_measurement_frozen_ = false;
    voxelmap_manager->last_effective_feature_num_ = 0;
    voxelmap_manager->last_average_residual_ = 0.0;
    updateRuntimeState(true);
    if (log_feature_stats)
    {
      RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                           *this->node->get_clock(),
                           2000,
                           "[ LIO ] No point.");
    }
    return;
  }

  const int lio_feature_log_interval = feature_stats_log_interval > 0 ? feature_stats_log_interval : 1;
  const bool log_lio_feature_stats = log_feature_stats && (((frame_num + 1) % lio_feature_log_interval) == 0);

  double t0 = omp_get_wtime();

  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);
  
  double t_down = omp_get_wtime();

  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;
  
  if (!lidar_map_inited) 
  {
    lidar_map_inited = true;
    voxelmap_manager->BuildVoxelMap();
  }

  double t1 = omp_get_wtime();

  voxelmap_manager->StateEstimation(state_propagat);
  _state = voxelmap_manager->state_;
  _pv_list = voxelmap_manager->pv_list_;
  updateRuntimeState(true);
  const auto &runtime_snapshot = runtime_state_machine.snapshot();
  const bool unstable_output_state =
      runtime_snapshot.state == RuntimeState::kFrozen || runtime_snapshot.state == RuntimeState::kLost;
  const bool suppress_map_update =
      runtime_snapshot.state == RuntimeState::kLost || runtime_snapshot.state == RuntimeState::kRecovering;
  const bool suppress_cloud_publish = runtime_control_suppress_cloud_on_unstable_state && unstable_output_state;
  const bool suppress_path_publish = runtime_control_suppress_path_on_unstable_state && unstable_output_state;
  const bool suppress_pose_publish = runtime_control_suppress_pose_on_lost && runtime_snapshot.state == RuntimeState::kLost;

  double t2 = omp_get_wtime();

  if (imu_prop_enable) 
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  if (pose_output_en) 
  {
    static bool pos_opend = false;
    static int ocount = 0;
    std::ofstream outFile, evoFile;
    if (!pos_opend) 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opend = true;
      if (!evoFile.is_open()) RCLCPP_ERROR(this->node->get_logger(), "open fail\n");
    } 
    else 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
      if (!evoFile.is_open()) RCLCPP_ERROR(this->node->get_logger(), "open fail\n");
    }
    Eigen::Matrix4d outT;
    Eigen::Quaterniond q(_state.rot_end);
    evoFile << std::fixed;
    evoFile << LidarMeasures.last_lio_update_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }
  
  euler_cur = RotMtoEuler(_state.rot_end);
  geoQuat = tf::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));
  const double state_time = std::max(0.0, LidarMeasures.last_lio_update_time);
  const double lio_update_time = !LidarMeasures.measures.empty() ? std::max(0.0, LidarMeasures.measures.back().lio_time) : state_time;
  const rclcpp::Time state_stamp = sec2Stamp(state_time);
  const rclcpp::Time lio_update_stamp = sec2Stamp(lio_update_time);
  if (!suppress_pose_publish)
  {
    publish_odometry(pubOdomAftMapped, state_stamp);
  }
  else
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "Runtime control active: state=LOST, suppressing odometry and mavros pose publication until tracking recovers.");
  }

  double t3 = omp_get_wtime();

  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);

  const std::size_t pv_size = voxelmap_manager->pv_list_.size();
  const std::size_t world_lidar_size = world_lidar->points.size();
  const std::size_t cross_mat_size = voxelmap_manager->cross_mat_list_.size();
  const std::size_t body_cov_size = voxelmap_manager->body_cov_list_.size();
  const std::size_t safe_update_size = std::min(std::min(pv_size, world_lidar_size), std::min(cross_mat_size, body_cov_size));

  if (safe_update_size != pv_size || safe_update_size != world_lidar_size || safe_update_size != cross_mat_size || safe_update_size != body_cov_size)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "LIO point-var container size mismatch: pv=%zu world=%zu cross=%zu body_cov=%zu. Truncating to %zu to avoid map corruption.",
                         pv_size,
                         world_lidar_size,
                         cross_mat_size,
                         body_cov_size,
                         safe_update_size);
    voxelmap_manager->pv_list_.resize(safe_update_size);
  }

  for (size_t i = 0; i < safe_update_size; i++) 
  {
    voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
    M3D var = voxelmap_manager->body_cov_list_[i];
    var = (_state.rot_end * extR) * var * (_state.rot_end * extR).transpose() +
          (-point_crossmat) * _state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + _state.cov.block<3, 3>(3, 3);
    voxelmap_manager->pv_list_[i].var = var;
  }
  if (voxelmap_manager->last_measurement_reliable_ && !suppress_map_update)
  {
    voxelmap_manager->UpdateVoxelMap(voxelmap_manager->pv_list_);
    if (log_lio_feature_stats)
    {
      std::cout << "[ LIO ] Update Voxel Map" << std::endl;
    }
  }
  else if (suppress_map_update)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "Runtime control active: state=%s, suppressing voxel map update until map recovery completes.",
                         fast_livo::runtime::ToString(runtime_snapshot.state));
  }
  else if (log_lio_feature_stats)
  {
    if (voxelmap_manager->last_measurement_frozen_)
    {
      std::cout << "[ LIO ] Occlusion guard active. Freeze remaining frames: "
                << voxelmap_manager->freeze_remaining_frames_ << std::endl;
    }
    else
    {
      std::cout << "[ LIO ] Skip Voxel Map update due to weak constraints. effective feature num: "
                << voxelmap_manager->last_effective_feature_num_
                << " average residual: " << voxelmap_manager->last_average_residual_ << std::endl;
    }
  }
  _pv_list = voxelmap_manager->pv_list_;
  
  double t4 = omp_get_wtime();

  if(voxelmap_manager->config_setting_.map_sliding_en)
  {
    voxelmap_manager->mapSliding();
  }

  if (!suppress_cloud_publish)
  {
    PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++) 
    {
      RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
    }
    *pcl_w_wait_pub = *laserCloudWorld;

    publish_frame_world(pubLaserCloudFullRes, vio_manager, lio_update_stamp, lio_update_time);
    if (pub_effect_point_en) publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_, lio_update_stamp);
    if (voxelmap_manager->config_setting_.is_pub_plane_map_) voxelmap_manager->pubVoxelMap();
  }
  else
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "Runtime control active: state=%s, suppressing cloud publication.",
                         fast_livo::runtime::ToString(runtime_snapshot.state));
  }

  if (!suppress_path_publish)
  {
    publish_path(pubPath, state_stamp);
  }
  else
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "Runtime control active: state=%s, suppressing path publication.",
                         fast_livo::runtime::ToString(runtime_snapshot.state));
  }

  if (!suppress_pose_publish)
  {
    publish_mavros(mavros_pose_publisher, state_stamp);
  }

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp, aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n",
  //         t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  const int lio_log_interval = std::max(1, timing_table_log_interval);
  if (log_timing_tables && ((frame_num + 1) % lio_log_interval == 0))
  {
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
    printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  }

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::savePCD() 
{
  if (pcd_save_en && (pcl_wait_save->points.size() > 0 || pcl_wait_save_intensity->points.size() > 0) && pcd_save_interval < 0) 
  {
    std::string raw_points_dir = std::string(ROOT_DIR) + "Log/pcd/all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "Log/pcd/all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en)
    {
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
      pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
      voxel_filter.setInputCloud(pcl_wait_save);
      voxel_filter.setLeafSize(filter_size_pcd, filter_size_pcd, filter_size_pcd);
      voxel_filter.filter(*downsampled_cloud);
  
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save); // Save the raw point cloud data
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save->points.size() << RESET << std::endl;
      
      pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud); // Save the downsampled point cloud data
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir 
                << " with point count after filtering: " << downsampled_cloud->points.size() << RESET << std::endl;

      if(colmap_output_en)
      {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i) 
        {
            const auto& point = downsampled_cloud->points[i];
            fout_points << i << " "
                        << std::fixed << std::setprecision(6)
                        << point.x << " " << point.y << " " << point.z << " "
                        << static_cast<int>(point.r) << " "
                        << static_cast<int>(point.g) << " "
                        << static_cast<int>(point.b) << " "
                        << 0 << std::endl;
        }
      }
    }
    else
    {      
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save_intensity->points.size() << RESET << std::endl;
    }
  }
}

void LIVMapper::run(rclcpp::Node::SharedPtr &node) 
{
  (void)node;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(this->node);
  std::thread spin_thread([&executor]() {
    executor.spin();
  });
  auto shutdown_run = [&]() noexcept {
    beginShutdown();
    executor.cancel();
    if (spin_thread.joinable())
    {
      spin_thread.join();
    }
    try
    {
      savePCD();
    }
    catch (const std::exception &e)
    {
      std::cerr << "FAST-LIVO2 shutdown warning: savePCD() failed: " << e.what() << std::endl;
    }
    catch (...)
    {
      std::cerr << "FAST-LIVO2 shutdown warning: savePCD() failed with unknown exception." << std::endl;
    }
    closeOutputFiles();
  };

  try
  {
    while (canUseRos())
    {
      if (!sync_packages(LidarMeasures)) 
      {
        if (sync_dequeue_success_count > 0 ||
            sync_wait_imu_count > 0 ||
            sync_wait_img_count > 0 ||
            sync_drop_stale_img_count > 0)
        {
          RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                              *this->node->get_clock(),
                              5000,
                              "Sync stats: dequeue_success=%zu wait_imu=%zu wait_img=%zu drop_stale_img=%zu",
                              sync_dequeue_success_count,
                              sync_wait_imu_count,
                              sync_wait_img_count,
                              sync_drop_stale_img_count);
        }
        std::unique_lock<std::mutex> lock(mtx_buffer);
        sig_buffer.wait_for(lock,
                            std::chrono::milliseconds(2),
                            [this]() {
                              return shutdown_requested_.load(std::memory_order_relaxed) || !canUseRos();
                            });
        continue;
      }

      handleFirstFrame();

      processImu();

      // if (!p_imu->imu_time_init) continue;

      stateEstimationAndMapping();
    }
  }
  catch (...)
  {
    shutdown_run();
    throw;
  }
  shutdown_run();
}

void LIVMapper::prop_imu_once(StatesGroup &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr)
{
  double mean_acc_norm = p_imu->IMU_mean_acc_norm;
  acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
  angvel_avr -= imu_prop_state.bias_g;

  M3D Exp_f = Exp(angvel_avr, dt);
  /* propogation of IMU attitude */
  imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

  /* Specific acceleration (global frame) of IMU */
  V3D acc_imu = imu_prop_state.rot_end * acc_avr + V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

  /* propogation of IMU */
  imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;

  /* velocity of IMU */
  imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
}

void LIVMapper::imu_prop_callback()
{
  if (!canUseRos()) { return; }
  if (p_imu->imu_need_init || !new_imu || !ekf_finish_once) { return; }
  mtx_buffer_imu_prop.lock();
  new_imu = false; // 控制 propagate 频率和 IMU 频率一致
  if (imu_prop_enable && !prop_imu_buffer.empty())
  {
    static double last_t_from_lidar_end_time = 0;
    if (state_update_flg)
    {
      imu_propagate = latest_ekf_state;
      // drop all useless imu pkg
      while ((!prop_imu_buffer.empty() && stamp2Sec(prop_imu_buffer.front().header.stamp) < latest_ekf_time))
      {
        prop_imu_buffer.pop_front();
      }
      last_t_from_lidar_end_time = 0;
      for (int i = 0; i < prop_imu_buffer.size(); i++)
      {
        double t_from_lidar_end_time = stamp2Sec(prop_imu_buffer[i].header.stamp) - latest_ekf_time;
        double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
        // cout << "prop dt" << dt << ", " << t_from_lidar_end_time << ", " << last_t_from_lidar_end_time << endl;
        V3D acc_imu(prop_imu_buffer[i].linear_acceleration.x, prop_imu_buffer[i].linear_acceleration.y, prop_imu_buffer[i].linear_acceleration.z);
        V3D omg_imu(prop_imu_buffer[i].angular_velocity.x, prop_imu_buffer[i].angular_velocity.y, prop_imu_buffer[i].angular_velocity.z);
        prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
        last_t_from_lidar_end_time = t_from_lidar_end_time;
      }
      state_update_flg = false;
    }
    else
    {
      V3D acc_imu(newest_imu.linear_acceleration.x, newest_imu.linear_acceleration.y, newest_imu.linear_acceleration.z);
      V3D omg_imu(newest_imu.angular_velocity.x, newest_imu.angular_velocity.y, newest_imu.angular_velocity.z);
      double t_from_lidar_end_time = stamp2Sec(newest_imu.header.stamp) - latest_ekf_time;
      double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
      prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
      last_t_from_lidar_end_time = t_from_lidar_end_time;
    }

    V3D posi, vel_i;
    Eigen::Quaterniond q;
    posi = imu_propagate.pos_end;
    vel_i = imu_propagate.vel_end;
    q = Eigen::Quaterniond(imu_propagate.rot_end);
    imu_prop_odom.header.frame_id = "world";
    imu_prop_odom.header.stamp = newest_imu.header.stamp;
    imu_prop_odom.pose.pose.position.x = posi.x();
    imu_prop_odom.pose.pose.position.y = posi.y();
    imu_prop_odom.pose.pose.position.z = posi.z();
    imu_prop_odom.pose.pose.orientation.w = q.w();
    imu_prop_odom.pose.pose.orientation.x = q.x();
    imu_prop_odom.pose.pose.orientation.y = q.y();
    imu_prop_odom.pose.pose.orientation.z = q.z();
    imu_prop_odom.twist.twist.linear.x = vel_i.x();
    imu_prop_odom.twist.twist.linear.y = vel_i.y();
    imu_prop_odom.twist.twist.linear.z = vel_i.z();
    if (canUseRos() && pubImuPropOdom)
    {
      pubImuPropOdom->publish(imu_prop_odom);
    }
  }
  mtx_buffer_imu_prop.unlock();
}

void LIVMapper::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR * p + extT) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LIVMapper::pointBodyToWorld(const PointType &pi, PointType &po)
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T> void LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T> Matrix<T, 3, 1> LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi)
{
  V3D p(pi[0], pi[1], pi[2]);
  p = (_state.rot_end * (extR * p + extT) + _state.pos_end);
  Eigen::Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LIVMapper::validatePointCloud2Contract(const sensor_msgs::msg::PointCloud2 &msg,
                                            const PointTimeAssessment *point_time_assessment)
{
  if (!input_validation_enabled) return;

  ++input_validation_lidar_frame_counter;
  const bool should_validate =
      !input_validation_lidar_initialized ||
      (input_validation_lidar_frame_counter % static_cast<std::size_t>(input_validation_lidar_sample_stride) == 0);
  if (!should_validate) return;

  PointTimeAssessment local_point_time_assessment;
  if (point_time_assessment == nullptr)
  {
    local_point_time_assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
        msg,
        makePointCloud2ContractConfig(*p_pre),
        pointcloud2_contract_timestamp_unit);
    point_time_assessment = &local_point_time_assessment;
  }
  FrameConvention convention;
  convention.frame_id = msg.header.frame_id;
  convention.semantic = FrameSemantic::kLidar;

  if (!input_validation_lidar_initialized)
  {
    RCLCPP_INFO(this->node->get_logger(),
                "Input contract lidar initialized: %s, point_unit=%s, accepted_point_count=%zu, relative=%d, monotonic=%d, invalid=%zu, raw_min=%.3f, raw_max=%.3f, observed_span_ms=%.6f",
                convention.Summary().c_str(),
                fast_livo::data_contract::ToString(point_time_assessment->timestamp_unit),
                point_time_assessment->accepted_point_count,
                point_time_assessment->point_time_is_relative,
                point_time_assessment->monotonic,
                point_time_assessment->invalid_point_count,
                point_time_assessment->raw_min,
                point_time_assessment->raw_max,
                point_time_assessment->observed_span_ms);
    input_validation_lidar_initialized = true;
  }

  runtime_input_lidar_contract_monotonic = point_time_assessment->monotonic;
  runtime_input_lidar_contract_valid = point_time_assessment->valid;
  if (!point_time_assessment->valid)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract lidar invalid: frame_id=%s, point_unit=%s, accepted_point_count=%zu, invalid_point_count=%zu, timestamp_field=%s",
                         msg.header.frame_id.c_str(),
                         fast_livo::data_contract::ToString(point_time_assessment->timestamp_unit),
                         point_time_assessment->accepted_point_count,
                         point_time_assessment->invalid_point_count,
                         p_pre->pointcloud2_timestamp_field.c_str());
    return;
  }

  if (!point_time_assessment->monotonic)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract lidar non-monotonic point timestamps: frame_id=%s, point_unit=%s, out_of_order=%zu, relative=%d, reordered=%d",
                         msg.header.frame_id.c_str(),
                         fast_livo::data_contract::ToString(point_time_assessment->timestamp_unit),
                         point_time_assessment->out_of_order_count,
                         point_time_assessment->point_time_is_relative,
                         0);
  }
  else if (point_time_assessment->has_invalid)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract lidar has invalid point timestamps: frame_id=%s, point_unit=%s, invalid_point_count=%zu, accepted_point_count=%zu",
                         msg.header.frame_id.c_str(),
                         fast_livo::data_contract::ToString(point_time_assessment->timestamp_unit),
                         point_time_assessment->invalid_point_count,
                         point_time_assessment->accepted_point_count);
  }
  else if (input_validation_log_valid_samples)
  {
    RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract lidar healthy: frame_id=%s, point_unit=%s, accepted_point_count=%zu, raw_min=%.3f, raw_max=%.3f, observed_span_ms=%.6f",
                         msg.header.frame_id.c_str(),
                         fast_livo::data_contract::ToString(point_time_assessment->timestamp_unit),
                         point_time_assessment->accepted_point_count,
                         point_time_assessment->raw_min,
                         point_time_assessment->raw_max,
                         point_time_assessment->observed_span_ms);
  }
}

void LIVMapper::validateImuContract(const sensor_msgs::msg::Imu &msg)
{
  if (!input_validation_enabled) return;

  const ImuPacket packet = fast_livo::sensor_bridge::BuildImuPacketFromImu(msg);
  FrameConvention convention;
  convention.frame_id = msg.header.frame_id;
  convention.semantic = FrameSemantic::kImu;

  if (!input_validation_imu_initialized)
  {
    RCLCPP_INFO(this->node->get_logger(),
                "Input contract IMU initialized: %s, stamp_ns=%ld, finite_measurement=%d",
                convention.Summary().c_str(),
                packet.stamp_ns,
                packet.HasFiniteMeasurement());
    input_validation_imu_initialized = true;
    input_validation_last_imu_stamp_ns = packet.stamp_ns;
    return;
  }

  ImuPacket previous_packet;
  previous_packet.stamp_ns = input_validation_last_imu_stamp_ns;
  const ImuContinuityReport continuity_report =
      fast_livo::data_contract::EvaluateImuContinuity(
          &previous_packet,
          packet,
          static_cast<int64_t>(input_validation_imu_gap_threshold_ms * 1.0e6));
  runtime_input_imu_contract_monotonic = continuity_report.is_monotonic;
  runtime_input_imu_large_gap = continuity_report.has_large_gap;
  runtime_input_imu_contract_valid =
      packet.is_time_valid && packet.HasFiniteMeasurement() &&
      continuity_report.is_monotonic && !continuity_report.has_large_gap;

  if (!packet.is_time_valid || !packet.HasFiniteMeasurement())
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract IMU invalid: frame_id=%s, stamp_ns=%ld, finite_measurement=%d",
                         msg.header.frame_id.c_str(),
                         packet.stamp_ns,
                         packet.HasFiniteMeasurement());
  }
  else if (!continuity_report.is_monotonic)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract IMU non-monotonic timestamp: frame_id=%s, %s",
                         msg.header.frame_id.c_str(),
                         continuity_report.Summary().c_str());
  }
  else if (continuity_report.has_large_gap)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract IMU large timestamp gap: frame_id=%s, %s",
                         msg.header.frame_id.c_str(),
                         continuity_report.Summary().c_str());
  }
  else if (input_validation_log_valid_samples)
  {
    RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         input_validation_log_interval_ms,
                         "Input contract IMU healthy: frame_id=%s, %s",
                         msg.header.frame_id.c_str(),
                         continuity_report.Summary().c_str());
  }

  input_validation_last_imu_stamp_ns = packet.stamp_ns;
}

void LIVMapper::updateRuntimeState(const bool measurement_available)
{
  if (!runtime_state_machine_enabled) return;

  RuntimeStateInputs inputs;
  inputs.lidar_contract_ready = !input_validation_enabled || input_validation_lidar_initialized;
  inputs.imu_contract_ready = !input_validation_enabled || input_validation_imu_initialized;
  inputs.alignment_complete = !p_imu->imu_need_init && (!gravity_align_en || gravity_align_finished);
  inputs.measurement_available = measurement_available;
  inputs.measurement_reliable = voxelmap_manager->last_measurement_reliable_;
  inputs.measurement_frozen = voxelmap_manager->last_measurement_frozen_;
  inputs.lidar_contract_monotonic = !input_validation_enabled || runtime_input_lidar_contract_monotonic;
  inputs.lidar_contract_valid = !input_validation_enabled || runtime_input_lidar_contract_valid;
  inputs.imu_contract_monotonic = !input_validation_enabled || runtime_input_imu_contract_monotonic;
  inputs.imu_contract_valid = !input_validation_enabled || runtime_input_imu_contract_valid;
  inputs.imu_large_gap = input_validation_enabled && runtime_input_imu_large_gap;
  inputs.severe_input_issue =
      input_validation_enabled &&
      (!runtime_input_lidar_contract_valid || !runtime_input_imu_contract_monotonic || runtime_input_imu_large_gap);
  inputs.effective_feature_num = voxelmap_manager->last_effective_feature_num_;
  inputs.average_residual = voxelmap_manager->last_average_residual_;

  if (inputs.measurement_frozen)
  {
    inputs.reason_hint = "occlusion_guard";
  }
  else if (!inputs.imu_contract_valid)
  {
    inputs.reason_hint = runtime_input_imu_large_gap ? "imu_large_gap" : "imu_non_monotonic";
  }
  else if (!inputs.lidar_contract_valid)
  {
    inputs.reason_hint = "invalid_lidar_contract";
  }
  else if (measurement_available && !inputs.measurement_reliable)
  {
    inputs.reason_hint = "weak_constraints";
  }

  const auto transition = runtime_state_machine.Update(inputs);
  publishRuntimeDiagnostics();
  publishRuntimeStateSummary();
  if (!runtime_state_log_transitions || !transition.changed) return;

  const auto &snapshot = runtime_state_machine.snapshot();
  const char *from_state = fast_livo::runtime::ToString(transition.from);
  const char *to_state = fast_livo::runtime::ToString(transition.to);

  if (transition.to == RuntimeState::kTracking ||
      transition.to == RuntimeState::kRecovering ||
      transition.to == RuntimeState::kInit ||
      transition.to == RuntimeState::kAligning)
  {
    RCLCPP_INFO(this->node->get_logger(),
                "Runtime state transition: %s -> %s, reason=%s, effective_feature_num=%d, average_residual=%.6f, recovery_hold_remaining=%d, lidar_contract_valid=%d, imu_contract_valid=%d",
                from_state,
                to_state,
                transition.reason.c_str(),
                snapshot.effective_feature_num,
                snapshot.average_residual,
                snapshot.recovery_hold_remaining_frames,
                snapshot.lidar_contract_valid,
                snapshot.imu_contract_valid);
  }
  else
  {
    RCLCPP_WARN(this->node->get_logger(),
                "Runtime state transition: %s -> %s, reason=%s, effective_feature_num=%d, average_residual=%.6f, degraded_frames=%d, frozen_frames=%d, recovery_hold_remaining=%d, lidar_contract_valid=%d, imu_contract_valid=%d",
                from_state,
                to_state,
                transition.reason.c_str(),
                snapshot.effective_feature_num,
                snapshot.average_residual,
                snapshot.consecutive_degraded_frames,
                snapshot.consecutive_frozen_frames,
                snapshot.recovery_hold_remaining_frames,
                snapshot.lidar_contract_valid,
                snapshot.imu_contract_valid);
  }
}

void LIVMapper::publishRuntimeDiagnostics()
{
  if (!canUseRos() || !runtime_diagnostics_enabled || !pubRuntimeDiagnostics) return;
  const auto message = fast_livo::diagnostics::BuildRuntimeStateDiagnosticArray(
      runtime_state_machine.snapshot(),
      this->node->now(),
      this->node->get_fully_qualified_name());
  pubRuntimeDiagnostics->publish(message);
}

void LIVMapper::publishRuntimeStateSummary()
{
  if (!canUseRos() || !runtime_state_summary_enabled || !pubRuntimeStateSummary) return;
  const auto message = fast_livo::diagnostics::BuildRuntimeStateSummaryMessage(
      runtime_state_machine.snapshot());
  pubRuntimeStateSummary->publish(message);
}

void LIVMapper::RGBpointBodyToWorld(PointType const *const pi, PointType *const po)
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
  po->curvature = pi->curvature;
  po->normal_x = pi->normal_x;
  po->normal_y = pi->normal_y;
  po->normal_z = pi->normal_z;
}

void LIVMapper::RGBpointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu(extR * p_body_lidar + extT);

  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
  po->curvature = pi->curvature;
  po->normal_x = pi->normal_x;
  po->normal_y = pi->normal_y;
  po->normal_z = pi->normal_z;
}

void LIVMapper::standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  if (!canUseRos()) return;
  if (!lidar_en) return;
  PointTimeAssessment point_time_assessment;
  PointTimeAssessment *point_time_assessment_ptr = nullptr;
  if (p_pre->lidar_type == kMrdvsPointCloud2LidarType)
  {
    point_time_assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
        *msg,
        makePointCloud2ContractConfig(*p_pre),
        pointcloud2_contract_timestamp_unit);
    point_time_assessment_ptr = &point_time_assessment;
  }
  validatePointCloud2Contract(*msg, point_time_assessment_ptr);

  double cur_head_time = stamp2Sec(msg->header.stamp) + lidar_time_offset;
  if (!pointcloud2_layout_logged)
  {
    RCLCPP_INFO(this->node->get_logger(), "First S10 PointCloud2 at time: %.6f", cur_head_time);
    const std::string layout_summary = fast_livo::sensor_bridge::SummarizePointCloud2Layout(
        *msg,
        makePointCloud2ContractConfig(*p_pre));
    RCLCPP_INFO(this->node->get_logger(), "%s", layout_summary.c_str());
    pointcloud2_layout_logged = true;
  }
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr, point_time_assessment_ptr);
  if (point_time_assessment_ptr != nullptr && p_pre->last_point_time_summary.assessed)
  {
    const auto &summary = p_pre->last_point_time_summary;
    if (!summary.valid || summary.has_invalid)
    {
      RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                           *this->node->get_clock(),
                           input_validation_log_interval_ms,
                           "MRDVS %s counters={non_monotonic=%zu sort=%zu normalization=%zu invalid=%zu}",
                           summary.Summary().c_str(),
                           p_pre->point_time_non_monotonic_count,
                           p_pre->point_time_sort_applied_count,
                           p_pre->point_time_normalization_applied_count,
                           p_pre->point_time_invalid_count);
    }
    else
    {
      RCLCPP_INFO_THROTTLE(this->node->get_logger(),
                           *this->node->get_clock(),
                           input_validation_log_interval_ms,
                           "MRDVS %s counters={non_monotonic=%zu sort=%zu normalization=%zu invalid=%zu}",
                           summary.Summary().c_str(),
                           p_pre->point_time_non_monotonic_count,
                           p_pre->point_time_sort_applied_count,
                           p_pre->point_time_normalization_applied_count,
                           p_pre->point_time_invalid_count);
    }
  }
  if (!ptr || ptr->empty())
  {
    RCLCPP_WARN(this->node->get_logger(), "Dropping empty point cloud after preprocessing.");
    return;
  }
  std::size_t dropped_lidar_frames = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (cur_head_time < last_timestamp_lidar)
    {
      RCLCPP_ERROR(this->node->get_logger(),"lidar loop back, clear buffer");
      lid_raw_data_buffer.clear();
      lid_header_time_buffer.clear();
    }
    lid_raw_data_buffer.push_back(ptr);
    lid_header_time_buffer.push_back(cur_head_time);
    while (lid_raw_data_buffer.size() > lidar_buffer_max_size && !lid_raw_data_buffer.empty() && !lid_header_time_buffer.empty())
    {
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      ++dropped_lidar_frames;
    }
    last_timestamp_lidar = cur_head_time;
  }
  if (dropped_lidar_frames > 0)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "LiDAR buffer overflow: dropped %zu old frame(s). limit=%zu",
                         dropped_lidar_frames,
                         lidar_buffer_max_size);
  }
  sig_buffer.notify_all();
}

void LIVMapper::mid360_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  if (!canUseRos() || !lidar_en) return;
  auto converted = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  std::string error;
  if (!fast_livo::sensor_bridge::ConvertMid360PointCloud2(*msg, *converted, error))
  {
    RCLCPP_ERROR_THROTTLE(this->node->get_logger(), *this->node->get_clock(), 2000,
                          "MID-360 PointCloud2 rejected: %s", error.c_str());
    return;
  }
  livox_pcl_cbk(converted);
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg_in)
{
  if (!canUseRos()) return;
  if (!lidar_en) return;
  livox_ros_driver2::msg::CustomMsg::SharedPtr msg(new livox_ros_driver2::msg::CustomMsg(*msg_in));
  // if ((abs(stamp2Sec(msg->header.stamp) - last_timestamp_lidar) > 0.2 && last_timestamp_lidar > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("lidar jumps %.3f\n", stamp2Sec(msg->header.stamp) - last_timestamp_lidar);
  //   sync_jump_flag = true;
  //   msg->header.stamp = rclcpp::Time().fromSec(last_timestamp_lidar + 0.1);
  // }
  const bool mid360 = p_pre->lidar_type == MID360_CUSTOM || p_pre->lidar_type == MID360_POINTCLOUD2;
  double cur_head_time = stamp2Sec(msg->header.stamp) + (mid360 ? lidar_time_offset : 0.0);
  if (log_sensor_timestamps)
  {
    RCLCPP_INFO(this->node->get_logger(), "Get LiDAR, its header time: %.6f", cur_head_time);
  }
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);

  if (!ptr || ptr->empty() || (mid360 && ptr->size() < 2)) {
    RCLCPP_ERROR(this->node->get_logger(), "Received an empty or insufficient point cloud");
    return;
  }

  bool log_hard_imu_lidar_lag = false;
  double timediff_imu_wrt_lidar = 0.0;
  std::size_t dropped_lidar_frames = 0;
  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (abs(last_timestamp_imu - stamp2Sec(msg->header.stamp)) > 1.0 && !imu_buffer.empty())
    {
      timediff_imu_wrt_lidar = last_timestamp_imu - stamp2Sec(msg->header.stamp);
      log_hard_imu_lidar_lag = true;
      // imu_time_offset = timediff_imu_wrt_lidar;
    }

    if (cur_head_time < last_timestamp_lidar)
    {
      RCLCPP_ERROR(this->node->get_logger(), "lidar loop back, clear buffer");
      lid_raw_data_buffer.clear();
      lid_header_time_buffer.clear();
    }
    lid_raw_data_buffer.push_back(ptr);
    lid_header_time_buffer.push_back(cur_head_time);
    while (lid_raw_data_buffer.size() > lidar_buffer_max_size && !lid_raw_data_buffer.empty() && !lid_header_time_buffer.empty())
    {
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      ++dropped_lidar_frames;
    }
    last_timestamp_lidar = cur_head_time;
  }
  if (log_hard_imu_lidar_lag)
  {
    RCLCPP_INFO(this->node->get_logger(), "\033[95mSelf sync IMU and LiDAR, HARD time lag is %.10lf \n\033[0m", timediff_imu_wrt_lidar - 0.100);
  }
  if (dropped_lidar_frames > 0)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "LiDAR buffer overflow: dropped %zu old frame(s). limit=%zu",
                         dropped_lidar_frames,
                         lidar_buffer_max_size);
  }
  sig_buffer.notify_all();
}

void LIVMapper::imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in)
{
  if (!canUseRos()) return;
  if (!imu_en) return;

  validateImuContract(*msg_in);

  if (last_timestamp_lidar < 0.0) return;
  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
  msg->header.stamp = sec2Stamp(stamp2Sec(msg->header.stamp) - imu_time_offset);
  double timestamp = stamp2Sec(msg->header.stamp);

  const double imu_lidar_delta = std::fabs(last_timestamp_lidar - timestamp);
  const bool sync_warning_grace_active =
      (_first_lidar_time <= 0.0) ||
      ((last_timestamp_lidar - _first_lidar_time) < sync_warning_grace_sec);
  if (imu_lidar_delta > 0.5 && (!ros_driver_fix_en) && !sync_warning_grace_active)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         sync_warning_interval_ms,
                         "IMU and LiDAR not synced! delta time: %.6f s.",
                         last_timestamp_lidar - timestamp);
  }

  if (ros_driver_fix_en) timestamp += std::round(last_timestamp_lidar - timestamp);
  mtx_buffer.lock();

  bool adjusted_imu_time_offset = false;
  double imu_time_jump_sec = 0.0;
  const char *imu_time_adjustment_reason = "";
  if (last_timestamp_imu > 0.0)
  {
    const double imu_timestamp_delta = timestamp - last_timestamp_imu;
    if (imu_timestamp_delta < 0.0)
    {
      const double loop_back_sec = -imu_timestamp_delta;
      if (loop_back_sec > imu_timestamp_jump_recovery_sec)
      {
        imu_time_offset += imu_timestamp_delta;
        timestamp -= imu_timestamp_delta;
        adjusted_imu_time_offset = true;
        imu_time_jump_sec = loop_back_sec;
        imu_time_adjustment_reason = "looped back";
      }
      else
      {
        mtx_buffer.unlock();
        sig_buffer.notify_all();
        RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                             *this->node->get_clock(),
                             imu_timestamp_recovery_warning_interval_ms,
                             "Dropping out-of-order IMU packet. offset=%.6f s.",
                             loop_back_sec);
        return;
      }
    }
    else if (imu_timestamp_delta > imu_timestamp_jump_recovery_sec)
    {
      imu_time_offset += imu_timestamp_delta;
      timestamp -= imu_timestamp_delta;
      adjusted_imu_time_offset = true;
      imu_time_jump_sec = imu_timestamp_delta;
      imu_time_adjustment_reason = "jumped forward";
    }
  }

  msg->header.stamp = sec2Stamp(timestamp);
  last_timestamp_imu = timestamp;

  imu_buffer.push_back(msg);
  std::size_t dropped_imu_msgs = 0;
  while (imu_buffer.size() > imu_buffer_max_size && !imu_buffer.empty())
  {
    imu_buffer.pop_front();
    ++dropped_imu_msgs;
  }
  if (dropped_imu_msgs > 0)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "IMU buffer overflow: dropped %zu old message(s). limit=%zu",
                         dropped_imu_msgs,
                         imu_buffer_max_size);
  }
  mtx_buffer.unlock();
  if (imu_prop_enable)
  {
    mtx_buffer_imu_prop.lock();
    if (imu_prop_enable && !p_imu->imu_need_init)
    {
      prop_imu_buffer.push_back(*msg);
      std::size_t dropped_prop_imu_msgs = 0;
      while (prop_imu_buffer.size() > imu_prop_buffer_max_size && !prop_imu_buffer.empty())
      {
        prop_imu_buffer.pop_front();
        ++dropped_prop_imu_msgs;
      }
      if (dropped_prop_imu_msgs > 0)
      {
        RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                             *this->node->get_clock(),
                             2000,
                             "IMU propagation buffer overflow: dropped %zu old message(s). limit=%zu",
                             dropped_prop_imu_msgs,
                             imu_prop_buffer_max_size);
      }
    }
    newest_imu = *msg;
    new_imu = true;
    mtx_buffer_imu_prop.unlock();
  }
  if (adjusted_imu_time_offset)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         imu_timestamp_recovery_warning_interval_ms,
                         "IMU timestamp %s by %.6f s. Adjusted imu_time_offset to %.6f s to keep the corrected IMU timeline continuous.",
                         imu_time_adjustment_reason,
                         imu_time_jump_sec,
                         imu_time_offset);
  }
  sig_buffer.notify_all();
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg)
{
  const auto cv_ptr = cv_bridge::toCvCopy(img_msg, "bgr8");
  return cv_ptr->image;
}

// static int i = 0;
void LIVMapper::img_cbk(const sensor_msgs::msg::Image::ConstSharedPtr &msg_in)
{
  if (!canUseRos()) return;
  if (!img_en) return;
  sensor_msgs::msg::Image::SharedPtr msg(new sensor_msgs::msg::Image(*msg_in));
  // if ((abs(stamp2Sec(msg->header.stamp) - last_timestamp_img) > 0.2 && last_timestamp_img > 0) || sync_jump_flag)
  // {
  //   RCLCPP_WARN(this->node->get_logger(), "img jumps %.3f\n", stamp2Sec(msg->header.stamp) - last_timestamp_img);
  //   sync_jump_flag = true;
  //   msg->header.stamp = rclcpp::Time().fromSec(last_timestamp_img + 0.1);
  // }

  // Hiliti2022 40Hz
  if (hilti_en)
  {
    static int frame_counter = 0;
    if (++frame_counter % 4 != 0) return;
  }
  // double msg_header_time =  stamp2Sec(msg->header.stamp);
  double msg_header_time = stamp2Sec(msg->header.stamp) + img_time_offset;
  if (abs(msg_header_time - last_timestamp_img) < 0.001) return;
  if (log_sensor_timestamps)
  {
    RCLCPP_INFO(this->node->get_logger(), "Get image, its header time: %.6f", msg_header_time);
  }
  if (last_timestamp_lidar < 0) return;

  if (msg_header_time < last_timestamp_img)
  {
    RCLCPP_ERROR(this->node->get_logger(), "image loop back. \n");
    return;
  }

  double img_time_correct = msg_header_time; // last_timestamp_lidar + 0.105;
  cv::Mat img_cur = getImageFromMsg(msg);
  std::size_t dropped_img_frames = 0;

  {
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (img_time_correct - last_timestamp_img < 0.02)
    {
      RCLCPP_WARN(this->node->get_logger(), "Image need Jumps: %.6f", img_time_correct);
      return;
    }

    img_buffer.push_back(img_cur);
    img_time_buffer.push_back(img_time_correct);
    while (img_buffer.size() > img_buffer_max_size && !img_buffer.empty() && !img_time_buffer.empty())
    {
      img_buffer.pop_front();
      img_time_buffer.pop_front();
      ++dropped_img_frames;
    }

    // ROS_INFO("Correct Image time: %.6f", img_time_correct);
    last_timestamp_img = img_time_correct;
  }
  if (dropped_img_frames > 0)
  {
    RCLCPP_WARN_THROTTLE(this->node->get_logger(),
                         *this->node->get_clock(),
                         2000,
                         "Image buffer overflow: dropped %zu old frame(s). limit=%zu",
                         dropped_img_frames,
                         img_buffer_max_size);
  }
  // cv::imshow("img", img);
  // cv::waitKey(1);
  // cout<<"last_timestamp_img:::"<<last_timestamp_img<<endl;
  sig_buffer.notify_all();
}

bool LIVMapper::sync_packages(LidarMeasureGroup &meas)
{
  constexpr int kMrdvsLidarType = 100;
  const auto compute_scan_end_time = [&](double frame_beg_time, const PointCloudXYZI::Ptr &cloud) -> double
  {
    if (pointcloud2_frame_duration_sec > 0.0 && p_pre->lidar_type == kMrdvsLidarType)
    {
      return frame_beg_time + pointcloud2_frame_duration_sec;
    }
    if (cloud == nullptr || cloud->points.empty())
    {
      return frame_beg_time;
    }
    return frame_beg_time + cloud->points.back().curvature / double(1000);
  };
  const auto imu_msg_time = [](const sensor_msgs::msg::Imu::ConstSharedPtr &imu_msg) -> double
  {
    return stamp2Sec(imu_msg->header.stamp);
  };

  switch (slam_mode_)
  {
  case ONLY_LIO:
  {
    PointCloudXYZI::Ptr lidar_cloud;
    double lidar_frame_beg_time = 0.0;
    double lidar_frame_end_time = 0.0;
    MeasureGroup m;
    bool shared_buffers_modified = false;

    {
      std::unique_lock<std::mutex> lock(mtx_buffer);
      if (lidar_en && (lid_raw_data_buffer.empty() || lid_header_time_buffer.empty()))
      {
        return false;
      }
      if (imu_en && imu_buffer.empty())
      {
        ++sync_wait_imu_count;
        return false;
      }

      lidar_cloud = lid_raw_data_buffer.front();
      if (!lidar_cloud || lidar_cloud->points.size() <= 1)
      {
        return false;
      }

      lidar_frame_beg_time = lid_header_time_buffer.front();
      lidar_frame_end_time = compute_scan_end_time(lidar_frame_beg_time, lidar_cloud);
      fast_livo::runtime::OnlyLioSyncInputs sync_inputs;
      sync_inputs.imu_enabled = imu_en;
      sync_inputs.has_imu_data = !imu_buffer.empty();
      sync_inputs.lidar_frame_end_time = lidar_frame_end_time;
      if (sync_inputs.has_imu_data)
      {
        sync_inputs.newest_imu_time = imu_msg_time(imu_buffer.back());
      }
      if (fast_livo::runtime::EvaluateOnlyLioSyncReadiness(sync_inputs) ==
          fast_livo::runtime::SyncReadiness::kWaitForImu)
      {
        ++sync_wait_imu_count;
        return false;
      }

      m.lio_time = lidar_frame_end_time;
      while (!imu_buffer.empty())
      {
        if (imu_msg_time(imu_buffer.front()) > lidar_frame_end_time) break;
        m.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
      }
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      shared_buffers_modified = true;
      ++sync_dequeue_success_count;
    }
    if (shared_buffers_modified) sig_buffer.notify_all();

    if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lidar_frame_beg_time;
    meas.lidar = lidar_cloud;
    meas.lidar_frame_beg_time = lidar_frame_beg_time;
    meas.lidar_frame_end_time = lidar_frame_end_time;
    meas.pcl_proc_cur = meas.lidar;
    meas.lio_vio_flg = LIO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(std::move(m));
    // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
    lidar_pushed = false; // sync one whole lidar scan.
    return true;

    break;
  }

  case LIVO:
  {
    /*** For LIVO mode, the time of LIO update is set to be the same as VIO, LIO
     * first than VIO imediatly ***/
    EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
    // double t0 = omp_get_wtime();
    switch (last_lio_vio_flg)
    {
    // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
    case WAIT:
    case VIO:
    {
      double img_capture_time = 0.0;
      double active_image_sync_slack = image_sync_slack;
      double stale_lag = 0.0;
      bool wait_for_img = false;
      bool wait_for_imu = false;
      bool dropped_stale_img = false;
      bool clamped_minor_lag = false;
      bool shared_buffers_modified = false;
      MeasureGroup m;
      std::vector<std::pair<PointCloudXYZI::Ptr, double>> lidar_frames;
      std::size_t queued_lidar_frame_count = 0;

      {
        std::unique_lock<std::mutex> lock(mtx_buffer);
        fast_livo::runtime::LivoSyncInputs sync_inputs;
        sync_inputs.has_lidar_data = !lid_raw_data_buffer.empty() && !lid_header_time_buffer.empty();
        sync_inputs.has_image_data = !img_buffer.empty() && !img_time_buffer.empty();
        sync_inputs.has_imu_data = !imu_buffer.empty();

        if (!sync_inputs.has_lidar_data ||
            !sync_inputs.has_image_data ||
            !sync_inputs.has_imu_data)
        {
          const auto decision = fast_livo::runtime::EvaluateLivoSyncDecision(sync_inputs);
          if (decision.readiness == fast_livo::runtime::SyncReadiness::kWaitForImu)
          {
            ++sync_wait_imu_count;
          }
          else
          {
            ++sync_wait_img_count;
          }
          return false;
        }

        img_capture_time = img_time_buffer.front() + exposure_time_init;
        if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();

        sync_inputs.use_startup_slack = (last_lio_vio_flg == WAIT);
        sync_inputs.image_sync_slack = image_sync_slack;
        sync_inputs.startup_image_sync_slack = startup_image_sync_slack;
        sync_inputs.last_lio_update_time = meas.last_lio_update_time;
        sync_inputs.image_capture_time = img_capture_time;
        sync_inputs.newest_lidar_time = compute_scan_end_time(lid_header_time_buffer.back(), lid_raw_data_buffer.back());
        sync_inputs.newest_imu_time = imu_msg_time(imu_buffer.back());

        const auto decision = fast_livo::runtime::EvaluateLivoSyncDecision(sync_inputs);
        active_image_sync_slack = decision.active_image_sync_slack;
        stale_lag = decision.stale_lag;

        if (decision.readiness == fast_livo::runtime::SyncReadiness::kDropStaleImage)
        {
          img_buffer.pop_front();
          img_time_buffer.pop_front();
          ++sync_drop_stale_img_count;
          dropped_stale_img = true;
          shared_buffers_modified = true;
        }
        else
        {
          if (decision.clamp_minor_lag)
          {
            img_capture_time = decision.adjusted_image_capture_time;
            img_time_buffer.front() = img_capture_time - exposure_time_init;
            clamped_minor_lag = true;
            shared_buffers_modified = true;
          }

          if (decision.readiness == fast_livo::runtime::SyncReadiness::kWaitForImage)
          {
            ++sync_wait_img_count;
            wait_for_img = true;
          }
          else if (decision.readiness == fast_livo::runtime::SyncReadiness::kWaitForImu)
          {
            ++sync_wait_imu_count;
            wait_for_imu = true;
          }
          else
          {
            m.lio_time = img_capture_time;
            while (!imu_buffer.empty())
            {
              if (imu_msg_time(imu_buffer.front()) > m.lio_time) break;
              if (imu_msg_time(imu_buffer.front()) > meas.last_lio_update_time)
              {
                m.imu.push_back(imu_buffer.front());
              }
              imu_buffer.pop_front();
              shared_buffers_modified = true;
            }

            queued_lidar_frame_count = lid_raw_data_buffer.size();
            while (!lid_raw_data_buffer.empty() && !lid_header_time_buffer.empty())
            {
              if (lid_header_time_buffer.front() > img_capture_time) break;
              lidar_frames.emplace_back(lid_raw_data_buffer.front(), lid_header_time_buffer.front());
              lid_raw_data_buffer.pop_front();
              lid_header_time_buffer.pop_front();
              shared_buffers_modified = true;
            }
            ++sync_dequeue_success_count;
          }
        }
      }
      if (shared_buffers_modified) sig_buffer.notify_all();
      if (dropped_stale_img)
      {
        RCLCPP_WARN(this->node->get_logger(),
                    "[ Data Cut ] Dropping stale image frame. lag=%.6f s, sync_slack=%.6f s, img=%.6f, last_lio=%.6f, img_time_offset=%.6f, lidar_time_offset=%.6f",
                    stale_lag,
                    active_image_sync_slack,
                    img_capture_time,
                    meas.last_lio_update_time,
                    img_time_offset,
                    lidar_time_offset);
        return false;
      }
      if (clamped_minor_lag)
      {
        RCLCPP_INFO(this->node->get_logger(),
                    "[ Data Cut ] Clamping minor image lag. lag=%.6f s, sync_slack=%.6f s",
                    stale_lag,
                    active_image_sync_slack);
      }
      if (wait_for_img || wait_for_imu)
      {
        return false;
      }

      *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
      PointCloudXYZI().swap(*meas.pcl_proc_next);

      int lid_frame_num = static_cast<int>(queued_lidar_frame_count);
      int max_size = meas.pcl_proc_cur->size() + 24000 * lid_frame_num;
      meas.pcl_proc_cur->reserve(max_size);
      meas.pcl_proc_next->reserve(max_size);

      for (const auto &lidar_frame : lidar_frames)
      {
        const auto &pcl = lidar_frame.first->points;
        const double frame_header_time = lidar_frame.second;
        float max_offs_time_ms = (m.lio_time - frame_header_time) * 1000.0f;

        for (int i = 0; i < static_cast<int>(pcl.size()); i++)
        {
          auto pt = pcl[i];
          if (pcl[i].curvature < max_offs_time_ms)
          {
            pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
            meas.pcl_proc_cur->points.push_back(pt);
          }
          else
          {
            pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
            meas.pcl_proc_next->points.push_back(pt);
          }
        }
      }

      meas.measures.push_back(std::move(m));
      meas.lio_vio_flg = LIO;
      // meas.last_lio_update_time = m.lio_time;
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      // printf("[ Data Cut ] pcl_proc_cur number: %d \n", meas.pcl_proc_cur
      // ->points.size()); printf("[ Data Cut ] LIO process time: %lf \n",
      // omp_get_wtime() - t0);
      return true;
    }

    case LIO:
    {
      double img_capture_time = 0.0;
      MeasureGroup m;
      bool shared_buffers_modified = false;

      {
        std::unique_lock<std::mutex> lock(mtx_buffer);
        if (img_buffer.empty() || img_time_buffer.empty())
        {
          ++sync_wait_img_count;
          return false;
        }
        img_capture_time = img_time_buffer.front() + exposure_time_init;
        m.vio_time = img_capture_time;
        m.lio_time = meas.last_lio_update_time;
        m.img = img_buffer.front();
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        shared_buffers_modified = true;
        ++sync_dequeue_success_count;
      }
      if (shared_buffers_modified) sig_buffer.notify_all();

      meas.lio_vio_flg = VIO;
      // printf("[ Data Cut ] VIO \n");
      meas.measures.clear();
      meas.measures.push_back(std::move(m));
      lidar_pushed = false; // after VIO update, the _lidar_frame_end_time will be refresh.
      // printf("[ Data Cut ] VIO process time: %lf \n", omp_get_wtime() - t0);
      return true;
    }

    default:
    {
      // printf("!! WRONG EKF STATE !!");
      return false;
    }
      // return false;
    }
    break;
  }

  case ONLY_LO:
  {
    PointCloudXYZI::Ptr lidar_cloud;
    double lidar_frame_beg_time = 0.0;
    double lidar_frame_end_time = 0.0;
    MeasureGroup m; // standard method to keep imu message.
    bool shared_buffers_modified = false;

    {
      std::unique_lock<std::mutex> lock(mtx_buffer);
      if (lid_raw_data_buffer.empty() || lid_header_time_buffer.empty())  return false;
      lidar_cloud = lid_raw_data_buffer.front(); // push the first lidar topic
      lidar_frame_beg_time = lid_header_time_buffer.front(); // generate lidar_beg_time
      lidar_frame_end_time = compute_scan_end_time(lidar_frame_beg_time, lidar_cloud); // calc lidar scan end time
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      shared_buffers_modified = true;
      ++sync_dequeue_success_count;
    }
    if (shared_buffers_modified) sig_buffer.notify_all();

    meas.lidar = lidar_cloud;
    meas.lidar_frame_beg_time = lidar_frame_beg_time;
    meas.lidar_frame_end_time = lidar_frame_end_time;
    m.lio_time = meas.lidar_frame_end_time;
    lidar_pushed = false; // sync one whole lidar scan.
    meas.lio_vio_flg = LO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(std::move(m));
    return true;
    break;
  }

  default:
  {
    printf("!! WRONG SLAM TYPE !!");
    return false;
  }
  }
  RCLCPP_ERROR(this->node->get_logger(), "out sync");
}

void LIVMapper::publish_img_rgb(const image_transport::Publisher &pubImage,
                                VIOManagerPtr vio_manager,
                                const rclcpp::Time &stamp)
{
  if (!canUseRos()) return;
  cv::Mat img_rgb = vio_manager->img_cp;
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = stamp;
  // out_msg.header.frame_id = "camera_init";
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb;
  pubImage.publish(out_msg.toImageMsg());
}

// Provide output format for LiDAR-visual BA
void LIVMapper::publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFullRes,
                                    VIOManagerPtr vio_manager,
                                    const rclcpp::Time &stamp,
                                    const double update_time_sec)
{
  if (!canUseRos() || !pubLaserCloudFullRes) return;
  if (pcl_w_wait_pub->empty()) return;
  PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());
  static int pub_num = 1;
  pub_num++;

  if (LidarMeasures.lio_vio_flg == VIO)
  {
    *pcl_wait_pub += *pcl_w_wait_pub;
    if(pub_num >= pub_scan_num)
    {
      pub_num = 1;
      size_t size = pcl_wait_pub->points.size();
      laserCloudWorldRGB->reserve(size);
      // double inv_expo = _state.inv_expo_time;
      cv::Mat img_rgb = vio_manager->img_rgb;
      for (size_t i = 0; i < size; i++)
      {
        PointTypeRGB pointRGB;
        pointRGB.x = pcl_wait_pub->points[i].x;
        pointRGB.y = pcl_wait_pub->points[i].y;
        pointRGB.z = pcl_wait_pub->points[i].z;

        V3D p_w(pcl_wait_pub->points[i].x, pcl_wait_pub->points[i].y, pcl_wait_pub->points[i].z);
        V3D pf(vio_manager->new_frame_->w2f(p_w)); if (pf[2] < 0) continue;
        V2D pc(vio_manager->new_frame_->w2c(p_w));

        if (vio_manager->new_frame_->cam_->isInFrame(pc.cast<int>(), 3)) // 100
        {
          V3F pixel = vio_manager->getInterpolatedPixel(img_rgb, pc);
          pointRGB.r = pixel[2];
          pointRGB.g = pixel[1];
          pointRGB.b = pixel[0];
          // pointRGB.r = pixel[2] * inv_expo; pointRGB.g = pixel[1] * inv_expo; pointRGB.b = pixel[0] * inv_expo;
          // if (pointRGB.r > 255) pointRGB.r = 255; else if (pointRGB.r < 0) pointRGB.r = 0;
          // if (pointRGB.g > 255) pointRGB.g = 255; else if (pointRGB.g < 0) pointRGB.g = 0;
          // if (pointRGB.b > 255) pointRGB.b = 255; else if (pointRGB.b < 0) pointRGB.b = 0;
          if (pf.norm() > blind_rgb_points) laserCloudWorldRGB->push_back(pointRGB);
        }
      }
    }
  }

  /*** Publish Frame ***/
  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  if (slam_mode_ == LIVO && LidarMeasures.lio_vio_flg == VIO)
  {
    pcl::toROSMsg(*laserCloudWorldRGB, laserCloudmsg);
  }
  if (slam_mode_ == ONLY_LIO || slam_mode_ == ONLY_LO)
  { 
    pcl::toROSMsg(*pcl_w_wait_pub, laserCloudmsg); 
  }
  // /cloud_registered follows the current fusion update time (lio_time or vio_time), not the raw LiDAR header time.
  laserCloudmsg.header.stamp = stamp;
  laserCloudmsg.header.frame_id = "camera_init";
  pubLaserCloudFullRes->publish(laserCloudmsg);

  /**************** save map ****************/
  /* 1. make sure you have enough memories
  /* 2. noted that pcd save will influence the real-time performences **/
  std::stringstream ss_time;
  ss_time << std::fixed << std::setprecision(6) << update_time_sec;

  if (pcd_save_en)
  {
    static int scan_wait_num = 0;

    switch (pcd_save_type)
    {
      case 0: /** world frame **/
        if (slam_mode_ == LIVO)
        {
          *pcl_wait_save += *laserCloudWorldRGB;
        }
        else
        {
          *pcl_wait_save_intensity += *pcl_w_wait_pub;
        }
        if(LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO) scan_wait_num++;
        break;

      case 1: /** body frame **/
        if (LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO)
        {
          int size = feats_undistort->points.size();
          PointCloudXYZI::Ptr laserCloudBody(new PointCloudXYZI(size, 1));
          for (int i = 0; i < size; i++)
          {
            RGBpointBodyLidarToIMU(&feats_undistort->points[i], &laserCloudBody->points[i]);
          }
          *pcl_wait_save_intensity += *laserCloudBody;
          scan_wait_num++;
          cout << "save body frame points: " << pcl_wait_save_intensity->points.size() << endl;
        }
        pcd_save_interval = 1;
        
        break;

      default:
        pcd_save_interval = 1;
        scan_wait_num++;
        break;
    }
    if ((pcl_wait_save->size() > 0 || pcl_wait_save_intensity->size() > 0) && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
    {
      string all_points_dir(string(string(ROOT_DIR) + "Log/pcd/") + ss_time.str() + string(".pcd"));

      pcl::PCDWriter pcd_writer;

      cout << "current scan saved to " << all_points_dir << endl;
      if (pcl_wait_save->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save); // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
        PointCloudXYZRGB().swap(*pcl_wait_save);
      }
      if(pcl_wait_save_intensity->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity);
        PointCloudXYZI().swap(*pcl_wait_save_intensity);
      }
      scan_wait_num = 0;
    }
    
    if(LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO)
    {
      Eigen::Quaterniond q(_state.rot_end);
      fout_lidar_pos << std::fixed << std::setprecision(6);
      fout_lidar_pos <<  LidarMeasures.measures.back().lio_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " " << q.x() << " " << q.y() << " " << q.z()
          << " " << q.w() << " " << endl;
    }
  }
  if (img_save_en && LidarMeasures.lio_vio_flg == VIO)
  {
    static int img_wait_num = 0;
    img_wait_num++;

    if (img_save_interval > 0 && img_wait_num >= img_save_interval)
    {
      imwrite(string(string(ROOT_DIR) + "Log/image/") + ss_time.str() + string(".png"), vio_manager->img_rgb);
      
      Eigen::Quaterniond q(_state.rot_end);
      fout_visual_pos << std::fixed << std::setprecision(6);
      fout_visual_pos << LidarMeasures.measures.back().vio_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
      img_wait_num = 0;
    }
  }

  if(laserCloudWorldRGB->size() > 0)  PointCloudXYZI().swap(*pcl_wait_pub); 
  if(LidarMeasures.lio_vio_flg == VIO)  PointCloudXYZI().swap(*pcl_w_wait_pub);
}

void LIVMapper::publish_visual_sub_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubSubVisualMap,
                                       const rclcpp::Time &stamp)
{
  if (!canUseRos() || !pubSubVisualMap) return;
  PointCloudXYZI::Ptr laserCloudFullRes(visual_sub_map);
  int size = laserCloudFullRes->points.size(); if (size == 0) return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laserCloudFullRes;
  if (1)
  {
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = stamp;
    laserCloudmsg.header.frame_id = "camera_init";
    pubSubVisualMap->publish(laserCloudmsg);
  }
}

void LIVMapper::publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudEffect,
                                     const std::vector<PointToPlane> &ptpl_list,
                                     const rclcpp::Time &stamp)
{
  if (!canUseRos() || !pubLaserCloudEffect) return;
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++)
  {
    laserCloudWorld->points[i].x = ptpl_list[i].point_w_[0];
    laserCloudWorld->points[i].y = ptpl_list[i].point_w_[1];
    laserCloudWorld->points[i].z = ptpl_list[i].point_w_[2];
  }
  sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
  pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
  laserCloudFullRes3.header.stamp = stamp;
  laserCloudFullRes3.header.frame_id = "camera_init";
  pubLaserCloudEffect->publish(laserCloudFullRes3);
}

template <typename T> void LIVMapper::set_posestamp(T &out)
{
  out.position.x = _state.pos_end(0);
  out.position.y = _state.pos_end(1);
  out.position.z = _state.pos_end(2);
  out.orientation.x = geoQuat.x;
  out.orientation.y = geoQuat.y;
  out.orientation.z = geoQuat.z;
  out.orientation.w = geoQuat.w;
}

void LIVMapper::publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &pubOdomAftMapped,
                                 const rclcpp::Time &stamp)
{
  if (!canUseRos() || !pubOdomAftMapped) return;
  odomAftMapped.header.frame_id = "camera_init";
  odomAftMapped.child_frame_id = "aft_mapped";
  odomAftMapped.header.stamp = stamp;
  set_posestamp(odomAftMapped.pose.pose);

  tf2::Transform transform;
  tf2::Quaternion q;
  transform.setOrigin(tf2::Vector3(_state.pos_end(0), _state.pos_end(1), _state.pos_end(2)));
  q.setW(geoQuat.w);
  q.setX(geoQuat.x);
  q.setY(geoQuat.y);
  q.setZ(geoQuat.z);
  transform.setRotation(q);
  if (tf_broadcaster)
  {
    tf_broadcaster->sendTransform(geometry_msgs::msg::TransformStamped(createTransformStamped(transform, odomAftMapped.header.stamp, "camera_init", "aft_mapped")));
  }
  pubOdomAftMapped->publish(odomAftMapped);
}

void LIVMapper::publish_mavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &mavros_pose_publisher,
                               const rclcpp::Time &stamp)
{
  if (!canUseRos() || !mavros_pose_publisher) return;
  msg_body_pose.header.stamp = stamp;
  msg_body_pose.header.frame_id = "camera_init";
  set_posestamp(msg_body_pose.pose);
  mavros_pose_publisher->publish(msg_body_pose);
}

void LIVMapper::publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr &pubPath,
                             const rclcpp::Time &stamp)
{
  if (!canUseRos() || !pubPath) return;
  set_posestamp(msg_body_pose.pose);
  msg_body_pose.header.stamp = stamp;
  msg_body_pose.header.frame_id = "camera_init";
  path.poses.push_back(msg_body_pose);
  if (path_max_poses > 0 && path.poses.size() > path_max_poses)
  {
    const auto overflow = path.poses.size() - path_max_poses;
    path.poses.erase(path.poses.begin(), path.poses.begin() + static_cast<std::ptrdiff_t>(overflow));
  }
  path.header = msg_body_pose.header;
  pubPath->publish(path);
}
