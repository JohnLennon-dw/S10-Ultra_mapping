/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIV_MAPPER_H
#define LIV_MAPPER_H

#include "IMU_Processing.h"
#include "vio.h"
#include "preprocess.h"
#include "fast_livo/data_contract/timestamps.h"
#include "fast_livo/diagnostics/runtime_state_diagnostics.h"
#include "fast_livo/runtime/runtime_state_machine.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <image_transport/image_transport.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <vikit/camera_loader.h>
#include <atomic>
#include <limits>
#include <unordered_set>

class LIVMapper
{
public:
  enum class CurrentExposureType : uint8_t { FULL_FRAME = 0, L_ONLY = 1, H_ONLY = 2, INTERLEAVED_RECON = 3 };

  LIVMapper(rclcpp::Node::SharedPtr &node, std::string node_name);
  ~LIVMapper();
  void initializeSubscribersAndPublishers(rclcpp::Node::SharedPtr &nh, image_transport::ImageTransport &it_);
  void initializeComponents(rclcpp::Node::SharedPtr &node);
  void initializeFiles();
  void run(rclcpp::Node::SharedPtr &node);
  void gravityAlignment();
  void handleFirstFrame();
  void stateEstimationAndMapping();
  void handleVIO();
  void handleLIO();
  void savePCD();
  void processImu();
  
  bool sync_packages(LidarMeasureGroup &meas);
  void prop_imu_once(StatesGroup &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr);
  void imu_prop_callback();
  void transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud);
  void pointBodyToWorld(const PointType &pi, PointType &po);
  void RGBpointBodyLidarToIMU(PointType const *const pi, PointType *const po);
  void RGBpointBodyToWorld(PointType const *const pi, PointType *const po);
	  void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
	  void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg_in);
  void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in);
  void img_cbk(const sensor_msgs::msg::Image::ConstSharedPtr &msg_in);
  void validatePointCloud2Contract(const sensor_msgs::msg::PointCloud2 &msg,
                                   const fast_livo::sensor_bridge::PointTimeAssessment *point_time_assessment = nullptr);
	  void validateImuContract(const sensor_msgs::msg::Imu &msg);
	  std::size_t pushLidarFrameToBuffer(const PointCloudXYZI::Ptr &cloud,
	                                     double frame_beg_time,
	                                     double frame_end_time,
	                                     CurrentExposureType exposure_type,
	                                     bool is_interleaved = false,
	                                     uint64_t recon_id = 0,
	                                     uint64_t segment_id_a = 0,
	                                     uint64_t segment_id_b = 0,
	                                     uint8_t exposure_id_a = 0,
	                                     uint8_t exposure_id_b = 0,
	                                     const std::vector<uint64_t> &point_segment_ids = {},
	                                     const std::vector<RoiPointTiming> &roi_point_timing = {},
	                                     bool has_valid_roi_timing = false,
	                                     bool true_roi_time_compensation_requested = false,
	                                     std::int64_t reconstructed_reference_time_ns = 0);
	  void popLidarFrameFromBuffer();
	  void clearLidarFrameBuffers();
	  void updateRuntimeState(bool measurement_available);
  void publishRuntimeDiagnostics();
  void publishRuntimeStateSummary();
  void beginShutdown();
  void closeOutputFiles();
  bool canUseRos() const;
  void publish_img_rgb(const image_transport::Publisher &pubImage, VIOManagerPtr vio_manager, const rclcpp::Time &stamp);
  void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFullRes,
                           VIOManagerPtr vio_manager,
                           const rclcpp::Time &stamp,
                           double update_time_sec);
  void publish_visual_sub_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubSubVisualMap,
                              const rclcpp::Time &stamp);
  void publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudEffect,
                            const std::vector<PointToPlane> &ptpl_list,
                            const rclcpp::Time &stamp);
  void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &pmavros_pose_publisherubOdomAftMapped,
                        const rclcpp::Time &stamp);
  void publish_mavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &mavros_pose_publisher,
                      const rclcpp::Time &stamp);
  void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr &pubPath,
                    const rclcpp::Time &stamp);
  void readParameters(rclcpp::Node::SharedPtr &node);
  void updateCameraExtrinsicSourceFromConfig();
  bool tryLoadCameraExtrinsicFromTf();
  void lockCameraExtrinsicAtStartup();
  void logExtrinsicStartupSummary();
  template <typename T> void set_posestamp(T &out);
  template <typename T> void pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi, Eigen::Matrix<T, 3, 1> &po);
  template <typename T> Eigen::Matrix<T, 3, 1> pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi);
  cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg);

  std::mutex mtx_buffer, mtx_buffer_imu_prop;
  std::condition_variable sig_buffer;

  SLAM_MODE slam_mode_;
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> voxel_map;
  
  string root_dir;
  string lid_topic, imu_topic, seq_name, img_topic;
  V3D extT;
  M3D extR;

  int feats_down_size = 0, max_iterations = 0;

  double res_mean_last = 0.05;
  double gyr_cov = 0, acc_cov = 0, b_gyr_cov = 0.0001, b_acc_cov = 0.0001, inv_expo_cov = 0;
  double blind_rgb_points = 0.0;
  double last_timestamp_lidar = -1.0, last_timestamp_imu = -1.0, last_timestamp_img = -1.0;
  double filter_size_surf_min = 0;
  double filter_size_pcd = 0;
  double _first_lidar_time = 0.0;
  double match_time = 0, solve_time = 0, solve_const_H_time = 0;

  bool lidar_map_inited = false, pcd_save_en = false, img_save_en = false, pub_effect_point_en = false, pose_output_en = false, ros_driver_fix_en = false, hilti_en = false;
  int img_save_interval = 1, pcd_save_interval = -1, pcd_save_type = 0;
  int pub_scan_num = 1;

  StatesGroup imu_propagate, latest_ekf_state;

  bool new_imu = false, state_update_flg = false, imu_prop_enable = true, ekf_finish_once = false;
  deque<sensor_msgs::msg::Imu> prop_imu_buffer;
  sensor_msgs::msg::Imu newest_imu;
  double latest_ekf_time;
  nav_msgs::msg::Odometry imu_prop_odom;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubImuPropOdom;
  double imu_time_offset = 0.0;
  double lidar_time_offset = 0.0;

  bool gravity_align_en = false, gravity_align_finished = false;
  bool pointcloud2_layout_logged = false;

  bool sync_jump_flag = false;

  bool lidar_pushed = false, imu_en, gravity_est_en, flg_reset = false, ba_bg_est_en = true;
  bool dense_map_en = false;
  int img_en = 1, imu_int_frame = 3;
  bool normal_en = true;
  bool exposure_estimate_en = false;
  double exposure_time_init = 0.0;
  bool inverse_composition_en = false;
  bool raycast_en = false;
  int lidar_en = 1;
  bool is_first_frame = false;
  int grid_size, patch_size, grid_n_width, grid_n_height, patch_pyrimid_level;
  int outlier_threshold;
  double plot_time;
  int frame_cnt;
  double img_time_offset = 0.0;
  double image_sync_slack = 0.0;
  double startup_image_sync_slack = 0.0;
  deque<PointCloudXYZI::Ptr> lid_raw_data_buffer;
  deque<double> lid_header_time_buffer;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;
  deque<cv::Mat> img_buffer;
  deque<double> img_time_buffer;
  vector<pointWithVar> _pv_list;
  vector<double> extrinT;
  vector<double> extrinR;
  vector<double> cameraextrinT;
  vector<double> cameraextrinR;
  bool use_tf_camera_extrinsic = true;
  bool camera_extrinsic_locked = false;
  bool camera_extrinsic_loaded_from_tf = false;
  bool camera_extrinsic_applied_to_vio = false;
  std::string camera_tf_parent_frame = "mrdvs_tof";
  std::string camera_tf_child_frame = "mrdvs_rgb";
  std::string camera_extrinsic_source = "fixed_yaml_tf_disabled";
  double camera_tf_timeout_sec = 0.5;
  int sensor_qos_depth = 100;
  std::size_t lidar_buffer_max_size = 120;
  std::size_t imu_buffer_max_size = 4000;
  std::size_t img_buffer_max_size = 120;
  std::size_t imu_prop_buffer_max_size = 4000;
  std::size_t path_max_poses = 2000;
  bool log_sensor_timestamps = false;
  bool log_timing_tables = false;
  int timing_table_log_interval = 50;
  bool log_feature_stats = false;
  int feature_stats_log_interval = 20;
  bool log_startup_status = false;
  bool log_undistort_diagnostics = true;
  int undistort_diagnostic_log_interval_ms = 1000;
  double undistort_trigger_rotation_deg = 5.0;
  double undistort_trigger_point_offset_m = 0.2;
  bool input_validation_enabled = true;
  bool input_validation_log_valid_samples = false;
  int input_validation_lidar_sample_stride = 10;
  int input_validation_log_interval_ms = 5000;
  double input_validation_imu_gap_threshold_ms = 50.0;
  double pointcloud2_frame_duration_sec = 0.0;
  double imu_timestamp_jump_recovery_sec = 0.2;
  int imu_timestamp_recovery_warning_interval_ms = 2000;
  double sync_warning_grace_sec = 6.0;
  int sync_warning_interval_ms = 2000;
  std::size_t sync_wait_imu_count = 0;
  std::size_t sync_wait_img_count = 0;
  std::size_t sync_drop_stale_img_count = 0;
  std::size_t sync_dequeue_success_count = 0;
  std::size_t input_validation_lidar_frame_counter = 0;
  bool input_validation_lidar_initialized = false;
  bool input_validation_imu_initialized = false;
  int64_t input_validation_last_imu_stamp_ns = 0;
  fast_livo::data_contract::TimestampUnit pointcloud2_contract_timestamp_unit = fast_livo::data_contract::TimestampUnit::kUnknown;
  bool runtime_state_machine_enabled = true;

	  // Paper sliding frame: 20Hz L/H sequential update
	  bool paper_exposure_sliding_frame_enabled = false;
	  bool paper_interleaved_segment_frame_enabled = false;
	  bool interleaved_debug_log = false;
	  bool interleaved_map_first_appearance_only = true;
	  bool interleaved_abort_on_timing_error = true;
	  bool interleaved_abort_on_double_deskew = true;
	  bool enable_true_roi_time_compensation = false;
	  bool paper_roi_undistortion_enabled_ = false;
	  int exposure_seq_recon_index_ = 0;
	  bool exposure_seq_composition_logged_ = false;

  // Iteration policy: per-exposure max iterations
  int max_iterations_full_frame = 10;
  int max_iterations_low_exposure = 7;
  int max_iterations_high_exposure = 3;
	  CurrentExposureType current_exposure_type_ = CurrentExposureType::FULL_FRAME;
	  std::deque<CurrentExposureType> lid_exposure_type_buffer_;
	  struct SegmentCloud
	  {
	    uint64_t segment_id = 0;
	    uint64_t source_frame_index = 0;
	    uint8_t exposure_id = 0;
	    double t_start = 0.0;
	    double t_end = 0.0;
	    double t_ref = 0.0;
	    PointCloudXYZI::Ptr raw_points;
	    std::vector<double> point_abs_time_sec;
	    std::vector<RoiPointTiming> roi_point_timing;
	    bool has_valid_roi_timing = false;
	    bool inserted_to_map = false;
	    SegmentCloud() : raw_points(new PointCloudXYZI()) {}
	  };
	  std::deque<SegmentCloud> interleaved_segment_buffer_;
	  std::deque<double> lid_frame_end_time_buffer_;
	  std::deque<bool> lid_interleaved_frame_buffer_;
	  std::deque<uint64_t> lid_recon_id_buffer_;
	  std::deque<uint64_t> lid_segment_id_a_buffer_;
	  std::deque<uint64_t> lid_segment_id_b_buffer_;
	  std::deque<uint8_t> lid_segment_exposure_id_a_buffer_;
	  std::deque<uint8_t> lid_segment_exposure_id_b_buffer_;
	  std::deque<std::vector<uint64_t>> lid_point_segment_id_buffer_;
	  std::deque<std::vector<RoiPointTiming>> lid_roi_point_timing_buffer_;
	  std::deque<bool> lid_roi_timing_valid_buffer_;
	  std::deque<bool> lid_true_roi_time_compensation_requested_buffer_;
	  std::deque<std::int64_t> lid_reconstructed_reference_time_ns_buffer_;
	  std::vector<uint64_t> current_lidar_point_segment_ids_;
	  bool current_lidar_frame_is_interleaved_ = false;
	  uint64_t current_recon_id_ = 0;
	  uint64_t current_segment_id_a_ = 0;
	  uint64_t current_segment_id_b_ = 0;
	  uint8_t current_segment_exposure_id_a_ = 0;
	  uint8_t current_segment_exposure_id_b_ = 0;
	  uint64_t next_interleaved_segment_id_ = 0;
	  uint64_t next_interleaved_recon_id_ = 0;
	  uint64_t interleaved_source_frame_index_ = 0;
	  std::unordered_set<uint64_t> inserted_segment_ids_;
	  bool runtime_state_log_transitions = true;
  bool runtime_diagnostics_enabled = true;
  std::string runtime_diagnostics_topic = "/fast_livo/diagnostics/runtime_state";
  bool runtime_state_summary_enabled = true;
  std::string runtime_state_summary_topic = "/fast_livo/runtime_state_summary";
  bool runtime_control_suppress_cloud_on_unstable_state = true;
  bool runtime_control_suppress_path_on_unstable_state = true;
  bool runtime_control_suppress_pose_on_lost = true;
  int runtime_state_lost_after_degraded_frames = 12;
  int runtime_state_lost_after_frozen_frames = 20;
  int runtime_state_recover_after_tracking_frames = 3;
  int runtime_state_recovery_hold_map_frames = 5;
  bool runtime_input_lidar_contract_valid = true;
  bool runtime_input_lidar_contract_monotonic = true;
  bool runtime_input_imu_contract_valid = true;
  bool runtime_input_imu_contract_monotonic = true;
  bool runtime_input_imu_large_gap = false;
  fast_livo::runtime::RuntimeStateMachine runtime_state_machine;
  int IMG_POINT_COV;

  PointCloudXYZI::Ptr visual_sub_map;
  PointCloudXYZI::Ptr feats_undistort;
  PointCloudXYZI::Ptr feats_down_body;
  PointCloudXYZI::Ptr feats_down_world;
  PointCloudXYZI::Ptr pcl_w_wait_pub;
  PointCloudXYZI::Ptr pcl_wait_pub;
  PointCloudXYZRGB::Ptr pcl_wait_save;
  PointCloudXYZI::Ptr pcl_wait_save_intensity;

  ofstream fout_pre, fout_out, fout_visual_pos, fout_lidar_pos, fout_points;

  pcl::VoxelGrid<PointType> downSizeFilterSurf;

  V3D euler_cur;

  LidarMeasureGroup LidarMeasures;
  StatesGroup _state;
  StatesGroup  state_propagat;

  nav_msgs::msg::Path path;
  nav_msgs::msg::Odometry odomAftMapped;
  geometry_msgs::msg::Quaternion geoQuat;
  geometry_msgs::msg::PoseStamped msg_body_pose;

  PreprocessPtr p_pre;
  ImuProcessPtr p_imu;
  VoxelMapManagerPtr voxelmap_manager;
  VIOManagerPtr vio_manager;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr plane_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr voxel_pub;
  std::shared_ptr<rclcpp::SubscriptionBase> sub_pcl;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubNormal;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubSubVisualMap;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDyn;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDynRmed;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudDynDbg;
  image_transport::Publisher pubImage;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_pose_publisher;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pubRuntimeDiagnostics;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubRuntimeStateSummary;
  rclcpp::TimerBase::SharedPtr imu_prop_timer;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
  rclcpp::Node::SharedPtr node;
  std::atomic<bool> shutdown_requested_{false};

  int frame_num = 0;
  double aver_time_consu = 0;
  double aver_time_icp = 0;
  double aver_time_map_inre = 0;
  bool colmap_output_en = false;
};
#endif
