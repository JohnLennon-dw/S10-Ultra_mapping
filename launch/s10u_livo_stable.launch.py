#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_name = "fast_livo"
    share_dir = get_package_share_directory(pkg_name)
    config_dir = os.path.join(share_dir, "config")
    rviz_dir = os.path.join(share_dir, "rviz_cfg")

    default_params = os.path.join(config_dir, "s10u_pointcloud2_ros2.yaml")
    default_cam_params = os.path.join(config_dir, "camera_s10u.yaml")
    default_rviz = os.path.join(rviz_dir, "fast_livo2.rviz")
    bringup_launch = os.path.join(share_dir, "launch", "s10u_bringup.launch.py")

    camera_ip = LaunchConfiguration("camera_ip")
    driver_log_level = LaunchConfiguration("driver_log_level")
    driver_log_path = LaunchConfiguration("driver_log_path")
    enable_gpu = LaunchConfiguration("enable_gpu")
    enable_rgb_preview = LaunchConfiguration("enable_rgb_preview")
    imu_accel_level = LaunchConfiguration("imu_accel_level")
    imu_angular_level = LaunchConfiguration("imu_angular_level")
    mapping_start_delay = LaunchConfiguration("mapping_start_delay")
    sensor_ready_gate_en = LaunchConfiguration("sensor_ready_gate_en")
    sensor_ready_hold_sec = LaunchConfiguration("sensor_ready_hold_sec")
    sensor_ready_timeout_sec = LaunchConfiguration("sensor_ready_timeout_sec")
    use_rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    load_camera_params = LaunchConfiguration("load_camera_params")
    params_file = LaunchConfiguration("params_file")
    mode_params_file = LaunchConfiguration("mode_params_file")
    camera_params_file = LaunchConfiguration("camera_params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    dense_map_en = LaunchConfiguration("dense_map_en")
    map_sliding_en = LaunchConfiguration("map_sliding_en")
    point_filter_num = LaunchConfiguration("point_filter_num")
    filter_size_surf = LaunchConfiguration("filter_size_surf")
    blind = LaunchConfiguration("blind")
    img_time_offset = LaunchConfiguration("img_time_offset")
    use_tf_camera_extrinsic = LaunchConfiguration("use_tf_camera_extrinsic")
    lio_voxel_size = LaunchConfiguration("lio_voxel_size")
    lio_max_iterations = LaunchConfiguration("lio_max_iterations")
    lio_min_eigen_value = LaunchConfiguration("lio_min_eigen_value")
    lio_min_effective_features = LaunchConfiguration("lio_min_effective_features")
    lio_max_average_residual = LaunchConfiguration("lio_max_average_residual")
    lio_occlusion_guard_min_bad_frames = LaunchConfiguration("lio_occlusion_guard_min_bad_frames")
    lio_occlusion_guard_freeze_frames = LaunchConfiguration("lio_occlusion_guard_freeze_frames")
    lio_max_points_num = LaunchConfiguration("lio_max_points_num")
    vio_max_iterations = LaunchConfiguration("vio_max_iterations")
    vio_img_point_cov = LaunchConfiguration("vio_img_point_cov")
    vio_outlier_threshold = LaunchConfiguration("vio_outlier_threshold")
    pub_scan_num = LaunchConfiguration("pub_scan_num")
    feature_stats = LaunchConfiguration("feature_stats")
    feature_stats_interval = LaunchConfiguration("feature_stats_interval")
    runtime_summary_enabled = LaunchConfiguration("runtime_summary_enabled")
    runtime_summary_topic = LaunchConfiguration("runtime_summary_topic")
    dual_exposure_input_mode = LaunchConfiguration("dual_exposure_input_mode")
    stage4_1_debug = LaunchConfiguration("stage4_1_debug")

    # 稳定 LIVO 入口：明确开启 RGB/VIO，但降低视觉权重并关闭稠密地图，
    # 便于后续真机调试和回归时与 LIO-only baseline 隔离对比。
    return LaunchDescription([
        DeclareLaunchArgument("camera_ip", default_value="192.168.100.82"),
        DeclareLaunchArgument("driver_log_level", default_value="1"),
        DeclareLaunchArgument("driver_log_path", default_value="./log/"),
        DeclareLaunchArgument("enable_gpu", default_value="0"),
        DeclareLaunchArgument("enable_rgb_preview", default_value="1"),
        DeclareLaunchArgument("imu_accel_level", default_value="0"),
        DeclareLaunchArgument("imu_angular_level", default_value="0"),
        DeclareLaunchArgument("mapping_start_delay", default_value="6.0"),
        DeclareLaunchArgument("sensor_ready_gate_en", default_value="true"),
        DeclareLaunchArgument("sensor_ready_hold_sec", default_value="2.0"),
        DeclareLaunchArgument("sensor_ready_timeout_sec", default_value="30.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("load_camera_params", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("mode_params_file", default_value=""),
        DeclareLaunchArgument("camera_params_file", default_value=default_cam_params),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),
        DeclareLaunchArgument("dense_map_en", default_value="false"),       # 稳定调试阶段先关闭稠密点云，降低 CPU/RViz 压力。
        DeclareLaunchArgument("map_sliding_en", default_value="false"),     # 与 S10 稳定基线一致，先避免滑窗裁图引入额外变量。
        DeclareLaunchArgument("point_filter_num", default_value="3"),
        DeclareLaunchArgument("filter_size_surf", default_value="0.1"),
        DeclareLaunchArgument("blind", default_value="0.5"),
        DeclareLaunchArgument("img_time_offset", default_value="0.020"),
        DeclareLaunchArgument("use_tf_camera_extrinsic", default_value="false"), # 默认使用 YAML 固化外参，不依赖运行期 tf。
        DeclareLaunchArgument("lio_voxel_size", default_value="0.5"),
        DeclareLaunchArgument("lio_max_iterations", default_value="10"),
        DeclareLaunchArgument("lio_min_eigen_value", default_value="0.0025"),
        DeclareLaunchArgument("lio_min_effective_features", default_value="50"),
        DeclareLaunchArgument("lio_max_average_residual", default_value="0.08"),
        DeclareLaunchArgument("lio_occlusion_guard_min_bad_frames", default_value="2"),
        DeclareLaunchArgument("lio_occlusion_guard_freeze_frames", default_value="8"),
        DeclareLaunchArgument("lio_max_points_num", default_value="50"),
        DeclareLaunchArgument("vio_max_iterations", default_value="3"),      # 视觉只做保守修正，避免相机坏匹配强拉状态。
        DeclareLaunchArgument("vio_img_point_cov", default_value="250"),     # 高于通用 bringup 默认值，降低视觉权重，保持 LIO 主导。
        DeclareLaunchArgument("vio_outlier_threshold", default_value="500"), # 比通用默认更严格地拒绝视觉离群 patch。
        DeclareLaunchArgument("pub_scan_num", default_value="1"),
        DeclareLaunchArgument("feature_stats", default_value="false"),
        DeclareLaunchArgument("feature_stats_interval", default_value="10"),
        DeclareLaunchArgument("runtime_summary_enabled", default_value="true"),
        DeclareLaunchArgument("runtime_summary_topic", default_value="/fast_livo/runtime_state_summary"),
        DeclareLaunchArgument("dual_exposure_input_mode", default_value="direct_concat"),
        DeclareLaunchArgument("stage4_1_debug", default_value="false"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={
                "camera_ip": camera_ip,
                "driver_log_level": driver_log_level,
                "driver_log_path": driver_log_path,
                "enable_gpu": enable_gpu,
                "enable_rgb_preview": enable_rgb_preview,
                "imu_accel_level": imu_accel_level,
                "imu_angular_level": imu_angular_level,
                "mapping_start_delay": mapping_start_delay,
                "sensor_ready_gate_en": sensor_ready_gate_en,
                "sensor_ready_hold_sec": sensor_ready_hold_sec,
                "sensor_ready_timeout_sec": sensor_ready_timeout_sec,
                "rviz": use_rviz,
                "use_sim_time": use_sim_time,
                "load_camera_params": load_camera_params,
                "params_file": params_file,
                "mode_params_file": mode_params_file,
                "camera_params_file": camera_params_file,
                "rviz_config": rviz_config,
                "img_en": "1",
                "dense_map_en": dense_map_en,
                "map_sliding_en": map_sliding_en,
                "point_filter_num": point_filter_num,
                "filter_size_surf": filter_size_surf,
                "blind": blind,
                "img_time_offset": img_time_offset,
                "use_tf_camera_extrinsic": use_tf_camera_extrinsic,
                "lio_voxel_size": lio_voxel_size,
                "lio_max_iterations": lio_max_iterations,
                "lio_min_eigen_value": lio_min_eigen_value,
                "lio_min_effective_features": lio_min_effective_features,
                "lio_max_average_residual": lio_max_average_residual,
                "lio_occlusion_guard_min_bad_frames": lio_occlusion_guard_min_bad_frames,
                "lio_occlusion_guard_freeze_frames": lio_occlusion_guard_freeze_frames,
                "lio_max_points_num": lio_max_points_num,
                "vio_max_iterations": vio_max_iterations,
                "vio_img_point_cov": vio_img_point_cov,
                "vio_outlier_threshold": vio_outlier_threshold,
                "pub_scan_num": pub_scan_num,
                "feature_stats": feature_stats,
                "feature_stats_interval": feature_stats_interval,
                "runtime_summary_enabled": runtime_summary_enabled,
                "runtime_summary_topic": runtime_summary_topic,
                "dual_exposure_input_mode": dual_exposure_input_mode,
                "stage4_1_debug": stage4_1_debug,
            }.items(),
        ),
    ])
