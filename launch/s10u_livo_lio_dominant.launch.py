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
    imu_accel_level = LaunchConfiguration("imu_accel_level")
    imu_angular_level = LaunchConfiguration("imu_angular_level")
    mapping_start_delay = LaunchConfiguration("mapping_start_delay")
    use_rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    camera_params_file = LaunchConfiguration("camera_params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    img_time_offset = LaunchConfiguration("img_time_offset")
    use_tf_camera_extrinsic = LaunchConfiguration("use_tf_camera_extrinsic")
    point_filter_num = LaunchConfiguration("point_filter_num")
    filter_size_surf = LaunchConfiguration("filter_size_surf")
    blind = LaunchConfiguration("blind")
    lio_voxel_size = LaunchConfiguration("lio_voxel_size")
    lio_max_iterations = LaunchConfiguration("lio_max_iterations")
    lio_min_eigen_value = LaunchConfiguration("lio_min_eigen_value")
    lio_max_points_num = LaunchConfiguration("lio_max_points_num")
    vio_max_iterations = LaunchConfiguration("vio_max_iterations")
    vio_img_point_cov = LaunchConfiguration("vio_img_point_cov")
    vio_outlier_threshold = LaunchConfiguration("vio_outlier_threshold")

    return LaunchDescription([
        DeclareLaunchArgument("camera_ip", default_value="192.168.100.82"),
        DeclareLaunchArgument("driver_log_level", default_value="1"),
        DeclareLaunchArgument("driver_log_path", default_value="./log/"),
        DeclareLaunchArgument("enable_gpu", default_value="0"),
        DeclareLaunchArgument("imu_accel_level", default_value="0"),
        DeclareLaunchArgument("imu_angular_level", default_value="0"),
        DeclareLaunchArgument("mapping_start_delay", default_value="6.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("camera_params_file", default_value=default_cam_params),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),
        DeclareLaunchArgument("img_time_offset", default_value="0.020"),
        DeclareLaunchArgument("use_tf_camera_extrinsic", default_value="false"),
        DeclareLaunchArgument("point_filter_num", default_value="3"),
        DeclareLaunchArgument("filter_size_surf", default_value="0.1"),
        DeclareLaunchArgument("blind", default_value="0.5"),
        DeclareLaunchArgument("lio_voxel_size", default_value="0.5"),
        DeclareLaunchArgument("lio_max_iterations", default_value="10"),
        DeclareLaunchArgument("lio_min_eigen_value", default_value="0.0025"),
        DeclareLaunchArgument("lio_max_points_num", default_value="50"),
        DeclareLaunchArgument("vio_max_iterations", default_value="3"),   # 适度恢复视觉迭代深度，保留几何主导同时减少过弱修正。
        DeclareLaunchArgument("vio_img_point_cov", default_value="250"),  # 明确降低视觉权重，让几何约束主导位姿更新。
        DeclareLaunchArgument("vio_outlier_threshold", default_value="500"), # 略放宽视觉离群门限，避免过早丢掉可用 patch。

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={
                "camera_ip": camera_ip,
                "driver_log_level": driver_log_level,
                "driver_log_path": driver_log_path,
                "enable_gpu": enable_gpu,
                "enable_rgb_preview": "1",
                "imu_accel_level": imu_accel_level,
                "imu_angular_level": imu_angular_level,
                "mapping_start_delay": mapping_start_delay,
                "rviz": use_rviz,
                "use_sim_time": use_sim_time,
                "load_camera_params": "true",
                "params_file": params_file,
                "camera_params_file": camera_params_file,
                "rviz_config": rviz_config,
                "img_en": "1",
                "dense_map_en": "true",
                "point_filter_num": point_filter_num,
                "filter_size_surf": filter_size_surf,
                "blind": blind,
                "img_time_offset": img_time_offset,
                "use_tf_camera_extrinsic": use_tf_camera_extrinsic,
                "lio_voxel_size": lio_voxel_size,
                "lio_max_iterations": lio_max_iterations,
                "lio_min_eigen_value": lio_min_eigen_value,
                "lio_max_points_num": lio_max_points_num,
                "vio_max_iterations": vio_max_iterations,
                "vio_img_point_cov": vio_img_point_cov,
                "vio_outlier_threshold": vio_outlier_threshold,
            }.items(),
        ),
    ])
