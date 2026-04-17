#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = "fast_livo"
    share_dir = get_package_share_directory(pkg_name)
    rviz_dir = os.path.join(share_dir, "rviz_cfg")

    default_rviz = os.path.join(rviz_dir, "s10u_rgb_preview.rviz")

    use_rviz = LaunchConfiguration("rviz")
    camera_ip = LaunchConfiguration("camera_ip")
    driver_log_level = LaunchConfiguration("driver_log_level")
    driver_log_path = LaunchConfiguration("driver_log_path")
    enable_gpu = LaunchConfiguration("enable_gpu")
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "camera_ip",
            default_value="192.168.100.82",
            description="Fixed S10 Ultra IP address.",
        ),
        DeclareLaunchArgument(
            "driver_log_level",
            default_value="1",
            description="MRDVS driver log level.",
        ),
        DeclareLaunchArgument(
            "driver_log_path",
            default_value="./log/",
            description="MRDVS driver log path.",
        ),
        DeclareLaunchArgument(
            "enable_gpu",
            default_value="0",
            description="Whether to enable the MRDVS GPU path.",
        ),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="rgb_preview_frame",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "world",
                "--child-frame-id", "mrdvs_rgb",
            ],
            output="screen",
        ),

        Node(
            package="lx_camera_ros",
            executable="lx_camera_node",
            namespace="lx_camera_node",
            output="screen",
            emulate_tty=True,
            parameters=[
                {"enable_gpu": ParameterValue(enable_gpu, value_type=int)},
                {"ip": camera_ip},
                {"log_level": ParameterValue(driver_log_level, value_type=int)},
                {"log_path": driver_log_path},
                {"is_depth": 1},
                {"is_xyz": 0},
                {"LX_BOOL_ENABLE_3D_AMP_STREAM": 0},
                {"LX_BOOL_ENABLE_2D_STREAM": 1},
                {"LX_BOOL_ENABLE_IMU": 0},
                {"LX_INT_XYZ_UNIT": 1},
                {"x": 0.0},
                {"y": 0.0},
                {"z": 0.0},
                {"roll": 0.0},
                {"pitch": 0.0},
                {"yaw": 0.0},
            ],
        ),

        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
