#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """
    Sensors-only recording entrypoint.

    Starts MRDVS S10 Ultra driver with XYZ + IMU + RGB enabled, and (optionally) RViz
    to visualize the raw streams. No FAST-LIVO2 algorithm node is launched.
    """

    pkg_name = "fast_livo"
    share_dir = get_package_share_directory(pkg_name)
    rviz_dir = os.path.join(share_dir, "rviz_cfg")

    default_rviz = os.path.join(rviz_dir, "s10u_record_sensors.rviz")

    use_rviz = LaunchConfiguration("rviz")
    camera_ip = LaunchConfiguration("camera_ip")
    driver_log_level = LaunchConfiguration("driver_log_level")
    driver_log_path = LaunchConfiguration("driver_log_path")
    enable_gpu = LaunchConfiguration("enable_gpu")
    rviz_config = LaunchConfiguration("rviz_config")
    rviz_force_software = LaunchConfiguration("rviz_force_software")
    rviz_qt_platform = LaunchConfiguration("rviz_qt_platform")

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "rviz_force_software",
            default_value="true",
            description="Force RViz software rendering to avoid libGL/GLX crash (SIGSEGV).",
        ),
        DeclareLaunchArgument(
            "rviz_qt_platform",
            default_value="xcb",
            description="QT_QPA_PLATFORM override for RViz. Use xcb for better OpenGL stability on many systems.",
        ),
        DeclareLaunchArgument(
            "camera_ip",
            default_value="192.168.100.82",
            description="S10 Ultra fixed IP address.",
        ),
        DeclareLaunchArgument(
            "driver_log_level",
            default_value="1",
            description="MRDVS driver log level.",
        ),
        DeclareLaunchArgument(
            "driver_log_path",
            default_value="./log/",
            description="MRDVS vendor SDK log directory.",
        ),
        DeclareLaunchArgument(
            "enable_gpu",
            default_value="0",
            description="Whether to enable the MRDVS GPU path (leave 0 unless verified).",
        ),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),

        # RViz can crash with libGL/GLX failures (e.g. wayland session, remote desktop, driver mismatch).
        # Apply these environment overrides only within this launch.
        SetEnvironmentVariable(
            condition=IfCondition(rviz_force_software),
            name="LIBGL_ALWAYS_SOFTWARE",
            value="1",
        ),
        SetEnvironmentVariable(
            condition=IfCondition(rviz_force_software),
            name="MESA_GL_VERSION_OVERRIDE",
            value="3.3",
        ),
        SetEnvironmentVariable(
            condition=IfCondition(rviz_force_software),
            name="MESA_GLSL_VERSION_OVERRIDE",
            value="330",
        ),
        SetEnvironmentVariable(
            condition=IfCondition(use_rviz),
            name="QT_QPA_PLATFORM",
            value=rviz_qt_platform,
        ),

        # S10 Ultra driver (raw streams).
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
                {"is_depth": 1},  # keep depth enabled (driver default expects it).
                {"is_xyz": 2},    # publish PointCloud2 path used by FAST-LIVO2.
                {"LX_BOOL_ENABLE_3D_AMP_STREAM": 1},
                {"LX_BOOL_ENABLE_2D_STREAM": 1},  # RGB on.
                {"LX_BOOL_ENABLE_IMU": 1},        # IMU on.
                {"LX_INT_XYZ_UNIT": 1},           # meters.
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
