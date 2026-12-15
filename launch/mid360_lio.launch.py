"""Dataset-specific MID-360 LIO-only entrypoint; does not launch S10 or a camera."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    share = get_package_share_directory("fast_livo")
    params = LaunchConfiguration("params_file")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", description="Audited dataset-specific ROS2 YAML, including LiDAR-to-IMU extrinsic"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="fast_livo", executable="fastlivo_mapping", name="laserMapping", output="screen",
             parameters=[params, {"common.img_en": 0, "common.lidar_en": 1,
                                  "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(share, "rviz_cfg", "fast_livo2.rviz")]),
    ])
