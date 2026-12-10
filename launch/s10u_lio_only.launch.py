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
    use_rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    mode_params_file = LaunchConfiguration("mode_params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    map_sliding_en = LaunchConfiguration("map_sliding_en")
    half_map_size = LaunchConfiguration("half_map_size")
    sliding_thresh = LaunchConfiguration("sliding_thresh")
    point_filter_num = LaunchConfiguration("point_filter_num")
    filter_size_surf = LaunchConfiguration("filter_size_surf")
    blind = LaunchConfiguration("blind")
    lio_voxel_size = LaunchConfiguration("lio_voxel_size")
    lio_max_iterations = LaunchConfiguration("lio_max_iterations")
    lio_min_eigen_value = LaunchConfiguration("lio_min_eigen_value")
    lio_min_effective_features = LaunchConfiguration("lio_min_effective_features")
    lio_max_average_residual = LaunchConfiguration("lio_max_average_residual")
    lio_occlusion_guard_min_bad_frames = LaunchConfiguration("lio_occlusion_guard_min_bad_frames")
    lio_occlusion_guard_freeze_frames = LaunchConfiguration("lio_occlusion_guard_freeze_frames")
    lio_max_points_num = LaunchConfiguration("lio_max_points_num")
    pub_scan_num = LaunchConfiguration("pub_scan_num")
    feature_stats = LaunchConfiguration("feature_stats")
    feature_stats_interval = LaunchConfiguration("feature_stats_interval")
    lost_after_degraded_frames = LaunchConfiguration("lost_after_degraded_frames")
    lost_after_frozen_frames = LaunchConfiguration("lost_after_frozen_frames")
    recover_after_tracking_frames = LaunchConfiguration("recover_after_tracking_frames")
    recovery_hold_map_frames = LaunchConfiguration("recovery_hold_map_frames")
    suppress_cloud_on_unstable_state = LaunchConfiguration("suppress_cloud_on_unstable_state")
    suppress_path_on_unstable_state = LaunchConfiguration("suppress_path_on_unstable_state")
    suppress_pose_on_lost = LaunchConfiguration("suppress_pose_on_lost")
    runtime_summary_enabled = LaunchConfiguration("runtime_summary_enabled")
    runtime_summary_topic = LaunchConfiguration("runtime_summary_topic")

    # 这个入口专门用于“先看纯 LIO 能不能稳”的现场排障。
    # 默认尽量贴近 ROS1 S10 参考配置：关闭视觉更新、关闭 RGB，并且不强制打开局部地图滑窗。
    # FAST-LIVO2 当前即使在 img_en=0 时也会构造相机模型，因此仍加载内参黑板；
    # 这只满足初始化依赖，不会让图像进入状态更新。
    return LaunchDescription([
        DeclareLaunchArgument("camera_ip", default_value="192.168.100.82"),
        DeclareLaunchArgument("driver_log_level", default_value="1"),
        DeclareLaunchArgument("driver_log_path", default_value="./log/"),
        DeclareLaunchArgument("enable_gpu", default_value="0"),
        DeclareLaunchArgument(
            "enable_rgb_preview",
            default_value="0",
            description="0：纯 LIO 并关闭 RGB；1：保留 RGB 预览，但图像不进入状态更新。",
        ),
        DeclareLaunchArgument("imu_accel_level", default_value="0"),
        DeclareLaunchArgument("imu_angular_level", default_value="0"),
        DeclareLaunchArgument("mapping_start_delay", default_value="6.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("mode_params_file", default_value=""),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),
        DeclareLaunchArgument("map_sliding_en", default_value="false"),    # 贴近 ROS1 S10 参考值。先避免滑窗裁图引入“突然失配”。
        DeclareLaunchArgument("half_map_size", default_value="100"),       # 只有在打开滑窗后才生效；默认也贴近 ROS1 参考值。
        DeclareLaunchArgument("sliding_thresh", default_value="8.0"),      # 只有在打开滑窗后才生效；默认也贴近 ROS1 参考值。
        DeclareLaunchArgument("point_filter_num", default_value="3"),      # 先保持现有抽稀，避免把稳定性变化和点数变化混在一起。
        DeclareLaunchArgument("filter_size_surf", default_value="0.1"),    # 先保持现有体素，避免地图细节变化掩盖门控效果。
        DeclareLaunchArgument("blind", default_value="0.5"),               # 保留近场约束，不靠扩大盲区换“表面平稳”。
        DeclareLaunchArgument("lio_voxel_size", default_value="0.5"),      # 继续沿用当前稳定基线。
        DeclareLaunchArgument("lio_max_iterations", default_value="10"),   # 先不靠加迭代次数换“更稳”，避免把坏约束拟合得更深。
        DeclareLaunchArgument("lio_min_eigen_value", default_value="0.0025"), # 保持现有弱平面门槛。
        DeclareLaunchArgument("lio_min_effective_features", default_value="80"), # 比通用基线更严格；弱约束帧更早拒绝更新，让纯 LIO 更“可信”。
        DeclareLaunchArgument("lio_max_average_residual", default_value="0.05"), # 比通用基线更严格；高残差帧更早拒绝写入状态和地图。
        DeclareLaunchArgument("lio_occlusion_guard_min_bad_frames", default_value="2"), # 连续两帧坏约束后再触发冻结，避免单帧噪声就过度保护。
        DeclareLaunchArgument("lio_occlusion_guard_freeze_frames", default_value="10"), # 一旦判断可疑，冻结窗口略拉长，优先保护地图而不是强行连续。
        DeclareLaunchArgument("lio_max_points_num", default_value="50"),   # 贴近 ROS1 S10 参考值。
        DeclareLaunchArgument("pub_scan_num", default_value="2"),          # 纯 LIO + RViz 时默认降一档发布负担，减轻长期卡顿。
        DeclareLaunchArgument("feature_stats", default_value="false"),     # 需要现场诊断“飞之前约束是否掉光”时再开。
        DeclareLaunchArgument("feature_stats_interval", default_value="10"),
        DeclareLaunchArgument("lost_after_degraded_frames", default_value="8"), # 纯 LIO 下更早显式暴露“长期弱约束”，避免误把勉强跟踪当正常结果。
        DeclareLaunchArgument("lost_after_frozen_frames", default_value="20"),   # 连续多少帧冻结后切到 LOST。排查遮挡恢复能力时会用到。
        DeclareLaunchArgument("recover_after_tracking_frames", default_value="3"), # LOST 恢复到 TRACKING 前至少需要连续多少帧健康跟踪。
        DeclareLaunchArgument("recovery_hold_map_frames", default_value="5"),    # 退出 LOST 后保留多少帧地图恢复窗口。恢复期只放开跟踪，不立刻回写地图。
        DeclareLaunchArgument("suppress_cloud_on_unstable_state", default_value="true"), # FROZEN/LOST 时是否暂停点云发布。
        DeclareLaunchArgument("suppress_path_on_unstable_state", default_value="true"),  # FROZEN/LOST 时是否暂停 path 更新。
        DeclareLaunchArgument("suppress_pose_on_lost", default_value="true"),             # LOST 时是否暂停 odometry/mavros 位姿输出。
        DeclareLaunchArgument("runtime_summary_enabled", default_value="true"),           # 是否发布轻量级状态摘要 topic，方便现场直接观察。
        DeclareLaunchArgument("runtime_summary_topic", default_value="/fast_livo/runtime_state_summary"), # 轻量级状态摘要话题名。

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
                "rviz": use_rviz,
                "use_sim_time": use_sim_time,
                "load_camera_params": "true",
                "params_file": params_file,
                "mode_params_file": mode_params_file,
                "rviz_config": rviz_config,
                "img_en": "0",
                "dense_map_en": "false",
                "map_sliding_en": map_sliding_en,
                "half_map_size": half_map_size,
                "sliding_thresh": sliding_thresh,
                "point_filter_num": point_filter_num,
                "filter_size_surf": filter_size_surf,
                "blind": blind,
                "lio_voxel_size": lio_voxel_size,
                "lio_max_iterations": lio_max_iterations,
                "lio_min_eigen_value": lio_min_eigen_value,
                "lio_min_effective_features": lio_min_effective_features,
                "lio_max_average_residual": lio_max_average_residual,
                "lio_occlusion_guard_min_bad_frames": lio_occlusion_guard_min_bad_frames,
                "lio_occlusion_guard_freeze_frames": lio_occlusion_guard_freeze_frames,
                "lio_max_points_num": lio_max_points_num,
                "pub_scan_num": pub_scan_num,
                "feature_stats": feature_stats,
                "feature_stats_interval": feature_stats_interval,
                "lost_after_degraded_frames": lost_after_degraded_frames,
                "lost_after_frozen_frames": lost_after_frozen_frames,
                "recover_after_tracking_frames": recover_after_tracking_frames,
                "recovery_hold_map_frames": recovery_hold_map_frames,
                "suppress_cloud_on_unstable_state": suppress_cloud_on_unstable_state,
                "suppress_path_on_unstable_state": suppress_path_on_unstable_state,
                "suppress_pose_on_lost": suppress_pose_on_lost,
                "runtime_summary_enabled": runtime_summary_enabled,
                "runtime_summary_topic": runtime_summary_topic,
            }.items(),
        ),
    ])
