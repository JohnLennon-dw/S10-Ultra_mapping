#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = "fast_livo"
    share_dir = get_package_share_directory(pkg_name)
    config_dir = os.path.join(share_dir, "config")
    rviz_dir = os.path.join(share_dir, "rviz_cfg")

    default_params = os.path.join(config_dir, "s10u_pointcloud2_ros2.yaml")
    default_cam_params = os.path.join(config_dir, "camera_s10u.yaml")
    default_rviz = os.path.join(rviz_dir, "fast_livo2.rviz")
    mapping_launch = os.path.join(share_dir, "launch", "s10u_mapping.launch.py")
    gate_script = os.path.join(os.path.dirname(os.path.dirname(share_dir)), "lib", pkg_name, "wait_for_sensor_ready.py")

    launch_driver = LaunchConfiguration("launch_driver")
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
    img_en = LaunchConfiguration("img_en")
    dense_map_en = LaunchConfiguration("dense_map_en")
    map_sliding_en = LaunchConfiguration("map_sliding_en")
    half_map_size = LaunchConfiguration("half_map_size")
    sliding_thresh = LaunchConfiguration("sliding_thresh")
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
    lost_after_degraded_frames = LaunchConfiguration("lost_after_degraded_frames")
    lost_after_frozen_frames = LaunchConfiguration("lost_after_frozen_frames")
    recover_after_tracking_frames = LaunchConfiguration("recover_after_tracking_frames")
    recovery_hold_map_frames = LaunchConfiguration("recovery_hold_map_frames")
    suppress_cloud_on_unstable_state = LaunchConfiguration("suppress_cloud_on_unstable_state")
    suppress_path_on_unstable_state = LaunchConfiguration("suppress_path_on_unstable_state")
    suppress_pose_on_lost = LaunchConfiguration("suppress_pose_on_lost")
    runtime_summary_enabled = LaunchConfiguration("runtime_summary_enabled")
    runtime_summary_topic = LaunchConfiguration("runtime_summary_topic")

    # 先让设备完成启动并稳定出流，再拉起 FAST-LIVO2。
    # 这样可以避开上电后的前几帧不稳定数据。
    mapping_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mapping_launch),
        launch_arguments={
            "rviz": use_rviz,
            "use_sim_time": use_sim_time,
            "load_camera_params": load_camera_params,
            "params_file": params_file,
            "mode_params_file": mode_params_file,
            "camera_params_file": camera_params_file,
            "rviz_config": rviz_config,
            "img_en": img_en,
            "dense_map_en": dense_map_en,
            "map_sliding_en": map_sliding_en,
            "half_map_size": half_map_size,
            "sliding_thresh": sliding_thresh,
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
    )

    sensor_ready_gate = ExecuteProcess(
        condition=IfCondition(sensor_ready_gate_en),
        output="screen",
        cmd=[
            gate_script,
            "--lidar-topic", LaunchConfiguration("lid_topic"),
            "--imu-topic", LaunchConfiguration("imu_topic"),
            "--image-topic", LaunchConfiguration("img_topic"),
            "--img-en", img_en,
            "--min-warmup-sec", mapping_start_delay,
            "--hold-sec", sensor_ready_hold_sec,
            "--timeout-sec", sensor_ready_timeout_sec,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "launch_driver",
            default_value="true",
            description="是否先启动 S10 Ultra 驱动。若你已经在别处单独启动了 lx_camera_ros，这里可设为 false。",
        ),
        DeclareLaunchArgument(
            "camera_ip",
            default_value="192.168.100.82",
            description="S10 Ultra 的固定 IP。如果设备 IP 变了，在这里覆盖。",
        ),
        DeclareLaunchArgument(
            "driver_log_level",
            default_value="1",
            description="MRDVS 驱动日志级别。越低越安静，越高打印的 SDK 诊断信息越多。",
        ),
        DeclareLaunchArgument(
            "driver_log_path",
            default_value="./log/",
            description="MRDVS 厂商 SDK 写日志的目录。",
        ),
        DeclareLaunchArgument(
            "enable_gpu",
            default_value="0",
            description="是否启用 MRDVS 的 GPU 路径。除非你已在本机验证过，否则保持 0。",
        ),
        DeclareLaunchArgument(
            "enable_rgb_preview",
            default_value="1",
            description="是否开启 S10 Ultra 的 2D RGB 流。跑 VIO 必须是 1；做纯 LIO 排障时可设为 0 以减轻负载。",
        ),
        DeclareLaunchArgument(
            "imu_accel_level",
            default_value="0",
            description="S10 Ultra IMU 加速度量程等级。只有在快速运动时 IMU 饱和才需要改。",
        ),
        DeclareLaunchArgument(
            "imu_angular_level",
            default_value="0",
            description="S10 Ultra IMU 角速度量程等级。只有在陀螺饱和时才需要增大。",
        ),
        DeclareLaunchArgument(
            "mapping_start_delay",
            default_value="6.0",
            description="传感器最短热机时间（秒）。就绪门在这段时间内不会放行算法启动。",
        ),
        DeclareLaunchArgument(
            "sensor_ready_gate_en",
            default_value="true",
            description="是否等待 LiDAR/IMU/RGB 连续稳定后再启动 FAST-LIVO2。",
        ),
        DeclareLaunchArgument(
            "sensor_ready_hold_sec",
            default_value="2.0",
            description="各传感器达到最低稳定条件后，连续保持多久才放行算法启动。",
        ),
        DeclareLaunchArgument(
            "sensor_ready_timeout_sec",
            default_value="30.0",
            description="等待传感器稳定的最长时间；超时后以 best-effort 方式继续启动。",
        ),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("load_camera_params", default_value="true"),      # 跑 VIO 时必须开启；若只排查 LIO，可关闭。
        DeclareLaunchArgument("params_file", default_value=default_params),     # S10 主运行参数 YAML。
        DeclareLaunchArgument("mode_params_file", default_value=""),           # 可选模式参数；用于让 LIVO/LIO 的关键开关保持自洽。
        DeclareLaunchArgument("camera_params_file", default_value=default_cam_params), # 提供给 parameter_blackboard 的 S10 相机内参 YAML。
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),       # 当前设备使用的 RViz 配置。
        DeclareLaunchArgument("lid_topic", default_value="/lx_camera_node/LxCamera_LidarCloud"), # 传感器就绪门订阅的 LiDAR 话题。
        DeclareLaunchArgument("imu_topic", default_value="/lx_camera_node/LxCamera_Imu"),         # 传感器就绪门订阅的 IMU 话题。
        DeclareLaunchArgument("img_topic", default_value="/lx_camera_node/LxCamera_Rgb"),         # 传感器就绪门订阅的图像话题。
        DeclareLaunchArgument("img_en", default_value="1"),                     # 1：LIVO；0：LIO-only。这里会覆盖 YAML 的 `common.img_en`。
        DeclareLaunchArgument("dense_map_en", default_value="true"),            # 是否发布稠密点云。只看轨迹稳定性时可关掉，减轻 CPU 和 RViz 负担。
        DeclareLaunchArgument("map_sliding_en", default_value="false"),         # S10 稳定基线先保持关闭。当前实测激进滑窗会把误差放大成突然失配。
        DeclareLaunchArgument("half_map_size", default_value="100"),            # 局部地图半径（米）。只在 `map_sliding_en=true` 时生效；默认贴近 ROS1 S10 参考值。
        DeclareLaunchArgument("sliding_thresh", default_value="8.0"),           # 位姿移动超过该阈值后触发局部地图裁剪；默认贴近 ROS1 S10 参考值。
        DeclareLaunchArgument("point_filter_num", default_value="3"),           # S10 稳定基线默认抽稀到 ROS1 参考值。当前实测仍能保住充足有效特征。
        DeclareLaunchArgument("filter_size_surf", default_value="0.1"),         # S10 稳定基线默认下采样体素。优先保证长时间稳定，不追求过密地图。
        DeclareLaunchArgument("blind", default_value="0.5"),                    # S10 稳定基线近场盲区，优先保留室内近场约束。
        DeclareLaunchArgument("img_time_offset", default_value="0.020"),        # RGB 相对 IMU 的时间偏移（秒）。当前设备短时实测从 0.010 提到 0.020 后，图像时间夹紧现象更少。
        DeclareLaunchArgument("use_tf_camera_extrinsic", default_value="false"), # false：直接使用固定 YAML 外参；true：启动时从 tf2 读取一次后锁定。
        DeclareLaunchArgument("lio_voxel_size", default_value="0.5"),          # S10 稳定基线地图体素。当前实测明显比 0.05 更稳。
        DeclareLaunchArgument("lio_max_iterations", default_value="10"),        # 贴近 ROS1 S10 参考值。
        DeclareLaunchArgument("lio_min_eigen_value", default_value="0.0025"),   # 贴近 ROS1 S10 参考值，减少弱平面误配。
        DeclareLaunchArgument("lio_min_effective_features", default_value="50"), # 低于该值时拒绝弱约束状态更新。
        DeclareLaunchArgument("lio_max_average_residual", default_value="0.08"), # 高于该值时拒绝高残差状态更新。
        DeclareLaunchArgument("lio_occlusion_guard_min_bad_frames", default_value="2"), # 连续坏帧达到该值后触发遮挡保护。
        DeclareLaunchArgument("lio_occlusion_guard_freeze_frames", default_value="8"), # 遮挡保护触发后的冻结帧数。
        DeclareLaunchArgument("lio_max_points_num", default_value="50"),        # 贴近 ROS1 S10 参考值，降低地图体素负担。
        DeclareLaunchArgument("vio_max_iterations", default_value="5"),         # 视觉每层最大迭代次数。调小后更偏向“微调”而非强修正。
        DeclareLaunchArgument("vio_img_point_cov", default_value="100"),        # 视觉点协方差。调大后更不信任视觉，对 LIO 更保守。
        DeclareLaunchArgument("vio_outlier_threshold", default_value="1000"),   # 视觉 patch 残差门限。调小后更激进地丢弃视觉离群。
        DeclareLaunchArgument("pub_scan_num", default_value="1"),               # 发布抽帧。值越大，RViz 负担越小。
        DeclareLaunchArgument("feature_stats", default_value="false"),          # 是否打印 LIO/VIO 高频特征统计，现场排障时再开。
        DeclareLaunchArgument("feature_stats_interval", default_value="10"),    # 开启特征统计后，每多少帧打印一次。
        DeclareLaunchArgument("lost_after_degraded_frames", default_value="12"), # 连续多少帧弱约束后切到 LOST。调小后更激进，适合快速验证保护逻辑。
        DeclareLaunchArgument("lost_after_frozen_frames", default_value="20"),   # 连续多少帧冻结后切到 LOST。值越大越能容忍短时遮挡。
        DeclareLaunchArgument("recover_after_tracking_frames", default_value="3"), # LOST 恢复到 TRACKING 前，至少需要连续多少帧健康跟踪。
        DeclareLaunchArgument("recovery_hold_map_frames", default_value="5"),    # 退出 LOST 后额外保留多少帧地图恢复窗口。恢复期先不写地图，避免脏约束立刻回灌。
        DeclareLaunchArgument("suppress_cloud_on_unstable_state", default_value="true"), # FROZEN/LOST 时是否暂停点云发布。
        DeclareLaunchArgument("suppress_path_on_unstable_state", default_value="true"),  # FROZEN/LOST 时是否暂停 path 更新。
        DeclareLaunchArgument("suppress_pose_on_lost", default_value="true"),             # LOST 时是否暂停 odometry/mavros 位姿输出。
        DeclareLaunchArgument("runtime_summary_enabled", default_value="true"),           # 是否发布轻量级状态摘要 topic，方便现场直接观察状态机关键字段。
        DeclareLaunchArgument("runtime_summary_topic", default_value="/fast_livo/runtime_state_summary"), # 轻量级状态摘要话题名。

        Node(
            condition=IfCondition(launch_driver),
            package="lx_camera_ros",
            executable="lx_camera_node",
            namespace="lx_camera_node",
            output="screen",
            emulate_tty=True,
            parameters=[
                {"enable_gpu": enable_gpu},
                {"ip": camera_ip},
                {"log_level": driver_log_level},
                {"log_path": driver_log_path},
                {"is_depth": 1},                                          # 发布深度流。
                {"is_xyz": 2},                                            # 发布 FAST-LIVO2 当前使用的 PointCloud2 路径。
                {"LX_BOOL_ENABLE_3D_AMP_STREAM": 1},                      # 保持幅值流开启；当前驱动链路默认依赖它。
                {"LX_BOOL_ENABLE_2D_STREAM": ParameterValue(enable_rgb_preview, value_type=int)}, # 1 表示开启 RGB，用于预览和 VIO。
                {"LX_BOOL_ENABLE_IMU": 1},                                # LIO/VIO 都依赖 IMU，必须开启。
                {"LX_INT_IMU_ACCELERATION_LEVEL": imu_accel_level},
                {"LX_INT_IMU_ANGULAR_RANGE_LEVEL": imu_angular_level},
                {"LX_INT_XYZ_UNIT": 1},                                   # 保持米制输出；改动这里会破坏当前尺度假设。
                {"x": 0.0},                                               # 驱动侧固定姿态偏移。这里保持 0，由 FAST-LIVO2 自己估计位姿。
                {"y": 0.0},
                {"z": 0.0},
                {"roll": 0.0},
                {"pitch": 0.0},
                {"yaw": 0.0},
            ],
        ),

        sensor_ready_gate,

        RegisterEventHandler(
            OnProcessExit(
                target_action=sensor_ready_gate,
                on_exit=[mapping_action],
            )
        ),

        TimerAction(
            condition=UnlessCondition(sensor_ready_gate_en),
            period=mapping_start_delay,
            actions=[mapping_action],
        ),
    ])
