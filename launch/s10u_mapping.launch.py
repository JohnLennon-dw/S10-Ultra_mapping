#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_name = "fast_livo"
    share_dir = get_package_share_directory(pkg_name)
    config_dir = os.path.join(share_dir, "config")
    rviz_dir = os.path.join(share_dir, "rviz_cfg")

    default_params = os.path.join(config_dir, "s10u_pointcloud2_ros2.yaml")
    default_cam_params = os.path.join(config_dir, "camera_s10u.yaml")
    default_rviz = os.path.join(rviz_dir, "fast_livo2.rviz")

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
    lio_max_iterations_full_frame = LaunchConfiguration("lio_max_iterations_full_frame")
    lio_max_iterations_low_exposure = LaunchConfiguration("lio_max_iterations_low_exposure")
    lio_max_iterations_high_exposure = LaunchConfiguration("lio_max_iterations_high_exposure")
    lio_min_eigen_value = LaunchConfiguration("lio_min_eigen_value")
    lio_min_effective_features = LaunchConfiguration("lio_min_effective_features")
    lio_max_average_residual = LaunchConfiguration("lio_max_average_residual")
    lio_occlusion_guard_min_bad_frames = LaunchConfiguration("lio_occlusion_guard_min_bad_frames")
    lio_occlusion_guard_freeze_frames = LaunchConfiguration("lio_occlusion_guard_freeze_frames")
    lio_distance_exposure_weight_enabled = LaunchConfiguration("lio_distance_exposure_weight_enabled")
    lio_distance_exposure_weight_log = LaunchConfiguration("lio_distance_exposure_weight_log")
    de_weight_model = LaunchConfiguration("de_weight_model")
    de_weight_eta = LaunchConfiguration("de_weight_eta")
    de_weight_alpha_h = LaunchConfiguration("de_weight_alpha_h")
    lio_distance_exposure_weight_log_interval = LaunchConfiguration("lio_distance_exposure_weight_log_interval")
    lio_distance_exposure_weight_stats_csv = LaunchConfiguration("lio_distance_exposure_weight_stats_csv")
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
    paper_interleaved_segment_frame = LaunchConfiguration("paper_interleaved_segment_frame")
    interleaved_debug_log = LaunchConfiguration("interleaved_debug_log")
    interleaved_map_first_appearance_only = LaunchConfiguration("interleaved_map_first_appearance_only")
    interleaved_abort_on_timing_error = LaunchConfiguration("interleaved_abort_on_timing_error")
    interleaved_abort_on_double_deskew = LaunchConfiguration("interleaved_abort_on_double_deskew")
    enable_true_roi_time_compensation = LaunchConfiguration("enable_true_roi_time_compensation")
    camera_param_ready_delay = LaunchConfiguration("camera_param_ready_delay")
    effective_mode_params_file = PythonExpression([
        "'", mode_params_file, "' if '", mode_params_file, "' != '' else '", params_file, "'"
    ])

    def make_mapping_node(context):
        roi_override = enable_true_roi_time_compensation.perform(context).strip().lower()
        if roi_override not in ('', 'true', 'false'):
            raise ValueError('enable_true_roi_time_compensation must be true, false, or empty (YAML)')
        optional_roi_params = [] if not roi_override else [{'enable_true_roi_time_compensation': roi_override == 'true'}]
        return [Node(
            package=pkg_name,
            executable="fastlivo_mapping",
            name="laserMapping",
            output="screen",
            parameters=[
                # rcl applies repeated parameter files from left to right; the
                # last value wins. Keep the precedence explicit:
                # launch-time overrides > mode YAML > base YAML.
                params_file,
                effective_mode_params_file,
                {
                    "use_sim_time": use_sim_time,
                    "common.img_en": ParameterValue(img_en, value_type=int),
                    "publish.dense_map_en": ParameterValue(dense_map_en, value_type=bool),
                    "publish.pub_scan_num": ParameterValue(pub_scan_num, value_type=int),
                    "local_map.map_sliding_en": ParameterValue(map_sliding_en, value_type=bool),
                    "local_map.half_map_size": ParameterValue(half_map_size, value_type=int),
                    "local_map.sliding_thresh": ParameterValue(sliding_thresh, value_type=float),
                    "preprocess.point_filter_num": ParameterValue(point_filter_num, value_type=int),
                    "preprocess.filter_size_surf": ParameterValue(filter_size_surf, value_type=float),
                    "preprocess.blind": ParameterValue(blind, value_type=float),
                    "time_offset.img_time_offset": ParameterValue(img_time_offset, value_type=float),
                    "extrin_calib.use_tf_camera_extrinsic": ParameterValue(use_tf_camera_extrinsic, value_type=bool),
                    "lio.voxel_size": ParameterValue(lio_voxel_size, value_type=float),
                    "lio.max_iterations": ParameterValue(lio_max_iterations, value_type=int),
                    "lio.max_iterations_full_frame": ParameterValue(lio_max_iterations_full_frame, value_type=int),
                    "lio.max_iterations_low_exposure": ParameterValue(lio_max_iterations_low_exposure, value_type=int),
                    "lio.max_iterations_high_exposure": ParameterValue(lio_max_iterations_high_exposure, value_type=int),
                    "lio.min_eigen_value": ParameterValue(lio_min_eigen_value, value_type=float),
                    "lio.min_effective_features": ParameterValue(lio_min_effective_features, value_type=int),
                    "lio.max_average_residual": ParameterValue(lio_max_average_residual, value_type=float),
                    "lio.occlusion_guard_min_bad_frames": ParameterValue(lio_occlusion_guard_min_bad_frames, value_type=int),
                    "lio.occlusion_guard_freeze_frames": ParameterValue(lio_occlusion_guard_freeze_frames, value_type=int),
                    "lio.distance_exposure_weight_enabled": ParameterValue(lio_distance_exposure_weight_enabled, value_type=bool),
                    "de_weight.model": de_weight_model,
                    "de_weight.eta": ParameterValue(de_weight_eta, value_type=float),
                    "de_weight.alpha_h": ParameterValue(de_weight_alpha_h, value_type=float),
                    "lio.distance_exposure_weight_log": ParameterValue(lio_distance_exposure_weight_log, value_type=bool),
                    "lio.distance_exposure_weight_log_interval": ParameterValue(lio_distance_exposure_weight_log_interval, value_type=int),
                    "lio.distance_exposure_weight_stats_csv": lio_distance_exposure_weight_stats_csv,
                    "lio.max_points_num": ParameterValue(lio_max_points_num, value_type=int),
                    "vio.max_iterations": ParameterValue(vio_max_iterations, value_type=int),
                    "vio.img_point_cov": ParameterValue(vio_img_point_cov, value_type=int),
                    "vio.outlier_threshold": ParameterValue(vio_outlier_threshold, value_type=int),
                    "runtime.logging.feature_stats": ParameterValue(feature_stats, value_type=bool),
                    "runtime.logging.feature_stats_interval": ParameterValue(feature_stats_interval, value_type=int),
                    "runtime.state_machine.lost_after_degraded_frames": ParameterValue(lost_after_degraded_frames, value_type=int),
                    "runtime.state_machine.lost_after_frozen_frames": ParameterValue(lost_after_frozen_frames, value_type=int),
                    "runtime.state_machine.recover_after_tracking_frames": ParameterValue(recover_after_tracking_frames, value_type=int),
                    "runtime.state_machine.recovery_hold_map_frames": ParameterValue(recovery_hold_map_frames, value_type=int),
                    "runtime.control.suppress_cloud_on_unstable_state": ParameterValue(suppress_cloud_on_unstable_state, value_type=bool),
                    "runtime.control.suppress_path_on_unstable_state": ParameterValue(suppress_path_on_unstable_state, value_type=bool),
                    "runtime.control.suppress_pose_on_lost": ParameterValue(suppress_pose_on_lost, value_type=bool),
                    "runtime.diagnostics.summary_enabled": ParameterValue(runtime_summary_enabled, value_type=bool),
                    "runtime.diagnostics.summary_topic": runtime_summary_topic,
                    "paper_interleaved_segment_frame": ParameterValue(paper_interleaved_segment_frame, value_type=bool),
                    "interleaved_debug_log": ParameterValue(interleaved_debug_log, value_type=bool),
                    "interleaved_map_first_appearance_only": ParameterValue(interleaved_map_first_appearance_only, value_type=bool),
                    "interleaved_abort_on_timing_error": ParameterValue(interleaved_abort_on_timing_error, value_type=bool),
                    "interleaved_abort_on_double_deskew": ParameterValue(interleaved_abort_on_double_deskew, value_type=bool),
                },
            ] + optional_roi_params,
        )]

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),                # 不改算法启动方式的情况下，单独控制 RViz 开关。
        DeclareLaunchArgument("use_sim_time", default_value="false"),       # 真机必须保持 false；只有存在 /clock 时才改成 true。
        DeclareLaunchArgument("load_camera_params", default_value="true"),  # 跑 VIO 时必须开启，因为 vikit 要从 parameter_blackboard 读相机内参。
        DeclareLaunchArgument("params_file", default_value=default_params), # S10 主运行参数 YAML。
        DeclareLaunchArgument("mode_params_file", default_value=""),        # 可选 M0-M4 语义参数；为空时回退到主参数，避免加载空路径。
        DeclareLaunchArgument("camera_params_file", default_value=default_cam_params), # 提供给 parameter_blackboard 的相机内参 YAML。
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),   # RViz 布局和固定坐标系配置。
        DeclareLaunchArgument("img_en", default_value="1"),                 # 1：LIVO；0：LIO-only。这里会覆盖 YAML 的 `common.img_en`。
        DeclareLaunchArgument("dense_map_en", default_value="true"),        # 是否发布稠密点云。关闭后更省 CPU，适合只看轨迹稳定性。
        DeclareLaunchArgument("map_sliding_en", default_value="false"),     # S10 稳定基线先保持关闭。当前已观察到激进滑窗会放大失配，导致 effective feature num 突然掉到 0。
        DeclareLaunchArgument("half_map_size", default_value="100"),        # 局部地图半径（米）。只在开启滑窗后生效；默认贴近 ROS1 S10 参考配置。
        DeclareLaunchArgument("sliding_thresh", default_value="8.0"),       # 位姿移动超过该阈值后触发一次滑窗；默认贴近 ROS1 S10 参考配置。
        DeclareLaunchArgument("point_filter_num", default_value="3"),       # S10 稳定基线默认抽稀到 ROS1 参考值。这样 CPU 更稳，且当前实测 effective feature num 仍然充足。
        DeclareLaunchArgument("filter_size_surf", default_value="0.1"),     # S10 稳定基线默认下采样体素。比 0.03 更稳，不容易把噪声细节直接喂进后端。
        DeclareLaunchArgument("blind", default_value="0.5"),                # S10 稳定基线近场盲区。比 0.8 更保留近场约束，且与 ROS1 参考值一致。
        DeclareLaunchArgument("img_time_offset", default_value="0.020"),    # RGB 相对 IMU 的时间偏移（秒）。当前设备短时实测从 0.010 提到 0.020 后，图像时间夹紧现象更少。
        DeclareLaunchArgument("use_tf_camera_extrinsic", default_value="false"), # false：直接使用固定 YAML 外参；true：启动时从 tf2 读取一次后锁定。
        DeclareLaunchArgument("lio_voxel_size", default_value="0.5"),       # S10 稳定基线地图体素。当前实测比 0.05 更不容易在长时间运行后失锁。
        DeclareLaunchArgument("lio_max_iterations", default_value="10"),
        DeclareLaunchArgument("lio_max_iterations_full_frame", default_value="10"),
        DeclareLaunchArgument("lio_max_iterations_low_exposure", default_value="7"),
        DeclareLaunchArgument("lio_max_iterations_high_exposure", default_value="3"),
        DeclareLaunchArgument("de_weight_model", default_value="range_exposure"),
        DeclareLaunchArgument("de_weight_eta", default_value="0.7"),
        DeclareLaunchArgument("de_weight_alpha_h", default_value="0.5"),
        DeclareLaunchArgument("lio_min_eigen_value", default_value="0.0025"), # 贴近 ROS1 S10 参考值，减少弱平面和噪声平面进入匹配。
        DeclareLaunchArgument("lio_min_effective_features", default_value="50"), # 低于该值时跳过状态更新，避免弱约束坏帧直接写进轨迹。
        DeclareLaunchArgument("lio_max_average_residual", default_value="0.08"), # 高于该值时跳过状态更新，避免明显错配写进轨迹和地图。
        DeclareLaunchArgument("lio_occlusion_guard_min_bad_frames", default_value="2"), # 连续多少帧坏约束后触发遮挡保护冻结。
        DeclareLaunchArgument("lio_occlusion_guard_freeze_frames", default_value="8"), # 触发遮挡保护后连续冻结多少帧地图/状态更新。
        DeclareLaunchArgument("lio_distance_exposure_weight_enabled", default_value="false"), # M3/M4 可由 mode yaml 顶层开关派生为 true；此参数供诊断显式覆盖。
        DeclareLaunchArgument("lio_distance_exposure_weight_log", default_value="false"), # true：输出只读 DE_WEIGHT_STATS。
        DeclareLaunchArgument("lio_distance_exposure_weight_log_interval", default_value="1"), # 权重统计输出间隔帧数。
        DeclareLaunchArgument("lio_distance_exposure_weight_stats_csv", default_value=""), # 非空时将权重统计追加写入该 CSV。
        DeclareLaunchArgument("lio_max_points_num", default_value="50"),    # 贴近 ROS1 S10 参考值，降低地图体素负担。
        DeclareLaunchArgument("vio_max_iterations", default_value="5"),     # 视觉更新每层最大迭代次数。调小后更偏向“弱修正”。
        DeclareLaunchArgument("vio_img_point_cov", default_value="100"),    # 视觉点协方差。调大后更不信任视觉，对 LIO 更保守。
        DeclareLaunchArgument("vio_outlier_threshold", default_value="1000"), # 视觉 patch 残差阈值。调小后更激进地拒绝视觉离群。
        DeclareLaunchArgument("pub_scan_num", default_value="1"),           # 发布抽帧。值越大，RViz 负担越小。
        DeclareLaunchArgument("feature_stats", default_value="false"),      # 是否打印 LIO/VIO 高频特征统计，现场定位“飞之前约束是否退化”时开启。
        DeclareLaunchArgument("feature_stats_interval", default_value="10"),# 开启特征统计后，每多少帧打印一次。
        DeclareLaunchArgument("lost_after_degraded_frames", default_value="12"), # 连续多少帧弱约束后切到 LOST。调小后更激进，适合复现和保护验证。
        DeclareLaunchArgument("lost_after_frozen_frames", default_value="20"),   # 连续多少帧冻结后切到 LOST。适合区分短时遮挡和真正失锁。
        DeclareLaunchArgument("recover_after_tracking_frames", default_value="3"), # LOST 恢复到 TRACKING 前至少需要连续多少帧健康跟踪。
        DeclareLaunchArgument("recovery_hold_map_frames", default_value="5"),    # 退出 LOST 后的地图恢复窗口帧数。恢复期只放开跟踪，不立刻写地图。
        DeclareLaunchArgument("suppress_cloud_on_unstable_state", default_value="true"), # FROZEN/LOST 时是否暂停发布点云，避免异常点云继续污染观察和录包。
        DeclareLaunchArgument("suppress_path_on_unstable_state", default_value="true"),  # FROZEN/LOST 时是否暂停更新 path，避免把异常段直接写进轨迹。
        DeclareLaunchArgument("suppress_pose_on_lost", default_value="true"),             # LOST 时是否暂停 odometry/mavros 位姿输出，避免错误位姿传给下游。
        DeclareLaunchArgument("runtime_summary_enabled", default_value="true"),           # 是否发布轻量级状态摘要 topic，适合现场直接 echo。
        DeclareLaunchArgument("runtime_summary_topic", default_value="/fast_livo/runtime_state_summary"), # 轻量级状态摘要话题名。
        DeclareLaunchArgument("paper_interleaved_segment_frame", default_value="false"),  # 默认关闭；仅 M4 interleaved smoke test 显式开启。
        DeclareLaunchArgument("interleaved_debug_log", default_value="false"),            # 打印 SEGMENT/RECON/MAP/RESIDUAL 诊断日志。
        DeclareLaunchArgument("interleaved_map_first_appearance_only", default_value="true"), # 同一 segment 只允许首次入图。
        DeclareLaunchArgument("interleaved_abort_on_timing_error", default_value="true"), # reconstructed frame 时间 sanity fail 时丢弃该帧。
        DeclareLaunchArgument("interleaved_abort_on_double_deskew", default_value="true"), # raw-to-recon-ref 保护开关，当前仅日志约束。
        DeclareLaunchArgument("enable_true_roi_time_compensation", default_value=""), # 空值遵循 YAML，显式 true/false 优先。
        DeclareLaunchArgument("camera_param_ready_delay", default_value="3.0"),          # Jetson 上 DDS 服务发现较慢；给黑板参数服务留出稳定可见时间。

        # 相机参数黑板。
        # vikit 会从这个固定节点名读取内参，所以名字必须保持 `parameter_blackboard`。
        Node(
            condition=IfCondition(load_camera_params),
            package="demo_nodes_cpp",
            executable="parameter_blackboard",
            name="parameter_blackboard",
            parameters=[camera_params_file, {"use_sim_time": use_sim_time}],
            output="screen",
        ),

        # FAST-LIVO2 主节点。
        # 这里只加载主运行参数；相机内参来自上面的 parameter_blackboard。
        # 当启用相机黑板时，稍等一会再启动主节点，避免远端参数服务尚未就绪。
        TimerAction(
            condition=IfCondition(load_camera_params),
            period=camera_param_ready_delay,
            actions=[OpaqueFunction(function=make_mapping_node)],
        ),
        OpaqueFunction(function=make_mapping_node, condition=UnlessCondition(load_camera_params)),

        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],  # 加载适配 S10 的 RViz 配置。
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
    ])
