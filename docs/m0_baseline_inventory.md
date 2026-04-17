# M0 Baseline 冻结清单

## 1. 冻结范围

当前先冻结两类 baseline：

- `S10 Ultra + IMU + LIO-only` 在线 baseline
- `S10 rosbag2 + LIO-only` 离线 baseline

原因：

- 这符合 `V1` 的边界定义
- 当前视觉链路还不是稳定基线
- 离线 baseline 现已冻结一组 `rosbag2` 基线包；后续只补充更强覆盖面的 `G3/G4`

## 2. 数据集清单

### 2.1 当前已冻结

| ID | 类型 | 来源 | 场景 | 备注 |
| --- | --- | --- | --- | --- |
| LIVE-S10-LIO-V1 | 在线实机 | S10 Ultra 真机 | 室内 LIO 调试 | 当前唯一已冻结 baseline |

### 2.2 当前已冻结的离线包

| ID | 路径 | 时长 | LiDAR / IMU / RGB | 用途 | 备注 |
| --- | --- | --- | --- | --- | --- |
| BAG-S10-STATIC-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g1_static_20260316_112853` | `49.81 s` | `498 / 9960 / 498` | 静止回归 | 当前 `G1 static` 默认基线包 |
| BAG-S10-LONGRUN-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g3_longrun_20260316_135803` | `204.62 s` | `2045 / 40884 / 2045` | 长时回归 | 当前 `G3 longrun` 默认基线包 |
| BAG-S10-OCCLUSION-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g4_occlusion_20260316_135038` | `59.63 s` | `592 / 11907 / 592` | 遮挡冲击回归 | 当前 `G4 occlusion` 默认基线包 |
| BAG-S10-SHORT-V1 | `/home/johnlennon/my_rosbags/mrdvs_fastlivo_data` | `17.05 s` | `171 / 3413 / 171` | 快速回归 | 当前最短的可用 S10 baseline 包 |
| BAG-S10-NORMAL-V1 | `/home/johnlennon/bags/s10/s10_livo_test02` | `31.02 s` | `311 / 6200 / 311` | 常规回放 | 当前推荐的默认离线 baseline 包 |
| BAG-S10-MEDIUM-V1 | `/home/johnlennon/mrdvs_fastlivo_data` | `38.39 s` | `384 / 7676 / 384` | 稍长时长回放 | 当前可用的较长离线 baseline 包 |

### 2.3 当前不纳入 baseline 的包

| ID | 路径 | 原因 |
| --- | --- | --- |
| BAG-S10-INVALID-TRASH | `/home/johnlennon/.local/share/Trash/files/s10_livo_test01` | LiDAR 主题是 `/lx_camera_node/LxCamera_Cloud`，且消息数为 `0`，不满足当前主链输入条件 |
| BAG-S10-LONGRUN-EMPTY-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g3_longrun_20260316_135315` | 录制时驱动未在出流，`metadata.yaml` 中 `message_count=0`，不能作为 `G3` 基线 |

### 2.4 当前仍未冻结

当前 `G1 / G2 / G3 / G4` 已全部有默认候选。后续若继续补包，只作为增强覆盖面，不影响 `M0` 收口。

## 3. 当前输入定义

### 3.1 ROS2 话题

| 类型 | 话题名 | 频率 | `frame_id` | 备注 |
| --- | --- | --- | --- | --- |
| LiDAR | `/lx_camera_node/LxCamera_LidarCloud` | 约 `9.9-10.0 Hz` | `mrdvs_tof` | 当前 S10 `PointCloud2` 主输入 |
| IMU | `/lx_camera_node/LxCamera_Imu` | 约 `199-200 Hz` | 待实机补记 | 当前 S10 IMU 主输入 |
| RGB | `/lx_camera_node/LxCamera_Rgb` | 约 `10 Hz` | 待实机补记 | `V1` baseline 不使用 |
| 输出点云 | `/cloud_registered` | 约 `10 Hz` | `camera_init` | 当前 `LIO-only` 基线输出 |
| 地图 | `/Laser_map` | 实时发布 | `camera_init` | 局部地图可视化 |
| 轨迹 | `/path` | 实时发布 | `camera_init` | 轨迹输出 |

### 3.2 点云字段

当前按 [s10u_pointcloud2_ros2.yaml](/home/johnlennon/fast_ws/src/FAST-LIVO2/config/s10u_pointcloud2_ros2.yaml) 和现场启动日志冻结：

| 字段名 | 数据类型 | 单位 | 说明 |
| --- | --- | --- | --- |
| `x` | `FLOAT32` | 米 | 点坐标 X |
| `y` | `FLOAT32` | 米 | 点坐标 Y |
| `z` | `FLOAT32` | 米 | 点坐标 Z |
| `intensity` | `UINT32` | 驱动原值 | 当前直接读入强度字段 |
| `timestamp` | `FLOAT64` | 微秒 `us` | 点级绝对时间；当前已确认帧内可能乱序 |
| `row_pos` | `UINT16` | 无 | 驱动附加字段，当前不进入估计主链 |
| `col_pos` | `UINT16` | 无 | 驱动附加字段，当前不进入估计主链 |

### 3.3 已冻结的数据语义

- 点时间字段使用 `timestamp`
- 点时间单位使用 `us`
- `timestamp_is_relative=false`
- 帧内点时间允许乱序，当前主链会自动排序
- `img_en=0` 的 `LIO-only` 作为 `V1` baseline

## 4. 当前最小启动入口

### 4.1 在线入口

推荐固定入口：

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_run_lio_baseline.sh
```

它等价于：

```bash
source /home/johnlennon/fast_ws/install/setup.bash
ros2 launch fast_livo s10u_lio_only.launch.py rviz:=true
```

### 4.2 在线检查入口

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_check_lio_baseline_topics.sh
```

### 4.3 离线入口

离线 LIO-only 启动入口：

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_run_lio_offline_baseline.sh
```

离线 bag 回放入口：

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_play_offline_baseline_bag.sh normal
```

当前支持的 bag 别名：

- `short`
- `normal`
- `medium`

默认离线 baseline：

- `normal -> /home/johnlennon/bags/s10/s10_livo_test02`

### 4.4 录制新 baseline 包

固定录制脚本：

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_record_baseline_bag.sh g1 static
```

录制规则文档：

- [s10_bag_recording_rules_v1.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/s10_bag_recording_rules_v1.md)

录制后的登记流程：

- [s10_bag_registration_workflow_v1.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/s10_bag_registration_workflow_v1.md)

`metadata` 快速检查脚本：

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_inspect_bag_metadata.sh /home/johnlennon/bags/s10_v1/<bag_name>
```

## 5. 当前稳定参数版本

### 5.1 当前基线文件

| 参数文件 | 适用场景 | 原因 | 备注 |
| --- | --- | --- | --- |
| [s10u_pointcloud2_ros2.yaml](/home/johnlennon/fast_ws/src/FAST-LIVO2/config/s10u_pointcloud2_ros2.yaml) | S10 Ultra 当前在线基线 | 已按 ROS1 S10 参考值和现场排障结果收紧 | 当前默认主配置 |

### 5.2 当前已冻结关键参数

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `common.img_en` | `0` for `LIO-only` baseline | `V1` baseline 不启用视觉 |
| `preprocess.point_filter_num` | `3` | 贴近 ROS1 S10 参考值 |
| `preprocess.filter_size_surf` | `0.1` | 稳定优先 |
| `preprocess.blind` | `0.5` | 保留近场约束 |
| `lio.voxel_size` | `0.5` | 降低地图复杂度 |
| `lio.max_iterations` | `10` | 当前稳定基线 |
| `lio.min_eigen_value` | `0.0025` | 减少弱平面误配 |
| `lio.max_points_num` | `50` | 降低单体素负担 |
| `local_map.map_sliding_en` | `false` | 当前不把滑窗作为默认策略 |
| `lio.min_effective_features` | `50` | 坏帧门控 |
| `lio.max_average_residual` | `0.08` | 坏帧门控 |
| `lio.occlusion_guard_min_bad_frames` | `2` | 遮挡保护触发阈值 |
| `lio.occlusion_guard_freeze_frames` | `8` | 遮挡保护冻结窗口 |

## 6. 当前性能记录

记录来源：`2026-03-14` 至 `2026-03-16` 的实机调试结果。

| 指标 | 数值 | 测试条件 | 备注 |
| --- | --- | --- | --- |
| 原始 LiDAR 频率 | 约 `9.9-10.0 Hz` | S10 在线，`LIO-only` | 输入链路稳定 |
| 原始 IMU 频率 | 约 `199-200 Hz` | S10 在线，`LIO-only` | 输入链路稳定 |
| `/cloud_registered` 频率 | 约 `10 Hz` | `s10u_lio_only.launch.py` | 当前 `V1` 基线输出 |
| `effective feature num` | 常见 `1200-1400` | 稳定室内段 | 说明约束仍充足 |
| `average residual` | 常见 `0.015-0.027` | 稳定室内段 | 当前收敛状态正常 |

当前尚未冻结：

- 平均 CPU 占用
- 平均内存占用
- 长时运行下的耗时统计文件

这三项将在后续离线回放和统一采样脚本落地后补齐。

## 7. 当前已知问题

| ID | 问题 | 触发条件 | 当前状态 | 备注 |
| --- | --- | --- | --- | --- |
| ISSUE-001 | `PointCloud2` 帧内点时间非单调 | S10 当前驱动输出 | Mitigated | 主链已自动排序，但这仍是设备输入风险点 |
| ISSUE-002 | 厂商驱动 `Ctrl-C` 退出异常 | 停止 `lx_camera_node` 时 | Open | 常见表现为 `-6` / `-11`，属于关停路径问题 |
| ISSUE-003 | 视觉链路当前不是稳定基线 | `img_en=1` | Open | 因此 `V1` baseline 明确排除视觉 |
| ISSUE-004 | 近场动态遮挡仍可能触发冻结 | 人体/遮挡物突然进入近场 | Mitigated | 当前有坏帧门控和遮挡冻结，但还没有完整动态点剔除 |
| ISSUE-005 | 长时离线 baseline 曾未冻结 | 需要做长跑回归时 | Mitigated | 当前 `G3 longrun` 基线包已补齐 |
| ISSUE-006 | 遮挡冲击离线 baseline 曾未冻结 | 需要做动态遮挡回归时 | Mitigated | 当前 `G4 occlusion` 基线包已补齐 |
| ISSUE-007 | 静止包命名和录制口径此前未统一 | 需要补 `G1` 时 | Mitigated | 已新增统一命名和录制规则 |

## 8. Baseline 判定规则

当前认定“仍在 baseline 内”的条件：

- 使用 `s10_run_lio_baseline.sh`
- `img_en=0`
- 关键参数保持第 5 节冻结值
- 原始 LiDAR 约 `10 Hz`
- 原始 IMU 约 `200 Hz`
- `effective feature num` 不长期跌到低值区
- `average residual` 不长期高于坏帧门控阈值

## 9. 冻结要求

- `M0` 结束前，不改输入语义，不改最小启动命令，不改关键参数默认值
- 后续任何重构都必须引用本页 baseline 做对比
- 任何“变好了”的结论都必须附带和本页同口径的对比指标
- 新增离线 baseline bag 时，必须补写到本页第 2 节
