# S10 Baseline Bag 录制规则 V1

## 1. 目的

这份规则用于补齐 `M0` 里缺失的 `G1 / G3 / G4` baseline bag，并确保：

- 命名统一
- 录制场景统一
- 录制话题统一
- 后续回放与论文复现口径统一

## 2. 命名规则

统一格式：

```text
s10_v1_<group>_<scene>_<yyyymmdd>_<hhmmss>
```

示例：

- `s10_v1_g1_static_20260316_110000`
- `s10_v1_g3_longrun_20260316_143000`
- `s10_v1_g4_occlusion_20260316_151500`

字段说明：

- `group`：对应测试矩阵中的 `g1 / g2 / g3 / g4`
- `scene`：场景标签，只允许用固定短词
- `yyyymmdd_hhmmss`：录制开始时间

## 3. 场景标签白名单

- `static`
- `normal`
- `longrun`
- `occlusion`
- `corridor`
- `room`
- `lab`

不允许使用：

- `test`
- `new`
- `final`
- `ok`
- `tmp`

这些名字没有实验语义，后期不可追溯。

## 4. 统一录制目录

统一放在：

```text
/home/johnlennon/bags/s10_v1/
```

每个 bag 独立一个目录，目录名与 bag 名完全一致。

## 5. 统一录制话题

固定录制：

- `/lx_camera_node/LxCamera_LidarCloud`
- `/lx_camera_node/LxCamera_Imu`
- `/lx_camera_node/LxCamera_Rgb`
- `/lx_camera_node/LxCamera_RgbInfo`

如果当前阶段是 `LIO-only` 基线，仍然保留 RGB 和 `CameraInfo` 录制。

原因：

- `V1` baseline 虽然不使用视觉
- 但后续 `M1 / M3` 做时间链路和遮挡分析时，RGB 仍然是有效诊断信息

## 6. 每类 Golden Bag 的录制要求

### G1: Static

目标：

- 验证静止时状态不发散

录制要求：

- 设备固定不动
- 周围尽量不要有人走动
- 连续录制 `30-60 s`

命名示例：

- `s10_v1_g1_static_20260316_110000`

### G2: Normal

目标：

- 验证正常运动时轨迹连续

录制要求：

- 正常手持或平台运动
- 包含转弯、平移、轻微姿态变化
- 连续录制 `30-60 s`

命名示例：

- `s10_v1_g2_normal_20260316_111500`

### G3: Longrun

目标：

- 验证长时间运行稳定性

录制要求：

- 连续稳定运动
- 尽量覆盖重复结构与非重复结构
- 连续录制 `180-300 s`

命名示例：

- `s10_v1_g3_longrun_20260316_143000`

### G4: Occlusion

目标：

- 验证近场动态遮挡时不会直接带飞

录制要求：

- 先有 `10-15 s` 正常稳定段
- 再让人从近场穿过视场至少 `2-3` 次
- 遮挡距离建议 `0.3-1.0 m`
- 录制后段再留 `10-15 s` 恢复段
- 总时长建议 `45-90 s`

命名示例：

- `s10_v1_g4_occlusion_20260316_151500`

## 7. 录制时必须同步记录的备注

每个新 bag 录完后，至少补一行备注：

- 设备安装方式
- 是否手持
- 场景类型
- 是否有人遮挡
- 遮挡次数
- 是否使用当前 baseline 参数

建议写入：

- [m0_baseline_inventory.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/m0_baseline_inventory.md)
- [test_matrix_v1.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/test_matrix_v1.md)

## 8. 录制完成后的最小校验

至少检查：

- `metadata.yaml` 存在
- LiDAR 主题是 `/lx_camera_node/LxCamera_LidarCloud`
- IMU 主题是 `/lx_camera_node/LxCamera_Imu`
- LiDAR 消息数不为 `0`
- IMU 消息数不为 `0`

不满足上述条件的 bag，不允许进入 baseline 清单。

## 9. 当前缺失项补录优先级

按这个顺序补：

1. `G1 static`
2. `G4 occlusion`
3. `G3 longrun`

原因：

- `G1` 能最快暴露时间链路和传播问题
- `G4` 直接对应当前最关键的遮挡鲁棒性问题
- `G3` 最耗时，放在后面录
