# S10 Baseline Bag 登记流程 V1

## 1. 目的

这份流程用于把新录制的 S10 bag 纳入 `M0 baseline`。

目标只有两个：

- 不让 bag 命名和口径继续发散
- 不让登记步骤依赖人工读 `metadata.yaml`

## 2. 使用顺序

### 第一步：录制

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_record_baseline_bag.sh g1 static
```

### 第二步：检查 `metadata`

```bash
bash /home/johnlennon/fast_ws/src/FAST-LIVO2/scripts/s10_inspect_bag_metadata.sh /home/johnlennon/bags/s10_v1/<bag_name>
```

### 第三步：人工补充场景备注

至少补：

- 是否手持
- 场景类型
- 是否有人遮挡
- 遮挡次数
- 是否使用 baseline 参数

### 第四步：登记到 `M0`

把结果写入：

- [m0_baseline_inventory.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/m0_baseline_inventory.md)
- [test_matrix_v1.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/test_matrix_v1.md)

## 3. 纳入 baseline 的准入条件

必须满足：

- `metadata.yaml` 存在
- LiDAR 主题必须是 `/lx_camera_node/LxCamera_LidarCloud`
- IMU 主题必须是 `/lx_camera_node/LxCamera_Imu`
- LiDAR 消息数大于 `0`
- IMU 消息数大于 `0`
- bag 名必须符合 `s10_v1_<group>_<scene>_<timestamp>` 规则

不满足其中任意一条，就不能进入 baseline 表。

## 4. 登记模板

### 4.1 写入 `m0_baseline_inventory.md`

按下面格式补一行：

```text
| BAG-S10-XXXX-V1 | `<bag_path>` | `<duration_s>` | `<lidar_count> / <imu_count> / <rgb_count>` | `<usage>` | `<remark>` |
```

### 4.2 写入 `test_matrix_v1.md`

如果它对应 `G1/G2/G3/G4` 中某一类，就在映射表中登记：

```text
| BAG-S10-XXXX-V1 | `<bag_path>` | `<Gx current candidate>` |
```

## 5. 当前建议

补录后优先纳入：

1. 第一份合格的 `G1 static`
2. 第一份合格的 `G4 occlusion`
3. 第一份合格的 `G3 longrun`

在这三类补齐前，不再新增新的 bag 分类。
