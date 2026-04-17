# S10 Ultra SLAM V1 测试矩阵

## 1. Golden Bags

| ID | 类型 | 目标 | 通过标准 |
| --- | --- | --- | --- |
| G1 | 静止包 | 验证静止不发散 | 轨迹无持续漂移 |
| G2 | 正常运动包 | 验证基本可跟踪 | 轨迹连续，地图不撕裂 |
| G3 | 长时运行包 | 验证长期稳定性 | 无持续失锁，无明显积累性发散 |
| G4 | 遮挡冲击包 | 验证动态遮挡鲁棒性 | 不因近场遮挡直接带飞 |

### 1.1 当前已冻结的离线 baseline

| Baseline ID | 路径 | 当前映射 |
| --- | --- | --- |
| BAG-S10-STATIC-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g1_static_20260316_112853` | `G1` 当前默认候选 |
| BAG-S10-LONGRUN-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g3_longrun_20260316_135803` | `G3` 当前默认候选 |
| BAG-S10-OCCLUSION-V1 | `/home/johnlennon/bags/s10_v1/s10_v1_g4_occlusion_20260316_135038` | `G4` 当前默认候选 |
| BAG-S10-SHORT-V1 | `/home/johnlennon/my_rosbags/mrdvs_fastlivo_data` | 快速回归候选 |
| BAG-S10-NORMAL-V1 | `/home/johnlennon/bags/s10/s10_livo_test02` | `G2` 当前默认候选 |
| BAG-S10-MEDIUM-V1 | `/home/johnlennon/mrdvs_fastlivo_data` | `G2/G3` 过渡候选 |

### 1.2 当前仍缺失

当前 `G1 / G2 / G3 / G4` 已全部有默认候选。

### 1.3 补录规则

统一按下列文档录制：

- [s10_bag_recording_rules_v1.md](/home/johnlennon/fast_ws/src/FAST-LIVO2/docs/s10_bag_recording_rules_v1.md)

## 2. 每轮测试固定产物

- `logs/`
- `traj/`
- `metrics/`
- `crash_dump/`

## 3. 核心指标

| 指标 | 说明 | 记录方式 |
| --- | --- | --- |
| 轨迹连续性 | 是否出现突然跳变或中断 | 轨迹文件 + 人工复核 |
| 平均帧耗时 | 每帧计算时间 | 运行日志 / 指标导出 |
| CPU 占用 | 处理负载 | 系统采样 |
| 内存占用 | 是否持续上涨 | 系统采样 |
| 丢帧/异常次数 | 时间异常、拒绝更新、冻结次数 | 运行状态日志 |
| 地图一致性 | 是否撕裂、发散或明显漂移 | RViz + 离线复核 |

## 4. M0-M4 测试绑定

### M0

- 目标：冻结当前 baseline
- 最少测试：G1、G2

### M1

- 目标：验证时间链路和数据契约
- 最少测试：G1、G2、输入异常复现包

### M2

- 目标：验证最小 LIO 闭环
- 最少测试：G1、G2、G3

### M3

- 目标：验证状态机和鲁棒性
- 最少测试：G2、G3、G4

### M4

- 目标：验证参数版本和回归稳定性
- 最少测试：全部 Golden Bags

## 5. 失败模式记录

每次失败必须归入下列类型之一：

- 漂移型失败
- 撕裂型失败
- 卡顿型失败
- 状态冻结后无法恢复
- IMU 异常后地图污染
- 动态遮挡导致失锁

## 6. 结果记录模板

| 测试时间 | 代码版本 | 参数版本 | 数据集 | 结果 | 失败类型 | 备注 |
| --- | --- | --- | --- | --- | --- | --- |
| 待填写 | 待填写 | 待填写 | 待填写 | 待填写 | 待填写 | 待填写 |
