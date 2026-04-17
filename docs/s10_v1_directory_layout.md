# S10 Ultra SLAM V1 目录结构建议

## 1. 说明

这份目录结构是面向 `V1` 的重构目标，不要求一次性完成迁移。
当前仓库可以先保持现状，但新代码按这个结构落位，旧代码逐步收拢。

## 2. 建议目录

```text
FAST-LIVO2/
├── config/
│   ├── datasets/
│   │   ├── default_v1.yaml
│   │   ├── indoor_v1.yaml
│   │   ├── outdoor_v1.yaml
│   │   └── highspeed_v1.yaml
│   ├── sensors/
│   │   ├── s10_ultra_input_v1.yaml
│   │   └── camera_s10u.yaml
│   └── runtime/
│       ├── lio_runtime_v1.yaml
│       └── diagnostics_v1.yaml
├── docs/
│   ├── s10_v1_engineering_plan.md
│   ├── s10_v1_directory_layout.md
│   ├── m0_baseline_inventory.md
│   └── test_matrix_v1.md
├── include/fast_livo/
│   ├── sensor_bridge/
│   │   ├── ros_input_adapter.h
│   │   └── bag_input_adapter.h
│   ├── data_contract/
│   │   ├── lidar_frame.h
│   │   ├── imu_packet.h
│   │   ├── timestamps.h
│   │   └── frame_convention.h
│   ├── runtime/
│   │   ├── runtime_state.h
│   │   ├── runtime_event.h
│   │   └── runtime_state_machine.h
│   ├── frontend/
│   │   ├── deskew/
│   │   ├── filtering/
│   │   ├── dynamic_rejection/
│   │   └── feature_prep/
│   ├── estimator/
│   │   ├── propagation/
│   │   ├── measurement/
│   │   ├── gating/
│   │   └── update/
│   ├── map/
│   │   ├── local_map/
│   │   ├── submap/
│   │   └── map_metrics/
│   ├── diagnostics/
│   │   ├── observability_report.h
│   │   ├── degeneracy_report.h
│   │   └── runtime_metrics.h
│   └── app/
│       ├── online_runner.h
│       └── offline_runner.h
├── launch/
│   ├── s10u_lio_online.launch.py
│   ├── s10u_lio_offline.launch.py
│   └── diagnostics.launch.py
├── scripts/
│   ├── replay/
│   ├── benchmark/
│   └── regression/
├── src/
│   ├── sensor_bridge/
│   ├── data_contract/
│   ├── runtime/
│   ├── frontend/
│   ├── estimator/
│   ├── map/
│   ├── diagnostics/
│   └── app/
├── test/
│   ├── unit/
│   ├── integration/
│   ├── replay/
│   └── golden_bags/
└── tools/
    ├── metrics_export/
    └── log_inspector/
```

## 3. 各层职责

### 3.1 `sensor_bridge/`

只负责和外部世界对接：

- ROS2 topic 输入
- bag 输入
- QoS、缓存、回放时钟

禁止在这一层直接做 estimator 逻辑。

### 3.2 `data_contract/`

这是 V1 必须显式独立的一层：

- 统一点云内部结构
- 统一 IMU 内部结构
- 固定时间戳单位
- 固定帧头时间和点时间关系
- 固定异常标记和乱序标记

后面所有算法模块只吃这里定义的结构。

### 3.3 `runtime/`

运行状态机单独收口：

- 当前状态
- 状态转换
- 保护模式
- 恢复策略

不要把这些逻辑散落在 estimator、frontend 和 map 里。

### 3.4 `frontend/`

V1 只保留与 LIO 直接相关的前端：

- 去畸变
- 下采样
- 盲区策略
- 动态遮挡分级处理
- 匹配前约束准备

### 3.5 `estimator/`

后端最小闭环：

- IMU 传播
- 测量构建
- 门控
- 状态更新
- 回退

### 3.6 `map/`

V1 只强制要求：

- `local_map/`

`submap/` 目录可以预留，但 V1 不要求完成。

### 3.7 `diagnostics/`

显式输出：

- 当前点数
- 有效点比例
- 残差
- 时间异常
- 当前状态机状态
- 退化评分

### 3.8 `app/`

把运行入口分成两套：

- `online_runner`：实机
- `offline_runner`：回放与评测

算法内核共用，不允许分叉成两套估计逻辑。

## 4. M0-M4 对应的文件落位

### M0

- `docs/m0_baseline_inventory.md`
- `scripts/replay/`
- `test/golden_bags/`

### M1

- `include/fast_livo/data_contract/`
- `src/data_contract/`
- `include/fast_livo/sensor_bridge/`
- `src/sensor_bridge/`

### M2

- `include/fast_livo/frontend/`
- `src/frontend/`
- `include/fast_livo/estimator/`
- `src/estimator/`
- `include/fast_livo/map/local_map/`
- `src/map/local_map/`

### M3

- `include/fast_livo/runtime/`
- `src/runtime/`
- `include/fast_livo/diagnostics/`
- `src/diagnostics/`

### M4

- `config/datasets/`
- `scripts/benchmark/`
- `scripts/regression/`
- `docs/test_matrix_v1.md`

## 5. 当前仓库的迁移建议

### 第一阶段

- 只新增 `docs/`
- 新逻辑优先按新目录写
- 旧文件继续工作，不立刻迁移

### 第二阶段

- 把输入时间链路抽到 `sensor_bridge/` 和 `data_contract/`
- 把失效保护抽到 `runtime/`

### 第三阶段

- 再逐步拆 `frontend/`、`estimator/`、`map/`

## 6. 迁移原则

- 每次迁移只动一层
- 每次迁移都必须绑定回归测试
- 目录重构不能先于 `M0` baseline 冻结
- 任何新参数都必须进入版本化参数文件
