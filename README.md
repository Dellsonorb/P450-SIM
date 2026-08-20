# P450-SIM

P450-SIM 是一套已在 Ubuntu 20.04、ROS Noetic 与 Gazebo 11 中完成定向
验收的空地协同仿真源码快照。仓库覆盖：

`P450 感知/MID360 BEV → M4 task-aware approach → BUNKER 导航 → D435 精定位 → AUBO i5 + AG95 side-up 抓取 → Lift`

当前发布以已验收源码为准，不包含编译目录、Docker 缓存、凭据或未使用的
AirSim 预编译文件。阿木实验室 Prometheus 原始说明保存在
[docs/upstream/PROMETHEUS_README.md](docs/upstream/PROMETHEUS_README.md)。

## 代码结构

- `Modules/brick_aerial_perception`：P450 RGB-D 砖块三维位姿（M1）。
- `Modules/aerial_ground_bridge`：`world → map → odom` 时间戳严格关联桥接（M2）。
- `Modules/task_aware_approach`：多候选 task-aware Approach 评估（M4）。
- `Modules/aerial_traversability`：MID360 多视点局部 BEV 与 aerial evidence（M5）。
- `Modules/system_baseline_freeze`：最终连续闭环、物理约束和验收证据。
- `Simulator/gazebo_simulator`：P450、传感器和 Gazebo 11 场景/模型。
- `Ground/`：Ground 稳定源码快照，含 BUNKER、AUBO i5、AG95、D435、
  MoveIt、导航、精定位和 side-up 物理抓取。
- `manifests/source-lock.json`：所有权威提交、tree hash 与运行验收 hash。

## 已验收结果

最终同一次运行闭环的基线结果：

| 场景 | 结果 | Navigation XY | Refine position | Brick lift |
|---|---:|---:|---:|---:|
| clear nominal side-up | PASS | 0.0275 m | 0.00137 m | 0.14450 m |
| occluded reachable side-up | PASS | 0.0191 m | 0.00145 m | 0.14453 m |
| no safe approach | PASS_SAFE_REJECTION | 零导航目标 | 未启动机械臂 | 0 m |

AG95 最大碰撞几何开口为 `0.0952 m`。flat 砖所需开口 `0.117 m`，会以
`PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP` 拒绝；side-up 所需开口
`0.055 m`，通过真实轨迹、接触门控和 guarded attachment 完成抓取。

完整证据位于
[`Modules/system_baseline_freeze/docs/results/final-simulation-readiness-87ea5ad6/`](Modules/system_baseline_freeze/docs/results/final-simulation-readiness-87ea5ad6/)。

## 环境与复现

- Integrated simulation：Ubuntu 20.04、ROS Noetic、Gazebo 11、MoveIt 1。
- Ground 权威历史环境：Ubuntu 18.04、ROS Melodic、Gazebo 9；本仓库的
  Noetic compatibility overlay 不代表 Ground 算法迁移。
- PX4/Prometheus 依赖版本和获取方式见
  [docs/REPRODUCTION.md](docs/REPRODUCTION.md)。

开始前请先阅读：

1. [系统架构](docs/ARCHITECTURE.md)
2. [源码来源与冻结边界](docs/SOURCE_PROVENANCE.md)
3. [复现说明](docs/REPRODUCTION.md)

仓库完整性检查：

```bash
python3 tests/test_release_layout.py
```

## 许可与上游

Prometheus 主体沿用仓库根目录 `LICENSE`。Ground 与第三方依赖可能具有
各自许可证；请同时遵守 `Ground/upstream.repos` 所列上游项目的许可条款。
本仓库不会将未使用的上游二进制重新打包发布。
