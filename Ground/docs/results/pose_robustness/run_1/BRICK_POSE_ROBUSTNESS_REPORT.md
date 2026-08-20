# Brick Pose Estimator 多位姿鲁棒性实测

- 位姿总数：25
- 成功：17（68.0%）
- 拒绝：8（32.0%）
- 预期结果匹配率：100.0%
- 运行时间（UTC）：2026-08-13T14:12:47.598747Z
- ROS run ID：`e37a5fd8-9720-11f1-8b78-f4b301199457`
- Git commit：`410cc1a5455bb5efcb62f95d54df10adb73b1303`
- 误差统计口径：仅统计 17 个成功场景，每个场景使用 7 个唯一帧的代表位姿。
- Strict 门限：XY 8.0 mm，Z 3.0 mm，Position 9.0 mm，Yaw 8.02 deg。

| 指标 | Mean | Median | Max |
|---|---:|---:|---:|
| XY | 1.253 mm | 0.852 mm | 6.727 mm |
| Z | 0.022 mm | 0.022 mm | 0.027 mm |
| POSITION | 1.253 mm | 0.852 mm | 6.727 mm |
| Yaw | 0.769 deg | 0.048 deg | 6.989 deg |

## 边界与拒绝机制证据

- 与所采用位姿帧同时间戳的 Mask 触边、且仍获得稳定估计：10 组。
- 这直接证明边界可见场景的端到端有效性；内部截断补偿分支由既有单元测试单独覆盖。
- 拒绝原因：cloud_below_min_points=8。
- 当前点数门限：60000；拒绝样本最大点数均记录于下表。

## 分层结果

| 类别 | 成功 | 拒绝 | 总数 |
|---|---:|---:|---:|
| center | 6 | 0 | 6 |
| expected_rejection | 0 | 6 | 6 |
| image_boundary | 6 | 1 | 7 |
| workspace_edge | 5 | 1 | 6 |

## 最差成功案例

- XY：`boundary_right_60`，6.727 mm
- Z：`boundary_left_0`，0.027 mm
- POSITION：`boundary_right_60`，6.727 mm
- YAW：`boundary_right_60`，6.989 deg

| # | ID | 类别 | 期望/结果 | 点数 | 触边 | XY / Z / Position / Yaw error |
|---:|---|---|---|---:|:---:|---|
| 1 | center_00 | center | success/success | 73702 | no | 0.81 / 0.02 / 0.81 mm / 0.02 deg |
| 2 | center_30 | center | success/success | 73655 | yes | 0.85 / 0.02 / 0.85 mm / 0.00 deg |
| 3 | center_60 | center | success/success | 73854 | no | 0.85 / 0.02 / 0.85 mm / 0.00 deg |
| 4 | center_90 | center | success/success | 73687 | no | 0.76 / 0.02 / 0.76 mm / 0.03 deg |
| 5 | center_120 | center | success/success | 73630 | no | 0.85 / 0.02 / 0.85 mm / 0.00 deg |
| 6 | center_150 | center | success/success | 73851 | yes | 0.86 / 0.02 / 0.86 mm / 0.01 deg |
| 7 | work_near | workspace_edge | success/success | 72400 | no | 0.90 / 0.02 / 0.90 mm / 0.19 deg |
| 8 | work_far | workspace_edge | rejected/rejected | 56633 | yes | — |
| 9 | work_left_0 | workspace_edge | success/success | 77242 | no | 0.84 / 0.03 / 0.84 mm / 0.06 deg |
| 10 | work_right_0 | workspace_edge | success/success | 76160 | no | 0.87 / 0.02 / 0.87 mm / 0.02 deg |
| 11 | work_left_45 | workspace_edge | success/success | 73408 | yes | 0.87 / 0.02 / 0.87 mm / 0.13 deg |
| 12 | work_right_45 | workspace_edge | success/success | 73186 | yes | 0.76 / 0.02 / 0.76 mm / 0.50 deg |
| 13 | boundary_near_0 | image_boundary | success/success | 64226 | yes | 0.83 / 0.02 / 0.83 mm / 0.05 deg |
| 14 | boundary_near_30 | image_boundary | success/success | 67427 | yes | 1.73 / 0.02 / 1.73 mm / 4.11 deg |
| 15 | boundary_left_0 | image_boundary | success/success | 78377 | yes | 1.25 / 0.03 / 1.25 mm / 0.80 deg |
| 16 | boundary_right_0 | image_boundary | success/success | 80422 | yes | 0.86 / 0.02 / 0.86 mm / 0.02 deg |
| 17 | boundary_left_60 | image_boundary | rejected/rejected | 58986 | yes | — |
| 18 | boundary_right_60 | image_boundary | success/success | 61041 | yes | 6.73 / 0.02 / 6.73 mm / 6.99 deg |
| 19 | boundary_far_90 | image_boundary | success/success | 68851 | yes | 0.68 / 0.02 / 0.68 mm / 0.15 deg |
| 20 | reject_near | expected_rejection | rejected/rejected | 43294 | yes | — |
| 21 | reject_left | expected_rejection | rejected/rejected | 34174 | yes | — |
| 22 | reject_right | expected_rejection | rejected/rejected | 38656 | yes | — |
| 23 | reject_near_left | expected_rejection | rejected/rejected | 44430 | yes | — |
| 24 | reject_near_right | expected_rejection | rejected/rejected | 47514 | yes | — |
| 25 | reject_far_left | expected_rejection | rejected/rejected | 24255 | yes | — |
