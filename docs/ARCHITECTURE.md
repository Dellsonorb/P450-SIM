# Baseline Architecture

## Runtime data flow

```mermaid
flowchart LR
  PX4[PX4 SITL] --> MAVROS[MAVROS / Prometheus]
  MAVROS --> P450[P450 Gazebo model]
  P450 --> RGBD[P450 RGB-D]
  P450 --> MID360[MID360 PointCloud2]
  RGBD --> M1[M1 Brick Pose in world]
  MID360 --> M5[M5 task-centred BEV]
  M1 --> BRIDGE[M2 timestamped TF bridge]
  BRIDGE --> M4[M4 task-aware candidates]
  M5 --> M4
  M4 --> APPROACH[Selected Approach Pose]
  APPROACH --> NAV[move_base + rear-heading safety gate]
  NAV --> STOP[Stable BUNKER stop]
  STOP --> OBS[AUBO MoveIt/FJT observation]
  OBS --> REFINE[Ground D435 refine]
  REFINE --> PICK[MoveIt + AG95 guarded pick]
  PICK --> LIFT[Physical lift]
```

## Frame contract

- `world`：P450/Gazebo aerial perception frame。
- `map`：显式空地全局标定 frame；不允许隐式 identity。
- `odom`：Ground navigation frame。
- `aubo_i5_base_link`：Ground refine 与抓取规划基座 frame。
- camera optical frames：RGB/depth 像素投影和点云反投影 frame。

M2 使用原始 RGB-D measurement timestamp 查询 TF，并以
`(secs, nsecs, seq)` 精确关联 pose 与 quality。过期、未来、重复、非法
四元数、frame 不可信或 TF 缺失均 fail closed。

## Safety authority

- Aerial BEV 是高层 evidence，不替代 Ground costmap。
- aerial occupied 可 hard reject；free 仅提供有界正向 evidence；unknown
  是有界风险，不自动变成 free。
- Ground costmap、BUNKER padded footprint、`make_plan`、完整 path sweep、
  target sweep、AUBO reachability 与 D435 observability 保持最终安全权威。
- 导航停止后才允许 Ground D435 新测量进入 refine；aerial coarse pose
  不得直接用于抓取。
- 任务运行期 AUBO 只经 MoveIt/FollowJointTrajectory 运动，无 joint/model
  teleport shortcut。

## Brick physical contract

Brick 尺寸固定为 `0.240 × 0.115 × 0.053 m`，支持 `flat` 与 `side_up`。
当前物理抓取基线使用 `side_up`：顶部为 `0.240 × 0.053 m`，高度
`0.115 m`，AG95 夹持 `0.053 m` 厚度方向。M5 不把 task Brick 当作普通
障碍；目标几何由 task layer/target sweep 管理。
