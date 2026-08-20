# M5 Step 1 Aerial Traversability Runtime Report

Date: 2026-08-18

Tested source commit: `94cba6bb857290cb9372f8d812f3f47048c34578`

Result: **PASS — fixed directed Gazebo smoke 4/4**

## Runtime chain

`/uav1/livox/lidar (livox_ros_driver/CustomMsg)`
→ `/m5/aerial_points (sensor_msgs/PointCloud2)`
→ measurement-time `world <- uav1/lidar_link` TF
→ ground-plane separation
→ conservative XY-column evidence
→ `/m5/aerial_traversability (nav_msgs/OccupancyGrid)`.

The P450 uses the existing `p450_D435i_mid360` Gazebo model and MID360
plugin. The M5 adapter preserves the source frame, sequence, and timestamp.
A real `sensor_msgs/PointCloud2` source can replace the adapter by remapping
`cloud_topic`; the mapper itself is independent of Livox `CustomMsg`.

## TF and ground separation

- World pose authority: Gazebo ground truth publishes
  `world -> uav1/base_link_gt`.
- Existing Prometheus LiDAR link extrinsic is reused and validated as
  `(0.13, 0, 0.23, roll=0, pitch=0.35, yaw=0)`.
- The official Gazebo SDF places the ray sensor another `0.05 m` along the
  MID360 link Z axis while the plugin labels the cloud `lidar_link`. The M5
  simulation wrapper composes that SDF-local sensor pose, without changing
  the P450 model or the reused link calibration. The runtime status was
  `REUSED / EXISTING_EXTRINSIC_VALID_SENSOR_POSE_APPLIED` in all four trials;
  fallback publication was not used.
- Every cloud is transformed at its original measurement timestamp. Missing,
  stale, future, invalid-frame, or unavailable-TF data fails closed.
- A deterministic near-horizontal RANSAC fit uses a bounded `0.60 s`
  measurement-time support window. Supported candidates are ranked by plane
  residual, tilt, expected ground height, and support, then refined by SVD.
  Only the current cloud is height-classified; temporal accumulation is used
  to make plane support robust under dense occlusion.

## BEV definition and semantics

- Frame: `world`.
- Center: current M1 Brick task region.
- Size/resolution: `6.0 m x 6.0 m`, `0.10 m/cell` (`60 x 60`).
- `100 = occupied`, `0 = free`, `-1 = unknown`.
- A cell with at least `min_obstacle_points_per_cell=2` obstacle returns is
  occupied. Otherwise, a cell with at least
  `min_ground_points_per_cell=2` ground returns is free. Otherwise it remains
  unknown. Occupied always overrides free.
- No XY ray carving or ray-projected free-space marking is performed.
- Free means only **aerially observed geometric free space**. It does not
  imply navigation reachability.
- Brick height (`0.053 m`) is intentionally below M5's obstacle threshold
  (`0.08 m`). Brick target collision is owned by the existing M4
  `target_sweep`, not by this map.

## Fixed four-scene Gazebo result

| Scene | Result | Key geometric evidence | Ground plane at task center | Runtime |
|---|---:|---|---:|---:|
| clear | PASS | clear ground free probe `61.06%`; occupied cells `0` | `-0.01 mm`, tilt `0.0005 deg` | `40.64 s` |
| side obstacle | PASS | obstacle overlap `24.00%`; obstacle-region free `8.00%`; opposite ground free `68.46%` | `0.03 mm`, tilt `0.0012 deg` | `54.27 s` |
| corridor | PASS | left/right overlap `53.57% / 53.57%`; both wall free `0`; center free `57.69%` | `0.61 mm`, tilt `0.0087 deg` | `40.64 s` |
| fully blocked | PASS | barrier overlap `86.11%`; barrier free `0` | `6.03 mm`, tilt `0.1414 deg` | `40.94 s` |

All maps and status messages used for evaluation share the exact cloud
measurement timestamp. All four were captured while the vehicle state was
`SAMPLING:m5_fixed_view`; each adapter output type was
`sensor_msgs/PointCloud2` and each map frame was `world`.

Machine-readable evidence is in [`summary.json`](summary.json) and its
artifact hashes are in [`manifest.json`](manifest.json).

## Visual evidence

- Clear: [Gazebo](visual/clear_gazebo.png), [RViz](visual/clear_rviz.png)
- Side obstacle: [Gazebo](visual/side_obstacle_gazebo.png),
  [RViz](visual/side_obstacle_rviz.png)
- Corridor: [Gazebo](visual/corridor_gazebo.png),
  [RViz](visual/corridor_rviz.png)
- Fully blocked: [Gazebo](visual/fully_blocked_gazebo.png),
  [RViz](visual/fully_blocked_rviz.png)

The GUI screenshots are a separate visualization session on the same tested
source commit. Obstacles were spawned with the exact SDF files and poses from
`m5_smoke.launch`; they are not used as the numeric acceptance source.

## Verification and frozen-module regression

- M5 unit/contract tests: `49/49 PASS`.
- M5 isolated Noetic catkin build: `PASS`.
- Frozen M4 task-aware tests: `53/53 PASS`.
- Frozen Ground/Aerial benchmark tests: `88/88 PASS`.
- Frozen M1 aerial perception tests: `28/28 PASS` after its required Noetic
  build metadata was generated with `/usr/bin/python3`.
- Frozen M2 bridge tests: `145/145 PASS`.

No M4 scorer, downstream Ground navigation, or end-to-end chain is connected
in M5 Step 1.

## Next M4 integration point

The next step can consume `/m5/aerial_traversability` as an independent,
timestamp-checked candidate-feasibility input: reject candidate footprint/path
samples that overlap occupied or required-but-unknown cells, then use observed
free coverage as one interpretable score component. M4's existing target
sweep remains authoritative for the Brick itself. This integration is only
reserved here; it has not been implemented.

## Current limitations

- The map is local to one fixed aerial viewpoint and one Brick-centered task
  region; it is not a persistent global map.
- Unknown is intentionally conservative, and no visibility free-space is
  inferred behind/under returns.
- Ground extraction assumes a near-horizontal ground plane close to the
  configured world ground height.
- Step 1 validates geometric mapping only; it does not claim that free cells
  are traversable by BUNKER or reachable by AUBO.
