# M5 Aerial Traversability Design

## Scope and frozen baselines

M5 starts from the accepted M4.1 commit
`dd73bc27787543e5dcbf2434474f9b9aed361e8b`. The accepted M4 algorithm at
`63b6a84206c4708092bff25bb3234a92d51c6c83` and all M4.1 benefit-smoke
results remain unchanged. This step adds an independent aerial perception
output and does not feed M4, Ground navigation, Refine, or Pick.

The first M5 deliverable is only:

```text
P450 Mid360 raw returns
  -> standard sensor_msgs/PointCloud2 boundary
  -> exact-time world transform
  -> local ground-plane BEV
  -> free / occupied / unknown traversability map
```

It uses one fixed, settled P450 viewpoint and four directed Gazebo scenes. It
does not introduce fusion, planning, learned perception, a paper matrix, or a
new flight-control implementation.

## Alternatives considered

1. Keep the existing Mid360 model and convert its Prometheus custom message to
   `sensor_msgs/PointCloud2` at an adapter boundary. This is selected because
   it reuses the tested P450 sensor model without changing frozen launches and
   leaves the mapper identical between simulation and a real PointCloud2
   source.
2. Copy the complete P450 SDF and change `publish_pointcloud_type` to the
   plugin's PointCloud2 mode. This avoids an adapter but creates a second large
   vehicle model whose dynamics and sensor configuration could drift.
3. Consume FAST-LIO or OctoMap output. This adds mapping/odometry dependencies,
   obscures raw visibility and unknown-space semantics, and is unnecessary for
   a local BEV smoke.

## Existing source and standard boundary

The existing `p450_D435i_mid360` Gazebo model publishes:

- topic: `/uav1/livox/lidar`;
- type: `prometheus_msgs/LivoxCustomMsg`;
- frame: `uav1/lidar_link`;
- rate: 10 Hz;
- simulated range: 0.1--40 m;
- horizontal field of view: 360 degrees;
- vertical field of view: approximately -53 to +7 degrees.

The plugin is configured with `publish_pointcloud_type=3`, so this topic is
not a PointCloud2 despite its name. A simulation-only adapter converts finite,
non-zero XYZ returns to `sensor_msgs/PointCloud2` and preserves the source
header stamp and frame without restamping. Its default output is
`/m5/aerial_points`.

The mapper subscribes only to the standard PointCloud2 topic. On a real P450,
the adapter is disabled and a calibrated LiDAR PointCloud2 source is remapped
to `/m5/aerial_points`; no mapper code or output interface changes.

## Frames, task center, and time

`world` is the BEV frame. The existing M1 ground-truth bridge provides
`world -> uav1/base_link_gt`. M5 adds only the static sensor extrinsic
`uav1/base_link_gt -> uav1/lidar_link`, using the existing P450 Mid360 mount
calibration `(0.13, 0.0, 0.23)` m and pitch `0.35` rad. It does not use the
legacy unscoped `base_link` tree.

Every cloud is transformed with `world <- cloud.header.frame_id` at the
original cloud measurement timestamp. `Time(0)` is forbidden. Empty or
unexpected frames, zero stamps, stale/future stamps, missing TF, non-finite
transforms, and non-planar task-center transforms fail closed and are reported
without updating map evidence.

The local map center is a validated `geometry_msgs/PoseStamped` task anchor.
The default live input is the M1 Brick pose topic
`/m1_aerial_brick_pose/brick_pose`; a fixed `world` center is permitted only
as an explicit smoke-test configuration. A live center is transformed at its
own measurement stamp, then stored as the task anchor. Center changes larger
than a configurable reset threshold clear the temporal evidence buffer.

ROS time controls measurement age, future tolerance, evidence expiry, and map
validity. Wall time is recorded only for launch/process audit. Simulation
launches explicitly enable `/use_sim_time` and wait for a non-zero clock.

## Ground and obstacle separation

For each accepted cloud, the mapper crops finite points to the parameterized
XY task region and plausible vertical range. It robustly fits
`z = ax + by + c` with deterministic RANSAC. A plane is accepted only when:

- its normal differs from world +Z by no more than the configured maximum
  ground tilt;
- its height at the task center is inside the configured ground-height bound;
- it has the configured minimum inlier count and inlier ratio;
- the residual statistic is finite and below the configured limit.

If the plane is invalid, that cloud contributes no free or occupied evidence.
The node reports `GROUND_PLANE_INVALID`; if no accepted evidence remains
fresh, it publishes an unknown-only map.

Signed height is measured along the accepted plane normal:

- `abs(height) <= ground_tolerance`: ground return;
- `min_obstacle_height <= height <= max_obstacle_height`: obstacle return;
- below-ground, ambiguous gap, excessive-height, zero-range, and non-finite
  returns: ignored.

The initial simulation configuration uses a 0.06 m ground band and an obstacle
height band of 0.08--2.0 m. These are parameters, not M4 or Ground thresholds.

## BEV construction and semantics

The default BEV is a 6 m by 6 m axis-aligned local grid centered on the task
anchor, at 0.10 m resolution. Dimensions, resolution, frame, and center reset
distance are parameters. Its `OccupancyGrid.info.origin` is the lower-left
world coordinate with an identity quaternion.

M5 Step 1 deliberately does not ray-carve free space. A 3D aerial ray can pass
over an obstacle before hitting the ground; projecting that ray onto XY and
clearing every traversed cell would create unsafe false-free evidence. Instead,
the mapper accumulates conservative XY-column evidence in each cell:

- at least `min_obstacle_points_per_cell` obstacle returns: occupied;
- otherwise, at least `min_ground_points_per_cell` ground returns: free;
- otherwise: unknown;
- occupied evidence always overrides ground/free evidence.

Both minimum point counts are positive integer parameters. A return contributes
only to the XY column containing its endpoint; it does not clear intermediate
columns. Therefore free means only *aerially observed geometric free space* at
that column. It does not mean a Ground path to the cell was observed or is
collision-free.

Evidence is recomputed from a bounded ROS-time observation window rather than
kept forever. Within that window, occupied evidence overrides free evidence in
the same cell. M5 publishes raw aerial geometric occupancy without BUNKER
inflation; future M4 integration must still evaluate its actual padded
footprint over the map.

The independent outputs are:

| Topic | Type | Semantics |
|---|---|---|
| `/m5/aerial_traversability` | `nav_msgs/OccupancyGrid` | `-1` unknown, `0` free, `100` occupied |
| `/m5/aerial_ground_points` | `sensor_msgs/PointCloud2` | accepted ground inliers in `world` |
| `/m5/aerial_obstacle_points` | `sensor_msgs/PointCloud2` | accepted obstacle points in `world` |
| `/m5/task_region` | `visualization_msgs/Marker` | BEV boundary and task-center marker |
| `/m5/status` | `std_msgs/String` JSON | source stamp/frame, TF, plane, counts, ages, state/reason |

The Brick is intentionally below the M5 obstacle-height threshold and is not
managed as an aerial traversability obstacle. Existing M4/Ground target-sweep
logic remains solely responsible for preventing the padded BUNKER footprint
from crossing the Brick target.

The occupancy map and debug clouds are non-latched. The status may be latched
for audit, but explicitly carries the last measurement stamp and current map
validity.

## Failure and lifecycle behavior

- An invalid cloud never updates the evidence deque.
- A single rejected cloud does not erase an otherwise fresh map; the rejection
  appears in status while the map retains its original evidence stamps.
- When the newest accepted evidence exceeds `max_map_age`, a timer publishes an
  unknown-only map and state `STALE`; it does not continue presenting the old
  occupancy as valid.
- A missing/invalid task center produces `WAITING_FOR_TASK_CENTER` and no valid
  map.
- A task-center reset clears all prior evidence before the next map update.
- Shutdown publishes no synthetic free space and does not command either UAV
  or Ground motion.

## Components and ownership

All new behavior lives in `Modules/aerial_traversability`:

- a pure-Python geometry/grid library for deterministic unit tests;
- a simulation-only Livox custom-message adapter;
- a ROS mapper wrapper for validation, exact-time TF, publications, and stale
  invalidation;
- a conditional static-TF wrapper that first checks the existing TF tree and
  publishes `uav1/base_link_gt -> uav1/lidar_link` only when that calibrated
  transform is absent;
- an M5 launch that reuses P450/PX4/Prometheus/M1 viewpoint components but
  selects the existing `p450_D435i_mid360` vehicle;
- RViz configuration showing the aerial point cloud, separated clouds, BEV,
  task region, P450 TF, and Brick;
- four small Gazebo world/scene descriptions plus a directed smoke monitor and
  provenance writer.

No existing M1--M4 or Ground source file is modified. If an integration launch
needs a different vehicle argument, the override is contained in the M5
package.

## Directed dynamic verification

One fixed P450 viewpoint is used for all cases after the flight mission reports
settled sampling. Obstacles are real Gazebo collision geometry, not injected
map cells.

1. `clear`: the task region contains ground and the Brick but no navigation
   obstacle; ground columns meeting the configured evidence count are free and
   insufficiently observed columns remain unknown.
2. `side_obstacle`: one box occupies a known side polygon; occupied cells
   overlap its ground-truth footprint while the opposite side remains free.
3. `corridor`: two parallel box walls create a known open corridor; both wall
   bands are occupied and the corridor centerline is observed free.
4. `fully_blocked`: a transverse barrier covers the task region; its occupied
   band agrees with Gazebo geometry and no false free gap crosses the barrier.

Each smoke records cloud type/frame/rate, exact TF stamp, fitted plane, grid
metadata, free/occupied/unknown counts, expected-vs-observed geometry checks,
terminal state, package source hash, git commit, dirty paths, launch command,
Docker/native environment identity, and Gazebo/RViz screenshots. These checks
are functional geometry assertions, not paper statistics.

## Future M4 integration boundary

M5 Step 1 does not subscribe to or publish any M4 decision topic. A later step
can add an M4 evidence provider that snapshots
`/m5/aerial_traversability`, rejects stale/unknown evidence, and evaluates each
candidate's padded footprint and full planned path. The raw aerial map remains
independent; hard-gate policy and travel scoring stay in M4. This preserves the
distinction between aerial perception evidence and downstream task decisions.
