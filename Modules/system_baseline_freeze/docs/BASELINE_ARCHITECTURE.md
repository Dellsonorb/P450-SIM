# System Baseline Architecture

Freeze date: 2026-08-20. Runtime source under test:
`87ea5ad6868eb9a3805ac900c62820b282e5e6c9` on
`feature/final-simulation-readiness`. Clear and persistent-occlusion E2E runs
and one no-safe-candidate rejection passed against this exact clean commit.

## Frozen source boundary

- P450/M1/M2/M4/M5 repository: this worktree. The M4 weights, M4/M5 safety
  thresholds, candidate generation and aerial-evidence semantics remain
  unchanged from the frozen M5 Step 2/3 line.
- Ground authority: clean `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`.
- Tested Ground side-up baseline: clean
  `e3db0f95b9f827c1862d04555e575f5db3711b41`, source SHA-256
  `c71f64c655749130ffe0390d1561a8b048269d5fa894e53a937fc2762d0e2bdd`.
- Noetic/Gazebo 11 changes live only in the generated compatibility overlay.
  No Ground file is edited by this package.

## Runtime data flow

```text
PX4/Prometheus P450
  -> D435 RGB + raw Depth + CameraInfo
  -> M1 red proposals + brick-shape component mask
  -> registered depth, 3-D points, PCA/OBB
  -> Brick Pose(world) + exact-key quality
  -> M2 measurement-time TF: odom <- world
  -> one-shot coarse Pose(odom)

MID360 PointCloud2 + the same task center
  -> M5 XY-column evidence
  -> /m5/aerial_traversability + /m5/status

exact-key coarse Pose + quality + M5 evidence
  -> M4 deterministic candidates
  -> aerial occupied hard gate / free reward / unknown penalty
  -> Ground costmap + make_plan + target sweep + reach/refine gates
  -> selected /bunker/approach_pose
  -> frozen move_base + rear-heading safety gate
  -> stable stop
  -> startup/mobile base anchor
  -> AUBO observation FJT -> D435 refine -> /brick_pose(aubo_i5_base_link)
  -> MoveIt pre-grasp/descend -> AG95 contact-qualified close/attach
  -> MoveIt lift -> measured Brick lift
```

The RGB frontend is an interchangeable boundary. The frozen simulation mode
is `rgb_shape_component`: HSV creates proposals, then connected-component
area, boundary, rectangularity and side-up projected-aspect checks select
exactly one component or reject. The backend remains unchanged:
`mono8 mask -> depth -> PointCloud2 -> PCA/OBB -> PoseStamped`. It does not use
Gazebo object IDs or an injected model pose.

The final visual audit binds raw RGB, CameraInfo, selected mask and debug RGB
at one exact measurement stamp. Because the Gazebo image header retains the
legacy `/uav1/camera_link` label while the actual M1 TF tree uses
`uav1/camera_color_optical_frame`, the raw label is archived but all projection
checks explicitly use the optical frame. Ground URDF link origins are projected
at that same stamp; visible BUNKER geometry must have zero selected-mask pixels.

## Brick physical contract

The nominal solid is always `0.240 x 0.115 x 0.053 m`. Orientation changes
only the mapping of those dimensions.

| Field | `flat` | `side_up` baseline |
|---|---:|---:|
| visible top | `0.240 x 0.115 m` | `0.240 x 0.053 m` |
| vertical height | `0.053 m` | `0.115 m` |
| resting center Z | `0.0265 m` | `0.0575 m` |
| short-axis grasp span | `0.115 m` | `0.053 m` |
| required opening, incl. 2 mm clearance | `0.117 m` | `0.055 m` |
| AG95 collision opening | `0.0952 m` | `0.0952 m` |
| feasibility | fail closed | geometrically feasible |

Yaw is the undirected long-axis angle in the horizontal plane: `yaw` and
`yaw + pi` are equivalent. M1 publishes in `world`; M2 preserves the original
measurement stamp while transforming to `odom`; refine publishes in
`aubo_i5_base_link`. Grasp generation closes the fingers across the oriented
short axis.

## Interface ownership

| Boundary | Authoritative interface |
|---|---|
| aerial RGB-D | `/uav1/camera/color/image_raw`, `/uav1/camera/depth/image_raw`, both CameraInfo topics |
| aerial Brick | `/m1_aerial_brick_pose/brick_pose` (`world`) plus `/m1_aerial_brick_pose/quality_status` |
| aerial cloud | `/m5/aerial_points`, `sensor_msgs/PointCloud2`, TF to `world` required |
| aerial BEV | `/m5/aerial_traversability` plus exact-stamp `/m5/status` |
| Ground coarse pose | `/ground_pick/known_brick_pose`, then one-shot `/m3/coarse_pose`, `odom` |
| task-aware output | `/bunker/approach_pose`, `/bunker/approach_status`, `/m4/task_feasibility` |
| navigation | `/move_base`, `/cmd_vel`, `/odom`, `/scan`, Ground costmaps remain final authority |
| Ground RGB-D | `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, CameraInfo |
| refined grasp pose | `/brick_pose`, `aubo_i5_base_link`, generated only after stop and a new D435 sample |
| arm/gripper | `arm_controller/follow_joint_trajectory`, `gripper_controller/follow_joint_trajectory` |

## Target exclusion contract

The M5 mapper is a geometric sensor layer and may classify the upright
115 mm target column as occupied. It does not own target semantics. The M5
evaluator excludes the current `0.240 x 0.053 m` task-target OBB from aerial
occupied hard rejection, while non-target occupied cells still reject. The
frozen Ground target sweep and local costmap remain the final collision safety
authority. No aerial free evidence can override either hard gate.

## Physical execution contract

The dynamic side-up Brick is placed in a four-stop passive physical fixture.
A read-only stability gate requires bounded pose, tilt and twist continuously
before P450 acquisition and through coarse-pose release. The fixture remains
present for the full task and leaves the center grasp corridor open.

The baseline contains no mission-time `set_model_configuration`, direct joint
write, model respawn/reset, or AUBO teleport. Compatibility initialization may
set the initial configuration only while Gazebo physics is paused; the audit
then observes no runtime write interface. The Gazebo 11 base wrapper applies a
fixed startup parking anchor, releases it on the first nonzero navigation
command, and re-anchors only after Ground has reported ARRIVED and stable stop.
AUBO/AG95 links keep gravity, collisions and running ros_control controllers
throughout; startup stow, observation and grasp motion use
MoveIt/FollowJointTrajectory.

Guarded simulation attachment is not a grasp substitute. It is allowed only
after the 55 mm required opening is pre-verified and bilateral pad contacts,
opposed normals, brick bracketing and bounded penetration all pass. The flat
117 mm required opening is rejected before gripper or attachment motion.
