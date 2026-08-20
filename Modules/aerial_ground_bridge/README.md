# M2 Aerial-to-Ground Bridge

This independent ROS Noetic package converts an exactly correlated M1 brick
pose and quality record from `world` into the frozen Ground coarse-pose input
in `odom`. It never launches or triggers the Ground pipeline.

Production launch requires the calibration identifier and requires the
corresponding `world -> map -> odom` TF chain to be supplied externally:

```bash
roslaunch aerial_ground_bridge aerial_ground_bridge.launch \
  calibration_id:=<audited-calibration-id>
```

The shared-Gazebo helper explicitly supplies the audited calibration file:

```bash
roslaunch aerial_ground_bridge m2_smoke.launch \
  calibration_file:=$(rospack find aerial_ground_bridge)/config/shared_gazebo_world_map_odom.yaml \
  calibration_id:=shared_gazebo_world_map_odom_2026-08-16
```

`/m1/viewpoint_state` is copied to bridge status for audit only. Measurement
acceptance uses the `viewpoint` in the exactly matched quality metadata.

## Interfaces and timing

Inputs:

- `/m1_aerial_brick_pose/brick_pose` (`geometry_msgs/PoseStamped`, `world`)
- `/m1_aerial_brick_pose/quality_status` (`std_msgs/String`, JSON)
- `/m1/viewpoint_state` (`std_msgs/String`, audit only)

Outputs:

- `/ground_pick/known_brick_pose` (`geometry_msgs/PoseStamped`, `odom`,
  non-latched)
- `/ground_pick/aerial_perception_quality` (source quality JSON unchanged)
- `/ground_pick/aerial_bridge/status` (latched bridge decision JSON)
- `/ground_pick/aerial_bridge/calibration_status` (latched calibration audit)

Pose and quality are paired by the exact integer tuple
`(measurement_stamp_secs, measurement_stamp_nsecs, source_seq)`. Staleness,
future tolerance, pairing, and cache expiry use ROS time. TF2 is queried as
`lookup_transform("odom", "world", pose.header.stamp)`; `Time(0)` is never
used. Wall time appears only in status audit fields.

ROS assigns a new transport `header.seq` on the output publisher. Bridge status
therefore records both the input `source_seq` and actual `output_seq`; the
measurement stamp is preserved exactly.

## Verified smoke results

The bounded non-identity rostest transforms input `(1.0, 2.0, 0.03)` into
`(1.175973483, 1.727780152, -0.02)` in `odom` and verifies:

- valid: `PUBLISHED`;
- stale: `REJECTED / STALE`, no Ground pose;
- invalid quaternion: `REJECTED / INVALID_QUATERNION`, no Ground pose;
- missing TF: `REJECTED / TF_MISSING`, no Ground pose.

Run it with:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rostest aerial_ground_bridge m2_bridge_smoke.test
```

The live P450 smoke used calibration
`shared_gazebo_world_map_odom_2026-08-16` and produced one exactly correlated
measurement at `1786882350.465354044`, `source_seq=1`, viewpoint `center_low`:

- input `world`: `(-0.0002936445, 0.0021099057, 0.0297955451)`;
- output `odom`: `(-0.0002936445, 0.0021099057, 0.0297955451)`;
- bridge: `PUBLISHED / VALID`;
- audit state: `SAMPLING:center_low`.

Equal live coordinates are expected because the shared-Gazebo file explicitly
calibrates `world -> map -> odom` as zero transforms. The separate non-identity
rostest proves coordinates are actually transformed rather than copied.

## M2 Step 2: one shared Gazebo 11 world

The Step 2 smoke composes the official Prometheus P450/PX4/D435 simulation and
the frozen Ground navigation implementation in one ROS master and one Gazebo
11 server:

```text
P450 RGB-D -> M1 pose(world) -> timestamped M2 bridge(odom)
  -> post-arm exact-key one-shot relay -> frozen Approach
  -> frozen move_base + rear-heading safety gate -> ARRIVED -> stable stop
```

The Ground repository remains clean at the exact authority commit
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400`. The runner generates and builds a
Noetic-only compatibility overlay below this repository's ignored `build/`
directory. It never copies back or patches Ground files.

Run the bounded smoke from a clean M2 source commit:

```bash
source /opt/ros/noetic/setup.bash
source /home/lu/P450/prometheus/Prometheus/devel/setup.bash --extend
source devel/setup.bash --extend
rosrun aerial_ground_bridge run_m2_step2_smoke.bash
```

Set `M2_STEP2_GUI=true` to show Gazebo. The fixed scene uses Brick world pose
`(3.0, 0.0, 0.0265, yaw=0)`, BUNKER initial pose `(0,0,0.36,yaw=0)`, and P450
spawn `(1.3,-1.5,0.15)`. Prometheus waypoint commands are local ENU, so the
single observation command `(0.0,1.5,1.05)` is separately audited from the
expected Gazebo world viewpoint `(1.3,0.0,1.26)`.

The relay service `/m2/one_shot_relay/arm` must be observed as `ARMED` before
the M1 mission start service is called. It accepts only a Bridge `PUBLISHED`
record whose `(secs,nsecs,source_seq)`, calibration id, and frames match the
paired pose. Its only output is `/m2/approach_known_brick_pose`; all later valid
pairs are counted as `DUPLICATE_IGNORED`.

Evidence is written under
`docs/results/m2_step2_shared_world/<run_id>/`. `result.json` records the M1
pose/quality, Bridge output and measurement-time TF, relay arm/source key,
Approach pose, final BUNKER world/odom pose, XY/yaw error, stop window, stage
times, and forbidden-node audit. `manifest.json` binds the successful result
and runtime log to the clean M2 commit/tree, frozen Ground commit/source hash,
and generated overlay manifest hash.

## M2 Step 3A: static Ground refine, pick, and lift

Step 3A is a manipulation-only ROS Noetic/Gazebo 11 compatibility overlay. It
proves this bounded chain with a stationary BUNKER and one known-safe brick:

```text
Ground D435 RGB-D -> frozen color/depth point extraction
  -> frozen pose estimator and quality gate -> /brick_pose
  -> frozen MoveIt pick -> AG95 contact -> physical lift
```

It deliberately does not start P450, the M2 Bridge, Approach generation,
`move_base`, Ground discovery, or the V0.3 orchestrator. Passing this smoke
means the Ground manipulation runtime is available for a later full Step 3;
it does not itself prove the complete aerial-to-ground task.

### Frozen source and overlay dependencies

The authoritative Ground repository must be clean at
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400`. The generated overlay contains
exactly these frozen packages:

- `aubo_description`, `bunker_description`, `dh_ag95_description`;
- `roboticsgroup_gazebo_plugins`;
- `bunker_aubo_description`, `bunker_aubo_gazebo`;
- `bunker_aubo_moveit_config`;
- `brick_rgbd_perception`, `brick_visual_pick`, `brick_pick_demo`.

The host runtime is Ubuntu 20.04 with ROS Noetic, Gazebo 11, MoveIt 1.1,
`gazebo_ros_control`, `controller_manager`, the ROS trajectory controllers,
TF, and Python 3/YAML. The runner performs a clean build of only the ten-package
allowlist below the ignored
`build/m2_ground_manipulation_noetic_overlay/` directory; it never patches or
copies files back into the Ground repository.

Two wrapper-only compatibility settings are intentionally isolated here:

- MoveIt's allowed goal-duration margin is set to `2.0 s`, matching the
  frozen arm controller's existing `constraints.goal_time` rather than
  changing trajectory or acceptance tolerances.
- Only the six AUBO P/D gains are reduced in the Gazebo 11 wrapper to prevent
  a high-frequency terminal velocity limit cycle. Frozen I gains, controller
  tolerances (including `0.05 rad/s` stopped velocity), grasp thresholds,
  perception thresholds, and Ground source stay unchanged. The P/D pairs are
  shoulder pan `1250/100`, shoulder lift `3000/100`, elbow `750/10`, wrist 1
  `250/10`, wrist 2 `125/5`, and wrist 3 `75/2`.

The frozen observation node is launched through an M2-owned, 30-second bounded
prefix that waits for `arm_controller` to report `RUNNING` from controller
manager. This closes the Gazebo 11 startup race where the action server can
exist briefly while its controller is still stopped; the prefix publishes no
commands and then `exec`s the frozen node unchanged.

### Run and inspect

Run from a clean M2 commit:

```bash
cd /home/lu/navCarProject_ws/p450-sensors
source /opt/ros/noetic/setup.bash
Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash
```

Use `M2_STEP3A_GUI=true` to display Gazebo. The scene spawns the fixed-base
BUNKER/AUBO/AG95/D435 at the world origin and the brick at
`(0.82, 0.0, 0.0265, yaw=0)`.

The monitored camera interfaces are:

- RGB: `/camera/color/image_raw`, `rgb8`,
  `camera_color_optical_frame`;
- Depth: `/camera/depth/image_rect_raw`, `32FC1`,
  `camera_depth_optical_frame`;
- CameraInfo: `/camera/color/camera_info` and
  `/camera/depth/camera_info`;
- brick cloud: `/brick_rgbd_perception/points`;
- estimator debug pose: `/brick_pose_estimator/pose_debug`;
- quality-gated pose: `/brick_pose`, frame `aubo_i5_base_link`;
- manipulation status: `/visual_pick/status`.

The monitor is observation-only: it has no publishers and does not bypass the
frozen pose gate or manipulation entry point. It accepts only one official
`/brick_pose`, live RGB/depth/CameraInfo and point cloud, running arm/gripper
controllers, all refine/planning/attachment/success milestones, at least
`0.10 m` physical brick lift, a stationary BUNKER, and an empty forbidden-node
audit.

Each run writes `result.json`, `runtime.log`, `overlay-build.log`,
`provenance.json`, and `manifest.json` below
`docs/results/m2_step3a_static_smoke/<run_id>/`. The manifest fails closed
unless the run used the recorded clean M2 commit/package tree, clean frozen
Ground commit and selected-source SHA-256, a fresh exact-package overlay,
ROS Noetic/Gazebo 11, exit code zero, unchanged M2 source through shutdown,
and matching result/runtime/provenance/build/overlay artifact hashes.

An AG95 trajectory may report `ABORTED` after its fingers contact the brick.
This is expected only when the frozen guarded-grasp logic simultaneously
observes a stopped contact position above its existing threshold and Gazebo
reports the brick attached; otherwise the smoke fails.

The strict-threshold tuning confirmation run `20260816_233416` on source
`b1edb7b9` produced 333 RGB and 333 depth frames, 155077 maximum brick points,
and one official `aubo_i5_base_link` pose. Its Ground-truth errors were
`1.01 mm` XY, `0.16 mm` Z, `1.02 mm` 3D position, and `0.00119 rad` yaw. The
observation joint error was `0.0218 rad`; all three arm trajectories completed,
the AG95 guarded attachment succeeded, and the Brick rose `0.1366 m`. BUNKER
XY/yaw drift was `5.25e-8 m / 9.73e-9 rad`, no forbidden node was present, and
the bounded wall duration was `26.68 s`.
