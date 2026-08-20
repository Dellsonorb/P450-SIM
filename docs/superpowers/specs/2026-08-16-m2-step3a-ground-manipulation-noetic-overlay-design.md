# M2 Step 3A Ground Manipulation Noetic Overlay Design

## Goal

Prove that the frozen Ground refine-and-pick chain can run under Ubuntu 20.04,
ROS Noetic, MoveIt 1, and Gazebo 11 before it is connected to the aerial M2
mission:

```text
stationary BUNKER + AUBO/AG95/D435
  -> D435 RGB-D -> frozen refine estimator -> frozen quality gate
  -> /brick_pose -> frozen MoveIt pick -> AG95 close -> lift
```

This step is a single static manipulation smoke. It does not start P450, the
M2 bridge, the one-shot relay, Approach generation, navigation, Ground initial
discovery, or the M2 Step 3 end-to-end orchestrator.

## Frozen Authority and Isolation

- `/home/lu/navCarProject_ws/bunker_aubo_ws` at commit
  `72bea5be3a5d7944ee7413ca2bdcdab51baf6400` is the authoritative Ground
  implementation.
- The Ground repository must be clean before build and launch and must remain
  byte-for-byte unchanged afterward.
- The compatibility workspace is generated below the ignored M2 `build/`
  directory. It references an explicit allowlist of frozen Ground packages.
- Noetic/Gazebo 11 launch adaptation, Python 3 adaptation, smoke monitoring,
  runners, and evidence writers live only in `aerial_ground_bridge`.
- The overlay is M2 compatibility infrastructure, not a Ground migration and
  not a new Ground baseline.

The runner fails closed on a Ground commit mismatch, a dirty Ground worktree,
an unexpected package, a selected-source hash mismatch, or any forbidden node
in the runtime graph.

## Chosen Architecture

Step 3A uses a manipulation-only overlay separate from the frozen Step 2
navigation overlay. Its package allowlist contains only:

- `aubo_description`, `bunker_description`, and `dh_ag95_description`;
- `roboticsgroup_gazebo_plugins` for the AG95 mimic joints;
- `bunker_aubo_description` and `bunker_aubo_gazebo`;
- `bunker_aubo_moveit_config`;
- `brick_rgbd_perception`, `brick_visual_pick`, and `brick_pick_demo`.

The M2 launch wrapper starts one Gazebo 11 empty world and spawns the frozen
fixed-base BUNKER/AUBO/AG95/D435 model with RGB-D enabled. It loads the frozen
arm, gripper, and joint-state controllers, frozen MoveIt configuration, frozen
RGB-D extraction and pose estimator, frozen visual-pick quality gate, and
frozen geometry-based pick node.

The existing M2 Python 3 URDF adapter invokes the frozen Melodic sanitizer and
decodes its Python 3 bytes representation. No generated URDF or patched Ground
source is written into the authoritative repository.

## Static Scenario

The smoke uses the previously validated Ground `center_yaw_000` geometry:

- fixed BUNKER pose: world `(0.0, 0.0, 0.0)`, yaw `0.0`;
- Brick pose: world `(0.82, 0.0, 0.0265)`, yaw `0.0`;
- Brick dimensions: `0.240 x 0.115 x 0.053 m`;
- frozen AUBO D435 observation joint target;
- required official refine frame: `aubo_i5_base_link`.

The model is generated with `mobile_base:=false`; no drive plugin, velocity
publisher, odometry controller, costmap, or move_base node participates. The
monitor samples the BUNKER pose before manipulation and after lift and requires
its XY/yaw drift and base twist to remain below explicit thresholds.

## Data and Control Flow

1. Start Gazebo paused and spawn the robot and Brick.
2. Load `joint_state_controller`, `arm_controller`, and `gripper_controller`.
3. Unpause Gazebo and wait for controller action servers, D435 topics, TF, and
   MoveIt readiness.
4. Execute the frozen `move_to_camera_observation.py` trajectory through
   `/arm_controller/follow_joint_trajectory`.
5. Only after the joint target is reached, the frozen visual gate accepts new
   `/brick_pose_estimator/pose_debug` samples.
6. The gate requires the frozen multi-frame stability conditions, then
   publishes exactly one `/brick_pose` in `aubo_i5_base_link`.
7. The frozen pick node uses MoveIt/RRTConnect for pre-grasp, a Cartesian
   descent, the real simulated AG95 trajectory controller, the guarded
   Gazebo-only attachment service, and a Cartesian lift.
8. The smoke ends after both the pick node reports success and Gazebo confirms
   that the Brick rose by at least `0.10 m`.

No manual `/brick_pose` publisher is present. RGB-D refine is the only pose
source in this launch graph.

## Failure and Safety Behaviour

The smoke fails without substitution or continuation when any of these occurs:

- required package, controller, action server, image stream, CameraInfo, TF,
  MoveIt service/action, or Gazebo model is unavailable;
- the observation trajectory fails, times out, or exceeds the frozen joint
  tolerance;
- RGB-D frames are malformed or the refine estimator/gate rejects or times out;
- `/brick_pose` has a wrong frame, non-finite data, invalid quaternion, stale
  timestamp, or is published more than once;
- MoveIt planning/execution, gripper actuation, guarded attachment, or lift
  verification fails;
- BUNKER drift exceeds the static-base tolerance;
- any P450, bridge, relay, Approach, navigation, Ground discovery, or Ground
  mission-orchestrator node is found.

On failure the runner records the terminal stage, stops the launch, and does
not publish a fallback pose or retry with manual manipulation commands.

## Smoke Result and Evidence

The overlay-only monitor records:

- RGB and depth frame counts, encodings, dimensions, frames, and CameraInfo;
- observation completion time and final maximum AUBO joint error;
- refine debug pose, official `/brick_pose`, visual gate state, point count and
  pose error against Gazebo ground truth;
- MoveIt planning and execution milestones;
- AG95 open/close and guarded attachment milestones;
- initial/final Brick pose and physical lift distance;
- initial/final BUNKER pose, drift, and final twist;
- stage timings and total wall duration;
- complete runtime node list and forbidden-node check.

The evidence manifest binds the result and log to the current M2 source commit
and source-tree hash, Ground commit and selected-source hash, exact allowlist,
overlay manifest hash, Ubuntu/ROS/Gazebo/MoveIt versions, launch command, exit
code, and artifact hashes. A Gazebo screenshot is optional evidence and cannot
replace the machine-checked result.

## Acceptance and Step 3 Readiness

Step 3A passes only when one clean run demonstrates all of the following:

- Noetic manipulation overlay builds successfully against Gazebo 11;
- D435 RGB and aligned `32FC1` depth are live;
- frozen refine publishes a quality-gated pose in `aubo_i5_base_link`;
- frozen MoveIt and real simulated controllers execute the full pick;
- AG95 closes, guarded attachment succeeds, and the Brick lifts at least
  `0.10 m`;
- the BUNKER remains stationary;
- no out-of-scope M2/Ground subsystem starts;
- Ground remains exactly at clean commit `72bea5b` after the run.

The conclusion is `STEP 3 READY` only if the smoke and provenance checks pass
without loosening the frozen Ground thresholds. It means the manipulation
runtime is available for a later long M2 Step 3 orchestrator; it does not claim
that the complete aerial-to-ground mission has already been run.

## Testing Strategy

Development follows TDD:

1. failing unit tests for the manipulation allowlist, provenance, static-base
   drift metrics, stage tracking, acceptance, and evidence binding;
2. failing launch-contract tests for exact frozen packages, controllers,
   refine/pick nodes, RGB-D opt-in, and forbidden subsystems;
3. minimal overlay and wrapper implementation;
4. fresh Noetic catkin build with Python 3 and Gazebo 11;
5. one static headless or GUI-capable Gazebo smoke using the validated Brick
   pose, without a scenario matrix;
6. final independent manifest/hash verification and Ground cleanliness check.
