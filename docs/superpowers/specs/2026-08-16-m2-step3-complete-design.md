# M2 Step 3 Complete Aerial-Ground Loop Design

## Scope

Build one M2-owned orchestration layer around the already validated M1, M2 Step 1/2, and Ground Step 3A modules. The authoritative Ground repository remains exactly at `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`; only copied Noetic/Gazebo 11 overlay artifacts and M2 wrappers may change. The existing `feature/m2-aerial-ground-bridge` branch remains at `96625ac9f7417461bba6ccb3a5449b87ea677532` and is neither merged nor pushed.

No fusion, RL, LiDAR, new perception, Ground threshold changes, or algorithm rewrites are in scope.

## Runtime architecture

One ROS master and one Gazebo 11 world contain a P450, a mobile BUNKER+AUBO+AG95+D435, and one dynamic brick. A union compatibility overlay copies only the package allowlists already validated separately by Step 2 navigation and Step 3A manipulation. It never writes into the Ground repository.

The runtime is composed as follows:

1. The existing M2 preflight gate validates initial geometry and P450 D435 visibility, arms the one-shot relay, observes `ARMED`, and only then starts the frozen M1 viewpoint mission.
2. The M1 mission uses one configured fixed viewpoint and a deliberately long sampling window. Frozen M1 RGB-D perception publishes the only initial brick pose in `world`.
3. The frozen M2 bridge and one-shot relay preserve the exact source key and measurement timestamp, transform through the explicit `world -> map -> odom` calibration, and publish one coarse pose to the frozen Approach node. Later measurements remain `DUPLICATE_IGNORED`.
4. Frozen Approach, move_base, and rear-heading safety gate move BUNKER. The M2 orchestrator accepts navigation only after `ARRIVED` and a continuous fresh zero-command/zero-odometry window.
5. The orchestrator publishes a latched `REFINE_START` phase. M2 launch-prefix wrappers then exec the frozen observation trajectory and frozen brick pose gate. Perception and MoveIt may already be alive, but no formal `/brick_pose` can be published before this phase.
6. The frozen gate accepts only post-observation D435 estimates and publishes `/brick_pose`; the frozen pick node plans, grips, and lifts.
7. After Gazebo proves brick lift is at least 0.10 m, the orchestrator stops the long M1 sampling lifecycle, commands P450 landing until disarmed, verifies BUNKER remains stopped, and emits `SUCCESS`.

The Ground aerial coarse pose is never connected to `/brick_pose`. The only `/brick_pose` publisher is the post-navigation frozen Ground gate.

## State machine and fail-safe

The audited states are `WAIT_RUNTIME`, `AERIAL_ACQUIRE`, `NAVIGATING`, `STABLE_STOP`, `REFINE_START`, `REFINING`, `PICKING`, `LIFT_VERIFIED`, `LANDING`, `SUCCESS`, and `FAILED:<stage>:<reason>`.

Each active stage has its own monotonic wall-time deadline. ROS time remains authoritative for measurement timestamps and TF lookup. On any failure, the orchestrator cancels navigation and arm/gripper goals, continuously publishes zero BUNKER velocity for the bounded shutdown window, stops M1 sampling, and commands P450 landing if it is armed. No later phase is published after a failure.

P450 and BUNKER command channels are disjoint: P450 uses `/uav1/prometheus/*`; navigation uses `/move_base` and `/cmd_vel`. Only the orchestrator owns the transition from navigation to Ground refine and from lift to landing.

## Evidence and acceptance

The first acceptance run uses the validated front-clear geometry with a dynamic brick at `(3.0, 0.0, 0.0265, 0)`. It must record:

- exact-key M1 pose, quality, bridge output, measurement-time TF, and one-shot counts;
- Approach pose, final BUNKER pose, navigation XY/yaw error, and stable-stop samples;
- Ground refine pose and its error against the post-navigation Gazebo brick truth;
- `/brick_pose` timestamp later than stable stop and no direct coarse-to-pick route;
- MoveIt/gripper stages, initial/final brick pose, lift distance, and terminal velocities;
- P450 takeoff/viewpoint/landing states and final disarmed state;
- stage timings and failure reason.

Only if that run passes will a five-scenario matrix execute. Each scenario varies brick position/yaw and fixed P450 viewpoint while preserving preflight clearance and camera visibility. Matrix acceptance reports stage rates, error distributions, failures, worst case, and end-to-end success without loosening frozen thresholds.

Every result is bound to the M2 Git commit/tree, exact clean Ground commit and source hash, overlay manifest, scenario file, launch command, Ubuntu/ROS/Gazebo/MoveIt versions, runtime log, result, and screenshots by SHA-256. Final evidence is generated from a committed source tree and committed separately.

