# Rear-goal heading gate final acceptance

- Run: `20260815_160432`
- Branch: `feature/rear-goal-heading-gate`
- Tested commit: `89a7ad772fa0cecb03786405fb301d9edc094eec`
- Tested tree: `3abe6d2d1dea1b3b4de8f0e5d26014f71897a7a2`
- Environment: Ubuntu 18.04.6, ROS Melodic, Gazebo 9.0.0
- Docker image ID: `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`

## Result

`MERGE READY`

- Full Melodic build: PASS.
- Navigation runtime tests: 43/43 PASS, including obstacle insertion while `ALIGNING` and transition to `BLOCKED`.
- Near obstacle: local costmap obstacle cost 100; `BLOCKED`; maximum command after goal/block 0; no footprint overlap or Gazebo collision.
- Safe obstacle: `ALIGNING -> PASS_THROUGH -> SUCCEEDED`; 164 alignment samples; no false block or collision; final XY error 0.0212 m and yaw error 0.00932 rad.
- Navigation matrix: 14/14 PASS; maximum XY error 0.0246 m; maximum yaw error 0.0253 rad; all stopped and all AUBO/AG95/D435 transforms preserved.
- V0.1 full-pick regression: 5/5 PASS.
- V0.2 visual-pick regression: 20/20 PASS; rejection control remained safe and did not execute manipulation.

## Safety behavior

The navigation demo publishes Gazebo laser data to `/scan` and feeds the standard `costmap_2d::ObstacleLayer`. Before every forced-rotation command, the gate samples the full remaining yaw arc at 0.025 rad resolution and checks the padded robot footprint against `/move_base/local_costmap/costmap`. A missing, stale, frame-incompatible, unknown/out-of-bounds, or occupied footprint sample latches `BLOCKED`, publishes zero velocity, and cannot fall through on a timeout. Goal lifecycle events reset the latch as covered by the runtime suite.

The manifest binds commands, source identity, environment, essential artifact hashes, and a hash covering the complete 86-file evidence set.
