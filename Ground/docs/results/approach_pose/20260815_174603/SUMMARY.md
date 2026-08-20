# V0.3 Step 2 automatic Approach Pose acceptance

## Result

- Tested source commit: `dce87307b9bf779a3d69183dbe7060c70cab603a`
- Docker image: `bunker-aubo:melodic` (`sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`)
- Melodic build and navigation tests: 58 tests, 0 errors, 0 failures
- Valid Approach trials: generation 10/10, navigation 10/10
- Unsafe/unreachable control: safe rejection 1/1; no navigation started and zero final velocity
- Existing navigation matrix: 14/14, with AUBO/AG95/D435 TF preserved
- V0.1 regression: full acceptance passed and physical Gazebo pick/lift 5/5
- V0.2 regression: perception/planning/grasp/end-to-end 20/20; rejection control safe

## Approach metrics

- Nominal BUNKER-centre-to-brick distance: 0.97 m
- Final distance error: mean 0.01831 m, maximum 0.02252 m
- Final facing error: mean 0.01176 rad (0.674 deg), maximum 0.02200 rad (1.260 deg)
- Worst distance case: `rear_gate`, 0.02252 m
- Worst facing and slowest case: `side_left`, 1.260 deg, navigation 14.735 s
- Obstacle fallback case: preferred `direct` candidate was rejected as `COLLISION`; `brick_long_positive` arrived with 0.00766 m distance and 0.336 deg facing error
- Rejection case: brick at x=8 m made every candidate `OUTSIDE_COSTMAP`; terminal state `REJECTED:NO_SAFE_CANDIDATE`

## Geometry and safety contract

The generator creates deterministic candidates on the direct brick bearing and the brick long/short axes. Every candidate points the BUNKER at the brick and places the brick 0.82 m ahead of `aubo_i5_base_link`; with the 0.15 m arm-base offset this is a 0.97 m BUNKER-centre distance. The configured arm workspace check is 0.75--0.88 m forward and +/-0.12 m lateral.

Candidates are rejected when their padded BUNKER footprint intersects a lethal/unknown/outside global-costmap cell, when `move_base/make_plan` cannot produce a path, or when their initial bearing lies in the deliberately unsupported 30--100 degree transition band. The remaining candidate is scored by plan length plus yaw change and sent to the existing `move_base` action. The accepted rear-goal heading gate and its collision sweep were not modified.

The node consumes `/known_brick_pose`, publishes `/bunker/approach_pose`, `/bunker/approach_status`, and `/bunker/approach_markers`, and sends only a navigation goal. It does not publish `/brick_pose` or trigger perception/manipulation.

## Visual verification

The Gazebo 9 server spawned the complete BUNKER+AUBO+AG95+D435 model and brick, generated a direct candidate for brick `(2.0, 0.6, 45 deg)`, and reached `ARRIVED`. RViz displayed the robot, costmaps, global/local paths, known brick and candidate/selected direction markers. The retained RViz image is `visual/rviz.png`.

The host has Gazebo 11, whose client transport is incompatible with the Gazebo 9 server. Therefore the retained GUI evidence is RViz, while Gazebo physics is evidenced by per-trial model-state, TF, action-state and final-velocity records.

## Commands

```bash
# Interactive demo in the Melodic container environment
roslaunch bunker_navigation approach_pose_demo.launch gui:=true rviz:=true

# One known brick input (example)
rostopic pub -1 /known_brick_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.6, z: 0.0265}, orientation: {z: 0.382683, w: 0.92388}}}"

# Repeatable matrix
rosrun bunker_navigation run_approach_matrix.py --output-dir /absolute/output/path
```

## Current limitation

Obstacle safety is only as complete as the 2D laser-fed global costmap. An obstacle that is physically present but not observable by the configured laser cannot be rejected from costmap data alone. This step intentionally does not add perception-driven map fusion or trigger a grasp after arrival.
