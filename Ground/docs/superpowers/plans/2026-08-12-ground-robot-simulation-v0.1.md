# Ground Robot Simulation V0.1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and verify a reproducible ROS Melodic/Gazebo 9 mobile-manipulator simulation that picks a parameterized brick from an externally supplied `/brick_pose` using BUNKER + AUBO i5 + AG95 + D435.

**Architecture:** The host only runs Docker and stores the workspace. A pinned Ubuntu 18.04/ROS Melodic container builds third-party packages separately from four project-owned wrapper packages. The BUNKER remains fixed; MoveIt controls the AUBO and AG95 through real Gazebo `ros_control`; the pick state machine consumes only `geometry_msgs/PoseStamped` and optionally calls a simulation-only link attachment service.

**Tech Stack:** Ubuntu 18.04, ROS Melodic, Gazebo 9, MoveIt 1, catkin, C++14, Python 2-compatible ROS nodes, ros_control, gazebo_ros_control, rostest.

---

### Task 1: Reproducible Melodic environment and upstream baseline

**Files:** `docker/Dockerfile`, `docker/build.sh`, `docker/run.sh`, `upstream.repos`, `README.md`

- [ ] Build `bunker-aubo:melodic`; verify `/etc/os-release`, `rosversion -d`, `gazebo --version`, and MoveIt package presence.
- [ ] Record all upstream commit SHAs and licenses; keep `src/third_party` ignored by the project repository.
- [ ] Use `CATKIN_IGNORE` to select only the minimum reusable upstream packages; run `rosdep check` and `catkin_make` before writing project packages.
- [ ] Commit the reproducible environment and baseline evidence.

### Task 2: BUNKER-only Gazebo baseline

**Files:** `src/bunker_aubo_project/bunker_aubo_gazebo/test/test_bunker_spawn.py`, wrapper launch/world files

- [ ] Write a failing rostest requiring `base_link`, finite model pose, and bounded displacement while uncommanded.
- [ ] Add a wrapper launch around upstream standard BUNKER; do not modify upstream Xacro.
- [ ] Run headless Gazebo until the spawn/stability test passes.
- [ ] Commit BUNKER baseline.

### Task 3: AUBO i5-only MoveIt/Gazebo baseline

**Files:** isolated AUBO launch test plus compatibility wrappers under project packages

- [ ] Write a failing controller contract test requiring a running `FollowJointTrajectory` action and six arm joints.
- [ ] Adapt only wrapper launch/config around upstream AUBO i5 description and controllers.
- [ ] Verify MoveIt RRTConnect plan and execute changes Gazebo joint states.
- [ ] Commit AUBO baseline and exact compatibility notes.

### Task 4: AG95-only control baseline

**Files:** `bunker_aubo_description/urdf/ag95_wrapper.xacro`, gripper controller config and tests

- [ ] Write failing URDF/controller tests for synchronized fingers, limits, transmissions, and open/close endpoints.
- [ ] Wrap the Scout Cobot simulation AG95 model; cross-check dimensions and limits with DH Robotics upstream.
- [ ] Implement a real Gazebo gripper trajectory controller and verify stable open/close cycles.
- [ ] Commit AG95 baseline.

### Task 5: Unified parameterized robot model

**Files:** `bunker_aubo_description/{urdf,config,launch,test}`, `package.xml`, `CMakeLists.txt`

- [ ] Write failing Xacro/URDF tests for a single rooted tree and required BUNKER→mount→AUBO→AG95/D435 frames.
- [ ] Add parameterized arm and Eye-in-Hand camera mounts; keep BUNKER and upper body as separate macros.
- [ ] Add visual-only D435 frames with ROS optical-frame convention; RGB-D plugins must remain optional.
- [ ] Run `xacro`, `check_urdf`, TF checks, and collision sanity checks; commit.

### Task 6: Brick world and simulation attachment

**Files:** `bunker_aubo_gazebo/worlds/brick_world.world`, model/config/launch/plugin tests

- [ ] Write failing tests for parameterized brick dimensions, mass, inertia, friction, gravity, and launch pose.
- [ ] Implement the simple box brick and one-command world launch with robot/controllers/state publisher.
- [ ] Try physical friction grasp for a bounded tuning period; if unstable, implement a project-owned attach/detach Gazebo plugin guarded by closed-gripper, region, and distance checks.
- [ ] Verify attach and detach semantics and explicitly mark the mechanism simulation-only; commit.

### Task 7: Combined MoveIt configuration

**Files:** `bunker_aubo_moveit_config/{config,launch}`, SRDF/controller tests

- [ ] Write failing tests for `manipulator`, `gripper`, end-effector, RRTConnect, kinematics, limits, collision matrix, and non-fake controllers.
- [ ] Create combined SRDF and MoveIt configs with BUNKER collision geometry but no base planning group.
- [ ] Connect MoveIt execution to Gazebo arm/gripper trajectory controllers.
- [ ] Verify RViz-equivalent plan and execute headlessly, then with RViz; commit.

### Task 8: Geometry-based top-down grasp core

**Files:** `brick_pick_demo/include/brick_pick_demo/grasp_geometry.h`, `src/grasp_geometry.cpp`, `test/test_grasp_geometry.cpp`

- [ ] Write failing unit tests for brick yaw, narrow-axis grasp orientation, pre-grasp height, approach, lift, and invalid frames/dimensions.
- [ ] Implement pure geometry functions independent of ROS transport and manual input.
- [ ] Run unit tests and commit.

### Task 9: Pick state machine and manual pose publisher

**Files:** `brick_pick_demo/src/brick_pick_node.cpp`, `scripts/manual_brick_pose_publisher.py`, configs/launch/tests

- [ ] Write failing state-machine tests for every required state and explicit failure transition.
- [ ] Implement `/brick_pose` subscriber, MoveIt pre-grasp RRTConnect execution, Cartesian approach, gripper close, attach/verify, Cartesian lift, and structured logs.
- [ ] Keep publisher separate so V0.2 can replace it without changing the pick node.
- [ ] Add `grasp.yaml`, `brick_pick.launch`, and `full_demo.launch`; commit.

### Task 10: Acceptance, reproducibility, and documentation

**Files:** `README.md`, `TEST_REPORT.md`, `scripts/run_acceptance.sh`, test result artifacts

- [ ] Run a clean container build, `catkin_make`, `check_urdf`, TF/controller/MoveIt tests, and verify Gazebo has no NaN/explosion/severe controller error.
- [ ] Execute five consecutive fresh-world pick trials and require 5/5 brick lift success.
- [ ] Record exact commands, errors/root causes/fixes, versions, TF, parameters, attachment status, known issues, and V0.2 D435 `/brick_pose` handoff.
- [ ] Audit every numbered PROMPT requirement against authoritative evidence; commit final deliverables.
