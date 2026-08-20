# M1 P450 Aerial Perception Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and validate the smallest P450 Gazebo RGB-D chain that flies to predefined viewpoints, detects the simulated brick, estimates `(x, y, z, yaw)`, and publishes it in `world`.

**Architecture:** Keep the existing Prometheus P450, PX4 SITL, MAVROS, UAV controller, and D435i Gazebo plugin unchanged. Add one isolated ROS package containing pure geometry, an RGB/depth registration and pose node, a ground-truth-to-TF bridge, a predefined-viewpoint mission node, an M1 world/launch, and a lightweight validation runner. Raw depth is explicitly registered to color because the current Gazebo color/depth intrinsics differ.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, PX4 1.12.3 SITL, Prometheus, Python 3, rospy, OpenCV, NumPy, tf2_ros, message_filters.

---

### Task 1: Create the isolated ROS package and pure perception geometry

**Files:**
- Create: `Modules/brick_aerial_perception/package.xml`
- Create: `Modules/brick_aerial_perception/CMakeLists.txt`
- Create: `Modules/brick_aerial_perception/setup.py`
- Create: `Modules/brick_aerial_perception/src/brick_aerial_perception/__init__.py`
- Create: `Modules/brick_aerial_perception/src/brick_aerial_perception/geometry.py`
- Create: `Modules/brick_aerial_perception/test/test_geometry.py`

- [ ] Write tests for depth-to-color registration, back-projection, finite/depth filtering, PCA yaw modulo pi, and visible-top-to-brick-center compensation.
- [ ] Run `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src python3 -m unittest Modules/brick_aerial_perception/test/test_geometry.py` and confirm missing-module/function failures.
- [ ] Implement only the tested NumPy geometry functions.
- [ ] Re-run the geometry tests and confirm all pass.

### Task 2: Add ROS contracts and world TF bridge

**Files:**
- Create: `Modules/brick_aerial_perception/scripts/world_tf_bridge.py`
- Create: `Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py`
- Create: `Modules/brick_aerial_perception/config/perception.yaml`
- Create: `Modules/brick_aerial_perception/test/test_ros_contract.py`

- [ ] Write static contract tests requiring synchronized color/depth/CameraInfo inputs, aligned-depth output, mask/debug/cloud outputs, `PoseStamped` in `world`, quality gating, and no Ground/BUNKER dependencies.
- [ ] Run the ROS contract test and confirm it fails because the scripts/config do not exist.
- [ ] Implement the ground-truth `world -> uav1/base_link_gt` broadcaster using receive-time stamps, plus the calibrated base-to-optical static transform.
- [ ] Implement approximate RGB/depth synchronization, explicit depth-to-color registration, HSV brick mask, 3D extraction, PCA/OBB yaw, center compensation, multi-frame stability gating, and debug publishers.
- [ ] Re-run the contract and geometry tests.

### Task 3: Add fixed-viewpoint flight state machine

**Files:**
- Create: `Modules/brick_aerial_perception/src/brick_aerial_perception/viewpoint_mission.py`
- Create: `Modules/brick_aerial_perception/scripts/aerial_viewpoint_mission.py`
- Create: `Modules/brick_aerial_perception/config/viewpoints.yaml`
- Create: `Modules/brick_aerial_perception/test/test_viewpoint_mission.py`

- [ ] Write failing tests for the 3-5 predefined viewpoints, arrival/settle gating, timeout abort, and safe landing state transitions.
- [ ] Implement the pure state/arrival logic and verify unit tests.
- [ ] Implement the ROS adapter by reusing Prometheus `UAVSetup`, `UAVCommand`, `UAVState`, and `UAVControlState` interfaces.
- [ ] Require actual arrived-and-stable state before enabling a perception sample window; on failure hover/land and publish an explicit failed state.

### Task 4: Add M1 Gazebo world, launch, and RViz visualization

**Files:**
- Create: `Modules/brick_aerial_perception/worlds/m1_brick.world`
- Create: `Modules/brick_aerial_perception/launch/m1_aerial_perception.launch`
- Create: `Modules/brick_aerial_perception/rviz/m1_aerial_perception.rviz`
- Modify: `Modules/brick_aerial_perception/CMakeLists.txt`

- [ ] Extend the contract test to require one P450 D435i official launch include, one red brick model with GT name, optional GUI/RViz flags, and no Ground launch includes.
- [ ] Run the contract test and confirm the new assertions fail.
- [ ] Add a lightweight Gazebo world with ground plane and one parameterized red brick.
- [ ] Compose official `sitl_p450_d435i.launch`, Prometheus UAV control, TF bridge, viewpoint mission, perception node, and RViz.
- [ ] Re-run unit/contract tests and build the package with `catkin build brick_aerial_perception` or the workspace's catkin build equivalent.

### Task 5: Add lightweight Gazebo validation and evidence

**Files:**
- Create: `Modules/brick_aerial_perception/scripts/validate_m1_matrix.py`
- Create: `Modules/brick_aerial_perception/config/validation_scenarios.yaml`
- Create: `Modules/brick_aerial_perception/test/test_validation_contract.py`
- Create: `Modules/brick_aerial_perception/README.md`
- Create at runtime: `Modules/brick_aerial_perception/docs/results/<run_id>/summary.json`

- [ ] Write failing tests for scenario coverage, GT comparison modulo pi, required topic/frame evidence, rejection accounting, and provenance fields.
- [ ] Implement a small matrix runner that sets only the Gazebo brick pose, waits for a settled UAV viewpoint and fresh gated estimate, and records position/yaw errors.
- [ ] Launch headless first, verify RGB/depth rates, TF connectivity, mask, cloud, pose, and failure state behavior.
- [ ] Run a few viewpoints by a few brick poses, store per-trial and summary results, and require nonzero scenario count with explicit pass thresholds.
- [ ] Launch Gazebo GUI/RViz, capture final visualization evidence, and ensure evidence source hashes match the current worktree.
- [ ] Run all new tests plus the existing 11 sensor-profile and 23 tutorial-demo baseline tests.

### Task 6: Final verification and handoff

**Files:**
- Modify: `Modules/brick_aerial_perception/README.md`

- [ ] Verify `git diff --check`, package dependency completeness, executable bits, and a clean build from the current branch.
- [ ] Verify actual topic names, message encodings, CameraInfo matrices, optical frame TF, world pose output, viewpoint list, and matrix metrics from runtime—not source inspection alone.
- [ ] Document the one-command launch and the exact coarse-pose adapter contract for later P450-to-Ground integration.
- [ ] Commit only M1 files and report visualization, accuracy, limitations, and next interface work.
