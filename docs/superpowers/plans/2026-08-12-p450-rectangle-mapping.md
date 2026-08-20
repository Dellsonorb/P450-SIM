# P450 Rectangle Mapping Demo Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and validate an automated P450 4 m by 4 m rectangle mapping mission with primary Mid360/FAST-LIO outputs, auxiliary D435i OctoMap, safe flight-state handling, and per-run artifacts.

**Architecture:** A testable Python mission core owns route progression and metrics while a thin rospy node adapts Prometheus messages, health topics, rosbag and map-saving processes. Existing Prometheus control remains the only flight-control path. FAST-LIO receives a small Trigger-based PCD snapshot interface.

**Tech Stack:** ROS Noetic, rospy, roscpp, Prometheus messages, MAVROS, PX4 SITL, Gazebo Classic, FAST-LIO, OctoMap, Python unittest, NumPy, C++17/PCL.

---

### Task 1: Pure mission state machine and metrics

**Files:**
- Create: `Modules/tutorial_demo/basic/p450_rectangle_mapping/scripts/rectangle_mission_core.py`
- Create: `Modules/tutorial_demo/test/test_rectangle_mission_core.py`

- [ ] Write failing tests asserting the five ENU route points, two-second continuous dwell, waypoint timeout transition, closure-error calculation, and rigidly aligned RMSE.
- [ ] Run `/usr/bin/python3 -m unittest Modules.tutorial_demo.test.test_rectangle_mission_core -v`; expect import/test failures because the core does not exist.
- [ ] Implement `MissionConfig`, `MissionState`, `RectangleMission`, `build_rectangle_waypoints`, `rigid_align`, and `compute_metrics` without ROS imports.
- [ ] Run the same unittest command; expect all core tests to pass.
- [ ] Commit the state-machine unit as `feat(demo): add rectangle mission state machine`.

### Task 2: ROS mission adapter and result recording

**Files:**
- Create: `Modules/tutorial_demo/basic/p450_rectangle_mapping/scripts/p450_rectangle_mapping.py`
- Create: `Modules/tutorial_demo/basic/p450_rectangle_mapping/launch/p450_rectangle_mapping.launch`
- Create: `Modules/tutorial_demo/test/test_rectangle_mapping_ros_contract.py`
- Modify: `Modules/tutorial_demo/CMakeLists.txt`
- Modify: `Modules/tutorial_demo/package.xml`

- [ ] Write failing static-contract tests for Prometheus command/setup topics, MAVROS/FAST-LIO/Gazebo health inputs, abort service, result parameters, rosbag topic selection, and launch defaults.
- [ ] Run `/usr/bin/python3 -m unittest Modules.tutorial_demo.test.test_rectangle_mapping_ros_contract -v`; expect failures for missing files.
- [ ] Implement the rospy adapter: publish `UAVSetup` and `UAVCommand`, subscribe to state/control/MAVROS/FAST-LIO/ground truth and lightweight sensor heartbeats, expose `~abort`, log events and trajectories, manage rosbag as a child process, save maps, and write metrics.
- [ ] Add `catkin_install_python` entries and precise runtime dependencies for rospy, rosbag, std_srvs, nav_msgs, sensor_msgs, mavros_msgs, prometheus_msgs and octomap_server.
- [ ] Run both tutorial-demo unittest modules; expect all tests to pass.
- [ ] Commit as `feat(demo): add P450 rectangle mapping mission node`.

### Task 3: FAST-LIO PCD snapshot service

**Files:**
- Modify: `Modules/FAST_LIO/src/laserMapping.cpp`
- Modify: `Modules/FAST_LIO/CMakeLists.txt`
- Modify: `Modules/FAST_LIO/package.xml`
- Modify: `Modules/FAST_LIO/launch/mapping_mid360_gazebo.launch`
- Create: `Modules/FAST_LIO/test/test_pcd_save_contract.py`

- [ ] Write a failing contract test requiring a `std_srvs/Trigger` `save_pcd` service, runtime `pcd_save_path`, exception-safe binary PCD writing, and launch arguments for accumulation/path.
- [ ] Run `/usr/bin/python3 -m unittest Modules.FAST_LIO.test.test_pcd_save_contract -v`; expect failure.
- [ ] Add `std_srvs`, implement the service callback against `pcl_wait_save`, and preserve the existing shutdown save behavior.
- [ ] Expose `pcd_save_en` and `pcd_save_path` arguments in `mapping_mid360_gazebo.launch`.
- [ ] Run the contract test and build FAST-LIO with system Python; expect success.
- [ ] Commit as `feat(fast-lio): add runtime PCD snapshot service`.

### Task 4: One-command demo composition and speed limit

**Files:**
- Create: `Modules/tutorial_demo/launch/p450_rectangle_mapping_demo.launch`
- Modify: `Simulator/gazebo_simulator/launch_uav_with_sensor/sitl_p450_sensor_mapping.launch`
- Modify: `Modules/uav_control/launch/uav_control_main_outdoor.launch`
- Extend: `Modules/tutorial_demo/test/test_rectangle_mapping_ros_contract.py`

- [ ] Extend the failing launch-contract test to require composition of sensor mapping, outdoor control and mission launch, plus `0.5` m/s Prometheus/PX4 limits and PCD accumulation.
- [ ] Run the contract test; expect the new assertions to fail.
- [ ] Add mapping passthrough arguments, mission-specific speed override arguments placed after YAML loading, and the one-command launch with GUI/RViz/raw-depth-record toggles.
- [ ] Run all Python contract/regression tests and `roslaunch --files prometheus_demo p450_rectangle_mapping_demo.launch`; expect successful expansion.
- [ ] Commit as `feat(sim): compose one-command rectangle mapping demo`.

### Task 5: Build, runtime acceptance, and sync

**Files:**
- Update only implementation files above if runtime evidence exposes defects.

- [ ] Build `prometheus_demo`, `fast_lio`, and `prometheus_gazebo` with `/usr/bin/python3`; expect zero compile errors.
- [ ] Run all relevant unit and regression tests; expect zero failures.
- [ ] Stop only stale PX4/Gazebo/ROS simulation processes after identifying their command lines, then launch `p450_rectangle_mapping_demo.launch`.
- [ ] Verify MAVROS connection, Mid360/D435i/FAST-LIO rates, automatic arm/takeoff, all five route points, landing and disarm.
- [ ] Verify the timestamped run directory contains YAML/CSV/bag/PCD/two BT files and metrics report mission success.
- [ ] Run `git diff --check` on changed files and review the final diff.
- [ ] Commit runtime corrections, apply the isolated branch patch to `/home/lu/P450/prometheus/Prometheus` without touching unrelated dirty files, rebuild there, and repeat contract tests.
