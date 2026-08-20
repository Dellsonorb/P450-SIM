# Manipulation Sim-to-Real Reality Check Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove mission-runtime AUBO teleport/respawn shortcuts and make AG95 attachment fail closed against its real 95.2 mm opening and actual two-finger contact.

**Architecture:** Keep the navigation-time combined model, then use the existing planar-drive world-anchor handoff to release the stopped manipulator in place. Start the real ros_control trajectory controllers and execute the observation joint target through `FollowJointTrajectory`; never call Gazebo joint/model configuration services after mission start. Add a hardware-opening preflight to the frozen geometry pick and require pre-open history, geometric feasibility, bilateral finger-pad contact, and bounded penetration before the simulation-only fixed attachment can be created.

**Tech Stack:** ROS Melodic/Noetic, Gazebo 9/11, ros_control `FollowJointTrajectory`, MoveIt 1, C++14, Python 2/3-compatible rospy, rostest/gtest.

---

### Task 1: Lock the no-teleport runtime contract

**Files:**
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/test/test_configuration.py`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/scripts/ground_pick_node.py`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/config/mission.yaml`

- [ ] Add a failing source/launch contract asserting the mission worker contains no `SetModelConfiguration`, delete/spawn/respawn call and requires `FollowJointTrajectoryGoal` for observation.
- [ ] Run the focused Python test and confirm it fails against `f452de31`.
- [ ] Replace kinematic preposition/respawn with bounded anchored release, controller startup, five-second observation trajectory, result/error verification, and safe failure.
- [ ] Re-run the focused and complete orchestrator unit suites.

### Task 2: Release the same Gazebo model safely after navigation

**Files:**
- Modify: `src/bunker_aubo_project/bunker_navigation/src/bunker_planar_drive_plugin.cpp`
- Modify: `src/bunker_aubo_project/bunker_navigation/CMakeLists.txt`
- Modify: `src/bunker_aubo_project/bunker_navigation/package.xml`
- Test: `src/bunker_aubo_project/bunker_navigation/test/test_mobile_manipulation_handoff.py`

- [ ] Add a failing contract for `INITIAL_HOLD -> ANCHORED_RELEASED -> ACTIVE_READY`, zero command after release, restored manipulator collisions, and a world-fixed base.
- [ ] Port the already-prototyped Gazebo 11 anchor/release mechanism without changing navigation semantics.
- [ ] Build and run the navigation package tests in Ubuntu 18.04 / ROS Melodic.

### Task 3: Reject physically impossible AG95 grasps before motion

**Files:**
- Create: `src/bunker_aubo_project/brick_pick_demo/include/brick_pick_demo/gripper_feasibility.h`
- Create: `src/bunker_aubo_project/brick_pick_demo/src/gripper_feasibility.cpp`
- Create: `src/bunker_aubo_project/brick_pick_demo/test/test_gripper_feasibility.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/src/brick_pick_node.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/config/grasp.yaml`
- Modify: `src/bunker_aubo_project/brick_pick_demo/CMakeLists.txt`

- [ ] Write failing tests that accept a target below the hardware opening and reject `0.115 m` against `0.0952 m`, including margin/non-finite cases.
- [ ] Implement the pure feasibility helper and call it before opening or moving the robot.
- [ ] Emit the exact terminal marker `PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP` with required/max opening values.
- [ ] Build and run all `brick_pick_demo` unit tests.

### Task 4: Make simulation attachment contact truthful

**Files:**
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/include/bunker_aubo_gazebo/attachment_guard.h`
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/src/attachment_guard.cpp`
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/test/test_attachment_guard.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/src/guarded_brick_attachment.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_description/urdf/bunker_aubo.urdf.xacro`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/CMakeLists.txt`

- [ ] Write failing pure guard tests for missing pre-open, oversize target, one-sided/no contact, excessive penetration, and a valid bilateral contact.
- [ ] Track real open history and query Gazebo ContactManager for Brick contacts on both finger-pad links.
- [ ] Reject before fixed-joint creation unless geometry, close state, bilateral contacts, and penetration all pass; log auditable values/reason.
- [ ] Build and run plugin/unit tests on Gazebo 9 and Gazebo 11.

### Task 5: Directed runtime evidence

**Files:**
- Create: `src/bunker_aubo_project/ground_pick_orchestrator/scripts/manipulation_reality_monitor.py`
- Create: `src/bunker_aubo_project/ground_pick_orchestrator/launch/manipulation_reality_check.launch`
- Create: `docs/results/manipulation_reality_check/<run>/...`

- [ ] Record phase, joint states, arm/gripper goals, model presence, controller states, contacts, attachment status, and brick height.
- [ ] Run one GUI Navigation-stop-to-Observation trial and prove monotonic continuous joint motion over the commanded trajectory with no model disappearance or Gazebo configuration call.
- [ ] Run the current 240 x 115 x 53 mm Brick and prove pre-motion physical rejection, zero attachment requests, zero Lift, and safe stop.
- [ ] Bind logs and metrics to Ground commit/source hash, ROS/Gazebo versions, launch command, and unchanged M4/M5 commits.

### Task 6: Final verification

- [ ] Run the full relevant Melodic build/tests and the focused Noetic/Gazebo 11 check.
- [ ] Run `git diff --check`, confirm M4/M5 worktrees remain clean and unchanged, and inspect the final diff for out-of-scope changes.
- [ ] Report trajectory history, opening calculation, contact/attachment evidence, and the physical feasibility verdict without claiming the 115 mm top-down grasp succeeds.
