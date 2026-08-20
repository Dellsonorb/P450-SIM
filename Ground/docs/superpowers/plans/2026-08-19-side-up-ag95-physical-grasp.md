# Side-up AG95 Physical Grasp Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Preserve the real 0.240 x 0.115 x 0.053 m Brick and real 95.2 mm AG95 opening while enabling a physically checked side-up, 53 mm-span MoveIt grasp and retaining flat-mode fail-closed behavior.

**Architecture:** A single `orientation_mode` (`flat` or `side_up`) derives the top-plane length/width, vertical height, grasp span, spawn center height, perception dimensions, grasp Z, and target OBB. The AUBO path remains MoveIt/FJT-only. Runtime probes proved that removing the upstream SDF loops while effort-coupling all five lightweight helper joints is dynamically invalid in ODE. The opt-in reality-check path therefore uses a reduced two-jaw compatibility linkage: the real master and opposite outer knuckle remain dynamic, the opposite knuckle receives bounded PD effort, and only the four non-actuated parallelogram helper joints are fixed at their real q=0 relative geometry. The original pad collision chains, 0..0.93 master limit and 95.2 mm open gap remain unchanged; no joint is teleported. Attachment remains a simulation-only consequence of verified opening, bilateral pad contact, bounded penetration, and the brick lying between the pads.

**Tech Stack:** ROS Melodic, Gazebo 9/ODE, MoveIt 1, ros_control `FollowJointTrajectory`, C++14, Python 2/3 compatible ROS nodes, xacro, gtest, nosetests, rostest.

---

### Task 1: Define the orientation-derived geometry contract

**Files:**
- Create: `src/bunker_aubo_project/brick_pick_demo/include/brick_pick_demo/brick_geometry.h`
- Create: `src/bunker_aubo_project/brick_pick_demo/src/brick_geometry.cpp`
- Create: `src/bunker_aubo_project/brick_rgbd_perception/src/brick_rgbd_perception/brick_geometry.py`
- Create: `src/bunker_aubo_project/brick_rgbd_perception/test/test_brick_geometry.py`
- Modify: `src/bunker_aubo_project/brick_pick_demo/test/test_gripper_feasibility.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/CMakeLists.txt`

- [x] **Step 1: Write failing C++ and Python tests**

The tests require these exact mappings:

```text
flat    -> top=(0.240, 0.115), vertical=0.053, grasp_span=0.115, center_z=0.0265
side_up -> top=(0.240, 0.053), vertical=0.115, grasp_span=0.053, center_z=0.0575
```

They also require rejection of unknown modes, non-finite dimensions, non-positive dimensions, and any physical dimensions where `length` is not the unique long axis.

- [x] **Step 2: Verify RED**

Run the new gtest/nosetest targets and confirm failure because `orientedBrickGeometry` / `oriented_brick_geometry` do not exist.

- [x] **Step 3: Implement the minimal pure geometry helpers**

Expose nominal physical dimensions separately from:

```cpp
struct OrientedBrickGeometry {
  double top_length;
  double top_width;
  double vertical_height;
  double grasp_span;
  double resting_center_z;
};
```

Do not encode side-up by changing nominal `width` or `height` in configuration.

- [x] **Step 4: Verify GREEN**

Run both test targets; expected result is all new orientation tests passing.

### Task 2: Make the Gazebo Brick and RGB-D estimator orientation-aware

**Files:**
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/urdf/brick.urdf.xacro`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/launch/brick_world.launch`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/test/test_brick_world.py`
- Modify: `src/bunker_aubo_project/brick_rgbd_perception/scripts/brick_pose_estimator.py`
- Modify: `src/bunker_aubo_project/brick_rgbd_perception/config/brick_pose_estimator.yaml`
- Modify: `src/bunker_aubo_project/brick_rgbd_perception/test/test_core.py`
- Modify: `src/bunker_aubo_project/brick_rgbd_perception/CMakeLists.txt`

- [x] **Step 1: Write failing xacro and estimator tests**

Tests expand both modes and assert collision/visual dimensions and inertias use the oriented axes. Side-up synthetic point clouds must recover XY/yaw using a 0.240 x 0.053 top and recover center Z by subtracting 0.115/2 from the observed top surface. Marker scales must use oriented dimensions.

- [x] **Step 2: Verify RED**

Confirm flat expansion still passes and side-up assertions fail against the current fixed 0.240 x 0.115 x 0.053 geometry.

- [x] **Step 3: Implement mode-derived URDF and estimator values**

The xacro retains nominal `length`, `width`, `height` arguments and adds `orientation_mode`. Its effective box axes are `(length,width,height)` for flat and `(length,height,width)` for side-up. The estimator reads nominal dimensions plus mode, calls the pure helper once, and passes only oriented top/vertical dimensions to the existing PCA/OBB algorithm. Mode-specific point-count configuration is explicit and justified by visible top area; geometric quality gates remain unchanged.

- [x] **Step 4: Verify GREEN**

Run xacro/check_urdf and perception tests for both modes.

### Task 3: Derive feasible grasp poses and verify real opening

**Files:**
- Modify: `src/bunker_aubo_project/brick_pick_demo/include/brick_pick_demo/grasp_geometry.h`
- Modify: `src/bunker_aubo_project/brick_pick_demo/src/grasp_geometry.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/include/brick_pick_demo/gripper_feasibility.h`
- Modify: `src/bunker_aubo_project/brick_pick_demo/src/gripper_feasibility.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/src/brick_pick_node.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/config/grasp.yaml`
- Modify: `src/bunker_aubo_project/brick_pick_demo/test/test_grasp_geometry.cpp`
- Modify: `src/bunker_aubo_project/brick_pick_demo/test/test_gripper_feasibility.cpp`

- [x] **Step 1: Add failing flat/side-up pose and opening tests**

Require side-up grasp Z = center Z + 0.115/2 + clearance, required opening = 0.053 + 0.002 = 0.055 m, and flat required opening = 0.115 + 0.002 = 0.117 m. Require a measured open master joint to imply a conservative opening greater than the requirement before pre-grasp planning.

- [x] **Step 2: Verify RED**

Current code must fail because it always uses nominal width and nominal height.

- [x] **Step 3: Implement the minimal grasp changes**

The sequence is fixed:

```text
geometry preflight -> open FJT -> measured joint/opening verification
-> MoveIt pre-grasp -> Cartesian descend -> close FJT/contact stall
-> guarded attachment -> Cartesian lift
```

Use the oriented geometry helper in both feasibility and pose generation. Preserve the 0..0.93 joint limit and 0.0952 m maximum collision gap. Log required span, clearance, estimated open separation, measured master joint, and every state transition.

- [x] **Step 4: Verify GREEN**

Run all brick-pick geometry, feasibility, and trajectory tests.

### Task 4: Replace unstable AG95 loop constraints with bounded effort coupling

**Files:**
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/include/bunker_aubo_gazebo/ag95_effort_coupling.h`
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/src/ag95_effort_coupling.cpp`
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/src/ag95_effort_coupling_plugin.cpp`
- Create: `src/bunker_aubo_project/bunker_aubo_gazebo/test/test_ag95_effort_coupling.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_description/scripts/sanitize_urdf_names.py`
- Modify: `src/bunker_aubo_project/bunker_aubo_description/urdf/bunker_aubo.urdf.xacro`
- Modify: `src/bunker_aubo_project/bunker_aubo_description/test/test_combined_description.py`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/CMakeLists.txt`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/launch/combined_robot.launch`

- [x] **Step 1: Add failing force-law and URDF contract tests**

Require the side-up reality mode to remove the two redundant SDF loop joints and upstream PID mimic plugins, retain all real passive revolute joints and the real master limit, and load one bounded-effort coupling plugin. The pure force law must be finite, oppose position/velocity error, and clamp to the unchanged 50 N-equivalent joint effort.

- [x] **Step 2: Verify RED**

Confirm no effort-coupling symbols/plugin exist and the new expansion contract fails.

- [x] **Step 3: Implement bounded effort coupling**

At each Gazebo update, read the controller-driven master joint and each passive joint and apply only:

```text
effort = clamp(kp*(master_position-passive_position)
               + kd*(master_velocity-passive_velocity), -50, +50)
```

Never call `SetPosition`, `SetJointPosition`, model configuration services, or spawn/respawn during the mission. Keep `lock_ag95_open` as the flat negative-test audit mode and make the two compatibility modes mutually exclusive.

- [x] **Step 4: Verify GREEN and run a controller-only Gazebo probe**

Command open and close trajectories without a brick. Verify finite monotonic master/passive joint histories, unchanged limits, no ODE LCP explosion, and stable AUBO/base poses.

### Task 5: Strengthen contact-qualified attachment

**Files:**
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/include/bunker_aubo_gazebo/attachment_guard.h`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/src/attachment_guard.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/src/guarded_brick_attachment.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_gazebo/test/test_attachment_guard.cpp`
- Modify: `src/bunker_aubo_project/bunker_aubo_description/urdf/bunker_aubo.urdf.xacro`

- [x] **Step 1: Add failing geometry/contact tests**

Require: flat geometry rejection before any other evidence; side-up geometry acceptance only after verified pre-open; at least one contact point per actual finger-pad/brick pair; brick center bracketed by pad centers; opposed contact normals; and finite penetration not exceeding 3 mm.

- [x] **Step 2: Verify RED**

Current bilateral booleans must be insufficient for the new positive test.

- [x] **Step 3: Implement guarded evidence collection**

Derive `required_opening` from nominal dimensions plus orientation mode and clearance. Collect link-qualified contacts, normal directions, counts, pad/brick geometry, joint position, and maximum penetration in the same Gazebo update before creating the fixed joint. Publish a complete audit string. Any missing/non-finite evidence fails closed.

- [x] **Step 4: Verify GREEN**

Run guard tests and runtime negative service probes for flat and missing-contact side-up cases.

### Task 6: Plumb the side-up smoke without navigation or target-policy regression

**Files:**
- Create: `src/bunker_aubo_project/ground_pick_orchestrator/launch/manipulation_side_up_smoke.launch`
- Create: `src/bunker_aubo_project/ground_pick_orchestrator/scripts/manipulation_smoke_monitor.py`
- Create: `src/bunker_aubo_project/ground_pick_orchestrator/test/test_side_up_smoke_contract.py`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/CMakeLists.txt`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/package.xml`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/config/mission.yaml`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/launch/ground_pick_demo.launch`
- Modify: `src/bunker_aubo_project/ground_pick_orchestrator/launch/ground_pick_trial.launch`

- [x] **Step 1: Add a failing launch/source contract test**

Require one fixed-base scene, side-up brick center Z 0.0575 m, no move_base/Approach process, no M4/M5 process, MoveIt/perception/refine/pick enabled, effort-coupled AG95 enabled, and telemetry topics for joint trajectories, contacts, model states, and attachment audit.

- [x] **Step 2: Verify RED**

The dedicated launch and monitor must be absent.

- [x] **Step 3: Implement the directed harness**

The harness waits for the startup hold, anchors the already stationary base through the existing handoff, invokes the existing MoveIt observation/refine/pick chain, and checks lift >=0.10 m and base XY/yaw drift limits. It does not publish a fake refined pose and does not call Gazebo joint/model teleport services.

- [x] **Step 4: Verify target handling without changing M4/M5 algorithms**

Against frozen M5 Step 3 commit `f2d915b5`, prove the mapper may label the 115 mm-high target column occupied while `AerialEvidenceEvaluator` excludes only the mode-derived 0.240 x 0.053 target OBB and leaves Ground target sweep authoritative. If a wrapper parameter is required, add only an orientation-derived target-size override in an isolated compatibility wrapper; do not change mapper, scorer, weights, thresholds, or M4/M5 source algorithms.

### Task 7: Directed dynamic acceptance

**Files:**
- Create evidence under: `docs/results/manipulation_sim_real_reality_check/side_up_<run_id>/`
- Update: `docs/results/manipulation_sim_real_reality_check/REPORT.md`

- [x] **Step 1: Build and run relevant tests serially**

Run Melodic build, all new unit/contract tests, existing reality-check tests, xacro/check_urdf, and `git diff --check`. Do not run the benchmark or parallel Gazebo matrix.

- [x] **Step 2: Run flat negative smoke**

Require exact `PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP`, zero gripper goal, zero attachment, zero lift, and stationary base.

- [x] **Step 3: Run side-up positive Gazebo smoke**

Record Gazebo GUI/screenshots, RGB/depth/mask, refined pose and GT error, MoveIt/FJT goals/results, master/passive gripper histories, pad/brick contact evidence, attachment audit, base pose, brick pose, and terminal status.

- [x] **Step 4: Apply acceptance gates**

Pass only if measured opening exceeds 0.055 m before descent; observation/refine succeed; pre-grasp/approach/lift are MoveIt trajectories; attachment contains complete qualified contact evidence; lift is at least 0.10 m; base drift stays within configured directed-smoke tolerances; and no teleport/respawn interface appears after mission start.

- [x] **Step 5: Report honestly**

Report `Sim-to-Real manipulation READY` only if all physical and runtime gates pass. Otherwise report the exact blocker and retain flat fail-closed behavior.
