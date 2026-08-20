# M2 Step 3 Complete Aerial-Ground Loop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Compose the frozen P450 perception, M2 bridge/navigation, and Ground refine/pick modules into one fail-closed Gazebo 11 loop that lifts the brick and then lands P450.

**Architecture:** An M2-owned state machine observes and gates existing ROS interfaces; a latched phase wrapper prevents Ground refine from starting before navigation has stopped. A union read-only Ground overlay and one shared-world launch provide the runtime, while pure metric/evidence modules and bounded runners produce auditable single-run and five-scenario results.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, PX4/Prometheus P450, move_base, MoveIt 1, Python 3 `rospy`, catkin, unittest, bash.

---

### Task 1: Freeze contracts and define pure orchestration state

**Files:**
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3_orchestration.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_orchestration.py`

- [ ] Write failing tests for legal stage order, per-stage deadlines, one-time `REFINE_START`, post-stop refine epoch, lift-before-land, and terminal fail-closed behavior.
- [ ] Run the focused test and verify failures are caused by the missing module.
- [ ] Implement the minimum pure state/deadline logic.
- [ ] Re-run focused and full M2 unit tests.
- [ ] Commit the green state-machine core.

### Task 2: Build the complete read-only compatibility overlay and shared launch

**Files:**
- Create: `Modules/aerial_ground_bridge/config/ground_complete_overlay.yaml`
- Create: `Modules/aerial_ground_bridge/worlds/m2_step3_shared.world`
- Create: `Modules/aerial_ground_bridge/launch/frozen_ground_complete_noetic.launch`
- Create: `Modules/aerial_ground_bridge/launch/m2_step3_shared_world.launch`
- Create: `Modules/aerial_ground_bridge/scripts/wait_for_m2_phase_then_exec.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_overlay.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_launch_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

- [ ] Write failing tests for the exact union allowlist, clean `72bea5b` authority, one Gazebo, one robot, dynamic brick, mobile base+laser+RGB-D, frozen node reuse, delayed observation/gate, and absence of Ground source writes.
- [ ] Run focused tests and confirm the expected missing-contract failures.
- [ ] Add the overlay configuration, world, phase prefix, and launch composition with no Ground source edits.
- [ ] Re-run focused tests, XML parsing, overlay preparation/build, and the full unit suite.
- [ ] Commit the green runtime composition.

### Task 3: Implement the fail-closed ROS orchestrator

**Files:**
- Create: `Modules/aerial_ground_bridge/scripts/m2_step3_orchestrator.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_orchestrator_contract.py`
- Modify: `Modules/aerial_ground_bridge/launch/m2_step3_shared_world.launch`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

- [ ] Write failing contract tests for every required input, exact source-key audit, fresh post-stop `/brick_pose`, zero-speed stop window, Ground-action cancellation, P450 abort/repeated land, and forbidden phase transitions.
- [ ] Run the focused test and verify red.
- [ ] Implement the observer/orchestrator using the pure core and existing Step 2/3A metric helpers.
- [ ] Re-run focused and full tests plus Python compilation.
- [ ] Commit the green orchestrator.

### Task 4: Add strict results, provenance, and bounded single-run acceptance

**Files:**
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3_metrics.py`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3_evidence.py`
- Create: `Modules/aerial_ground_bridge/scripts/write_m2_step3_manifest.py`
- Create: `Modules/aerial_ground_bridge/scripts/run_m2_step3_single.bash`
- Create: `Modules/aerial_ground_bridge/test/test_step3_metrics.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_evidence.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_runner_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`

- [ ] Write failing tests that require every stage, >=0.10 m lift, final disarm/stop, post-stop refine stamp, exact provenance, source/artifact hashes, and nonzero exit on any missing condition.
- [ ] Run focused tests and verify red.
- [ ] Implement metrics, manifest validation, and a timeout-bounded clean-tree runner.
- [ ] Re-run focused/full tests and shell syntax checks.
- [ ] Commit source before any runtime evidence is generated.

### Task 5: Run and repair the first complete safe scenario

**Files:**
- Runtime evidence: `Modules/aerial_ground_bridge/docs/results/m2_step3_complete/<run-id>/`
- Modify only M2 overlay/wrapper files if a failure demonstrates a compatibility defect.

- [ ] Build the full Noetic overlay from clean Ground `72bea5b` and record its manifest.
- [ ] Launch the one-world headless scenario under the bounded runner and inspect every stage result.
- [ ] For each failure, reproduce, write a failing regression test, make the smallest M2-only fix, and restart the clean acceptance run.
- [ ] Require E2E success, lift >=0.10 m, P450 disarmed, BUNKER stopped, and exact provenance before proceeding.
- [ ] Run once with Gazebo/RViz enabled and save bounded visual evidence tied to the same scenario/source.
- [ ] Commit the passing single-scenario source/evidence.

### Task 6: Add and execute the five-scenario long matrix

**Files:**
- Create: `Modules/aerial_ground_bridge/config/m2_step3_matrix.yaml`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3_matrix.py`
- Create: `Modules/aerial_ground_bridge/scripts/run_m2_step3_matrix.bash`
- Create: `Modules/aerial_ground_bridge/test/test_step3_matrix.py`
- Create: `Modules/aerial_ground_bridge/test/test_step3_matrix_runner_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`

- [ ] Write failing tests for exactly five safe, distinct brick/viewpoint combinations and strict stage/error aggregation.
- [ ] Run focused tests and verify red.
- [ ] Implement the scenario renderer, sequential bounded runner, summary, failure classification, and worst-case selection.
- [ ] Re-run focused/full tests and commit source before matrix execution.
- [ ] Run all five scenarios without threshold changes; preserve every per-trial log/result/provenance/manifest.
- [ ] Generate and validate the aggregate summary and visual evidence.

### Task 7: Final verification and evidence commit

**Files:**
- Modify: `Modules/aerial_ground_bridge/README.md`
- Create: `Modules/aerial_ground_bridge/docs/M2_STEP3_TEST_REPORT.md`

- [ ] Verify original `feature/m2-aerial-ground-bridge` still points to `96625ac9` and was not merged/pushed.
- [ ] Verify Ground HEAD, clean status, and deterministic source hash match all manifests.
- [ ] Run all M2 unit tests, clean Noetic overlay build, launch/XML/Python/shell checks, and manifest validators from the final source commit.
- [ ] Document actual first-run/matrix rates, stage failures, aerial/refine/navigation errors, lift, timings, terminal states, and evidence paths.
- [ ] Commit final evidence on `feature/m2-step3-complete` without merging or pushing.

