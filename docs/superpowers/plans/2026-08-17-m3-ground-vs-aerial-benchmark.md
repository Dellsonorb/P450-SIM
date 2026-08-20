# M3 Ground-only vs P450-assisted Benchmark Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and execute a fair 15-pair Gazebo 11 benchmark comparing frozen Ground initial Discovery with frozen P450 M1/M2 coarse perception while sharing the exact same Ground downstream pipeline.

**Architecture:** A new `ground_aerial_benchmark` ROS package validates scenario pairs, prepares a read-only Ground Noetic overlay, coordinates strategy-specific initial perception, and gates one accepted coarse pose into a common frozen Approach/navigation/refine/pick runtime. Pure Python modules aggregate paired metrics and bind every runtime artifact to exact source, scenario, and environment provenance.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, PX4/Prometheus P450, MoveIt 1, move_base, Python 3 `rospy`, catkin, unittest, YAML/JSON, RViz.

---

## File structure

- `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/scenarios.py`: strict 15-scenario schema, geometry, pairing, and tier validation.
- `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/source_gate.py`: fail-closed one-shot initial-source state independent of ROS.
- `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/metrics.py`: per-tier/per-strategy aggregation, paired deltas, failures, and benefit decision.
- `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/evidence.py`: source/scenario/artifact provenance validation.
- `Modules/ground_aerial_benchmark/scripts/noetic_stationary_search_urdf.py`: Noetic-only adapter for frozen V0.4 fixed search URDF.
- `Modules/ground_aerial_benchmark/scripts/m3_trial_orchestrator.py`: ROS process/lifecycle coordinator and trial recorder; it does not implement perception, planning, or grasping.
- `Modules/ground_aerial_benchmark/scripts/render_m3_trial_inputs.py`: deterministic per-trial world/scenario/viewpoint rendering.
- `Modules/ground_aerial_benchmark/scripts/run_m3_single.bash`: bounded clean-source build and one-trial runner.
- `Modules/ground_aerial_benchmark/scripts/run_m3_matrix.py`: sequential `ground` then `aerial` runner for each of 15 scenarios.
- `Modules/ground_aerial_benchmark/scripts/write_m3_manifest.py`: strict per-trial evidence binder.
- `Modules/ground_aerial_benchmark/launch/*.launch`: existing-world Discovery, common Ground downstream, aerial source, and one-trial composition.
- `Modules/ground_aerial_benchmark/config/*.yaml`: exact overlay allowlist, 15 scenarios, and timeouts.
- `Modules/ground_aerial_benchmark/models/*.sdf`: real Medium/Hard collision occluders.
- `Modules/ground_aerial_benchmark/rviz/m3_benchmark.rviz`: shared perception/navigation/refine visualization.
- `Modules/ground_aerial_benchmark/test/test_*.py`: pure and static contract tests.

### Task 1: Scaffold package and strict scenario contract

**Files:**
- Create: `Modules/ground_aerial_benchmark/CMakeLists.txt`
- Create: `Modules/ground_aerial_benchmark/package.xml`
- Create: `Modules/ground_aerial_benchmark/setup.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/__init__.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/scenarios.py`
- Create: `Modules/ground_aerial_benchmark/config/benchmark_matrix.yaml`
- Create: `Modules/ground_aerial_benchmark/test/test_scenarios.py`

- [ ] **Step 1: Write RED tests** requiring exactly 15 unique scenarios, five per tier, finite brick/P450 poses, one fixed Ground pose, valid real occluder dimensions/pose, P450 line-of-sight clearance, and stable canonical scenario hashes.
- [ ] **Step 2: Verify RED** with `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/ground_aerial_benchmark/src python3 -m unittest Modules/ground_aerial_benchmark/test/test_scenarios.py -v`; expected failure is the missing package/module.
- [ ] **Step 3: Implement GREEN** with immutable scenario records and strict YAML parsing.  Populate five Easy, five Medium, and five Hard entries; each contains `brick_pose`, `p450_initial`, `viewpoint_world_pose`, `viewpoint_command_pose`, and either `occluder: null` or explicit SDF geometry.
- [ ] **Step 4: Re-run focused tests** and `python3 -c "import yaml; yaml.safe_load(open('Modules/ground_aerial_benchmark/config/benchmark_matrix.yaml'))"`.
- [ ] **Step 5: Commit** `feat(m3): define paired benchmark scenarios`.

### Task 2: Implement one-shot source gate and paired metrics

**Files:**
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/source_gate.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/metrics.py`
- Create: `Modules/ground_aerial_benchmark/test/test_source_gate.py`
- Create: `Modules/ground_aerial_benchmark/test/test_metrics.py`

- [ ] **Step 1: Write RED source tests** for `WAITING -> ACCEPTED/REJECTED`, exact source strategy, positive measurement stamp/key, finite normalized pose, one publication only, duplicate rejection, and no downstream release after rejection.
- [ ] **Step 2: Run the focused source test** and confirm missing symbols cause failure.
- [ ] **Step 3: Implement minimal source state** returning an explicit publication event only for the first valid selected-source measurement.
- [ ] **Step 4: Write RED metric tests** using a complete synthetic 15x2 payload.  Require per-tier detection/E2E rates, coarse error/time distributions, downstream rates, failure-stage counts, P450 flight metrics, paired deltas, worst cases, and quantitative-benefit classification.
- [ ] **Step 5: Implement minimal aggregation** and reject missing/duplicate strategy pairs, scenario-hash mismatch, unequal downstream-source hashes, or fewer than 30 completed trials.
- [ ] **Step 6: Re-run both focused tests and commit** `feat(m3): add source gate and paired metrics`.

### Task 3: Build the read-only Ground overlay and fixed-search compatibility phase

**Files:**
- Create: `Modules/ground_aerial_benchmark/config/ground_benchmark_overlay.yaml`
- Create: `Modules/ground_aerial_benchmark/scripts/noetic_stationary_search_urdf.py`
- Create: `Modules/ground_aerial_benchmark/launch/ground_discovery_phase.launch`
- Create: `Modules/ground_aerial_benchmark/test/test_ground_overlay.py`
- Create: `Modules/ground_aerial_benchmark/test/test_launch_contracts.py`
- Modify: `Modules/ground_aerial_benchmark/CMakeLists.txt`
- Modify: `Modules/ground_aerial_benchmark/package.xml`

- [ ] **Step 1: Write RED tests** requiring Ground commit `72bea5b`, exact package allowlist including `brick_initial_discovery` and `ground_pick_orchestrator`, no writable Ground paths, the validated M2 Gazebo 11 plugin, nine unchanged search views, MoveIt planning, FollowJointTrajectory execution, and no Gazebo process inside the discovery phase.
- [ ] **Step 2: Verify RED** and confirm failures are missing files/contracts.
- [ ] **Step 3: Implement the Noetic URDF adapter** by decoding the frozen sanitizer output then applying frozen `normalize_ground_odom`; do not alter link/joint/sensor parameters.
- [ ] **Step 4: Implement the existing-world Discovery launch** with the fixed RGB-D model, frozen PID/controller config, MoveIt, frozen RGB-D/coarse nodes, and output remap to `/m3/raw_ground_coarse`.
- [ ] **Step 5: Prepare/build the overlay** with `prepare_ground_noetic_overlay.py --config ... --overlay build/m3_ground_noetic_overlay --bunker-mobile-manipulation-plugin ... --clean-build --build` and require clean Ground provenance.
- [ ] **Step 6: Run focused/full M3 tests, XML parsing, and commit** `feat(m3): run frozen Ground discovery in Noetic overlay`.

### Task 4: Compose the identical downstream and aerial source

**Files:**
- Create: `Modules/ground_aerial_benchmark/launch/shared_ground_downstream.launch`
- Create: `Modules/ground_aerial_benchmark/launch/aerial_source.launch`
- Create: `Modules/ground_aerial_benchmark/config/benchmark_timeouts.yaml`
- Create: `Modules/ground_aerial_benchmark/test/test_shared_runtime_contract.py`

- [ ] **Step 1: Write RED contract tests** that prove both strategies publish only to `/m3/coarse_pose`, the shared launch includes the exact frozen Approach/move_base/rear-heading/refine/MoveIt/AG95 stack, and neither launch contains a manual pose publisher or threshold override.
- [ ] **Step 2: Verify RED**.
- [ ] **Step 3: Implement the shared downstream** by including `frozen_ground_complete_noetic.launch` and the frozen Ground `ground_pick_node.py`, mapping its coarse input to `/m3/coarse_pose` and its Approach output to `/m2/approach_known_brick_pose`.
- [ ] **Step 4: Implement the aerial source** from frozen P450 M1, explicit calibration, M2 bridge, preflight, and one-shot relay remapped to `/m3/raw_aerial_coarse`.
- [ ] **Step 5: Re-run contract tests and commit** `feat(m3): compose shared downstream and aerial source`.

### Task 5: Implement bounded trial orchestration and evidence

**Files:**
- Create: `Modules/ground_aerial_benchmark/scripts/m3_trial_orchestrator.py`
- Create: `Modules/ground_aerial_benchmark/scripts/render_m3_trial_inputs.py`
- Create: `Modules/ground_aerial_benchmark/scripts/run_m3_single.bash`
- Create: `Modules/ground_aerial_benchmark/scripts/write_m3_manifest.py`
- Create: `Modules/ground_aerial_benchmark/launch/m3_trial.launch`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/evidence.py`
- Create: `Modules/ground_aerial_benchmark/test/test_trial_orchestrator_contract.py`
- Create: `Modules/ground_aerial_benchmark/test/test_evidence.py`
- Create: `Modules/ground_aerial_benchmark/test/test_runner_contract.py`

- [ ] **Step 1: Write RED tests** for exact strategy lifecycle, Ground fixed-to-mobile reset before release, aerial relay source-key binding, P450 land-before-release, single coarse publication, fail-closed timeouts, physical lift >=0.10 m, and required metrics.
- [ ] **Step 2: Verify RED**.
- [ ] **Step 3: Implement the ROS orchestrator** as lifecycle/measurement code only.  It starts/stops child launch groups, observes source status, records Gazebo truth/flight path, releases one coarse pose, monitors frozen Ground status, and always cancels/stops children on failure.
- [ ] **Step 4: Write RED evidence tests** requiring exact Git/package trees, clean Ground hash before/after, scenario/input hashes, ROS/Gazebo/MoveIt/PX4 versions, launch command/exit, terminal record, and artifact hashes.
- [ ] **Step 5: Implement deterministic input rendering, bounded runner, and manifest binder**.  A scientifically valid rejection exits zero only when the infrastructure and evidence are complete; crashes/timeouts/provenance violations exit nonzero.
- [ ] **Step 6: Re-run focused/full tests, `py_compile`, `bash -n`, XML parsing, and commit** `feat(m3): automate bounded paired trials`.

### Task 6: Add real occluders and calibrate three representative pairs

**Files:**
- Create: `Modules/ground_aerial_benchmark/models/medium_occluder.sdf`
- Create: `Modules/ground_aerial_benchmark/models/hard_occluder.sdf`
- Create: `Modules/ground_aerial_benchmark/worlds/m3_benchmark.world`
- Create: `Modules/ground_aerial_benchmark/rviz/m3_benchmark.rviz`
- Create runtime evidence below `Modules/ground_aerial_benchmark/docs/results/m3_preflight/`

- [ ] **Step 1: Write RED SDF/static tests** requiring visual+collision geometry, static models, nonzero dimensions, no sensor/result manipulation, and an unchanged obstacle for both paired strategies.
- [ ] **Step 2: Verify RED then implement the models/world/RViz config**.
- [ ] **Step 3: Run one Easy Ground/Aerial pair** and require both initial sources plus shared downstream lift.
- [ ] **Step 4: Run one Medium pair**; verify physical partial Ground occlusion, P450 visibility, ObstacleLayer marking, safe navigation, and refine/pick behavior.
- [ ] **Step 5: Run one Hard pair**; require a real Ground search rejection or materially lower initial success while P450 remains observable, and require no manually generated pose.
- [ ] **Step 6: Diagnose each runtime failure systematically, add a failing regression test, and apply only overlay/benchmark compatibility fixes.  Never adjust frozen quality/safety thresholds.**
- [ ] **Step 7: Commit validated source before full-matrix evidence** `test(m3): validate representative paired scenes`.

### Task 7: Execute and aggregate the 15x2 matrix

**Files:**
- Create: `Modules/ground_aerial_benchmark/scripts/run_m3_matrix.py`
- Create: `Modules/ground_aerial_benchmark/scripts/write_m3_report.py`
- Create: `Modules/ground_aerial_benchmark/test/test_matrix_runner_contract.py`
- Runtime evidence: `Modules/ground_aerial_benchmark/docs/results/m3_matrix/<run-id>/`

- [ ] **Step 1: Write RED runner tests** requiring exactly 15 paired scenarios, fixed `ground -> aerial` order, isolated run directories, no stale result reuse, complete exit/provenance checks, and abort on infrastructure failure.
- [ ] **Step 2: Implement the sequential runner and report writer**, using the pure aggregator and preserving every trial input/log/result/manifest.
- [ ] **Step 3: Run all M3 unit/static tests and commit source** `test(m3): add strict 15-pair matrix runner`.
- [ ] **Step 4: Execute the complete 30-trial matrix** without changing thresholds or scenario tier labels.
- [ ] **Step 5: Validate aggregate rates/errors/times/failures, paired scenario hashes, representative/worst cases, and the quantitative-benefit decision.**

### Task 8: Visual evidence, complete regression, and final commit

**Files:**
- Create: `Modules/ground_aerial_benchmark/scripts/write_visual_manifest.py`
- Create: `Modules/ground_aerial_benchmark/docs/M3_TEST_REPORT.md`
- Create representative images/logs below the final matrix result directory.
- Modify: `Modules/ground_aerial_benchmark/README.md`

- [ ] **Step 1: Capture one representative Easy, Medium, and Hard paired case** in Gazebo/RViz and bind images to exact trial terminal JSON, strategy, scenario hash, commit, and overlay manifest.
- [ ] **Step 2: Run fresh M1 build/tests, all 145 M2 tests, all M3 tests/build, clean Ground overlay build, XML/Python/shell checks, and matrix/visual manifest validators.**
- [ ] **Step 3: Verify Ground remains at clean `72bea5b`, `feature/m2-step3-complete` remains retained, and no remote push occurred.**
- [ ] **Step 4: Document the actual Easy/Medium/Hard comparison table, failure distribution, representative evidence, P450 flight overhead, and benefit conclusion.**
- [ ] **Step 5: Run `git diff --check`, inspect tracked artifacts, commit final evidence, and report the exact final branch/commit without merging or pushing M3.**
