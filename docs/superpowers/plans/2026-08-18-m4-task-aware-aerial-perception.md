# M4 Task-Aware Aerial Perception Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a deterministic P450-side task-aware approach advisor that selects only navigation-, collision-, manipulation-, and refine-feasible BUNKER approach poses while preserving the frozen Ground downstream interfaces.

**Architecture:** A pure-Python core generates a radial candidate lattice and performs fail-closed feasibility/ranking from explicit evidence. A thin ROS Noetic adapter obtains matched M1 quality, TF, costmap, and frozen move_base plans; it publishes the existing Ground approach lifecycle plus an auditable M4 status. A default-preserving overlay switch replaces the pose-only node only in the M4 launch.

**Tech Stack:** ROS Noetic, Python 3, `rospy`, `tf`, `actionlib`, `move_base_msgs`, `nav_msgs/GetPlan`, frozen `bunker_navigation` geometry, Gazebo 11, `unittest`/catkin nosetests.

---

### Task 1: Record version closure and package skeleton

**Files:**
- Create: `Modules/task_aware_approach/CMakeLists.txt`
- Create: `Modules/task_aware_approach/package.xml`
- Create: `Modules/task_aware_approach/setup.py`
- Create: `Modules/task_aware_approach/src/task_aware_approach/__init__.py`
- Create: `Modules/task_aware_approach/test/test_package_contract.py`

- [ ] **Step 1: Write a failing package contract test**

The test parses `package.xml`/`CMakeLists.txt` and requires direct runtime
dependencies on `actionlib`, `bunker_navigation`, `geometry_msgs`, `move_base_msgs`,
`nav_msgs`, `rospy`, `std_msgs`, `tf`, and `visualization_msgs`, plus installation
of the ROS node, config, and launch directories.

- [ ] **Step 2: Run the test and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/task_aware_approach/test/test_package_contract.py -v
```

Expected: failure because `Modules/task_aware_approach` does not exist.

- [ ] **Step 3: Add the minimal catkin Python package**

Use `catkin_python_setup()`, `catkin_install_python()` for
`scripts/task_aware_approach_node.py`, and install `config`, `launch`, and
`docs`. Do not add perception, MoveIt, or Gazebo dependencies to the core.

- [ ] **Step 4: Re-run the contract test and verify GREEN**

Expected: one passing package contract test.

- [ ] **Step 5: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "build(m4): add task-aware approach package"
```

### Task 2: Candidate lattice and exact source identity

**Files:**
- Create: `Modules/task_aware_approach/src/task_aware_approach/model.py`
- Create: `Modules/task_aware_approach/test/test_candidates.py`

- [ ] **Step 1: Write failing candidate tests**

Tests must prove that `generate_candidates()`:

```python
candidates = generate_candidates(
    brick_pose=(1.4, 0.1, 0.7),
    current_pose=(0.0, 0.0, 0.0),
    source_key=MeasurementKey(12, 34, 5),
    work_distance=0.67,
    arm_offset=(0.15, 0.0),
    radial_count=8,
)
```

returns finite, unique candidates that face the Brick, preserves the source
key, includes all four brick axes and direct bearing, and rejects invalid
counts/non-finite inputs/invalid keys.

- [ ] **Step 2: Run and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
python3 -m unittest Modules/task_aware_approach/test/test_candidates.py -v
```

Expected: import failure for `task_aware_approach.model`.

- [ ] **Step 3: Implement immutable model types and lattice generation**

Implement `MeasurementKey`, `ApproachCandidate`, `normalize_angle()`, and
`generate_candidates()`. Deduplicate headings within `1e-6`, assign stable IDs
and priorities, and validate every numeric input before geometry.

- [ ] **Step 4: Run and verify GREEN**

Expected: all candidate tests pass.

- [ ] **Step 5: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "feat(m4): generate auditable radial approach candidates"
```

### Task 3: Fail-closed downstream feasibility and scoring

**Files:**
- Create: `Modules/task_aware_approach/src/task_aware_approach/feasibility.py`
- Create: `Modules/task_aware_approach/test/test_feasibility.py`

- [ ] **Step 1: Write failing hard-gate tests**

Create real `CandidateEvidence` values and assert one stable reason for each
missing/failed footprint, plan, target sweep, manipulation, and observability
gate. Assert non-finite metrics raise `InvalidEvidence` and no rejected
candidate can be selected.

- [ ] **Step 2: Run hard-gate tests and verify RED**

Expected: import failure for `task_aware_approach.feasibility`.

- [ ] **Step 3: Implement geometry-derived task metrics**

Implement:

```python
manipulation_metrics(candidate, brick_pose, arm_offset,
                     reach_min, reach_max, lateral_limit,
                     position_uncertainty)
observability_metrics(candidate, brick_pose,
                      x_bounds, lateral_limit,
                      position_uncertainty)
```

Both functions transform Brick XY into the predicted BUNKER/AUBO frame and
require the uncertainty-expanded interval to stay inside the configured
envelope.

- [ ] **Step 4: Implement and test deterministic ranking**

`evaluate_candidate()` applies all hard gates before computing the four
normalized components. `select_candidate()` sorts by score then priority and
returns a structured selection or `NO_TASK_FEASIBLE_CANDIDATE` with every
rejection.

- [ ] **Step 5: Run candidate and feasibility tests**

Expected: all pure-core tests pass without ROS installed in `PYTHONPATH`.

- [ ] **Step 6: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "feat(m4): gate and rank candidates by downstream feasibility"
```

### Task 4: Matched-quality and ROS node adapter

**Files:**
- Create: `Modules/task_aware_approach/scripts/task_aware_approach_node.py`
- Create: `Modules/task_aware_approach/config/task_aware_approach.yaml`
- Create: `Modules/task_aware_approach/test/test_ros_contract.py`

- [ ] **Step 1: Write failing ROS contract tests**

Require exact pose/quality key matching, `odom` input trust, finite spread,
fresh costmap, reuse of `candidate_is_clear()` and
`path_sweep_avoids_target()`, use of `/move_base/make_plan`, and publication of
`/bunker/approach_pose`, `/bunker/approach_status`,
`/m4/task_feasibility`, and `/m4/candidate_markers`. Forbid `/brick_pose`, arm
actions, and manual coarse-pose publishers.

- [ ] **Step 2: Run and verify RED**

Expected: node/config missing contract failures.

- [ ] **Step 3: Implement the bounded node**

The node caches quality by `(secs,nsecs,seq)`, pairs once, waits for costmap,
TF, make-plan, and move_base within explicit timeouts, evaluates every
candidate, publishes the complete JSON audit, and only sends the selected goal.
On zero candidates it publishes `REJECTED/NO_TASK_FEASIBLE_CANDIDATE`; on
navigation timeout it cancels and publishes `NAVIGATION_FAILED/TIMEOUT`.

- [ ] **Step 4: Implement candidate visualization**

Publish green for selected, blue for feasible alternatives, and red for
rejected candidates. Marker text carries candidate ID, score, or first
rejection reason.

- [ ] **Step 5: Run core and ROS contract tests**

Expected: all M4 tests pass.

- [ ] **Step 6: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "feat(m4): add fail-closed ROS task-aware approach advisor"
```

### Task 5: Default-preserving frozen-downstream adapter

**Files:**
- Modify: `Modules/aerial_ground_bridge/launch/frozen_ground_complete_noetic.launch`
- Modify: `Modules/ground_aerial_benchmark/launch/shared_ground_downstream.launch`
- Create: `Modules/task_aware_approach/launch/m4_ground_downstream.launch`
- Create: `Modules/task_aware_approach/test/test_downstream_contract.py`

- [ ] **Step 1: Write failing launch-contract tests**

Assert the frozen overlay has a `start_pose_only_approach` argument defaulting
to `true`; the original node is conditional; all existing launches omit the
argument and therefore remain pose-only. Assert the M4 launch explicitly sets
it to `false`, starts exactly one task-aware node, and retains the existing
Ground orchestrator/refine/pick topic interfaces.

- [ ] **Step 2: Run and verify RED**

Expected: missing argument and M4 launch failures.

- [ ] **Step 3: Add the minimal opt-in switch and M4 launch**

Only guard the P450 compatibility overlay's pose-only node. Do not modify
Ground files or values. Add a shared-launch argument with the default
`pose_only` behavior, and make the M4 launch the sole explicit opt-in.

- [ ] **Step 4: Run M4 and the existing 88 package tests**

Expected: M4 tests pass and the frozen baseline remains 88/88.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_ground_bridge Modules/ground_aerial_benchmark Modules/task_aware_approach
git commit -m "feat(m4): opt into task-aware advisor without changing defaults"
```

### Task 6: Directed smoke harness and fail-closed evidence

**Files:**
- Create: `Modules/task_aware_approach/config/m4_smoke_scenarios.yaml`
- Create: `Modules/task_aware_approach/scripts/run_m4_smoke.py`
- Create: `Modules/task_aware_approach/scripts/m4_smoke_monitor.py`
- Create: `Modules/task_aware_approach/test/test_smoke_contract.py`

- [ ] **Step 1: Write failing smoke-contract tests**

Require exactly four named scenarios, real Gazebo obstacle geometry, no retry,
no matrix expansion option, one scenario with direct blocked/side open, one
high-yaw reachable scenario, and one traversal-barrier safe rejection. Require
the monitor to bind result identity to source key, selected candidate,
navigation/refine/pick states, source hashes, image ID, and full scenario.

- [ ] **Step 2: Run and verify RED**

Expected: smoke files missing.

- [ ] **Step 3: Implement the bounded single-pass harness**

Reuse the existing M3 renderer/world/runtime and M1/M2 source. Select M4 mode,
run each scenario once, and never write into M3.1 or M3.2 result directories.
Positive runs require `ARRIVED`; designated full-chain runs additionally
require fresh refine, successful pick, and Lift `>=0.10 m`. The rejection run
requires no move_base goal, no arm goal, and terminal
`NO_TASK_FEASIBLE_CANDIDATE`.

- [ ] **Step 4: Run contract tests and commit**

```bash
git add Modules/task_aware_approach
git commit -m "test(m4): add four-scenario targeted Gazebo smoke"
```

### Task 7: Build, targeted Gazebo verification, provenance, and review

**Files:**
- Create: `Modules/task_aware_approach/docs/results/m4_task_aware_smoke/...`
- Create: `Modules/task_aware_approach/TEST_REPORT.md`
- Create: `Modules/task_aware_approach/README.md`

- [ ] **Step 1: Build in Ubuntu 20.04/ROS Noetic**

Run a clean package build including `task_aware_approach` and the existing
Noetic overlay packages. Record command, exit code, source SHA, and Docker image
ID.

- [ ] **Step 2: Run all M4 unit/contract tests**

Expected: zero failures.

- [ ] **Step 3: Re-run the frozen P450/M2/M3 unit baseline**

Run the existing `ground_aerial_benchmark` 88-test command. Do not run the M3
paper matrix.

- [ ] **Step 4: Run the four directed Gazebo smokes once**

Confirm alternate selection and the full-chain Lift in positive cases, plus
safe no-goal/no-arm behavior in the barrier case. Capture Gazebo/RViz evidence
for representative positive and rejection cases.

- [ ] **Step 5: Verify Ground immutability and frozen result hashes**

Require Ground authority `72bea5b`, Ground stable baseline `f452de31`, M3.1
matrix/config/result hashes, and M3.2 result-tree hashes to match their frozen
records.

- [ ] **Step 6: Request code review and fix only in-scope findings**

Review for fail-closed behavior, source-key pairing, candidate evidence
completeness, default compatibility, and evidence provenance. Re-run affected
tests after each fix.

- [ ] **Step 7: Final verification and commit**

Run `git diff --check`, full M4 tests, the 88 baseline tests, and validate all
evidence manifests against current HEAD/source hashes before the final commit.
