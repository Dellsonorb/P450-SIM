# M5 Step 2 Aerial Evidence Integration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Integrate exact-paired M5 aerial traversability evidence into the frozen M4 candidate decision, retain Ground safety authority, and verify four fixed Gazebo smoke scenarios.

**Architecture:** Add a ROS-independent `AerialEvidenceEvaluator` beside the frozen M4 feasibility code, then adapt the M4 ROS node to build fail-closed paired snapshots and evaluate each validated Ground plan. Keep the existing four-component M4 base score intact and add a separately reported bounded adjustment. Add an isolated M5 Step 2 launch/test harness; do not modify the M5 mapper or Ground implementation.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, Python 3, `rospy`, `tf`, `nav_msgs/OccupancyGrid`, `nav_msgs/GetPlan`, `unittest`, `rostest`/launch-contract tests.

---

## Task 1: Define exact-pair snapshot and metadata validation

**Files:**

- Create: `Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py`
- Create: `Modules/task_aware_approach/test/test_aerial_evidence.py`
- Modify: `Modules/task_aware_approach/src/task_aware_approach/__init__.py`

**Step 1: Write failing tests**

Add tests covering:

- exact integer-nanosecond key agreement between map stamp and status `source_stamp`;
- required `VALID` state, configured frame, axis-aligned finite origin, dimensions, resolution, data length, and values limited to `-1/0/100`;
- `ray_carving_enabled=false` and `free_semantics=aerially_observed_geometric_free`;
- map-center/status-task-center agreement;
- current ROS measurement/receipt freshness and future-stamp rejection;
- missing, stale, invalid, TF-missing, and Brick/task-center mismatch reason codes.

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
  python3 -m unittest Modules/task_aware_approach/test/test_aerial_evidence.py -v
```

Expected: FAIL because the module does not exist.

**Step 2: Implement the immutable snapshot types and validator**

Implement dataclasses for `AerialGridSnapshot`, `AerialStatus`, and stable `AerialSnapshotError` reasons. Convert the JSON float stamp using `int(round(source_stamp * 1e9))` and compare it to ROS `secs * 1_000_000_000 + nsecs`; never pair by arrival order or tolerance.

The validator API is ROS-independent:

```python
validate_snapshot(
    grid, status_payload, now_ns, received_ns,
    expected_frame, max_age_ns, future_tolerance_ns,
    expected_task_center_xy=None, task_center_tolerance=None,
) -> AerialGridSnapshot
```

**Step 3: Run the focused test**

Expected: PASS.

**Step 4: Commit**

```bash
git add Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py \
        Modules/task_aware_approach/src/task_aware_approach/__init__.py \
        Modules/task_aware_approach/test/test_aerial_evidence.py
git commit -m "feat(m5): validate exact-paired aerial snapshots"
```

## Task 2: Implement conservative full-path padded-footprint evidence

**Files:**

- Modify: `Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py`
- Modify: `Modules/task_aware_approach/test/test_aerial_evidence.py`

**Step 1: Add failing evaluator tests**

Cover:

- path densification includes exact start/end and all interpolation poses;
- a real asymmetric padded footprint is transformed at every path yaw;
- conservative polygon/cell intersection, including edge and corner contact;
- cells are deduplicated over the complete path;
- occupied dominates and produces `AERIAL_OCCUPIED` hard reject;
- free produces bounded reward, unknown/out-of-map bounded penalty, and neither unknown state hard-rejects;
- non-finite path/transform/footprint fails closed.

**Step 2: Implement `AerialEvidenceEvaluator`**

Use the existing M4 path interpolation resolution unchanged. Transform each densified target-frame pose through a validated planar `aerial <- target` transform, sweep the supplied padded BUNKER polygon, and classify every intersected BEV cell. Do not ray carve or infer free cells.

Expose:

```python
evaluate(snapshot, path, padded_footprint, planar_transform,
         linear_step, angular_step, task_center_error,
         transform_stamp_ns) -> AerialEvidence
```

Return counts, ratios, map/source stamps, transform stamp, task-center error, path-pose count, unique-cell count, hard-gate state/reason, and:

```text
aerial_adjustment = clamp(-0.05 * free_ratio + 0.10 * unknown_ratio,
                          -0.05, +0.10)
```

**Step 3: Run focused tests**

Expected: PASS.

**Step 4: Commit**

```bash
git add Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py \
        Modules/task_aware_approach/test/test_aerial_evidence.py
git commit -m "feat(m5): evaluate aerial evidence over full footprint path"
```

## Task 3: Preserve M4 base scoring and add separate adjustment

**Files:**

- Modify: `Modules/task_aware_approach/src/task_aware_approach/feasibility.py`
- Modify: `Modules/task_aware_approach/test/test_feasibility.py`
- Modify: `Modules/task_aware_approach/test/test_candidates.py`

**Step 1: Add failing compatibility tests**

Assert:

- legacy M4 calls produce byte-for-byte equivalent four score components and ordering;
- `base_score` equals the old score;
- `final_score = base_score + aerial_adjustment` only when aerial evidence is required and valid;
- any `AERIAL_OCCUPIED` candidate remains infeasible regardless of reward;
- missing aerial evidence is fail closed only in `m5_task_aware`, while legacy M4 behavior is unchanged.

**Step 2: Extend evidence models minimally**

Append defaulted fields to `CandidateEvidence` so existing constructors remain valid:

- validated complete plan;
- optional aerial evidence.

Expose `base_score`, `aerial_adjustment`, and `final_score` separately. Do not edit the four frozen weights or their formulas.

**Step 3: Run M4 unit tests**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
  python3 -m unittest discover -s Modules/task_aware_approach/test -p 'test_*.py'
```

Expected: all tests PASS and legacy ordering remains unchanged.

**Step 4: Commit**

```bash
git add Modules/task_aware_approach/src/task_aware_approach/feasibility.py \
        Modules/task_aware_approach/test/test_feasibility.py \
        Modules/task_aware_approach/test/test_candidates.py
git commit -m "feat(m5): add auditable aerial score adjustment"
```

## Task 4: Integrate fail-closed aerial evidence into the M4 ROS node

**Files:**

- Modify: `Modules/task_aware_approach/scripts/task_aware_approach_node.py`
- Modify: `Modules/task_aware_approach/config/task_aware_approach.yaml`
- Modify: `Modules/task_aware_approach/launch/m4_ground_downstream.launch`
- Modify: `Modules/task_aware_approach/CMakeLists.txt`
- Modify: `Modules/task_aware_approach/package.xml`
- Modify: `Modules/task_aware_approach/test/test_ros_contract.py`
- Modify: `Modules/task_aware_approach/test/test_downstream_contract.py`
- Modify: `Modules/task_aware_approach/test/test_package_contract.py`

**Step 1: Add failing ROS contract tests**

Require:

- subscriptions to `/m5/aerial_traversability` and `/m5/status` only in `m5_task_aware` mode;
- exact key caches with bounded size and no arrival-order pairing;
- original Brick measurement timestamp for Brick-to-aerial TF/task-center validation;
- exact map measurement timestamp for plan-frame-to-aerial TF;
- no Pose-only fallback on any snapshot/TF failure;
- all Ground gates run before aerial scoring and remain unchanged;
- final snapshot freshness/task consistency and selected-path aerial sweep occur immediately before approach publication;
- mission rejection publishes no approach pose.

**Step 2: Implement cache and TF adapter**

The node shall atomically form a snapshot only after an exact map/status key pair exists. Validate both ROS age and receipt age each time it is used. Use bounded exact-time TF calls and reject with stable reason codes rather than using `Time(0)`.

**Step 3: Integrate per-candidate evaluation**

Store the validated full Ground path, call the independent evaluator after all existing Ground hard gates, and attach the full evidence record. Ground-rejected candidates get `NOT_EVALUATED_GROUND_REJECTED` rather than missing audit fields.

**Step 4: Integrate final revalidation**

Before publishing `/bunker/approach_pose`, acquire the newest valid exact pair, re-check map freshness and Brick task-center consistency, reacquire exact-time TF, and re-sweep the selected stored path. Any failure or occupied hit rejects the mission with no navigation trigger.

**Step 5: Run tests**

Run all `task_aware_approach` unit/contract tests. Expected: PASS.

**Step 6: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "feat(m5): connect aerial evidence to M4 candidate decisions"
```

## Task 5: Add the isolated four-scenario Step 2 smoke harness

**Files:**

- Create: `Modules/task_aware_approach/config/m5_step2_smoke_scenarios.yaml`
- Create: `Modules/task_aware_approach/launch/m5_step2_aerial_source.launch`
- Create: `Modules/task_aware_approach/launch/m5_step2_trial.launch`
- Create: `Modules/task_aware_approach/scripts/m5_step2_trial_orchestrator.py`
- Create: `Modules/task_aware_approach/scripts/m5_step2_smoke_monitor.py`
- Create: `Modules/task_aware_approach/scripts/run_m5_step2_single.bash`
- Create: `Modules/task_aware_approach/scripts/run_m5_step2_smoke.py`
- Create: `Modules/task_aware_approach/scripts/write_m5_step2_manifest.py`
- Create: `Modules/task_aware_approach/test/test_m5_step2_smoke_contract.py`
- Modify: `Modules/task_aware_approach/CMakeLists.txt`
- Modify: `Modules/task_aware_approach/package.xml`

**Step 1: Add failing harness contract tests**

Require exactly the four scenario IDs `clear`, `side_obstacle`, `corridor`, and `fully_blocked`; prohibit limit/skip switches. Require one ROS master and one Gazebo, the P450 MID360 M5 source, M1/bridge provenance, `m5_task_aware` mode, and the frozen Ground overlay hashes.

For positive cases require candidate audits, exactly one selected approach/goal, Navigation → Refine → Pick → Lift, and lift at least `0.10 m`. For `fully_blocked` require `AERIAL_OCCUPIED`, zero approach publications, zero navigation goals, zero refine starts, zero arm trajectory commands, and stable zero BUNKER velocity.

**Step 2: Implement an overlay-only orchestrator adapter**

Reuse the existing frozen M3/M4 orchestration rather than copying Ground algorithms. Keep the P450 M5 source alive until M4 has consumed fresh map evidence, map the MID360 model name in the harness only, and land/stop the P450 after the downstream terminal state. Never inject a manual coarse pose.

**Step 3: Implement audit monitor and manifest**

Record exact M1/bridge source key, map/status stamp pair, all candidate evidence and score components, selected geometry, approach/nav/refine/pick/lift stages, velocities/arm commands in the reject case, commands, image IDs, commits, source-tree hashes, and artifact SHA-256 values.

**Step 4: Run harness tests and shell/XML checks**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
  python3 -m unittest Modules/task_aware_approach/test/test_m5_step2_smoke_contract.py -v
bash -n Modules/task_aware_approach/scripts/run_m5_step2_single.bash
```

Expected: PASS.

**Step 5: Commit**

```bash
git add Modules/task_aware_approach
git commit -m "test(m5): add directed aerial-evidence smoke harness"
```

## Task 6: Build and run static regressions

**Files:**

- Modify only if a genuine compatibility defect is found; do not change frozen weights, thresholds, scenario contracts, M5 mapper, or Ground source.

**Step 1: Run source-tree checks**

```bash
git diff --check
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
  python3 -m unittest discover -s Modules/task_aware_approach/test -p 'test_*.py'
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_traversability/src \
  python3 -m unittest discover -s Modules/aerial_traversability/test -p 'test_*.py'
```

**Step 2: Build in the existing Noetic runtime environment**

Build only the affected overlay packages and verify launch XML, executable bits, ROS package discovery, and imports.

**Step 3: Commit only minimal build fixes**

Use a focused `fix(m5): ...` commit if required.

## Task 7: Run exactly four dynamic Gazebo smoke trials

**Files:**

- Generate: `docs/results/m5_step2/<run_id>/...`

**Step 1: Verify clean provenance and runtime access**

Record branch/HEAD, repository/package hashes, Docker image ID or host Noetic environment, Ground authority commit/hash, overlay commit/hash, launch command, and scenario configuration before launch.

**Step 2: Run the fixed harness**

```bash
python3 Modules/task_aware_approach/scripts/run_m5_step2_smoke.py
```

Run exactly four trials. Do not add a matrix or tune behavior between trials.

**Step 3: Diagnose only genuine blockers**

If a trial fails, use systematic debugging to identify the first causal stage. Apply only a minimal correctness/compatibility fix; rerun the affected directed smoke and then the fixed four once. Do not loosen thresholds, weights, or scene contracts.

**Step 4: Validate acceptance**

- `clear`, `side_obstacle`, `corridor`: aerial evidence is present and downstream reaches Lift ≥ 0.10 m.
- side/corridor audits contain occupied rejection for unsafe candidates and a selected clear alternative.
- `fully_blocked`: explicit safe reject, zero navigation, zero refine, zero arm action.
- stale/invalid/TF/task mismatch contract probes fail closed with stable reasons.

## Task 8: Bind evidence, regress, and freeze Step 2

**Files:**

- Create: `Modules/task_aware_approach/M5_STEP2_TEST_REPORT.md`
- Generate: `docs/results/m5_step2/<run_id>/manifest.json`
- Modify: `Modules/task_aware_approach/README.md`

**Step 1: Run final verification**

Repeat affected M4 and M5 unit/contract suites, `git diff --check`, launch/shell syntax, executable discovery, and the provenance manifest checker. Confirm M5 mapper source tree and Ground authority tree hashes are unchanged.

**Step 2: Write the factual report**

Report evaluator interface, exact pairing/TF/freshness behavior, candidate count/ratios/reasons/scores, four scene selections and E2E stages, safe-reject zero-action proof, artifacts, and any remaining limitations. Do not claim paper-level benefit.

**Step 3: Commit source and evidence**

```bash
git add Modules/task_aware_approach docs/results/m5_step2
git commit -m "test(m5): record aerial evidence dynamic acceptance"
```

**Step 4: Final review**

Review the committed diff against the design, confirm a clean worktree, and report `M5 STEP 2 READY` only when all four fixed dynamic trials and fail-closed probes are evidenced against the final commit/source hash.
