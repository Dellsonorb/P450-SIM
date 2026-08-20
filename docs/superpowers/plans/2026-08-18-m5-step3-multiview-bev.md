# M5 Step 3 Multi-view BEV Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Accumulate conservative M5 XY-column evidence from three settled P450 viewpoints, prove increased observed-free coverage without erasing occupancy, and feed the unchanged M5 Step 2 candidate evaluator through three directed E2E smokes.

**Architecture:** Add an opt-in, pure multi-view lifecycle to the existing mapper and an opt-in final-view hold/audit to the existing Prometheus waypoint mission; both default to their frozen behavior. A new Step 3 wrapper/orchestrator waits for one P450 coarse pose, all three view audits, and a final exact map/status pair before releasing the unchanged Ground downstream. Existing M4 scoring, `AerialEvidenceEvaluator`, Ground algorithms, and M5 column classification remain untouched.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, PX4/Prometheus P450, Python 3, `rospy`, `nav_msgs/OccupancyGrid`, `sensor_msgs/PointCloud2`, YAML, `unittest`, roslaunch, frozen Ground Noetic compatibility overlay.

---

## File map

- `Modules/aerial_traversability/src/aerial_traversability/multiview.py`: pure mission/view gating and evidence audit state.
- `Modules/aerial_traversability/scripts/aerial_traversability_node.py`: opt-in state subscription, reset/gate integration, stale-without-erasure behavior, and status audit fields.
- `Modules/aerial_traversability/config/multiview.yaml`: Step 3-only evidence window and lifecycle parameters.
- `Modules/brick_aerial_perception/src/brick_aerial_perception/viewpoint_mission.py`: backward-compatible final-view hold event and completed-view tracking.
- `Modules/brick_aerial_perception/scripts/aerial_viewpoint_mission.py`: opt-in hold plus latched sequence audit.
- `Modules/task_aware_approach/config/m5_step3_smoke_scenarios.yaml`: exactly three directed physical scenes.
- `Modules/task_aware_approach/launch/m5_step3_*.launch`: one-world source/downstream/trial wrappers; downstream includes the frozen Step 2 launch unchanged.
- `Modules/task_aware_approach/scripts/render_m5_step3_trial_inputs.py`: render three Brick-facing waypoint commands and immutable scene inputs.
- `Modules/task_aware_approach/scripts/m5_step3_trial_orchestrator.py`: wait for the three-view exact-pair contract before the one-shot handoff.
- `Modules/task_aware_approach/scripts/m5_step3_smoke_monitor.py`: per-view grids, occupied identities, and frozen candidate audit capture.
- `Modules/task_aware_approach/scripts/write_m5_step3_manifest.py`, `run_m5_step3_single.bash`, `run_m5_step3_smoke.py`: acceptance and provenance.
- `Modules/aerial_traversability/test/test_multiview.py`, `Modules/brick_aerial_perception/test/test_viewpoint_mission.py`, `Modules/task_aware_approach/test/test_m5_step3_smoke_contract.py`: RED/GREEN coverage.

### Task 1: Repair the drifting historical package-isolation assertion

**Files:**
- Modify: `Modules/aerial_traversability/test/test_package_contract.py`

- [ ] **Step 1: Preserve the already reproduced RED result**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest \
  Modules.aerial_traversability.test.test_package_contract.PackageContractTest.test_package_is_new_and_does_not_edit_frozen_modules
```

Expected: FAIL because `dd73bc27..HEAD` includes the intentionally added Step 2 `task_aware_approach` package.

- [ ] **Step 2: Bind the historical check to the accepted Step 1 evidence commit**

Replace the moving endpoint with the frozen range:

```python
M5_STEP1_PARENT = "dd73bc27"
M5_STEP1_EVIDENCE = "2f16773b"

changed = subprocess.check_output(
    ["git", "diff", "--name-only",
     "{}..{}".format(M5_STEP1_PARENT, M5_STEP1_EVIDENCE)],
    cwd=str(REPOSITORY_ROOT), text=True,
).splitlines()
```

Keep the allowed paths as `Modules/aerial_traversability/` and `docs/superpowers/`; do not widen them to hide later changes.

- [ ] **Step 3: Verify GREEN and commit**

Run the exact test and the complete aerial package tests. Expected: PASS with no functional production change.

```bash
git add Modules/aerial_traversability/test/test_package_contract.py
git commit -m "test(m5): bind Step 1 isolation to frozen evidence"
```

### Task 2: Implement the pure multi-view mapper lifecycle

**Files:**
- Create: `Modules/aerial_traversability/src/aerial_traversability/multiview.py`
- Create: `Modules/aerial_traversability/test/test_multiview.py`

- [ ] **Step 1: Write RED tests for mission reset and sampling-only acceptance**

Define tests that require this public API:

```python
lifecycle = MultiViewEvidenceLifecycle(enabled=True)
event = lifecycle.observe_state("PREFLIGHT")
self.assertTrue(event.reset_required)
self.assertEqual(1, lifecycle.generation)
self.assertEqual((False, "VIEW_NOT_SAMPLING"), lifecycle.acceptance())
lifecycle.observe_state("SAMPLING:north_center")
self.assertEqual((True, "SAMPLING:north_center"), lifecycle.acceptance())
lifecycle.record_accepted_frame()
self.assertEqual({"north_center": 1}, lifecycle.audit()["view_frame_counts"])
```

Add cases for repeated `PREFLIGHT` not double-incrementing, `MOVING` rejecting,
new PREFLIGHT clearing accepted views, task-reset clearing evidence audit, and
disabled mode always accepting with no reset.

- [ ] **Step 2: Run RED**

Run:

```bash
PYTHONPATH=Modules/aerial_traversability/src \
  python3 -m unittest Modules.aerial_traversability.test.test_multiview -v
```

Expected: import failure because `multiview.py` does not exist.

- [ ] **Step 3: Implement the minimum immutable event/state API**

Implement:

```python
@dataclass(frozen=True)
class LifecycleEvent:
    reset_required: bool
    reason: str

class MultiViewEvidenceLifecycle:
    def observe_state(self, state: str) -> LifecycleEvent: ...
    def acceptance(self) -> Tuple[bool, str]: ...
    def record_accepted_frame(self) -> None: ...
    def task_reset(self) -> None: ...
    def audit(self) -> dict: ...
```

Validate nonempty viewpoint IDs, increment generation only on a transition
into `PREFLIGHT`, clear view counts on mission/task reset, and copy all returned
collections.

- [ ] **Step 4: Run GREEN, the grid tests, and commit**

Expected: multi-view and existing grid tests PASS; occupied-over-free tests remain unchanged.

```bash
git add Modules/aerial_traversability/src/aerial_traversability/multiview.py \
        Modules/aerial_traversability/test/test_multiview.py
git commit -m "feat(m5): add multi-view evidence lifecycle"
```

### Task 3: Integrate multi-view lifecycle into the mapper without changing defaults

**Files:**
- Modify: `Modules/aerial_traversability/scripts/aerial_traversability_node.py`
- Create: `Modules/aerial_traversability/config/multiview.yaml`
- Modify: `Modules/aerial_traversability/test/test_mapper_contract.py`

- [ ] **Step 1: Write RED contract tests**

Require `multi_view_mode` default false, `/m1/viewpoint_state` subscription only
when enabled, `VIEW_NOT_SAMPLING` rejection before point-cloud processing,
mission/task reset of grid and plane windows, and status keys
`mission_generation`, `active_viewpoint`, `evidence_viewpoints`,
`view_frame_counts`, and `evidence_window`.

Require the Step 3 overlay to set:

```yaml
multi_view_mode: true
viewpoint_state_topic: /m1/viewpoint_state
evidence_window: 120.0
preserve_unexpired_evidence_on_stale: true
```

Also require that the default frozen `traversability.yaml` retains
`evidence_window: 0.60` and contains no Step 3 opt-in.

- [ ] **Step 2: Run RED**

Expected: FAIL on missing parameters, subscription, audit keys, and overlay.

- [ ] **Step 3: Add the minimum node integration**

Instantiate `MultiViewEvidenceLifecycle`, process `String` state callbacks,
apply resets under the existing `RLock`, gate clouds before TF/point decoding,
and call `record_accepted_frame()` only after a frame is added to the grid.

Change `_unknown_only(now)` to accept an explicit `clear_evidence` argument.
The stale timer passes `not self.preserve_unexpired_evidence_on_stale`; the
preserve option is rejected unless multi-view mode is enabled. Add audit-only
consistency counts derived from `GridResult`:

```python
free_without_ground_evidence = np.count_nonzero(
    (result.values == 0) &
    (result.ground_counts < self.grid.min_ground_points))
occupied_override_cells = np.count_nonzero(
    (result.values == 100) &
    (result.ground_counts >= self.grid.min_ground_points))
```

Do not change `ColumnEvidenceGrid`, thresholds, topic names, map values, or
exact-pair timestamps.

- [ ] **Step 4: Run mapper/multi-view/grid tests and commit**

Expected: all PASS and the non-multi-view code path still clears stale data.

```bash
git add Modules/aerial_traversability/scripts/aerial_traversability_node.py \
        Modules/aerial_traversability/config/multiview.yaml \
        Modules/aerial_traversability/test/test_mapper_contract.py
git commit -m "feat(m5): accumulate gated multi-view column evidence"
```

### Task 4: Hold the final P450 view and publish a sequence audit

**Files:**
- Modify: `Modules/brick_aerial_perception/src/brick_aerial_perception/viewpoint_mission.py`
- Modify: `Modules/brick_aerial_perception/scripts/aerial_viewpoint_mission.py`
- Modify: `Modules/brick_aerial_perception/test/test_viewpoint_mission.py`

- [ ] **Step 1: Write RED behavioral tests**

Add tests showing `finish_sample(now, hold_on_final=True)` returns
`sequence_ready`, leaves the pure mission in `SAMPLING`, and records the final
view exactly once; the default call still returns `mission_complete` and enters
`COMPLETE`. Starting a new mission must clear completed IDs.

- [ ] **Step 2: Run RED**

Expected: TypeError for the new keyword and missing `completed_ids`.

- [ ] **Step 3: Implement pure behavior and node-level opt-in**

Add `hold_after_last_sample` default false. Add a latched
`/m1/viewpoint_sequence_status` publisher containing:

```json
{
  "generation": 1,
  "state": "SAMPLING:north_east",
  "viewpoint_ids": ["north_center", "north_west", "north_east"],
  "completed_viewpoints": ["north_center", "north_west", "north_east"],
  "active_viewpoint": "north_east",
  "ready": true,
  "ros_time": 0.0,
  "wall_time": 0.0
}
```

When ready, continue `Current_Pos_Hover` and do not call `Land`; abort and
health-failure paths remain unchanged. Do not use this status as M1 pose
quality identity.

- [ ] **Step 4: Run M1 tests and commit**

Expected: all existing default mission tests plus new hold tests PASS.

```bash
git add Modules/brick_aerial_perception/src/brick_aerial_perception/viewpoint_mission.py \
        Modules/brick_aerial_perception/scripts/aerial_viewpoint_mission.py \
        Modules/brick_aerial_perception/test/test_viewpoint_mission.py
git commit -m "feat(m5): hold final predefined aerial viewpoint"
```

### Task 5: Build the Step 3 source, renderer, and orchestrator contract

**Files:**
- Create: `Modules/task_aware_approach/config/m5_step3_smoke_scenarios.yaml`
- Create: `Modules/task_aware_approach/launch/p450_m5_step3_existing_gazebo.launch`
- Create: `Modules/task_aware_approach/launch/m5_step3_aerial_source.launch`
- Create: `Modules/task_aware_approach/launch/m5_step3_ground_downstream.launch`
- Create: `Modules/task_aware_approach/launch/m5_step3_trial.launch`
- Create: `Modules/task_aware_approach/scripts/render_m5_step3_trial_inputs.py`
- Create: `Modules/task_aware_approach/scripts/m5_step3_trial_orchestrator.py`
- Create: `Modules/task_aware_approach/test/test_m5_step3_smoke_contract.py`
- Modify: `Modules/task_aware_approach/CMakeLists.txt`

- [ ] **Step 1: Write RED contract tests**

Require exactly `side_obstacle`, `corridor`, and `single_view_shadow`; three
unique viewpoint IDs; yaws geometrically facing the Brick; final hold enabled;
Step 3 mapper overlay loaded after frozen config; no second Gazebo world; the
Ground wrapper to include `m5_step2_ground_downstream.launch` without altered
parameters; and no publication to Ground before `_wait_multiview_ready_pair()`.

Require the orchestrator to match exact map/status stamps, the same mission
generation, all expected view IDs, final active view, task-center tolerance,
one accepted aerial source key, and to fail closed on timeout/mismatch.

- [ ] **Step 2: Run RED**

Expected: missing files.

- [ ] **Step 3: Implement renderer and wrappers**

Render command positions relative to the scenario's Step 2 first view:

```python
offsets = ((0.0, 0.0), (-1.10, -0.20), (1.10, -0.20))
yaw = math.atan2(brick_y - world_y, brick_x - world_x)
```

Convert the world deltas to the existing command frame using the scenario
spawn relation, keep altitude `1.05`, and emit the three IDs in fixed order.
Render the shadow as physical SDF collision/visual geometry outside the
audited padded Ground route.

- [ ] **Step 4: Implement the orchestrator as a Step 2 subclass**

Subscribe to `/m1/viewpoint_sequence_status`; retain exact-pair caches; capture
the first valid map for each view; wait for `ready=true` plus all IDs; require a
new final exact pair carrying the same generation and all view counts; then
call the inherited one-shot handoff exactly once. Keep the inherited landing,
sensor quiescence, Navigation, Refine, Pick, and Lift lifecycle.

- [ ] **Step 5: Run contract tests, XML parsing, and commit**

Expected: tests PASS, every new launch parses, and no frozen M4/evaluator file appears in the diff.

```bash
git add Modules/task_aware_approach
git commit -m "feat(m5): orchestrate three-view aerial evidence handoff"
```

### Task 6: Add dynamic coverage/candidate auditing and strict acceptance

**Files:**
- Create: `Modules/task_aware_approach/scripts/m5_step3_smoke_monitor.py`
- Create: `Modules/task_aware_approach/scripts/write_m5_step3_manifest.py`
- Create: `Modules/task_aware_approach/scripts/run_m5_step3_single.bash`
- Create: `Modules/task_aware_approach/scripts/run_m5_step3_smoke.py`
- Modify: `Modules/task_aware_approach/test/test_m5_step3_smoke_contract.py`
- Modify: `Modules/task_aware_approach/CMakeLists.txt`

- [ ] **Step 1: Write RED acceptance tests**

Require the monitor to store exact map/status pairs per accepted view,
free/occupied/unknown counts, occupied index sets/hashes, and terminal frozen
candidate documents. Require the manifest to reject unless:

```python
completed_viewpoints == expected_viewpoints
final_free_count > first_free_count
first_occupied_indices <= final_occupied_indices
selected["aerial"]["free_count"] > 0
(-0.05 * selected["aerial"]["free_ratio"]) < 0.0
navigation_success and refine_success and grasp_success
brick_lift >= 0.10
```

Also require a `ranking_changed_by_observed_free` audit computed from existing
`base_score` and `final_score`, without recomputing or modifying either score.

- [ ] **Step 2: Run RED**

Expected: missing monitor/manifest/runner tokens and behavior.

- [ ] **Step 3: Implement monitor, manifest, and runners**

The single runner must verify clean commit, exact Ground authority/overlay,
package source hashes, Docker image, Noetic/Gazebo versions, generated
viewpoint hash, launch command, and artifact hashes. The three-case runner has
no `--limit`, `--skip`, retry, or threshold override.

- [ ] **Step 4: Run static tests and commit**

Expected: all Step 3 contract tests PASS and scripts have executable modes.

```bash
git add Modules/task_aware_approach
git update-index --chmod=+x \
  Modules/task_aware_approach/scripts/run_m5_step3_single.bash \
  Modules/task_aware_approach/scripts/run_m5_step3_smoke.py
git commit -m "test(m5): add strict multi-view E2E smoke acceptance"
```

### Task 7: Build and run the directed Gazebo smokes

**Files:**
- Create after runtime: `Modules/task_aware_approach/docs/results/<run-id>/...`

- [ ] **Step 1: Run all local static suites**

Run aerial traversability, M1, task-aware, benchmark, bridge, and launch/XML
checks with `PYTHONDONTWRITEBYTECODE=1`. Expected: all PASS; no M4 weight,
threshold, evaluator, or Ground source diff.

- [ ] **Step 2: Run a clean Noetic build/smoke preflight**

Use the existing Noetic overlay and package source paths from the Step 2
runner. Verify `roslaunch --files` for each new launch and source lookup for
all new executable nodes.

- [ ] **Step 3: Run exactly three directed Gazebo trials**

Run:

```bash
python3 Modules/task_aware_approach/scripts/run_m5_step3_smoke.py \
  --run-dir /home/lu/m5_step3_acceptance_<commit>
```

Expected per case: three settled sampling views, final exact pair, increased
free coverage, preserved first-view occupancy, nonzero selected-path free
evidence, Navigation → Refine → Pick → Lift, and no safety-threshold override.

- [ ] **Step 4: If a trial fails, debug one root cause at a time**

Inspect flight state → map/status exact pair → lifecycle generation → mapper
coverage → candidate audit → Ground stage in that order. Add one failing test
before each minimal fix. Do not tune M4 weights/thresholds or modify scenes to
fit the result.

- [ ] **Step 5: Bind evidence and commit**

Copy the accepted immutable result tree into the package docs, create a report
with the three viewpoint poses, first/final coverage, candidate evidence,
ranking observation, E2E stages, and provenance, then commit.

### Task 8: Final verification and readiness decision

**Files:**
- Modify if needed: `Modules/task_aware_approach/docs/results/<run-id>/M5_STEP3_TEST_REPORT.md`

- [ ] **Step 1: Run verification from the committed tree**

Run `git diff --check`, executable/source lookup, all relevant unit tests,
launch XML parsing, artifact SHA verification, and `git status --short`.

- [ ] **Step 2: Verify the frozen boundary**

Compare M4 scoring/config/evaluator blobs at the final commit with `119926c8`:

```bash
git diff --exit-code 119926c8..HEAD -- \
  Modules/task_aware_approach/config/task_aware_approach.yaml \
  Modules/task_aware_approach/config/m5_task_aware.yaml \
  Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py \
  Modules/task_aware_approach/scripts/task_aware_approach_node.py
```

Expected: no diff.

- [ ] **Step 3: Decide readiness from evidence**

Report `M5 STEP 3 READY` only if all lifecycle, coverage, occupied-preservation,
nonzero-free-path, free-reward, and downstream criteria pass. Report ranking
change independently and objectively. Otherwise report `NOT READY` with the
single evidenced blocker and no expanded matrix.
