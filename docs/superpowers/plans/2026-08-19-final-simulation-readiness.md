# Final Simulation Readiness Implementation Plan

Execution status (2026-08-20): implemented by TDD and dynamically accepted at
runtime commit `4f37564f6833e707bcbb1fb0c5999ce8d8c413fe`. The clear and
persistent-occlusion runs completed physical lifts; the no-safe run rejected
before downstream motion. The final documentation/test-only freeze commit does
not alter the accepted runtime.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the ambiguous M1 all-red mask, enforce a physically reproducible side-up Brick stability protocol, and produce one provenance-bound continuous Gazebo E2E lift without changing frozen M4/M5/Ground algorithms.

**Architecture:** Add a pure RGB `MaskFrontend` boundary ahead of the unchanged M1 depth/pointcloud/pose backend. Add a passive four-stop fixture and a read-only model-state stability gate ahead of P450 sampling. Extend only the baseline adapter/runner to bind those contracts and retain the existing frozen downstream.

**Tech Stack:** ROS Noetic, Python 3, OpenCV, NumPy, Gazebo 11 SDF, rospy, catkin, unittest, existing Prometheus/PX4 and Ground Noetic compatibility overlay.

---

## File structure

- Create `Modules/brick_aerial_perception/src/brick_aerial_perception/mask_frontend.py`: pure RGB-to-mask frontend and candidate audit.
- Create `Modules/brick_aerial_perception/test/test_mask_frontend.py`: synthetic discrimination and fail-closed tests.
- Modify `Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py`: select frontend and pass only its mask into the unchanged backend.
- Modify `Modules/brick_aerial_perception/config/perception.yaml`: final frontend parameters.
- Modify `Modules/brick_aerial_perception/test/test_ros_contract.py`: preserve topics/key and require frontend audit.
- Create `Modules/system_baseline_freeze/setup.py` and `src/system_baseline_freeze/{__init__.py,stability.py}`: pure stability state machine.
- Create `Modules/system_baseline_freeze/scripts/brick_stability_gate_node.py`: read-only Gazebo monitor and abort client.
- Create `Modules/system_baseline_freeze/test/test_brick_stability.py`: continuous-window and terminal-failure tests.
- Create `Modules/system_baseline_freeze/models/side_up_fixture/model.sdf`: passive four-stop placement jig.
- Modify `Modules/system_baseline_freeze/launch/baseline_trial.launch`: spawn jig and start stability gate.
- Modify `Modules/system_baseline_freeze/scripts/baseline_trial_orchestrator.py`: wait for READY, enforce until one-shot coarse release, retain audit.
- Modify `Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash`: bind frontend/fixture/stability provenance and acceptance.
- Modify `Modules/system_baseline_freeze/CMakeLists.txt`, `package.xml`, and baseline tests: install/runtime contracts.
- Create `Modules/system_baseline_freeze/docs/FINAL_SIMULATION_READINESS.md` and a timestamped result manifest after dynamic acceptance.

### Task 1: RGB mask frontend pure logic

**Files:**
- Create: `Modules/brick_aerial_perception/test/test_mask_frontend.py`
- Create: `Modules/brick_aerial_perception/src/brick_aerial_perception/mask_frontend.py`

- [x] **Step 1: Write failing tests for discrimination and fail-closed behavior**

Create synthetic RGB frames containing a long rectangular Brick candidate plus
larger/irregular red robot components. Assert the requested API:

```python
frontend = RGBShapeComponentFrontend(config)
result = frontend.segment(rgb)
self.assertEqual("VALID", result.state)
self.assertEqual(1, len(result.accepted_candidates))
self.assertGreater(np.count_nonzero(result.mask[brick_slice]), 0)
self.assertEqual(0, np.count_nonzero(result.mask[robot_slice]))
```

Add separate tests for no candidate, boundary-touching candidate, two
equivalent candidates (`AMBIGUOUS_CANDIDATES`), mono8 output and legacy
`HSVAllFrontend` behavior.

- [x] **Step 2: Run the new tests and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src \
python3 -m unittest Modules/brick_aerial_perception/test/test_mask_frontend.py -v
```

Expected: import failure because `mask_frontend` does not exist.

- [x] **Step 3: Implement minimal deterministic frontend**

Define immutable result/audit values and these public constructors:

```python
class RGBShapeComponentFrontend:
    def __init__(self, config): ...
    def segment(self, rgb): ...

class HSVAllFrontend:
    def __init__(self, config): ...
    def segment(self, rgb): ...

def make_mask_frontend(mode, config): ...
```

Use OpenCV HSV thresholding only for proposals. Apply morphology, connected
contours, boundary rejection, rotated rectangle, `long/short` aspect ratio,
rectangularity and area limits. Rank accepted candidates by deterministic
distance from configured target aspect plus rectangularity; require a minimum
score and top-two ambiguity margin. Return only the selected filled contour.

- [x] **Step 4: Run tests and verify GREEN**

Run the Step 2 command. Expected: all new tests pass.

- [x] **Step 5: Commit**

```bash
git add Modules/brick_aerial_perception/src/brick_aerial_perception/mask_frontend.py \
  Modules/brick_aerial_perception/test/test_mask_frontend.py
git commit -m "feat(m1): add interchangeable RGB brick mask frontend"
```

### Task 2: Integrate frontend without changing the RGB-D backend

**Files:**
- Modify: `Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py`
- Modify: `Modules/brick_aerial_perception/config/perception.yaml`
- Modify: `Modules/brick_aerial_perception/test/test_ros_contract.py`

- [x] **Step 1: Write failing ROS contract tests**

Require `mask_frontend: rgb_shape_component` in YAML; require the node to call
`make_mask_frontend`, publish candidate audit in quality JSON, and retain the
same aligned depth/mask/cloud/pose topics and exact `(secs,nsecs,seq)` identity.
Assert no M4/M5 import appears in M1.

- [x] **Step 2: Run targeted tests and verify RED**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src \
python3 -m unittest Modules/brick_aerial_perception/test/test_ros_contract.py -v
```

Expected: missing frontend configuration/factory assertions fail.

- [x] **Step 3: Wire the frontend into the node**

Instantiate from ROS params, replace `_segment_red(rgb)` with
`mask_result = self.mask_frontend.segment(rgb)`, and pass
`mask_result.mask` unchanged to `backproject_mask`. On frontend rejection,
clear the pose stability buffer, publish the debug outputs with the returned
mask, and publish the frontend reason. Add to every relevant status:

```python
"mask_frontend": self.mask_frontend_name,
"frontend": mask_result.audit,
```

Do not change depth registration, TF, PCA/OBB, pose publication or timestamps.

- [x] **Step 4: Verify targeted and complete M1 tests**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src \
python3 -m unittest discover -s Modules/brick_aerial_perception/test -p 'test_*.py'
```

Expected: all M1 tests pass.

- [x] **Step 5: Commit**

```bash
git add Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py \
  Modules/brick_aerial_perception/config/perception.yaml \
  Modules/brick_aerial_perception/test/test_ros_contract.py
git commit -m "fix(m1): isolate brick-shaped RGB component"
```

### Task 3: Side-up stability state machine

**Files:**
- Create: `Modules/system_baseline_freeze/setup.py`
- Create: `Modules/system_baseline_freeze/src/system_baseline_freeze/__init__.py`
- Create: `Modules/system_baseline_freeze/src/system_baseline_freeze/stability.py`
- Create: `Modules/system_baseline_freeze/test/test_brick_stability.py`
- Modify: `Modules/system_baseline_freeze/CMakeLists.txt`

- [x] **Step 1: Write failing state-machine tests**

Define tests around a wished-for API:

```python
gate = BrickStabilityGate(config)
self.assertEqual("WAITING", gate.observe(stable_state, 0.0).state)
self.assertEqual("READY", gate.observe(stable_state, 2.1).state)
self.assertEqual("FAILED", gate.observe(tipped_state, 2.2).state)
self.assertEqual("FAILED", gate.observe(stable_state, 3.0).state)
```

Cover continuous settle reset, height error, XY slide, excessive twist, stale
updates, missing model and the `COMPLETE` latch after coarse handoff.

- [x] **Step 2: Run tests and verify RED**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/system_baseline_freeze/src \
python3 -m unittest Modules/system_baseline_freeze/test/test_brick_stability.py -v
```

Expected: import failure because the stability module does not exist.

- [x] **Step 3: Implement the minimal pure gate**

Add finite-value validation and a state machine with states `WAITING`, `READY`,
`FAILED`, `COMPLETE`. `READY` requires all limits continuously for
`settle_duration`; any violation after READY latches `FAILED`; `complete()`
latches `COMPLETE`. Return a serializable audit with measured deviations and a
single explicit reason.

- [x] **Step 4: Run tests and verify GREEN**

Run the Step 2 command. Expected: all stability tests pass.

- [x] **Step 5: Commit**

```bash
git add Modules/system_baseline_freeze/setup.py \
  Modules/system_baseline_freeze/src Modules/system_baseline_freeze/test/test_brick_stability.py \
  Modules/system_baseline_freeze/CMakeLists.txt
git commit -m "feat(baseline): add side-up stability protocol"
```

### Task 4: Passive fixture and read-only ROS gate

**Files:**
- Create: `Modules/system_baseline_freeze/models/side_up_fixture/model.sdf`
- Create: `Modules/system_baseline_freeze/scripts/brick_stability_gate_node.py`
- Modify: `Modules/system_baseline_freeze/launch/baseline_trial.launch`
- Modify: `Modules/system_baseline_freeze/CMakeLists.txt`
- Modify: `Modules/system_baseline_freeze/package.xml`
- Modify: `Modules/system_baseline_freeze/test/test_baseline_contract.py`

- [x] **Step 1: Write failing fixture/node contract tests**

Parse the SDF and assert four collision stops, a central grasp corridor wider
than 53 mm, stop height bounded by the configured low fixture height, and
`static=true`. Assert the node subscribes `ModelStates`, publishes a latched
status, may call only the existing abort service, and contains none of
`SetModelState`, `SetModelConfiguration`, spawn/delete or joint-writing APIs.

- [x] **Step 2: Run baseline tests and verify RED**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/system_baseline_freeze/src \
python3 -m unittest discover -s Modules/system_baseline_freeze/test -p 'test_*.py'
```

Expected: missing fixture/node assertions fail.

- [x] **Step 3: Add physical fixture and ROS gate**

Create a static SDF fixture with four low gray collision/visual stops. Spawn it
at the same `(x,y,yaw)` as the dynamic Brick. The node converts quaternion to
roll/pitch/yaw, feeds the pure gate using ROS time, publishes full status JSON,
subscribes the one-shot coarse topic to call `complete()`, and calls the
existing P450 abort Trigger only on a terminal failure after READY.

- [x] **Step 4: Verify tests and launch XML**

Run the Step 2 command plus:

```bash
python3 -c "import xml.etree.ElementTree as E; E.parse('Modules/system_baseline_freeze/launch/baseline_trial.launch')"
```

Expected: pass.

- [x] **Step 5: Commit**

```bash
git add Modules/system_baseline_freeze/models \
  Modules/system_baseline_freeze/scripts/brick_stability_gate_node.py \
  Modules/system_baseline_freeze/launch/baseline_trial.launch \
  Modules/system_baseline_freeze/CMakeLists.txt Modules/system_baseline_freeze/package.xml \
  Modules/system_baseline_freeze/test/test_baseline_contract.py
git commit -m "feat(baseline): enforce physical side-up placement"
```

### Task 5: Orchestrator safety and provenance binding

**Files:**
- Modify: `Modules/system_baseline_freeze/scripts/baseline_trial_orchestrator.py`
- Modify: `Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash`
- Modify: `Modules/system_baseline_freeze/test/test_baseline_contract.py`

- [x] **Step 1: Write failing integration-contract tests**

Require the orchestrator to wait for stability `READY` before source launch,
fail immediately on terminal instability while enforced, require `READY` again
at `_publish_coarse_once`, and include exact accepted frontend/stability audits
and fixture model state in its result. Require runner provenance to hash the
frontend source/config, fixture SDF and stability source, and acceptance to
assert `rgb_shape_component`, stability completion, one-shot coarse, guarded
contact and physical lift. Retain frozen-path `git diff --quiet` checks.

- [x] **Step 2: Run baseline tests and verify RED**

Run the Task 4 Step 2 command. Expected: new orchestration/provenance assertions
fail.

- [x] **Step 3: Implement minimal adapter changes**

Subscribe to `/baseline/brick_stability/status`; wait for READY before calling
the inherited aerial source; while enforced, make `_wait` reject terminal
failure; make `_publish_coarse_once` recheck READY before delegating. Preserve
the exact valid quality payload paired to the forwarded pose. Extend result and
provenance documents without changing inherited M5/M4/Ground decisions.

- [x] **Step 4: Verify targeted tests and static scripts**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/system_baseline_freeze/src \
python3 -m unittest discover -s Modules/system_baseline_freeze/test -p 'test_*.py'
python3 -m py_compile Modules/system_baseline_freeze/scripts/*.py
bash -n Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash
git diff --check
```

Expected: pass.

- [x] **Step 5: Commit**

```bash
git add Modules/system_baseline_freeze/scripts Modules/system_baseline_freeze/test
git commit -m "feat(baseline): bind stable RGB source to E2E acceptance"
```

### Task 6: Offline regression and clean runtime commit

**Files:** no intended production changes.

- [x] **Step 1: Run all affected offline suites**

Run M1, M2, M4, M5 and baseline unittest discovery with their source paths.
Expected: zero failures.

- [x] **Step 2: Build the M1 and baseline packages with Noetic Python**

Configure isolated package build directories with
`-DPYTHON_EXECUTABLE:FILEPATH=/usr/bin/python3`; build and confirm exit zero.

- [x] **Step 3: Verify frozen boundaries**

Run the existing M4 frozen-path diff check, confirm both Ground trees are clean
and at pinned commits, scan baseline runtime sources for forbidden Gazebo/joint
state-writing APIs, and run `git diff --check`.

- [x] **Step 4: Commit any test-only corrections, then require clean HEAD**

The dynamic runner must start only when `git status --porcelain` is empty.

### Task 7: Directed Gazebo diagnostics and one continuous E2E acceptance

**Files:**
- Create after evidence exists: `Modules/system_baseline_freeze/docs/FINAL_SIMULATION_READINESS.md`
- Create after evidence exists: `Modules/system_baseline_freeze/docs/results/<timestamp>/manifest.json`

- [x] **Step 1: Run one frontend/stability diagnostic in the real scene**

Run the clear scenario with the existing runner and a new unique run directory.
Inspect M1 frontend candidate audit and Brick stability history. The accepted
mask must select the Brick component and exclude red robot components; Brick
must remain within side-up pose/velocity bounds through coarse release.

- [x] **Step 2: Diagnose any failure before changing code**

Use logged candidate metrics, exact source pose versus Gazebo GT, model-state
history and first failing phase. Make only a root-cause-specific frontend or
protocol correction, write and observe its failing test first, commit it, and
start a fresh clean run. Do not adjust M4/M5/Ground thresholds or scene task
geometry.

- [x] **Step 3: Run the clean continuous acceptance**

```bash
Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash \
  --scenario-id clear_nominal_side_up \
  --run-dir /tmp/final-simulation-readiness-clear-<commit>
```

Require one run to report correct aerial pose, M5 exact multiview pair, M4
selection, navigation success/stable stop, fresh Ground refine, planning/grasp
success, bilateral contact-qualified attachment and measured lift `>= 0.10 m`.

- [x] **Step 4: Audit evidence and hashes**

Hash result, runtime log, provenance, overlay manifest, M4/M5 audit, frontend
audit and fixture/stability evidence. Confirm exact commit/source hashes,
Ground cleanliness, one-shot pose, no forbidden shortcut and terminal zero
BUNKER speed.

- [x] **Step 5: Write final report and manifest**

Report the final simulation baseline, actual dynamic stage metrics, remaining
Sim-to-Real gaps and one of `FINAL SIMULATION READY` or `NOT READY`. Never use
older subsystem evidence to satisfy a missing current-run stage.

- [x] **Step 6: Run final verification and commit evidence**

Re-run all offline suites and static checks; validate manifest JSON and report
contracts; commit with:

```bash
git add Modules/system_baseline_freeze/docs Modules/system_baseline_freeze/test
git commit -m "docs(baseline): freeze final simulation readiness evidence"
```
