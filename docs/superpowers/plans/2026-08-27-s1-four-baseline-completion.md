# S1 Four-Baseline Completion Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make all four frozen internal methods run the same side-up scenario through one isolated, auditable paper-benchmark runner and locally merge the verified S1 branch into `main`.

**Architecture:** Keep `Modules/paper_benchmark` as the experiment authority. Correct lifecycle ownership using recursively sampled process lineage (including descendants that create new POSIX sessions), add bounded port-release auditing, and compose the existing frozen source/downstream through method-specific wrappers. Aerial-BEV uses an action proxy around exactly one frozen Pose-only candidate; it never invokes M4 candidate generation or scoring.

**Tech Stack:** Python 3.8, ROS Noetic, roslaunch/actionlib, Gazebo 11, PX4 SITL/MAVROS, MoveIt 1, `unittest`, YAML, Bash, Git worktrees.

---

### Task 1: Own every recursively observed descendant process

**Files:**
- Modify: `Modules/paper_benchmark/src/paper_benchmark/lifecycle.py`
- Modify: `Modules/paper_benchmark/test/fixtures/orphan_child.py`
- Create: `Modules/paper_benchmark/test/fixtures/nested_process_group.py`
- Modify: `Modules/paper_benchmark/test/test_lifecycle.py`

- [ ] **Step 1: Write the failing nested-process-group test**

Create a fixture that starts `timeout 60s python3 -c 'import time; time.sleep(60)'` and records both child PIDs. Add a test that starts the fixture with `ProcessSupervisor`, waits until the nested `timeout` process has a PGID different from the wrapper PID but the same session ID, and asserts both processes appear in the record's ownership snapshot.

```python
def test_snapshot_and_teardown_cover_nested_process_groups(self):
    record = supervisor.start(
        "nested", (sys.executable, str(FIXTURES / "nested_process_group.py"),
                   str(pid_file)), log_path)
    wait_for_pid_file(pid_file)
    snapshot = record.process_session_snapshot()
    self.assertGreaterEqual(len(snapshot), 3)
    self.assertGreater(len({item["process_group"] for item in snapshot}), 1)
    audit = supervisor.teardown(sigint_grace=0.2,
                                sigterm_grace=0.2,
                                sigkill_grace=0.5)
    self.assertTrue(audit["clean"])
    self.assertEqual(record.session_members, [])
```

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=Modules/paper_benchmark/src \
python3 -m unittest \
  Modules.paper_benchmark.test.test_lifecycle.LifecycleTest.test_snapshot_and_teardown_cover_nested_process_groups -v
```

Expected: FAIL because `ProcessRecord` only exposes the original process group.

- [ ] **Step 3: Implement session-member discovery and bounded signalling**

Add `process_session_members(session_id)` by parsing `/proc/<pid>/stat` field 6. Store `session_id=process.pid` because `start_new_session=True`. Replace the ownership snapshot with `process_session_snapshot()`. During teardown, collect unique live PGIDs in the owned session and call `os.killpg` for each; re-scan after every grace period. Never signal the runner's own session.

```python
@property
def session_members(self):
    return process_session_members(self.session_id)

@property
def session_running(self):
    return bool(self.session_members)
```

- [ ] **Step 4: Run lifecycle and full S1 unit tests and verify GREEN**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/paper_benchmark/src \
python3 -m unittest discover -s Modules/paper_benchmark/test -p 'test_*.py' -v
```

Expected: all tests pass and no fixture process remains.

- [ ] **Step 5: Commit**

```bash
git add Modules/paper_benchmark/src/paper_benchmark/lifecycle.py \
  Modules/paper_benchmark/test/fixtures \
  Modules/paper_benchmark/test/test_lifecycle.py
git commit -m "fix: supervise complete benchmark process sessions"
```

- [ ] **Step 6: Cover descendants that create their own session**

The first dynamic audit showed that Gazebo and ROS nodes may call `setsid()`;
session membership alone is not an ownership boundary. Add a RED fixture that
starts a `start_new_session=True` child, exits, and leaves it re-parented. Track
recursive descendants in a background `/proc` sampler, add an inherited
per-root ownership token for the fast-orphan window, retain `(pid, start_time)`
identities to prevent PID-reuse errors, and signal every live owned process
group during teardown. Require the lineage snapshot to include the detached
child and teardown to remove it.

### Task 2: Make port postflight condition-based and auditable

**Files:**
- Modify: `Modules/paper_benchmark/src/paper_benchmark/runner.py`
- Modify: `Modules/paper_benchmark/test/test_runner.py`

- [ ] **Step 1: Write failing tests for transient and permanent port occupancy**

Add tests around a public helper named `wait_for_port_release`. One test owns a TCP socket, releases it after 0.15 seconds, and expects success with more than one probe. A second keeps the socket bound and expects `available=false` after a 0.10 second deadline.

```python
audit = wait_for_port_release(
    ({"protocol": "tcp", "port": port, "role": "test"},),
    timeout=1.0, poll_interval=0.02)
self.assertTrue(audit["complete"])
self.assertGreater(audit["probe_count"], 1)
```

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/paper_benchmark/src \
python3 -m unittest Modules.paper_benchmark.test.test_runner.RunnerTest.test_port_release_waits_for_transient_unavailability -v
```

Expected: FAIL because the helper does not exist and postflight probes only once.

- [ ] **Step 3: Implement bounded postflight polling**

Implement `wait_for_port_release(entries, timeout=15.0, poll_interval=0.10)` using monotonic time and `_audit_fixed_ports`. Return `complete`, `elapsed`, `probe_count`, and the final per-port audit. Use it after session teardown for fixed PX4/MAVROS ports; retain the existing direct open check for the two runner-owned ROS/Gazebo masters. Record the audit in `manifest.isolation.fixed_network_port_postflight` and `teardown.fixed_port_release_wait`.

- [ ] **Step 4: Verify unit tests**

Run the full S1 unittest command from Task 1. Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add Modules/paper_benchmark/src/paper_benchmark/runner.py \
  Modules/paper_benchmark/test/test_runner.py
git commit -m "fix: audit bounded benchmark port release"
```

### Task 3: Define one scientific geometry for four method inputs

**Files:**
- Create: `Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_ground_only.yaml`
- Create: `Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_pose_only_uav.yaml`
- Create: `Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_aerial_bev.yaml`
- Create: `Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_task_aware.yaml`
- Modify: `Modules/paper_benchmark/config/demo_scenario.yaml`
- Modify: `Modules/paper_benchmark/test/test_schema.py`

- [ ] **Step 1: Write a failing scientific-equivalence test**

Load all four documents, remove only `task.method`, canonicalize the remaining mapping with sorted YAML, and require one identical SHA-256. Require the exact methods `ground_only`, `pose_only_uav`, `aerial_bev`, and `task_aware`.

- [ ] **Step 2: Verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/paper_benchmark/src \
python3 -m unittest Modules.paper_benchmark.test.test_schema.SchemaTest.test_four_demo_inputs_share_one_scientific_geometry -v
```

Expected: FAIL because the four scenario documents do not exist.

- [ ] **Step 3: Add the four strict scenario documents**

Use the current brick `[1.30, 0.00, 0.0575, 0.00]`, no obstacles, side-up physical dimensions, and the exact three existing viewpoints. Keep `demo_scenario.yaml` byte-equivalent to the task-aware scenario for backward compatibility.

- [ ] **Step 4: Verify schema tests and commit**

Run all S1 tests, then:

```bash
git add Modules/paper_benchmark/config Modules/paper_benchmark/test/test_schema.py
git commit -m "test: freeze common four-baseline scenario"
```

### Task 4: Add method-specific frozen runtime composition

**Files:**
- Create: `Modules/paper_benchmark/scripts/paper_trial_orchestrator.py`
- Create: `Modules/paper_benchmark/scripts/run_internal_baseline.bash`
- Create: `Modules/paper_benchmark/launch/paper_trial.launch`
- Create: `Modules/paper_benchmark/launch/pose_only_ground_downstream.launch`
- Create: `Modules/paper_benchmark/launch/ground_discovery_side_up.launch`
- Create: `Modules/paper_benchmark/launch/multiview_pose_source.launch`
- Modify: `Modules/paper_benchmark/CMakeLists.txt`
- Modify: `Modules/paper_benchmark/package.xml`
- Modify: `Modules/paper_benchmark/test/test_package_contract.py`
- Create: `Modules/paper_benchmark/test/test_runtime_contract.py`

- [ ] **Step 1: Write failing launch/package contract tests**

Require every launch XML to parse, every Python/Bash entry point to be executable and installed, and the composition to satisfy:

```text
ground_only   -> strategy=ground, downstream=pose_only, side_up overrides
pose_only_uav -> strategy=aerial, M5 absent, task_aware node absent
aerial_bev    -> strategy=aerial, M5 present, action proxy present, M4 absent
task_aware    -> existing system_baseline_freeze runner
```

- [ ] **Step 2: Verify RED**

Run `test_runtime_contract.py`; expected failure is missing runtime files.

- [ ] **Step 3: Implement the minimal orchestrator adapter**

Subclass the existing `BaselineTrialOrchestrator`. Read a required
`~benchmark_method`. For Ground-only select the existing Ground source and a
side-up discovery wrapper. For Pose-only UAV wait for the same three-view
sequence but do not start the M5 mapper. For Aerial-BEV wait for the exact M5
map/status pair before releasing the one-shot coarse pose. Set downstream
package/launch explicitly; reject every unsupported method before starting a
child process.

- [ ] **Step 4: Implement the runtime shell boundary**

`run_internal_baseline.bash` accepts only `--method`, `--scenario-id`,
`--run-dir`, and `--gui=true|false`. It derives repository/package roots,
verifies clean pinned sources, prepares the existing Noetic overlay, renders
the canonical scenario into the new run directory, starts one bounded
roslaunch, writes method-specific acceptance, and never calls Gazebo reset.

- [ ] **Step 5: Verify contracts and commit**

Run the S1 suite, XML parsing, `bash -n`, and Python compilation, then:

```bash
git add Modules/paper_benchmark
git commit -m "feat: compose frozen internal baseline runtimes"
```

### Task 5: Enable Ground-only and Pose-only UAV adapters

**Files:**
- Modify: `Modules/paper_benchmark/src/paper_benchmark/adapters.py`
- Modify: `Modules/paper_benchmark/src/paper_benchmark/metrics.py`
- Modify: `Modules/paper_benchmark/src/paper_benchmark/runner.py`
- Modify: `Modules/paper_benchmark/test/test_adapters.py`
- Modify: `Modules/paper_benchmark/test/test_metrics.py`
- Modify: `Modules/paper_benchmark/test/test_runner.py`

- [ ] **Step 1: Replace the old disabled-adapter test with failing ProcessSpec tests**

For both methods require `dynamic_demo_validated=True`, the internal runner
command with the exact method argument, physical-lift terminal contract, and
runtime evidence that proves source exclusivity (`P450` absent for Ground-only;
M5 and M4 absent for Pose-only UAV).

- [ ] **Step 2: Verify RED**

Run `test_adapters.AdapterTest.test_ground_and_pose_only_build_frozen_commands`.
Expected: `AdapterError: not dynamically validated`.

- [ ] **Step 3: Implement adapter and normalized metrics support**

Share common geometry validation and external runtime identity without sharing
candidate policy. Normalize the common result fields while preserving method,
initial source timings, aerial flight metrics as null for Ground-only, and
scientific failure stage.

- [ ] **Step 4: Verify and commit**

Run all S1 tests, then commit with:

```bash
git add Modules/paper_benchmark/src Modules/paper_benchmark/test
git commit -m "feat: enable ground and pose-only paper adapters"
```

### Task 6: Gate exactly one Pose-only candidate with aerial BEV

**Files:**
- Create: `Modules/paper_benchmark/scripts/aerial_bev_action_proxy.py`
- Create: `Modules/paper_benchmark/launch/aerial_bev_ground_downstream.launch`
- Create: `Modules/paper_benchmark/src/paper_benchmark/aerial_bev_gate.py`
- Create: `Modules/paper_benchmark/test/test_aerial_bev_gate.py`
- Modify: `Modules/paper_benchmark/src/paper_benchmark/adapters.py`
- Modify: `Modules/paper_benchmark/test/test_adapters.py`

- [ ] **Step 1: Write failing pure gate tests**

Build a small occupancy grid and full path. Require an occupied footprint cell
to return `AERIAL_OCCUPIED` regardless of free reward; require free/unknown
evidence to return an auditable decision without generating or ranking another
candidate; require stale, frame-invalid, TF-missing, and task-center-mismatched
evidence to fail closed.

- [ ] **Step 2: Verify RED**

Run `test_aerial_bev_gate.py`; expected failure is missing gate module.

- [ ] **Step 3: Implement the pure decision wrapper**

Wrap the existing `AerialEvidenceEvaluator` and return:

```python
{
    "accepted": bool,
    "reason": "AERIAL_CLEAR" or "AERIAL_OCCUPIED",
    "candidate_count": 1,
    "occupied_cells": int,
    "free_cells": int,
    "unknown_cells": int,
    "map_stamp_ns": int,
    "task_center_error": float,
}
```

Do not import M4 candidate generation or scoring.

- [ ] **Step 4: Implement the action proxy**

Run the frozen Pose-only Approach with its pose/status and `/move_base` action
remapped to private names. The proxy waits for exact-stamp M5 grid/status,
queries real `/move_base/make_plan`, evaluates the complete interpolated path
with the real padded footprint, and forwards the unchanged goal only when the
hard gate accepts. It publishes one official approach pose/status stream and
mirrors the real action result. Rejection sends zero navigation goals and no
manipulation trigger.

- [ ] **Step 5: Enable the adapter, verify, and commit**

Run pure tests, launch contracts, and all S1 tests, then:

```bash
git add Modules/paper_benchmark
git commit -m "feat: add single-candidate aerial BEV baseline"
```

### Task 7: Run four fresh paper-grade dynamic smokes

**Files:**
- Modify: `Modules/paper_benchmark/docs/TEST_REPORT.md`
- Create: `Modules/paper_benchmark/docs/results/s1-four-baseline-20260827/README.md`
- Create compact retained manifest/metrics/checksum files under the same result directory

- [ ] **Step 1: Verify the current Task-aware infrastructure fix**

Run a new task-aware trial outside the repository. Require raw acceptance pass,
`trial_status=SUCCESS`, `paper_grade=true`, a roslaunch descendant in the
session snapshot, all session members gone, and all owned/fixed ports released.

- [ ] **Step 2: Run Ground-only, Pose-only UAV, and Aerial-BEV sequentially**

For each method use its matching scenario file, a never-before-created `/tmp`
trial directory, `--mode benchmark`, and GUI disabled. Do not reuse a ROS
master or Gazebo process. Require Lift at least 0.10 m for this clear scenario.

- [ ] **Step 3: Retain compact evidence without rewriting history**

Copy scenario, baseline, metrics, manifest, lifecycle, source/runtime identity,
and SHA256SUMS. Keep large raw archives outside Git and record their absolute
run path and complete archive hash in the result README. Do not delete the
existing task-aware evidence.

- [ ] **Step 4: Run complete S1 regression**

Run  all  S1 tests, `tests/test_release_layout.py`, Python compilation, launch
XML parsing, YAML loading, Bash syntax, `git diff --check`, credential scan,
and tracked-file-size audit.

- [ ] **Step 5: Commit evidence and report**

```bash
git add Modules/paper_benchmark/docs
git commit -m "test: verify four paper benchmark baselines"
```

### Task 8: Locally merge S1 into main without pushing

**Files:**
- No source-file edits

- [ ] **Step 1: Verify both worktrees are clean and record heads**

Run `git status --short --branch`, `git log --oneline -10`, and the complete
S1 regression from Task 7 in the feature worktree.

- [ ] **Step 2: Merge locally**

From `/home/lu/navCarProject_ws/P450-SIM`, run:

```bash
git checkout main
git merge --no-ff feature/s1-paper-benchmark-infrastructure \
  -m "merge: complete S1 paper benchmark infrastructure"
```

- [ ] **Step 3: Re-run lightweight regression on merged main**

Use the same unit/static command set. Do not rerun the four dynamic smokes if
the merge tree matches the tested feature tree.

- [ ] **Step 4: Record merge state and stop before remote mutation**

Record the merge commit, preserve the feature branch/worktree, verify `main`
is clean, and do not push, create a PR, tag, release, or Zenodo upload.
