# S1 Paper Benchmark Infrastructure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build an independent, test-driven single-trial benchmark runner with strict inputs, four frozen adapter definitions, paper-grade isolation, normalized metrics, provenance, and one real task-aware demo.

**Architecture:** `paper_benchmark` validates and hashes inputs, selects a controlled adapter, supervises one trial, translates frozen outputs into one metrics schema, and seals all retained evidence in a manifest. Benchmark mode owns a fresh process session and master/port bundle; development mode may reuse resources but can never be paper-grade.

**Tech Stack:** Python 3, PyYAML, ROS Noetic command-line tools, POSIX process groups/signals, catkin, `unittest`.

---

## File map

- `Modules/paper_benchmark/src/paper_benchmark/schema.py`: strict v1 parsers and canonical hashes.
- `Modules/paper_benchmark/src/paper_benchmark/adapters.py`: fixed adapter registry and frozen command construction.
- `Modules/paper_benchmark/src/paper_benchmark/lifecycle.py`: state transitions, owned process group, timeouts and teardown.
- `Modules/paper_benchmark/src/paper_benchmark/metrics.py`: frozen-result normalization and failure mapping.
- `Modules/paper_benchmark/src/paper_benchmark/provenance.py`: source/environment snapshots, artifact index and manifest sealing.
- `Modules/paper_benchmark/src/paper_benchmark/runner.py`: single-trial orchestration.
- `Modules/paper_benchmark/scripts/run_benchmark.py`: CLI only.
- `Modules/paper_benchmark/config/baseline.yaml`: four controlled method definitions.
- `Modules/paper_benchmark/config/demo_scenario.yaml`: real clear-side-up task-aware demo.
- `Modules/paper_benchmark/test/`: focused tests matching each responsibility.
- `Modules/paper_benchmark/{CMakeLists.txt,package.xml,setup.py,README.md}`: ROS package metadata and user entry point.

### Task 1: Strict scenario and baseline schemas

**Files:**
- Create: `Modules/paper_benchmark/test/test_schema.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/__init__.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/schema.py`
- Create: `Modules/paper_benchmark/config/baseline.yaml`
- Create: `Modules/paper_benchmark/config/demo_scenario.yaml`

- [ ] **Step 1: Write failing parser tests**

Cover valid demo parsing, unknown-field rejection, non-finite values, exact
side-up dimensions, viewpoint count equality, controlled method names, and
stable canonical SHA-256:

```python
def test_scenario_hash_is_order_independent(self):
    first = load_scenario(self.scenario_path)
    reordered = dict(reversed(list(first.data.items())))
    self.assertEqual(first.sha256, canonical_hash(reordered))

def test_unknown_scenario_field_is_rejected(self):
    payload = valid_scenario()
    payload["unexpected"] = True
    with self.assertRaisesRegex(SchemaError, "unexpected"):
        validate_scenario(payload)
```

- [ ] **Step 2: Verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/paper_benchmark/src \
  python3 -m unittest Modules/paper_benchmark/test/test_schema.py -v
```

Expected: import failure for `paper_benchmark.schema`.

- [ ] **Step 3: Implement the minimum strict parser**

Define immutable `ValidatedDocument(data, sha256)`, `SchemaError`,
`canonical_hash`, `validate_scenario`, `validate_baselines`, `load_scenario`,
and `load_baselines`. Use explicit allowed/required key sets at every object
level, reject booleans as numeric values, require finite values and positive
sizes, and require this exact adapter mapping:

```python
ADAPTERS = {
    "ground_only": "ground_only",
    "pose_only_uav": "pose_only_uav",
    "aerial_bev": "aerial_bev_single_candidate",
    "task_aware": "task_aware",
}
```

- [ ] **Step 4: Verify GREEN and commit**

Run the Task 1 test command and expect all tests to pass. Commit only Task 1
files with `feat: add strict benchmark schemas`.

### Task 2: Fixed baseline adapter registry

**Files:**
- Create: `Modules/paper_benchmark/test/test_adapters.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/adapters.py`

- [ ] **Step 1: Write failing adapter contract tests**

Assert all four methods resolve, no YAML command is executed, `aerial_bev`
reports `candidate_policy == "pose_only_single_candidate"`, task-aware builds
the audited frozen runner command, and unsupported dynamic demos fail before a
process starts:

```python
adapter = registry.resolve("aerial_bev")
self.assertEqual(adapter.candidate_policy, "pose_only_single_candidate")
self.assertFalse(adapter.dynamic_demo_validated)
```

- [ ] **Step 2: Verify RED**

Run the adapter test directly and expect import failure.

- [ ] **Step 3: Implement controlled adapters**

Define immutable `ProcessSpec`, `TerminalContract`, and adapter descriptors.
Only `TaskAwareAdapter.build_command()` is enabled in this milestone. It must
resolve `Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash` below
the repository root and build:

```python
(runner, "--scenario-id", scenario["id"],
 "--run-dir", str(trial_dir / "raw"), "--gui=false")
```

It must verify the scenario matches the frozen `clear_nominal_side_up` demo and
must not accept a command path from YAML.

- [ ] **Step 4: Verify GREEN and commit**

Run Task 2 tests and Task 1 tests. Commit with
`feat: define frozen benchmark adapters`.

### Task 3: Lifecycle and isolation supervisor

**Files:**
- Create: `Modules/paper_benchmark/test/fixtures/terminal_child.py`
- Create: `Modules/paper_benchmark/test/test_lifecycle.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/lifecycle.py`

- [ ] **Step 1: Write subprocess-first failing tests**

Use a real temporary child process that writes a terminal JSON then waits for
SIGINT. Cover valid transition order, duplicate trial-directory refusal,
unique ROS/Gazebo URI allocation, benchmark process-session ownership,
startup/task timeout, escalation, development grading, and absence of reset
commands.

- [ ] **Step 2: Verify RED**

Run `test_lifecycle.py`; expect import failure.

- [ ] **Step 3: Implement lifecycle primitives**

Implement `LifecycleJournal`, `PortBundle`, `allocate_port_bundle`,
`ProcessSupervisor`, and `wait_for_file`. `ProcessSupervisor` starts children
with `start_new_session=True`; teardown calls `os.killpg` with `SIGINT`, waits,
then `SIGTERM`, then `SIGKILL`. It stores PID, start/end time, exit code and
signals. Benchmark grading requires a new master, owned session, and clean
teardown; development grading is always false.

- [ ] **Step 4: Verify GREEN and commit**

Run Task 3 tests twice to expose leaked processes, then commit with
`feat: add isolated trial lifecycle`.

### Task 4: Metrics normalization

**Files:**
- Create: `Modules/paper_benchmark/test/test_metrics.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/metrics.py`

- [ ] **Step 1: Write failing metric tests**

Provide representative frozen success, safe rejection, refine failure, and
infrastructure failure JSON. Assert null-not-zero defaults, correct stage
mapping, physical lift propagation, navigation/refine errors, aerial ratios,
and separation of scientific vs infrastructure failures.

- [ ] **Step 2: Verify RED**

Run `test_metrics.py`; expect import failure.

- [ ] **Step 3: Implement normalizer**

Create `empty_metrics()` and `normalize_task_aware(raw_result,
acceptance, infrastructure)`. Whitelist eight scientific failure strings and
map frozen lowercase/details deterministically. If infrastructure did not
complete, set `trial_status=INFRASTRUCTURE_FAILED` and `failure_stage=None`.

- [ ] **Step 4: Verify GREEN and commit**

Run Task 4 and prior unit tests. Commit with
`feat: normalize benchmark metrics`.

### Task 5: Provenance and manifest sealing

**Files:**
- Create: `Modules/paper_benchmark/test/test_provenance.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/provenance.py`

- [ ] **Step 1: Write failing provenance tests**

Assert deterministic source-tree hashing excludes generated caches/results,
repository dirty paths are recorded, required snapshot failures are explicit,
every retained regular file is indexed exactly once, `SHA256SUMS` agrees with
the manifest, and a development run cannot be paper-grade.

- [ ] **Step 2: Verify RED**

Run `test_provenance.py`; expect import failure.

- [ ] **Step 3: Implement evidence helpers**

Implement bounded command capture, Git/environment identity, source-tree hash,
ROS graph/TF/parameter snapshots, recursive artifact hashing, and
`seal_manifest`. Snapshot functions write either command output or a structured
capture-error record. The final manifest records input hashes, exact child
command, allowlisted environment, processes, lifecycle, metrics hash,
artifacts, and grading reasons.

- [ ] **Step 4: Verify GREEN and commit**

Run Task 5 and all unit tests. Commit with
`feat: seal benchmark provenance`.

### Task 6: Single-trial runner and CLI

**Files:**
- Create: `Modules/paper_benchmark/test/test_runner.py`
- Create: `Modules/paper_benchmark/src/paper_benchmark/runner.py`
- Create: `Modules/paper_benchmark/scripts/run_benchmark.py`

- [ ] **Step 1: Write failing runner tests**

Inject the real fixture adapter, not mocks. Verify validation happens before
directory/process creation, benchmark mode launches a private roscore command,
development mode records reuse, terminal evidence is collected before
teardown, failures still tear down, and the final manifest/exit code agree.

- [ ] **Step 2: Verify RED**

Run `test_runner.py`; expect import failure.

- [ ] **Step 3: Implement orchestration and CLI**

Implement `TrialConfig`, `run_trial`, and `main`. CLI arguments are:

```text
--scenario PATH --baselines PATH --trial-dir PATH
--mode {benchmark,development} [--gui] [--validate-only]
```

`--validate-only` prints scenario/method/hash and creates no trial directory.
Benchmark mode starts `roscore -p PORT`, waits via a TCP connection, then runs
the adapter with isolated environment variables. Collection invokes ROS
snapshots while the graph is alive, normalizes metrics, tears down, verifies
ports/PIDs, and seals the manifest. Development mode inherits the master and
is permanently non-paper-grade.

- [ ] **Step 4: Verify GREEN and commit**

Run all `paper_benchmark` tests. Commit with
`feat: add single trial benchmark runner`.

### Task 7: ROS package metadata and operator documentation

**Files:**
- Create: `Modules/paper_benchmark/CMakeLists.txt`
- Create: `Modules/paper_benchmark/package.xml`
- Create: `Modules/paper_benchmark/setup.py`
- Create: `Modules/paper_benchmark/README.md`
- Create: `Modules/paper_benchmark/test/test_package_contract.py`

- [ ] **Step 1: Write failing package-contract tests**

Check catkin Python setup/install, executable CLI mode, direct dependencies
(`rospy`, `rosgraph`, `python3-yaml`), four baseline entries, and README commands
for validation, development demo, and benchmark demo.

- [ ] **Step 2: Verify RED**

Run `test_package_contract.py`; expect missing metadata.

- [ ] **Step 3: Add metadata and concise usage docs**

Document output layout, grading semantics, supported first demo, frozen module
boundary, failure taxonomy, and exact commands. Mark the three not-yet-dynamic
adapters clearly without changing their definitions.

- [ ] **Step 4: Verify GREEN and commit**

Run package tests and `bash -n`/Python compile checks. Commit with
`docs: document benchmark demo workflow`.

### Task 8: Real demo, full verification, and evidence commit

**Files:**
- Create: `Modules/paper_benchmark/docs/results/s1-demo-<run-id>/...`
- Modify: `Modules/paper_benchmark/README.md` only if the verified command or
  observed limits differ from the documented command.

- [ ] **Step 1: Validate inputs without side effects**

Run:

```bash
PYTHONPATH=Modules/paper_benchmark/src \
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --trial-dir /tmp/s1-validate-must-not-exist \
  --mode benchmark --validate-only
```

Expected: task-aware scenario/hash printed and no trial directory created.

- [ ] **Step 2: Run one paper-grade task-aware demo**

Run the same command without `--validate-only`, with a unique result directory
under `Modules/paper_benchmark/docs/results`. Expect frozen acceptance success,
physical lift at least 0.10 m, clean teardown, and exit code 0.

- [ ] **Step 3: Verify provenance and regressions**

Run all new tests, the 64 frozen final-baseline tests, release-layout tests,
`git diff --check`, XML parsing, executable/source lookup, and verify no process
from the trial remains. Independently recompute artifact hashes and source
hashes from the manifest.

- [ ] **Step 4: Commit retained evidence**

Retain only bounded, useful demo evidence; compress oversized raw logs while
preserving their hashes. Commit with `test: record S1 task-aware demo`.

## Self-review

- Every approved first-phase requirement has a task: schema (1), adapters (2),
  lifecycle/isolation (3, 6), metrics (4), provenance (5), one demo (8).
- The four method semantics are fixed and `aerial_bev` cannot silently become
  M4 task-aware selection.
- Frozen modules are only read or launched.
- No matrix, Docker orchestration, algorithm, threshold, or new visualization
  system is introduced.
- Benchmark and development evidence cannot be confused.
- Test commands use the same package paths and public names defined above.
- No placeholders or deferred implementation steps remain in the milestone.
