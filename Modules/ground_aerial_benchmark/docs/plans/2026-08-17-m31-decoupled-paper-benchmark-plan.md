# M3.1 Decoupled Paper Benchmark Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and execute an exact 18-scene/36-trial Ground-only versus P450-assisted benchmark in which visual occlusion and Ground reachability are independently controlled.

**Architecture:** Preserve the accepted M3 Pilot configuration and evidence unchanged. Add an M3.1-specific scenario/metric/report layer, while extending only the benchmark trial adapter enough to accept a matrix path and render multiple real Gazebo obstacles; the existing M3 orchestrator and frozen downstream remain the sole runtime.

**Tech Stack:** Python 3, ROS Noetic, Gazebo 11 SDF, YAML, `unittest`/nose, shell runners, SHA-256 evidence manifests.

---

### Task 1: Strict four-condition scenario schema

**Files:**
- Create: `Modules/ground_aerial_benchmark/test/test_paper_scenarios.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/paper_scenarios.py`
- Create: `Modules/ground_aerial_benchmark/config/paper_benchmark_matrix.yaml`
- Modify: `Modules/ground_aerial_benchmark/CMakeLists.txt`

- [ ] **Step 1: Write the failing schema test**

```python
def test_matrix_has_exact_4_6_4_4_condition_counts(self):
    matrix = load_paper_matrix(str(PACKAGE / "config/paper_benchmark_matrix.yaml"))
    counts = Counter(item.condition for item in matrix.scenarios)
    self.assertEqual({"O0T0": 4, "O1T0": 6,
                      "O0T1": 4, "O1T1": 4}, dict(counts))
    self.assertEqual(36, len(strategy_trial_order(matrix)))
```

- [ ] **Step 2: Run RED**

Run: `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/ground_aerial_benchmark/src python3 -m unittest Modules/ground_aerial_benchmark/test/test_paper_scenarios.py -v`

Expected: fail because `paper_scenarios` does not exist.

- [ ] **Step 3: Implement the minimal schema**

Implement immutable `PaperObstacle`, `PaperScenario`, and `PaperMatrix`
records.  `load_paper_matrix()` must require 18 scenarios, strategies
`[ground, aerial]`, unique IDs, exact 4/6/4/4 counts, finite geometry, role
consistency, P450 visibility, T0 safe-candidate admission, and T1 restriction.
`PaperScenario.difficulty` must return its condition so the unchanged result
pipeline groups records without another runtime message type.

- [ ] **Step 4: Run GREEN and the Pilot scenario suite**

Run the new test plus `test_scenarios.py`; expect both suites to pass and the
Pilot canonical hashes to remain unchanged.

- [ ] **Step 5: Commit**

```bash
git add Modules/ground_aerial_benchmark/{config,CMakeLists.txt,src/ground_aerial_benchmark,test}
git commit -m "feat(m3.1): define decoupled paper scenarios"
```

### Task 2: Render and execute M3.1 through the existing runtime

**Files:**
- Create: `Modules/ground_aerial_benchmark/test/test_paper_runner_contract.py`
- Modify: `Modules/ground_aerial_benchmark/scripts/render_m3_trial_inputs.py`
- Modify: `Modules/ground_aerial_benchmark/scripts/run_m3_single.bash`
- Modify: `Modules/ground_aerial_benchmark/scripts/m3_trial_orchestrator.py`
- Modify: `Modules/ground_aerial_benchmark/launch/m3_trial.launch`

- [ ] **Step 1: Write failing adapter tests**

Assert that the renderer dispatches by matrix schema, every paper obstacle
creates one SDF model with both `<collision>` and `<visual>`, the single runner
accepts an explicit `--matrix`, and the orchestrator uses a runtime loader that
accepts both Pilot and Paper scenarios.

- [ ] **Step 2: Run RED**

Run `test_paper_runner_contract.py`; expect failures for the missing dispatcher,
matrix argument, and multi-obstacle rendering.

- [ ] **Step 3: Implement the minimal adapter**

Add `load_runtime_matrix()`/`load_runtime_scenario()` dispatch functions.  Add
`--matrix PATH` to `run_m3_single.bash`, defaulting to the original Pilot YAML.
Render occlusion obstacles into the initial world and traversal obstacles into
a separately hashed SDF model.  After the source measurement is terminal,
remove occlusion geometry, spawn traversal geometry, and require fresh global
costmap evidence of both transitions before releasing the coarse pose.  Pass
the paper condition through the existing `difficulty` result field.  Do not
change source acquisition, source gating, Approach, navigation, refine, or pick
parameters.

- [ ] **Step 4: Run GREEN and all existing runner/orchestrator tests**

Run the new contract test, `test_runner_contract.py`,
`test_trial_orchestrator_contract.py`, and `test_scenarios.py`; expect all to
pass.

- [ ] **Step 5: Commit**

```bash
git add Modules/ground_aerial_benchmark/{scripts,launch,test,src}
git commit -m "feat(m3.1): run paper scenes through frozen pipeline"
```

### Task 3: Stage funnels and conditional probabilities

**Files:**
- Create: `Modules/ground_aerial_benchmark/test/test_paper_metrics.py`
- Create: `Modules/ground_aerial_benchmark/test/test_paper_report.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/paper_metrics.py`
- Create: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/paper_report.py`
- Modify: `Modules/ground_aerial_benchmark/CMakeLists.txt`

- [ ] **Step 1: Write failing metric tests**

```python
conditional = summary["by_condition"]["O1T0"]["aerial"]["conditional"]
self.assertEqual({"numerator": 5, "denominator": 6, "rate": 5 / 6.0},
                 conditional["navigation_given_valid_coarse"])
self.assertIsNone(
    summary["by_condition"]["O1T1"]["ground"]["conditional"]
           ["navigation_given_valid_coarse"]["rate"])
```

Also assert exact stage-funnel counts, failure distributions, paired condition
deltas, pose/time/flight statistics, and rejection of incomplete, duplicate,
or downstream-mismatched trials.

- [ ] **Step 2: Run RED**

Run both new test files; expect import failures for `paper_metrics` and
`paper_report`.

- [ ] **Step 3: Implement metrics and report**

`summarize_paper_benchmark()` must validate exactly 36 paired trials, aggregate
all required fields by condition and strategy, retain conditional numerator and
denominator, and return `rate=None` for a zero denominator.  The Markdown and
CSV renderers must include every stage, both conditionals, failure distribution,
errors, task time, and P450 flight metrics.

- [ ] **Step 4: Run GREEN**

Run the new suites plus Pilot `test_metrics.py` and `test_matrix_report.py`;
expect all to pass.

- [ ] **Step 5: Commit**

```bash
git add Modules/ground_aerial_benchmark/{CMakeLists.txt,src/ground_aerial_benchmark,test}
git commit -m "feat(m3.1): report funnels and conditional success"
```

### Task 4: Exact 36-trial runner and evidence root

**Files:**
- Create: `Modules/ground_aerial_benchmark/scripts/run_m31_matrix.py`
- Create: `Modules/ground_aerial_benchmark/test/test_paper_evidence.py`
- Modify: `Modules/ground_aerial_benchmark/src/ground_aerial_benchmark/evidence.py`
- Modify: `Modules/ground_aerial_benchmark/CMakeLists.txt`

- [ ] **Step 1: Write failing runner/evidence tests**

Assert exact 36-trial order, Ground-then-aerial pairing, no retry/limit/expected
outcome controls, abort on infrastructure failure, matrix-copy hashing, all
nested trial manifest hashes, one M3 source tree, one Ground commit/hash, and
one downstream source hash.

- [ ] **Step 2: Run RED**

Run `test_paper_evidence.py` and the runner contract suite; expect failure
because the M3.1 matrix runner is absent.

- [ ] **Step 3: Implement the minimal matrix runner**

Run `run_m3_single.bash --matrix paper_benchmark_matrix.yaml` exactly once for
each ordered pair.  Generate `trials.json`, `summary.json`, `comparison.csv`,
`REPORT.md`, and `matrix-manifest.json`; stop immediately on nonzero launch exit
or incomplete evidence.

- [ ] **Step 4: Run GREEN and complete M3 package tests**

Run the full `ground_aerial_benchmark` test target and require zero failures.

- [ ] **Step 5: Commit**

```bash
git add Modules/ground_aerial_benchmark/{CMakeLists.txt,scripts,src,test}
git commit -m "feat(m3.1): automate exact paired paper matrix"
```

### Task 5: Gazebo admission smoke and geometry tuning

**Files:**
- Modify only as proven necessary by failing tests/smoke:
  `Modules/ground_aerial_benchmark/config/paper_benchmark_matrix.yaml`
- Add regression tests before any geometry-validator code change.

- [ ] **Step 1: Run one Ground and one aerial trial for each condition**

Use fresh `/tmp/m31_smoke_*` directories and `--gui=false`.  Record detection,
selected Approach pose, navigation state, refine, grasp, collision evidence,
and the rendered world.

- [ ] **Step 2: Diagnose every mismatch before editing**

Trace whether the failure is source visibility, model interference, costmap
observation, candidate selection, DWA execution, observation view, planning, or
grasp.  Do not change frozen thresholds or algorithms.

- [ ] **Step 3: Add a failing geometry/contract test**

Encode the smallest admission invariant that reproduces the mismatch, run it,
and observe the expected failure.

- [ ] **Step 4: Apply one matrix-only geometry correction and rerun**

Change only obstacle/brick/P450 poses or dimensions.  Require O1T0 to reject or
strongly suppress Ground initial detection while allowing a valid aerial coarse
pose to execute the frozen downstream.  Require T1 to remain a real path or
approach restriction.

- [ ] **Step 5: Commit the admitted matrix**

```bash
git add Modules/ground_aerial_benchmark/config/paper_benchmark_matrix.yaml Modules/ground_aerial_benchmark/test
git commit -m "test(m3.1): admit decoupled Gazebo geometry"
```

### Task 6: Formal 36-trial matrix and GUI evidence

**Files:**
- Create after the source commit is clean:
  `Modules/ground_aerial_benchmark/docs/results/m31_<source>/matrix/**`
  `Modules/ground_aerial_benchmark/docs/results/m31_<source>/visual/**`
  `Modules/ground_aerial_benchmark/docs/results/m31_<source>/TEST_REPORT.md`
  `Modules/ground_aerial_benchmark/docs/results/m31_<source>/evidence-index.json`

- [ ] **Step 1: Run the formal matrix once without retry**

Use `run_m31_matrix.py --run-dir /tmp/m31_paper_<source>`.  Require 36/36
infrastructure-complete records and exact nested manifests.

- [ ] **Step 2: Render one GUI trial per condition**

Capture O0T0, O1T0, O0T1, and O1T1 screenshots from runs tied to the same
source commit and scenario hashes.  Keep each complete runtime/provenance
directory.

- [ ] **Step 3: Generate the scientific report**

Answer the O1T0 E2E question from measured paired rates and answer the T1
Pose-only limitation from conditional navigation/downstream outcomes.  Link,
but do not modify, `docs/results/m3_22505abf/` as Pilot evidence.

- [ ] **Step 4: Verify every hash and binding**

Parse all JSON; verify matrix, trial, visual, screenshot, report, source tree,
Ground hash, environment, and downstream hashes.  Require the authored report
and index to pass `git diff --check`; preserve raw logs byte-for-byte.

### Task 7: Full milestone regression and evidence commit

**Files:**
- Add regression logs beneath the M3.1 result directory.

- [ ] **Step 1: Run Noetic tests**

Build and test M1, M2, M3, and M3.1; run `catkin_test_results` and require zero
errors/failures.

- [ ] **Step 2: Run frozen Ground regression in Melodic**

Mount Ground `72bea5b` read-only in the accepted Docker image, run all authority
acceptance suites and physical full-pick five times, and retain original logs.

- [ ] **Step 3: Verify immutable sources and evidence**

Require the Ground repository to be clean at `72bea5b`, the current repository
to contain no changes outside benchmark/docs paths, and every evidence index
hash to resolve.

- [ ] **Step 4: Commit evidence locally**

```bash
git add Modules/ground_aerial_benchmark/docs/results/m31_*
git commit -m "test(m3.1): record decoupled paper benchmark"
```

Do not merge or push unless separately requested.
