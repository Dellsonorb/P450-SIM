# Final Scientific Freeze Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove decision-side target ground truth from the paper runtime and prepare frozen scenarios, statistics, and plots without running a formal matrix.

**Architecture:** Keep the authoritative Ground tree unchanged and place all Noetic scientific-isolation behavior in the existing system-baseline compatibility layer. Enforce a one-way pre-trial/t0/evaluator boundary, then validate it with an explicit source inventory and static audit. Add method-independent paper scenario documents and standalone analysis/plotting tools that consume trial artifacts only.

**Tech Stack:** ROS Noetic, Gazebo 11, Python 3, C++14, catkin, YAML, CSV, matplotlib, unittest.

---

### Task 1: Ground-truth policy primitives and audit

**Files:**
- Create: `docs/GT_INFORMATION_POLICY.md`
- Create: `Modules/paper_benchmark/config/gt_consumers.yaml`
- Create: `Modules/paper_benchmark/src/paper_benchmark/gt_policy.py`
- Create: `Modules/paper_benchmark/scripts/audit_gt_consumers.py`
- Create: `Modules/paper_benchmark/test/test_gt_policy.py`
- Modify: `Modules/paper_benchmark/CMakeLists.txt`

- [ ] Write tests that require the four exact categories, reject post-t0
  Brick/obstacle decision reads, allow P450/BUNKER ego reads, allow explicit
  evaluator reads, and fail on any unclassified active source match.
- [ ] Run `PYTHONPATH=Modules/paper_benchmark/src python3 -m unittest Modules.paper_benchmark.test.test_gt_policy -v` and verify failures name the missing policy/audit implementation.
- [ ] Implement the pure `InformationBoundary` state machine and inventory
  scanner for ROS GT interfaces plus Gazebo `Model::WorldPose()` and
  `Link::WorldPose()`.
- [ ] Run the focused test again and require PASS.

### Task 2: Pre-trial/t0 isolation

**Files:**
- Modify: `Modules/system_baseline_freeze/src/system_baseline_freeze/stability.py`
- Modify: `Modules/system_baseline_freeze/scripts/brick_stability_gate_node.py`
- Modify: `Modules/aerial_ground_bridge/scripts/shared_world_preflight_gate.py`
- Modify: `Modules/system_baseline_freeze/scripts/baseline_trial_orchestrator.py`
- Modify: `Modules/paper_benchmark/scripts/paper_trial_orchestrator.py`
- Modify: `Modules/system_baseline_freeze/test/test_brick_stability.py`
- Modify: `Modules/system_baseline_freeze/test/test_baseline_contract.py`
- Modify: `Modules/aerial_ground_bridge/test/test_preflight.py`
- Modify: `Modules/paper_benchmark/test/test_runtime_contract.py`

- [ ] Add failing tests proving the stability gate becomes read-inert after
  `t0`, cannot abort a mission after `t0`, and shared preflight never reads or
  projects Brick GT after mission start.
- [ ] Run the four focused test modules and observe the expected failures.
- [ ] Add the one-way t0 latch, close the ModelStates subscriber at t0, publish
  post-t0 anomaly only through evaluator state, and remove the post-takeoff
  Brick visibility GT projection.
- [ ] Make the paper orchestrator latch pre-trial readiness before source
  execution and reject unexpected post-t0 target/obstacle model-state calls.
- [ ] Re-run the focused tests and require PASS.

### Task 3: Manipulation decision isolation in the Noetic compatibility layer

**Files:**
- Modify: `Modules/system_baseline_freeze/scripts/startup_stow_node.py`
- Create: `Modules/system_baseline_freeze/src/guarded_brick_attachment_scientific.cpp`
- Create: `Modules/system_baseline_freeze/src/brick_pick_node_scientific.cpp`
- Create: `Modules/system_baseline_freeze/scripts/ground_pick_node_scientific.py`
- Create: `Modules/system_baseline_freeze/scripts/trial_ground_truth_evaluator.py`
- Modify: `Modules/system_baseline_freeze/launch/baseline_ground_downstream.launch`
- Modify: `Modules/paper_benchmark/launch/paper_trial.launch`
- Modify: `Modules/system_baseline_freeze/CMakeLists.txt`
- Modify: `Modules/system_baseline_freeze/package.xml`
- Modify: `Modules/system_baseline_freeze/test/test_startup_stow.py`
- Create: `Modules/system_baseline_freeze/test/test_gt_isolation_contract.py`

- [ ] Write failing tests that forbid `GetModelState` in startup stow and the
  scientific Ground runtime, forbid Brick `WorldPose()` in attachment, require
  bilateral/opposed/penetration/enclosure gates, and prove evaluator topics are
  absent from runtime subscribers.
- [ ] Run the focused tests and verify RED.
- [ ] Replace startup Brick GT with an optional finite task-pose subscriber,
  retaining the ground guard and chassis-contained stow when no task pose
  exists.
- [ ] Build scientific compatibility attachment/pick/orchestrator targets that
  preserve frozen numeric parameters but split runtime completion from
  evaluator lift outcome.
- [ ] Wire a read-only evaluator whose output is artifact-only or evaluator
  namespace and has no command/service publisher.
- [ ] Re-run focused Python/static C++ contract tests and require PASS.

### Task 4: RBP terminology and numeric lock

**Files:**
- Modify only the existing RBP terminology changes under
  `Modules/baselines/irm_base_placement`, `Modules/paper_benchmark`, root docs,
  tests, and `manifests/paper-artifact-lock.json`.

- [ ] Add/retain tests requiring public key `rbp`, full scientific name, and
  the legacy-path disclaimer.
- [ ] Run naming tests and verify they fail on any remaining active IRM method
  label.
- [ ] Finish text/path compatibility cleanup without changing candidate or
  ranking data.
- [ ] Compare old/new offline-map and numeric-config canonical hashes and
  require exact equality.

### Task 5: Canonical paper scenario configuration

**Files:**
- Create: `Modules/paper_benchmark/config/paper_experiments/schema.yaml`
- Create: `Modules/paper_benchmark/config/paper_experiments/pilot/development/*.yaml`
- Create: `Modules/paper_benchmark/config/paper_experiments/formal/evaluation/*.yaml`
- Create: `Modules/paper_benchmark/config/paper_experiments/README.md`
- Modify: `Modules/paper_benchmark/src/paper_benchmark/schema.py`
- Modify: `Modules/paper_benchmark/test/test_schema.py`

- [ ] Write failing schema tests for all five families, O/T consistency,
  side-up dimensions, static obstacles, 1-5 viewpoints, sensor identity,
  deterministic seed, and rejection of expected algorithm outcomes.
- [ ] Run the schema tests and verify RED.
- [ ] Implement the separate method-independent paper scenario validator and
  add one development and one evaluation configuration per family.
- [ ] Re-run schema tests and require PASS without launching ROS/Gazebo.

### Task 6: Statistics pipeline

**Files:**
- Create: `Modules/paper_benchmark/analysis/__init__.py`
- Create: `Modules/paper_benchmark/analysis/benchmark_analysis.py`
- Create: `Modules/paper_benchmark/analysis/analyze_benchmark.py`
- Create: `Modules/paper_benchmark/test/fixtures/analysis_trials/**`
- Create: `Modules/paper_benchmark/test/test_analysis.py`

- [ ] Write fixture-based failing tests for paper-grade filtering,
  `INVALID_TRIAL`, infrastructure separation, null preservation, O/T grouping,
  stage counts, failure distribution, and Wilson intervals.
- [ ] Run `python3 -m unittest Modules.paper_benchmark.test.test_analysis -v`
  and verify RED.
- [ ] Implement trial loading and the five required CSV outputs using the
  Python standard library.
- [ ] Re-run focused tests and require PASS.

### Task 7: Plotting pipeline

**Files:**
- Create: `Modules/paper_benchmark/analysis/plot_benchmark.py`
- Create: `Modules/paper_benchmark/test/test_plotting.py`
- Modify: `Modules/paper_benchmark/package.xml`
- Modify: `Modules/paper_benchmark/README.md`

- [ ] Write failing tests that generate plots only from fixture CSV files and
  require both PNG and PDF for E2E, funnel, family, failure, and cost figures.
- [ ] Run the focused test and verify RED or an explicit missing matplotlib
  dependency.
- [ ] Implement restrained matplotlib plots with no embedded smoke values.
- [ ] Re-run and require all ten output artifacts.

### Task 8: Full static freeze verification and candidate commit

**Files:**
- Modify: `manifests/paper-artifact-lock.json`
- Modify: `docs/PAPER_ARTIFACT.md`
- Modify: `Modules/paper_benchmark/README.md`

- [ ] Run all repository lightweight unit/static tests, schema validation,
  GT audit, RBP naming audit, active runtime path audit, artifact lock audit,
  secret scan, Python/XML/YAML/bash syntax, and `git diff --check`.
- [ ] Verify `Ground/` tree hash and all frozen M1/M2/M4/M5 numeric parameter
  hashes remain unchanged relative to `4c8f438` except the explicitly allowed
  orchestration/interface files.
- [ ] Do not run a formal matrix. Run at most one development smoke only if a
  GT-isolation property cannot be proven statically.
- [ ] Commit the candidate locally, do not push/tag/release, and report only
  `READY_FOR_CLEAN_BUILD` or `BLOCKER`.
