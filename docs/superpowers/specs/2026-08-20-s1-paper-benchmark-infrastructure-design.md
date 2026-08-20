# S1 Paper Benchmark Infrastructure Design

**Date:** 2026-08-20
**Status:** Approved for implementation
**Scope:** Minimum runnable benchmark infrastructure only

## 1. Goal and invariants

Create an independent `Modules/paper_benchmark` package that can validate one
scenario, select one of four frozen method adapters, run one trial, normalize
its metrics, and emit an auditable manifest.

The package is an orchestration and evidence layer. It must not modify the
P450 perception, M3/M4/M5, Ground navigation, refine, MoveIt, AG95, safety
thresholds, or algorithm parameters. The frozen modules remain the execution
authority.

Two execution modes are explicit:

- `benchmark`: a fresh ROS master, Gazebo, PX4 SITL, MAVROS, and Ground overlay
  process tree is created for each trial and fully destroyed afterward. Gazebo
  reset and ROS-master reuse are forbidden. A successful run may be marked
  `paper_grade=true` only after clean teardown is proven.
- `development`: an existing environment may be reused. Every result is marked
  `paper_grade=false`, `non_paper_grade=true`, and records which resources were
  reused.

## 2. Package boundary

All new runtime code lives in `Modules/paper_benchmark`. The package contains:

- strict YAML schema validation and canonical input hashing;
- a small adapter registry for the four fixed baselines;
- a process supervisor and single-trial state machine;
- normalized metrics and failure classification;
- provenance and artifact hashing;
- the `run_benchmark.py` command-line entry point;
- one real `task_aware` clear-side-up demo configuration.

The first milestone defines all four adapters but dynamically validates only
one. It does not build a matrix runner, Docker orchestrator, scheduling system,
or new visualization subsystem.

## 3. Scenario schema

`scenario.yaml` has `schema_version: 1` and rejects unknown or missing fields.
All numeric values must be finite. Its canonical form is serialized with
sorted keys and compact separators, then SHA-256 hashed.

Required shape:

```yaml
schema_version: 1
id: clear_nominal_side_up
environment:
  type: clear
  obstacle_density: none
  task_region:
    center: [1.3, 0.0]
    size: [4.0, 4.0]
  brick:
    frame: world
    pose: [1.3, 0.0, 0.0575, 0.0]
    orientation_mode: side_up
    dimensions: [0.240, 0.115, 0.053]
  obstacles: []
perception:
  sensor_profile: p450_d435_mid360
  viewpoint_count: 3
  viewpoints:
    - id: north_center
      world_pose: [1.30, 1.80, 1.26, -1.3507963267948966]
      command_pose: [0.00, 0.00, 1.05, -1.3507963267948966]
    - id: north_east
      world_pose: [1.95, 1.70, 1.26, -1.7159977765830698]
      command_pose: [0.65, -0.10, 1.05, -1.7159977765830698]
    - id: corridor_east
      world_pose: [4.35, 0.00, 1.26, 3.141592653589793]
      command_pose: [3.05, -1.80, 1.05, 3.141592653589793]
task:
  method: task_aware
```

The first schema supports box obstacles only. Every obstacle contains `id`,
`role`, `geometry: box`, `pose: [x,y,z,yaw]`, and `size: [x,y,z]`.
`viewpoint_count` must equal the number of viewpoints. The initial baseline
requires `orientation_mode: side_up` and the frozen physical dimensions.

## 4. Baseline schema and adapter contract

`baseline.yaml` is a controlled registry, not a shell-command injection point:

```yaml
schema_version: 1
methods:
  ground_only: {adapter: ground_only}
  pose_only_uav: {adapter: pose_only_uav}
  aerial_bev: {adapter: aerial_bev_single_candidate}
  task_aware: {adapter: task_aware}
```

Unknown method names, adapter names, and fields are rejected. The semantics are
fixed:

- `ground_only`: Ground initial discovery followed by frozen downstream.
- `pose_only_uav`: P450 pose followed by the frozen single Pose-only approach.
- `aerial_bev`: the same single Pose-only approach, audited/gated by the frozen
  `AerialEvidenceEvaluator`; it does not use M4 multi-candidate selection.
- `task_aware`: P450 pose + M5 evidence + M4 task-aware selection followed by
  frozen Ground downstream.

Each adapter implements:

```python
validate(scenario, context) -> None
build_command(context) -> ProcessSpec
terminal_contract() -> TerminalContract
extract_metrics(trial_dir) -> dict
```

Adapters emit commands from vetted code, never from scenario YAML. The first
dynamic demo uses `system_baseline_freeze/scripts/run_baseline_smoke.bash` for
`task_aware`; the other adapters are registered and schema-valid but marked
`dynamic_demo_validated: false` until a later milestone runs them.

## 5. Trial lifecycle

The state machine is:

```text
CREATED -> VALIDATED -> PREPARED -> STARTING_MASTER -> STARTING_STACK
        -> READY -> RUNNING -> TERMINAL -> COLLECTING -> TEARDOWN
        -> VERIFIED -> COMPLETE
```

Any error transitions to `FAILED` and then mandatory teardown. Lifecycle state
changes are appended to `lifecycle.jsonl` with wall time, monotonic time, and
reason.

In benchmark mode, the supervisor:

1. creates a never-before-used trial directory;
2. allocates unique ROS/Gazebo master ports and records them;
3. starts a new `roscore` in a new POSIX session/process group;
4. waits for the master before starting the selected frozen adapter;
5. enforces startup, task, and teardown timeouts;
6. collects evidence before teardown;
7. sends `SIGINT`, then `SIGTERM`, then `SIGKILL` after bounded grace periods;
8. verifies every member of each owned POSIX process group is gone and owned
   ports are no longer listening.

The frozen single-P450 launch has fixed PX4/MAVROS/Gazebo-MAVLink ports. The
S1 runner does not rewrite that frozen launch: it fail-closes unless those
documented TCP/UDP ports are free before the trial, records their roles, and
verifies they are free after teardown. Paper-grade trials are therefore
sequentially isolated; parallel port remapping is outside this milestone.

The adapter's existing frozen launch starts Gazebo, PX4 SITL, MAVROS, and the
Ground overlay under the isolated ROS/Gazebo environment. The supervisor does
not issue reset services. In development mode the supervisor may omit a new
master and inherit the current environment, but records that reuse.

## 6. Metrics and failure semantics

`metrics.json` uses `null` for unavailable values, never zero. It includes:

- perception: detection success, coarse pose error, map coverage, and
  free/occupied/unknown ratios;
- navigation: approach generation, success, XY/yaw error, path length, and
  duration;
- manipulation: refine success/error, planning success, grasp success, and
  lift height;
- end-to-end: retrieval success, total task time, and failure stage.

Scientific failure stages are restricted to:

`PERCEPTION_FAILED`, `NO_FEASIBLE_APPROACH`, `NAVIGATION_FAILED`,
`REFINE_FAILED`, `PLANNING_FAILED`, `GRASP_FAILED`, `LIFT_FAILED`, and
`SAFETY_REJECTED`.

Infrastructure failures are not misclassified as scientific failures. They use
`trial_status: INFRASTRUCTURE_FAILED`, leave `failure_stage: null`, and record
the lifecycle state, timeout, and child exit codes.

An algorithm/task failure may still be a valid paper-grade observation when
the terminal artifacts, runtime/scenario binding, provenance, snapshots, and
teardown are complete. Frozen acceptance success is the demo success criterion,
not the definition of execution grade.

## 7. Provenance and evidence

Each trial directory contains at least:

```text
scenario.yaml                 canonical input copy
baseline.yaml                 canonical adapter registry copy
lifecycle.jsonl               state transitions
runner.log                    benchmark supervisor output
raw/                          frozen adapter outputs
metrics.json                  normalized metrics
provenance.json               source/runtime/environment identity
rosgraph.txt                  nodes, topics and connections
tf.yaml                       TF snapshot or explicit capture failure
parameters.yaml               ROS parameter snapshot or explicit capture failure
environment.json              host, ROS/Gazebo/PX4 and port identity
manifest.json                 final trial record
SHA256SUMS                    every retained artifact except itself
```

Provenance records the repository HEAD/tree state and dirty paths, byte hashes
for all runtime/publication source roots, identities and runtime artifact hashes
for external PX4/Prometheus/overlay components, exact command, the allowlisted
environment actually observed from the runtime process group, scenario and
baseline hashes, ROS/Gazebo/MoveIt/PX4 identities, ROS graph/TF/parameters,
process IDs and exits, wall/ROS timestamps, artifact hashes, and teardown
result. The hashed scenario is also compared with rendered geometry, the full
three-view command sequence, and M5 view snapshots. A manifest cannot be
paper-grade if those bindings are incomplete, required snapshots are missing,
the repository is dirty at launch, or teardown is incomplete.

Existing screenshots and visual artifacts emitted by the frozen demo are
hashed and indexed. Automated screenshot capture for every baseline is outside
this minimum milestone.

## 8. Testing and demo acceptance

Development proceeds test-first. Unit and subprocess integration tests cover:

- strict scenario/baseline parsing and canonical hashes;
- adapter registry semantics, especially `aerial_bev_single_candidate`;
- lifecycle ordering, timeout, process-group teardown, and mode grading;
- metric extraction/failure classification;
- provenance consistency and artifact hashes;
- CLI dry validation and one real `task_aware` clear-side-up demo.

The demo passes only if the frozen acceptance output reports a successful
physical lift, normalized metrics are complete, provenance is internally
consistent, and benchmark-mode teardown is clean. The milestone does not run a
scenario matrix or claim paper-scale statistics.

## 9. Self-review decisions

- Full isolation is enforced by runtime behavior, not just a YAML label.
- Scientific and infrastructure failures remain separate.
- Development reuse can never be promoted to paper-grade.
- YAML never controls arbitrary executables.
- All four baseline meanings are fixed; only one is dynamically certified in
  this phase.
- Frozen-source edits are unnecessary and prohibited.
