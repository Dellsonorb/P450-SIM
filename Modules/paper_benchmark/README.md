# S1 Paper Benchmark Infrastructure

This package is an orchestration and evidence layer around the frozen P450,
M5, M4, and Ground downstream. It does not implement or tune perception,
navigation, approach generation, refine, MoveIt, or grasp algorithms.

## First milestone

The v1 schemas define four controlled baseline adapters:

| Method | Fixed meaning | S1 dynamic demo |
|---|---|---|
| `ground_only` | Ground initial discovery → frozen downstream | Not yet run |
| `pose_only_uav` | P450 pose → one frozen Pose-only approach → downstream | Not yet run |
| `aerial_bev` | the same one Pose-only approach, audited/gated by `AerialEvidenceEvaluator` | Not yet run |
| `task_aware` | P450 pose + M5 evidence + M4 multi-candidate selection → downstream | `clear_nominal_side_up` |

`aerial_bev` never invokes M4 multi-candidate generation or the task-aware
scorer. YAML selects a registered adapter; it cannot provide a shell command.

## Validate inputs

From the repository root:

```bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=Modules/paper_benchmark/src \
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --trial-dir /tmp/s1-validation-must-not-exist \
  --mode benchmark --validate-only
```

Validation is side-effect free: the trial directory must not be created.

## Development demo

Development mode may reuse the currently configured ROS/Gazebo environment:

```bash
PYTHONPATH=Modules/paper_benchmark/src \
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --trial-dir /tmp/s1-development-$(date +%Y%m%d-%H%M%S) \
  --mode development
```

Every development result is permanently marked `non-paper-grade`, even if the
task succeeds.

## Paper-grade isolated demo

Commit all source changes first, stop unrelated simulations, and use a new
directory outside the Git worktree so the frozen runner can independently
verify a clean repository:

```bash
PYTHONPATH=Modules/paper_benchmark/src \
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --trial-dir /tmp/s1-task-aware-$(date +%Y%m%d-%H%M%S) \
  --mode benchmark
```

Benchmark mode starts a private ROS master and assigns explicit Gazebo/PX4/
MAVLink ports. The frozen adapter starts Gazebo, PX4 SITL, MAVROS, and Ground
overlay in that environment. On every exit path the runner applies bounded
`SIGINT → SIGTERM → SIGKILL` cleanup and verifies its ports are closed. It does
not call Gazebo reset services or reuse a ROS master.

## Trial record

Every trial contains canonical input copies, `lifecycle.jsonl`, child logs,
frozen raw results, normalized `metrics.json`, ROS graph/TF/parameter snapshots,
environment and source identity, `manifest.json`, and `SHA256SUMS`. Missing
values remain JSON `null`; they are not replaced by zero.

Scientific task failures use only:

- `PERCEPTION_FAILED`
- `NO_FEASIBLE_APPROACH`
- `NAVIGATION_FAILED`
- `REFINE_FAILED`
- `PLANNING_FAILED`
- `GRASP_FAILED`
- `LIFT_FAILED`
- `SAFETY_REJECTED`

Runtime/bootstrap/teardown failures are recorded separately as
`INFRASTRUCTURE_FAILED`; they are never counted as an algorithm failure.

This first milestone runs one baseline demo only. It intentionally has no
matrix scheduler, Docker orchestration, paper-scale statistics, or new capture
framework. Existing visual evidence emitted by the frozen task-aware runner is
retained and hashed when present.
