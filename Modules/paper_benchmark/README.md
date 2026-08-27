# S1 Paper Benchmark Infrastructure

This package is an orchestration and evidence layer around the frozen P450,
M5, M4, and Ground downstream. It does not implement or tune perception,
navigation, approach generation, refine, MoveIt, or grasp algorithms.

## First milestone

The v1 schemas define five controlled baseline adapters:

| Method | Fixed meaning | S1 dynamic demo |
|---|---|---|
| `ground_only` | Ground initial discovery → frozen downstream | `clear_nominal_side_up` |
| `pose_only_uav` | P450 pose → one frozen Pose-only approach → downstream | `clear_nominal_side_up` |
| `aerial_bev` | the same one Pose-only approach, audited/gated by `AerialEvidenceEvaluator` | `clear_nominal_side_up` |
| `rbp` | P450 pose → sampled AUBO i5 IK/reachability candidates → common Ground safety/downstream | directed clear + obstacle only |
| `task_aware` | P450 pose + M5 evidence + M4 multi-candidate selection → downstream | `clear_nominal_side_up` |

`aerial_bev` never invokes M4 multi-candidate generation or the task-aware
scorer. YAML selects a registered adapter; it cannot provide a shell command.
The external `rbp` adapter never starts M5/M4 and ranks only offline MoveIt IK
reachability/joint margin before Ground travel tie-breaks.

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

Benchmark mode starts private ROS and Gazebo masters. The frozen adapter starts
Gazebo, PX4 SITL, MAVROS, and Ground overlay in that environment. Its frozen
PX4/MAVLink ports are audited free before and after the sequential trial. On
every exit path the runner applies bounded `SIGINT → SIGTERM → SIGKILL`
cleanup to the complete owned process groups and verifies no group member or
owned/fixed port remains. It does not call Gazebo reset services or reuse a ROS
master.

## Trial record

Every trial contains canonical input copies, `lifecycle.jsonl`, child logs,
frozen raw results, normalized `metrics.json`, ROS graph/TF/parameter snapshots,
environment and source identity, `manifest.json`, and `SHA256SUMS`. Missing
values remain JSON `null`; they are not replaced by zero.

The hashed three-view scenario is checked against the renderer output, the
executed viewpoint sequence, and all M5 snapshots before a run can be graded.
Paper grade describes execution/provenance validity, independently of whether
the scientific task succeeds; task outcome remains in `trial_status` and
`failure_stage`.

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

The runner intentionally has no distributed scheduler, Docker orchestration,
or new capture framework. Existing visual evidence
emitted by the frozen runtime is retained and hashed when present.

## Frozen experiment splits

`config/paper_experiments/pilot/` is the development split and
`config/paper_experiments/formal/` is the evaluation split. Each contains the
five canonical families `O0T0`, `O1T0`, `O0T1`, `O1T1`, and `T2`. The formal
files become immutable at the candidate freeze and must never be used to tune
M4, RBP, perception, or Ground parameters. These configurations have not been
run by this freeze task.

## Statistics and plots

After paper-grade trial directories have been copied to the new artifact SSD:

```bash
export PYTHONPATH="$PWD/Modules/paper_benchmark/src"

python3 Modules/paper_benchmark/analysis/analyze_benchmark.py \
  /media/$USER/P450_PAPER/trials \
  --output-dir /media/$USER/P450_PAPER/analysis/freeze-01

python3 Modules/paper_benchmark/analysis/plot_benchmark.py \
  --analysis-dir /media/$USER/P450_PAPER/analysis/freeze-01 \
  --output-dir /media/$USER/P450_PAPER/figures/freeze-01
```

The analyzer writes `summary.csv`, `method_summary.csv`,
`scenario_summary.csv`, `stage_success.csv`, and
`failure_distribution.csv`. Empty measurements remain empty/`null`, not zero.
Non-paper-grade, infrastructure-failed, and invalid trials are retained in the
trial table but excluded from scientific denominators. Binomial rates include
success counts, valid totals, and 95% Wilson intervals. The plotter reads these
tables and emits five figure classes as both PDF and PNG; no current smoke
number is embedded in plotting code.

Ground-truth policy and its executable consumer inventory are documented in
[`../../docs/GT_INFORMATION_POLICY.md`](../../docs/GT_INFORMATION_POLICY.md).
