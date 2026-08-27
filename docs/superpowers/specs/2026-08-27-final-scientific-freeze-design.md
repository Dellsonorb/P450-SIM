# Final Scientific Freeze Design

Date: 2026-08-27

## Scope

This freeze removes simulator target-state information from runtime decisions,
finishes the public RBP terminology, and prepares scenario, statistics, and
plotting tools for later paper experiments. It does not change M1/M2/M4/M5
algorithms, Ground navigation, D435 refine, MoveIt grasp behavior, AG95 safety
limits, M4 weights, or RBP ranking numbers. No formal benchmark is run.

## Ground-truth information boundary

Every Gazebo ground-truth use belongs to exactly one category:

- `EGO_STATE`: simulated P450/BUNKER self-localization. This is an explicit
  perfect-localization assumption shared by every baseline.
- `PRE_TRIAL`: existence, spawn pose, obstacle presence, and side-up settling
  checks before a one-way `t0` latch.
- `EVALUATOR`: read-only pose, error, displacement, lift, and outcome
  measurement after `t0`. Evaluator outputs are not subscribed to by runtime
  control nodes.
- `FORBIDDEN`: Brick/obstacle truth used by perception, M5, M4, RBP,
  navigation, planning, grasp, attachment, or a control-state transition.

The lifecycle is:

`BOOTSTRAP -> PRE_TRIAL_VALIDATION -> t0 -> ROBOT_EXECUTION -> EVALUATOR`.

`t0` is a one-way latch emitted immediately before the perception/task source
is allowed to execute. Pre-trial GT monitors close their Gazebo subscriptions
at that boundary. A physical anomaly observed by a separate evaluator after
`t0` may mark the trial `INVALID_TRIAL`, but its output is data-only and cannot
cancel, advance, retry, or retarget the runtime state machine.

Runtime manipulation completion and scientific retrieval outcome are separate:

- `runtime_task_state` is derived only from planning/controller/action/contact
  contracts and is allowed to stop the mission safely;
- `evaluator_task_outcome` is derived from read-only GT after runtime terminal
  state and is consumed only by result normalization.

## Manipulation isolation

The frozen Ground tree stays byte-identical. Noetic/Gazebo 11 scientific
isolation replacements live in `Modules/system_baseline_freeze` and are
selected only by the compatibility launch/build layer.

- Startup stow never calls `/gazebo/get_model_state`. Its always-present ground
  guard and chassis-contained target protect bootstrap motion. A Brick
  collision object is added only when a finite, fresh task/perception
  `PoseStamped` is available; absence of such a pose during bootstrap never
  causes a scenario/GT pose to be substituted.
- Guarded attachment never reads Brick `Model::WorldPose()`. It requires valid
  AG95 opening, bilateral pad contact on the Brick, opposed contact normals,
  bounded penetration, and contact enclosure measured from pad/contact
  geometry. Robot pad link pose is own-mechanism geometry, not target truth.
- The scientific pick executable treats successful planned lift trajectory and
  guarded contact attachment as runtime completion. It does not query Brick
  world height.
- A scientific Ground orchestrator consumes that runtime completion only. A
  separate evaluator records physical lift and retrieval success without a
  command interface.

## Paper runtime guard

The paper orchestrator owns an information-boundary policy guard. Before `t0`,
Brick/obstacle model state can be read only for pre-trial validation. After
`t0`, only P450/BUNKER ego-state reads are accepted in runtime code. Target and
obstacle reads are available only inside an explicit result-evaluation scope.
Any unexpected post-`t0` decision-side query fails closed as infrastructure
invalid instead of returning data.

Shared-world preflight validates initial geometry before `t0`. It no longer
projects the Brick GT into the camera after takeoff; camera sampling is released
from relay readiness, CameraInfo, TF, and the actual perception pipeline.

## RBP terminology

The scientific method name is `Reachability-Based Base Placement (RBP)` and
the benchmark key is `rbp`. `Modules/baselines/irm_base_placement` remains only
as a legacy implementation path. The 36-sample candidate set, offline sampled
IK reachability map, joint-margin representation, ranking values, and Ground
feasibility filters remain numerically unchanged.

## Scenario preparation

Canonical physical scenarios are method-independent. Mutable development
scenarios live under `paper_experiments/pilot/development`; frozen evaluation
candidates live under `paper_experiments/formal/evaluation`. Each document
records O/T factors, side-up Brick geometry, static obstacle geometry, UAV
viewpoints, sensor identity, deterministic seed, and a geometric scientific
property. It never predicts an algorithm result.

The canonical families are `O0T0`, `O1T0`, `O0T1`, `O1T1`, and `T2`.
Occluders are placed outside the BUNKER approach corridor when T is zero;
traversability blockers do not rely on changing the perception threshold.

## Analysis and plotting

The analysis package reads only completed trial directories. A trial enters
formal denominators only when its manifest is paper-grade, infrastructure is
complete, and it is not `INVALID_TRIAL`. Missing measurements stay null/NaN.
Infrastructure failures are reported separately from scientific failures.
Wilson 95% intervals provide a simple, auditable binomial interval.

CSV outputs are `summary.csv`, `method_summary.csv`,
`scenario_summary.csv`, `stage_success.csv`, and
`failure_distribution.csv`. Plotting reads those files and emits PNG and PDF
without embedded result constants.

## Completion gate

The candidate may be reported only as `READY_FOR_CLEAN_BUILD` after unit,
schema, GT-consumer, RBP naming, active-path, artifact-lock, diff, and secret
checks pass. Clean build and paper-grade smoke are deliberately deferred to the
new SSD. The state `PAPER READY` is out of scope.
