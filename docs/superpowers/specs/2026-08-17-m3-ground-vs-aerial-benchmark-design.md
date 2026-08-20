# M3 Ground-only vs P450-assisted Benchmark Design

## Goal and frozen boundary

Build a deterministic 15-pair Gazebo 11 benchmark that measures the task-level
effect of replacing Ground initial Discovery with P450 aerial perception.  It
does not change perception, Approach, navigation, refinement, manipulation, or
safety thresholds.  M1, M2, and Ground authority commit
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400` remain read-only inputs.

Each scenario is run in this order:

1. `ground`: Ground 9-view Discovery produces the initial coarse pose.
2. `aerial`: P450 M1 perception and the M2 TF bridge produce the initial coarse
   pose.

The brick, obstacle geometry, initial BUNKER pose, and downstream configuration
are byte-identical within a pair.  Only the coarse-perception source differs.

## Runtime architecture

A new `ground_aerial_benchmark` package owns only experiment composition,
measurement, and evidence.  It creates one ROS master and one Gazebo 11 world
per trial.  A generated Noetic overlay symlinks the required packages from the
clean Ground authority and uses the already validated M2 Gazebo 11 mobile-base
compatibility plugin.

The shared downstream is the frozen Ground pipeline:

`coarse pose -> Approach generator -> move_base + rear-heading safety gate ->
stable stop -> Ground D435 refine -> MoveIt + AG95 pick -> lift`

Both strategies feed the same non-latched benchmark handoff topic exactly
once.  A source adapter accepts only a terminal, quality-gated result from the
selected initial-perception chain and records its original measurement stamp.
No artificial pose or forced perception result is permitted.

For `ground`, the existing V0.4 Step 2 Discovery node executes all nine search
views through MoveIt/FollowJointTrajectory.  Discovery initially uses a fixed
Gazebo model because the validated mobile compatibility model intentionally
holds the arm kinematic during navigation.  After accepted Discovery or final
rejection, the search launch is stopped.  On acceptance the fixed model is
deleted and the exact shared mobile runtime is spawned at the audited initial
pose before the coarse pose is released.  Thus no search-arm state leaks into
the downstream comparison.

For `aerial`, the frozen P450 M1 pipeline, explicit `world -> map -> odom`
calibration, M2 bridge, and one-shot relay provide the coarse pose.  P450 lands
at its remote launch/viewpoint location after acquisition so it cannot affect
BUNKER navigation or manipulation.  Its flight time and Gazebo-ground-truth
path length are recorded separately.

## Scenarios and physical occlusion

The matrix contains exactly five `Easy`, five `Medium`, and five `Hard`
scenarios.  Each entry specifies brick pose, P450 spawn/viewpoint, and zero or
one static box occluder.

- Easy has no occluder and a fully exposed brick.
- Medium uses a narrow, low wall near the brick that clips some Ground search
  views while leaving other search views and the aerial side/top view clear.
- Hard uses a wider wall that blocks the initial Ground line of sight but does
  not cover the aerial view.  The wall remains present for navigation and
  refinement; it is never removed after initial perception.

Every occluder has visual and collision geometry in the shared world.  The
BUNKER laser must observe it through the existing ObstacleLayer.  Scenario
preflight rejects model intersections, a blocked P450 camera ray, or an
occluder configuration with no safe Ground approach candidate.  Scenario
classification is fixed before the 15x2 acceptance run; it is not rewritten
from observed results.

## Measurement and fairness rules

The trial monitor records:

- initial detection success, source terminal status, and source measurement
  key/stamp;
- coarse XY, Z, position, and pi-equivalent yaw error against Gazebo truth;
- coarse perception/search time;
- Approach, navigation, refine perception, planning, grasp, lift, and
  end-to-end success;
- approach pose, final BUNKER pose, navigation XY/yaw error, total time to
  physical lift, and failure stage;
- aerial-only flight time, integrated 3-D flight distance, landing state, RGB
  and Depth frame counts.

`total_task_time` is measured from trial readiness to physical lift or terminal
failure for both strategies.  P450 landing completion is recorded as a
separate safety-terminal duration, so the task-time comparison has the same
endpoint.  Failures are fail-closed and no downstream node receives a coarse
pose after initial rejection.

The aggregate report groups results by difficulty and strategy, includes
rates, error/time distributions, failure-stage counts, paired deltas, and the
representative/worst cases.  A quantitative P450 benefit is declared only when
P450 has a positive end-to-end success-rate delta in Medium or Hard and the
paired evidence proves identical scenario geometry and downstream sources.

## Evidence and validation

Pure unit tests cover scenario validation, one-shot source gating, metric
aggregation, paired fairness, benefit classification, and fail-closed
provenance.  Contract tests verify launch composition and forbid threshold
overrides or manual coarse-pose publishers.  Runtime development uses one
Easy, one Medium, and one Hard pair before the full matrix.

Each trial preserves inputs, logs, result JSON, Ground overlay manifest, source
hashes, Git commits, package-tree hashes, ROS/Gazebo/MoveIt versions, launch
command, and artifact SHA-256 values.  The matrix manifest requires exactly 30
unique successful runner completions (15 scenarios x 2 strategies) even when
the task outcome is a valid perception rejection.  Representative Gazebo and
RViz images are bound to terminal trial records and exact source provenance.

M3 milestone completion requires the full 15x2 run plus one final regression:
M1 tests/build, M2 tests, M3 tests/build, overlay build, XML/Python/shell
checks, Ground authority cleanliness/hash, and evidence validation.
