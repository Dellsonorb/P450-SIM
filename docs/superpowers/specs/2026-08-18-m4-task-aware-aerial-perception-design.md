# M4 Task-Aware Aerial Perception Design

## Scope and frozen baselines

M4 starts after M3.2 stabilization and does not alter either frozen baseline:

- Ground generic fixes: `f452de316a11abd9259ce1139b37d7edc1625e31`
  (`baseline/ground-m32-stable`), verified with a Melodic catkin build,
  64 navigation tests, 14 pick tests, and one real Gazebo full-pick rostest.
- P450/M2/M3: `d19ed69b01004486b6a536bef45cbaa93328931d`
  (`baseline/p450-m3.2-stable`), with the immutable M3.1 results and the six
  targeted M3.2 smoke records. The package unit baseline is 88/88.

M4 will not change the M3.1 scenarios, result tree, perception thresholds,
navigation safety thresholds, Ground refine estimator, or pick geometry. It
adds a Noetic-side approach advisor that is wire-compatible with the frozen
Ground downstream.

## Alternatives considered

1. Patch the Ground `approach_pose_generator` in place. This was rejected
   because it would mix a research method with the stable Ground baseline.
2. Copy the complete Ground approach implementation into P450. This was
   rejected because safety fixes would diverge between two copies.
3. Add a P450-side task-aware node that consumes the same coarse pose and
   publishes the same approach/status interfaces. This is selected: the node
   reuses the frozen costmap, path, footprint, and target-sweep interfaces,
   while its new candidate lattice and downstream-feasibility score remain
   isolated in one package.

## Data flow

```text
M1 pose + quality
       |
       v
M2 TF bridge (validated odom pose, immutable measurement key)
       |
       v
Ground orchestrator coarse-pose handoff (accepts pose, refreshes request stamp)
       |
       v
M4 source-key relay (unchanged pose + seq + bounded delay handshake)
       |
       v
M4 task-aware approach advisor
  | candidate lattice around Brick
  | hard feasibility gates
  | deterministic ranking
       |
       v
/bunker/approach_pose + /bunker/approach_status
       |
       v
frozen move_base -> stable stop -> frozen Refine -> frozen Pick
```

The M4 launch disables only the P450 overlay's pose-only approach node. Its
default remains enabled, so all existing M2/M3 launches retain byte-for-byte
runtime behavior unless M4 is explicitly selected. Ground source code is not
modified.

## 1. Candidate representation

An internal `ApproachCandidate` has:

- `identifier`: deterministic ID such as `radial_045` or `direct`;
- `x`, `y`, `yaw`: candidate BUNKER pose in `odom`;
- `work_distance`: Brick-to-AUBO-base radial working distance;
- `heading_source`: `brick_radial` or `direct`;
- `priority`: stable tie-break value;
- the source `(secs, nsecs, seq)` measurement key.

The candidate set contains `brick_yaw + k*pi/4`, `k=0..7`, plus the current
BUNKER-to-Brick direct bearing when it is not a duplicate. Every candidate
faces the Brick. The pose-only baseline's direct, long-axis, and short-axis
candidates are a strict subset.

Each evaluated candidate adds a structured record containing all hard-gate
results, path length, initial turn, manipulation metrics, observability
metrics, total score, and zero or more stable rejection reason codes.

## 2. Task-feasibility decision and score

The decision is fail-closed. A candidate is feasible only when all evidence is
present and all of these gates pass:

1. `FOOTPRINT_COLLISION`: the padded BUNKER footprint is clear at the goal;
2. `NO_GLOBAL_PLAN`: frozen `/move_base/make_plan` returns a non-empty path;
3. `TARGET_SWEEP_COLLISION`: the interpolated footprint never intersects the
   padded Brick along the path;
4. `MANIPULATION_UNREACHABLE`: the uncertainty-expanded Brick position in the
   predicted AUBO base frame remains inside the frozen reach/lateral envelope;
5. `REFINE_NOT_OBSERVABLE`: the uncertainty-expanded Brick position remains
   inside the conservative Ground D435 refine envelope validated by the
   existing 25-pose robustness experiment;
6. `EVIDENCE_MISSING` or `INVALID_EVIDENCE`: any missing, stale, non-finite,
   mismatched, or malformed input rejects the candidate or the whole request.

The planner gate additionally validates the path frame, every pose/quaternion,
its start position, terminal position and terminal yaw. The exact requested
start and goal are appended to collision sampling so a planner response cannot
omit the final in-place turn. Every interpolated pose is checked against a
fresh costmap with the padded BUNKER footprint, and the selected candidate is
replanned and revalidated against the newest admissible snapshot immediately
before publication. The service call has a wall-time bound; a hung planner
rejects the request and cannot release a navigation goal.

No soft score may compensate for a failed hard gate. Feasible candidates are
ranked by the lower-is-better deterministic score:

```text
0.45 * normalized_path_length
+ 0.15 * normalized_initial_turn
+ 0.25 * manipulation_conditioning_cost
+ 0.15 * refine_observability_cost
+ deterministic_priority_epsilon
```

Manipulation conditioning favors the preferred working radius, low lateral
offset, and a Brick long axis requiring less wrist rotation. Observability
cost is the inverse normalized clearance to the conservative refine-envelope
boundaries. The exact components and all rejected candidates are published;
the score is therefore auditable rather than learned.

If no candidate survives, the node publishes `REJECTED/NO_TASK_FEASIBLE_CANDIDATE`,
sends no move_base goal, and does not permit timeout-based continuation.

## 3. Information sources

| Information | Source | Use |
|---|---|---|
| Brick pose and measurement key | M2 bridge/one-shot path plus M4 restamp handshake | Candidate geometry and identity |
| Position/yaw spread | exactly matched M1 quality metadata | Robust manipulation/observability margins |
| Current BUNKER pose | `odom <- base_link` TF at planning time | Direct bearing and travel/turn cost |
| Occupancy and footprint | frozen move_base global costmap and Ground footprint config | Candidate collision gate |
| Path | frozen `/move_base/make_plan` | Reachability, path length, target sweep |
| Brick dimensions/sweep padding | Ground `f452de31` approach config | Low-profile target protection |
| AUBO envelope | Ground `work_distance/reach_min/reach_max/lateral_limit` | Robust kinematic feasibility |
| D435 refine envelope | conservative subset of Ground 25-pose robustness results | Post-arrival refine observability |

The D435 v1 model deliberately uses the validated conservative envelope rather
than a new camera or neural model. A future method may replace this information
source, but that is outside M4's first implementation.

## 4. Relationship to Pose-only Approach

The M4 node is a wire-compatible replacement, not a modification:

- Ground handshake input: `/m2/approach_known_brick_pose` plus the original
  `/m3/coarse_pose` (`geometry_msgs/PoseStamped`);
- keyed advisor input: `/m4/keyed_approach_known_brick_pose`, carrying the
  original M1/M2 `(secs,nsecs,seq)` only after the frozen Ground state machine
  has accepted an unchanged copy of that pose;
- matched quality: `/ground_pick/aerial_perception_quality`
  (`std_msgs/String` JSON);
- selected pose: `/bunker/approach_pose` (`PoseStamped`, `frame_id=odom`);
- downstream lifecycle: `/bunker/approach_status` with the existing
  `APPROACH_GENERATED -> NAVIGATING -> ARRIVED` and failure states;
- new audit: `/m4/task_feasibility` JSON and `/m4/candidate_markers`.

The frozen Ground orchestrator, move_base, controller handoff, D435 refine,
MoveIt, AG95, and Lift logic continue to consume their existing interfaces.
M4 neither publishes `/brick_pose` nor triggers manipulation directly.

## Failure handling

- Pose/quality must match exactly by `(secs,nsecs,seq)` and be finite.
- The task-aware launch waits for Ground, source-key relay, and advisor READY
  states before releasing the non-latched one-shot coarse pose.
- Each source key is processed once; repeats become `DUPLICATE_IGNORED`.
- Unmatched raw quality records are audit diagnostics only and can never emit a
  Ground lifecycle rejection. A keyed Ground request without matching quality
  does fail closed after the bounded official-pair timeout.
- Costmap, move_base, make-plan, and TF readiness are bounded by explicit
  timeouts.
- Costmap frame/stamp/origin and planning TF frame/time/planarity are validated
  before they can serve as hard-gate evidence.
- A planning rejection sends no navigation goal.
- Navigation timeout/non-success cancels the goal and publishes
  `NAVIGATION_FAILED`; Ground's existing state machine prevents Refine/Pick.
- ROS shutdown cancels an active move_base goal.

## 5. Minimal functional verification

No paper matrix is run. Four directed scenarios are sufficient:

1. `clear_nominal`: all criteria are available; an aligned low-cost candidate
   is selected and BUNKER arrives.
2. `direct_blocked_side_open`: a real local obstacle invalidates the direct
   candidate while a radial side candidate remains path-feasible; M4 selects
   the alternate and the frozen downstream completes at least one Lift.
3. `edge_yaw60_reachable`: a previously difficult high-yaw O1T0 Brick remains
   inside the conservative refine/manipulation envelope and completes the
   targeted chain without threshold relaxation.
4. `traversal_barrier_reject`: the real T1 barrier removes all safe paths;
   M4 reports per-candidate reasons, publishes no navigation goal, and never
   starts Refine/Pick.

Artifacts record source commits/hashes, scenario geometry, source key,
candidate table, selected candidate, navigation terminal state, refine/pick
terminal state when applicable, and relevant logs/screenshots. These are
functional smoke records, not replacement M3 benchmark results.
