# M5 Step 2 Aerial Evidence Integration Design

Date: 2026-08-18
Branch: `feature/m5-step2-aerial-evidence`
Frozen parents: M5 Step 1 source `94cba6bb`, evidence `2f16773b`; M4 `63b6a842`

## Goal and scope

Connect `/m5/aerial_traversability` to the existing M4 approach-candidate
decision without modifying the M5 mapper, injecting data into Ground
costmaps, changing the frozen M4 safety thresholds/weights, or adding a new
perception/planning method.

The aerial map is independent high-level evidence. Ground global/local
costmaps, `make_plan`, the padded BUNKER footprint, target sweep, AUBO
reachability, and D435 observability remain authoritative and are all retained.

## Components and interfaces

### Exact-pair snapshot cache

The M4 node subscribes to:

- `/m5/aerial_traversability` (`nav_msgs/OccupancyGrid`)
- `/m5/status` (`std_msgs/String`, JSON)

Maps and `VALID` statuses are cached by exact integer nanosecond measurement
stamp. A snapshot becomes usable only when:

- map `header.stamp == status.source_stamp` exactly;
- map frame and status world frame match the configured aerial frame;
- status declares `ray_carving_enabled=false` and
  `free_semantics=aerially_observed_geometric_free`;
- map dimensions, resolution, data length, axis-aligned origin, values, and
  finite JSON fields are valid;
- both receipt age and measurement age are within the configured freshness
  bound and not in the future;
- map geometric center agrees with the status task center;
- the current Brick pose transformed at its original measurement stamp agrees
  with that task center within `0.25 m`.

Missing, stale, invalid, TF-missing, or task-center-inconsistent snapshots
reject the entire `m5_task_aware` mission. There is no Pose-only fallback.

### `AerialEvidenceEvaluator`

The ROS-independent evaluator accepts:

- an immutable aerial grid snapshot;
- the exact Ground `make_plan` path in the M4 target frame;
- the current padded BUNKER footprint;
- one planar `aerial_frame <- target_frame` transform at the map measurement
  stamp;
- the unchanged M4 path interpolation steps.

It densifies every segment including exact start/goal, transforms every pose
to the aerial frame, rasterizes the real padded footprint into intersected
BEV cells, and deduplicates cells across the complete path. Cells outside the
map are counted as unknown. The result contains:

- occupied/free/unknown cell counts and ratios;
- checked path-pose and unique-cell counts;
- map stamp/frame and task-center error;
- hard-gate state/reason;
- bounded score adjustment.

No ray carving or geometric extrapolation is performed.

## Decision semantics

- Any occupied cell (`100`) touched by the swept footprint sets
  `hard_reject=true`, reason `AERIAL_OCCUPIED`, and the candidate is infeasible.
- Free cells (`0`) provide a bounded reward.
- Unknown cells (`-1`) and out-of-map cells provide a bounded risk penalty but
  never directly hard reject.
- Other values are invalid map metadata and fail the whole mission.

The frozen M4 score remains unchanged:

`base_score = path + initial_turn + manipulation + observability`

with the existing weights `0.45 / 0.15 / 0.25 / 0.15`.

For otherwise feasible candidates only:

`aerial_adjustment = -0.05 * free_ratio + 0.10 * unknown_ratio`

The adjustment is independently reported and bounded to `[-0.05, +0.10]`.
Ranking uses `final_score = base_score + aerial_adjustment`. No score is
computed for a candidate with an aerial or Ground hard-gate failure, so free
reward can never offset an occupied collision.

## M4 integration order

For every generated candidate:

1. Run the existing navigation-bearing gate.
2. Run the existing Ground footprint check.
3. Call the existing bounded `make_plan` and validate the returned complete
   path.
4. Run the existing Ground full-path footprint sweep and Brick target sweep.
5. Run unchanged AUBO reachability and D435 observability checks.
6. Acquire a fresh exact-paired aerial snapshot and evaluate the same complete
   path with the real padded footprint.
7. Apply the separate aerial hard gate and, only if all hard gates pass, the
   bounded score adjustment.

Candidates rejected before a valid path exists still receive an explicit
`aerial.state=NOT_EVALUATED_GROUND_REJECTED` audit document rather than
missing fields.

Immediately before publishing `/bunker/approach_pose`, the node acquires the
newest valid paired snapshot, refreshes TF/task consistency, and re-evaluates
the selected stored path. A changed/stale map or new occupied hit publishes an
explicit rejection and sends no approach goal.

## Audit and lifecycle

Each candidate document on `/m4/task_feasibility` adds:

- `base_score`, `aerial_adjustment`, and `final_score`;
- `aerial.state/reason/hard_reject`;
- occupied/free/unknown counts and ratios;
- map stamp/frame, path pose count, unique cell count;
- task-center error and transform stamp.

Mission-level failures use stable reasons including
`AERIAL_MAP_MISSING`, `AERIAL_MAP_STALE`, `AERIAL_MAP_INVALID`,
`AERIAL_TF_MISSING`, and `AERIAL_TASK_CENTER_MISMATCH`. The node publishes no
approach pose and no move_base goal on these failures.

## Directed dynamic acceptance

Exactly four existing physical M5 scenes are run, with the normal P450 source
and frozen Ground downstream:

- `clear`: aerial evidence is used; a candidate reaches
  Navigation → Refine → Pick → Lift.
- `side_obstacle`: candidates/path cells touching the side obstacle show
  `AERIAL_OCCUPIED`; a clear candidate reaches downstream.
- `corridor`: wall-touching candidates are rejected, a corridor-safe candidate
  reaches downstream.
- `fully_blocked`: all executable paths are rejected with aerial occupied
  evidence; no approach publication, navigation goal, refine, or arm motion.

The smoke records exact map/status pairing, candidate evidence, selected
candidate, downstream stages, final Brick lift, zero-action rejection proof,
source hashes, commit, launch command, and runtime environment. It is a
directed functional check, not a benchmark or statistical experiment.

## Non-goals

- No change to M5 map generation, thresholds, or four scene geometries.
- No Ground costmap fusion/replacement.
- No M4 candidate generation or frozen safety-threshold change.
- No paper matrix, tuning loop, RL, LiDAR fusion, or new network.
