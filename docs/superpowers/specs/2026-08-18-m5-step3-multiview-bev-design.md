# M5 Step 3 Multi-view BEV Design

Date: 2026-08-18
Branch: `feature/m5-step3-multiview-bev`
Frozen parent: M5 Step 2 `119926c8`

## Goal and scope

Increase the observed-free coverage of the existing task-centered aerial BEV
by accumulating conservative XY-column evidence from exactly three predefined
P450 viewpoints. The output remains `/m5/aerial_traversability` plus the
exact-stamp `/m5/status` metadata consumed by the frozen M5 Step 2
`AerialEvidenceEvaluator`.

This stage does not change M4 candidate generation, the four M4 base weights,
any Ground or aerial safety threshold, the Step 2 evaluator semantics, Ground
costmaps, or the Ground downstream. It does not add ray carving, NBV, RL, a new
network, or a new flight controller.

## Flight sequence

Each directed scenario renders three command-frame viewpoints from the known
Brick/task center and the scenario P450 spawn:

1. `north_center`: the Step 2 north-side view, at `1.05 m` commanded altitude;
2. `north_west`: a lateral view approximately `1.10 m` west of the first;
3. `north_east`: a lateral view approximately `1.10 m` east of the first.

All three viewpoints remain on the safe north side of the task region and use
the existing Prometheus position/yaw command path. Each yaw is computed to
face the Brick. Existing arrival, yaw, speed, continuous-settle, timeout, and
flight-health gates remain authoritative.

The existing waypoint node receives one additive, opt-in mode:
`hold_after_last_sample=true`. Intermediate views sample for the configured
duration and advance normally. When the last view has sampled long enough,
the node publishes a latched sequence-ready audit and continues hovering at
that final view while retaining `SAMPLING:<id>`. The existing abort service,
health failure, and orchestrator landing path still cause a safe landing.
The default is false, so M1 and all prior single-view launches retain their
current behavior byte-for-behavior at runtime.

The additive `/m1/viewpoint_sequence_status` JSON contains the mission
generation, state, configured IDs, completed IDs, active ID, ready flag, and
ROS/wall timestamps. It is audit/control metadata for Step 3 only; M1 pose
quality continues to obtain view identity from the existing measurement-time
metadata, never from this topic.

## Multi-view mapper lifecycle

The mapper receives an opt-in `multi_view_mode=false` parameter and the
existing `/m1/viewpoint_state` stream. Its normal Step 1/Step 2 behavior is
unchanged when the parameter is false.

In multi-view mode:

- `PREFLIGHT` starts a new mission generation and atomically clears the
  evidence grid, ground-plane window, accepted-view audit, and last accepted
  measurement stamp.
- only clouds received while `SAMPLING:<view_id>` are accepted as evidence;
  clouds during takeoff, motion, landing, complete, or failure are ignored and
  produce an explicit audit reason;
- every accepted evidence frame records its measurement-time view ID and
  mission generation;
- a task-center displacement above the existing reset distance still resets
  all evidence and view audit, preventing old-task contamination;
- the Step 3 overlay extends the ROS-time evidence window only far enough to
  cover one three-view mission. `ColumnEvidenceGrid.render()` still prunes any
  frame outside that window, so expired-view evidence cannot survive;
- a short inter-view gap may publish an externally stale/unknown map but does
  not erase the still-unexpired internal evidence. New final-view data restores
  a valid exact-paired map. The existing non-multi-view stale path still clears
  its evidence exactly as before;
- occupied evidence retains the existing unconditional precedence over free
  evidence. A cell becomes free only from sufficient measured ground points;
  no union, interpolation, or missing-view rule converts unknown to free.

The map message format, frame, topic, free/occupied/unknown values, and exact
measurement-stamp pairing remain unchanged. `/m5/status` only gains audit
fields: multi-view enabled, mission generation, active view, accepted view
IDs/frame counts, and evidence-window duration.

## Handoff and freshness

The Step 3 orchestrator extends the Step 2 harness without changing its frozen
Ground launch. It arms the existing P450/bridge one-shot source before flight,
then:

1. accepts exactly one valid P450 Brick pose and stores its source key;
2. waits for sequence-ready with the configured three completed view IDs;
3. requires an exact map/status pair from the final sampling view in the same
   mission generation, with all three view IDs represented and the original
   task center consistent with the one-shot Brick pose;
4. snapshots per-view map coverage for audit;
5. publishes the one-shot coarse pose to the unchanged M4/M5 Step 2 input;
6. keeps the P450 hovering and the final view sampling until M4 has selected or
   safely rejected a candidate, so Step 2 freshness and final revalidation
   remain unchanged;
7. uses the existing safe landing and sensor-quiescence handoff before Ground
   Refine/Pick.

Missing viewpoints, generation mismatch, stale data, invalid exact pairing,
task-center reset, flight failure, or timeout fail closed and do not release a
Ground coarse pose.

## Directed scenarios and evidence

Exactly three multi-view dynamic smokes are used:

- `side_obstacle`: retain the Step 2 physical side obstacle and verify later
  ground evidence cannot erase occupied cells;
- `corridor`: retain both physical corridor walls and verify free aisle
  coverage increases while wall occupancy persists;
- `single_view_shadow`: add a physical, north-view ground-occlusion screen
  positioned outside the required Ground route; the first view leaves a
  chosen path sector unknown while a lateral view directly observes its ground.

The test harness records, for every view, map stamp, free/occupied/unknown
counts, occupied-cell identity/hash, accepted frame count, and view ID. It
compares the first-view snapshot with the final three-view snapshot and
requires:

- final free count and free coverage to increase by a configured nonzero
  minimum;
- all first-view occupied cells that remain inside the unchanged task grid to
  remain occupied in the final map;
- no cell lacking sufficient accumulated ground evidence to be labelled free;
- the selected M4 path to contain a nonzero free-cell count and a negative
  free reward component in `aerial_adjustment`;
- Ground Navigation, Refine, Pick, and Lift to retain their frozen success
  criteria in all three executable scenes.

For ranking audit, the harness recomputes no scores. It reads the frozen M4
candidate documents and reports whether the candidate with the lowest
unchanged `base_score` differs from the candidate with the lowest
`final_score`, together with each candidate's existing aerial counts, ratios,
and adjustment. A ranking change is reported as observed evidence, not forced
by changing weights or scenes. If no tested scene exhibits a genuine ranking
change, Step 3 is `NOT READY` for that acceptance item and the real blocker is
reported without tuning.

## Provenance and acceptance boundary

The result manifest binds the exact branch/commit, dirty-path hash, Docker
image ID, Ground source commit/hash, three rendered viewpoint files, scenario
geometry, launch command, exact map/status stamps, first/final map snapshots,
candidate audits, E2E results, and visual artifacts.

`M5 STEP 3 READY` requires all three directed smokes to satisfy the lifecycle,
coverage, occupied-preservation, nonzero-free-path, free-reward, and frozen
downstream checks. It also reports, separately and objectively, whether a true
observed-free ranking change occurred.

## Non-goals

- No M4 score, weight, threshold, candidate, or evaluator-semantic change.
- No M5 endpoint-column or ground/obstacle classification change.
- No 2D or 3D ray carving and no inferred free cells.
- No Ground costmap injection or Ground algorithm modification.
- No benchmark matrix, statistical claim, NBV, optimization, fusion, RL, or
  learned perception.
