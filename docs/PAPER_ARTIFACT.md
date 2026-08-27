# Paper Artifact

## Baseline architecture

The paper artifact freezes one common Ground downstream:

`Approach → move_base navigation → stable stop → D435 refine → MoveIt/AG95 pick → lift`

Four internal adapters and one external reachability-based comparison change only the
initial coarse perception/evidence and approach policy:

1. `ground_only`: Ground D435 discovery and the frozen single-candidate
   downstream.
2. `pose_only_uav`: P450 pose and the same frozen single candidate.
3. `aerial_bev`: P450 pose plus M5 evidence applied to that one candidate;
   occupied is a hard rejection and no M4 fallback is allowed.
4. `rbp`: P450 pose plus an offline sampled MoveIt/AUBO i5 IK/reachability table,
   followed by common Ground safety/path filters. It uses neither M5 nor M4.
5. `task_aware`: P450 pose plus M5 BEV and M4 multi-candidate selection.

The canonical input files are
`Modules/paper_benchmark/config/demo_scenario.yaml` and `baseline.yaml`.

## Paper-grade execution

`--mode benchmark` requires a clean repository, starts a private ROS master,
allocates an isolated Gazebo master, owns descendant process groups, checks
fixed PX4/MAVROS ports, captures runtime snapshots and requires clean teardown.
Every trial writes canonical input copies, environment, parameters, ROS graph,
TF, lifecycle journal, normalized metrics, manifest and checksums.

`--mode development` may reuse an external runtime. It is permanently marked
`non_paper_grade` and cannot be promoted by copying its artifacts.

## Metrics and failure semantics

The normalized schema covers detection and coarse-pose error; aerial
free/occupied/unknown coverage; approach/navigation success, error, distance
and duration; refine/planning/grasp success and lift height; total duration and
the terminal failure stage. Scientific failures remain valid completed trials;
infrastructure or provenance failures are classified separately.

## Version boundary

- `manifests/source-lock.json` records upstream and frozen Ground/PX4 identity.
- `manifests/paper-artifact-lock.json` hashes the canonical scenario, baseline,
  sensor/method parameters and runner source.
- Historical evidence paths and hostnames are immutable provenance, not active
  runtime defaults.
- The accepted simulator is Ubuntu 20.04 / ROS Noetic / Gazebo 11 / MoveIt 1.

The artifact demonstrates simulation reproducibility. It does not validate
real MID360/D435 timing, BUNKER slip, physical AUBO/AG95 force/contact,
calibration, time synchronization or emergency-stop integration.

## Smoke evidence boundary

All four internal methods completed the common clear side-up trial in
paper-grade full-isolation mode at S1 commit `3de1109`. The compact record is
[`Modules/paper_benchmark/docs/results/s1-four-baselines-3de1109/summary.json`](../Modules/paper_benchmark/docs/results/s1-four-baselines-3de1109/summary.json).

The external RBP baseline completed clear navigation, refine, physical grasp
and a `0.14525 m` lift at commit `bde7974`. Its obstacle smoke was also a valid
paper-grade trial: obstacle observation, collision filtering, lateral approach,
navigation and refine passed, while the frozen Cartesian arrival gate rejected
the grasp twice at approximately `10.0 mm`. That scientific failure is not
relabelled as an infrastructure failure or hidden by threshold changes. See
[`Modules/baselines/irm_base_placement/docs/results/paper-release-bde7974/summary.json`](../Modules/baselines/irm_base_placement/docs/results/paper-release-bde7974/summary.json).
That immutable evidence uses the former `irm` label; this audit reclassifies
the unchanged method as Reachability-Based Base Placement (RBP).
