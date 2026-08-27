# Reachability-Based Base Placement (RBP)

This isolated package implements a sampled reachability/IK base-placement
comparison for the paper artifact. The package directory retains its historical
`irm_base_placement` identifier for compatibility, but the benchmark-visible
method and all new reports use the scientifically accurate name RBP.

```text
P450 coarse Brick pose
  -> offline AUBO i5 sampled IK/reachability table
  -> BUNKER base-pose candidates
  -> frozen Ground costmap/footprint/make_plan/target-sweep filters
  -> frozen Navigation -> D435 Refine -> Pick -> Lift
```

It deliberately does **not** subscribe to M5 aerial traversability, import the
M4 scorer, evaluate Ground-camera observability, or use the M4 multi-factor
score. Candidate order is lexicographic: MoveIt IK reachability ratio, joint
limit margin, Ground path length, then initial turn.

## Scientific classification

The implementation is not a classical Inverse Reachability Map (IRM) as
defined by [Vahrenkamp et al., *Robot Placement based on Reachability
Inversion* (2013)](https://h2t.iar.kit.edu/pdf/Vahrenkamp2013.pdf). The
distinction is structural, not merely terminological:

| Step | Classical IRM | This baseline |
|---|---|---|
| Offline representation | A 6D voxelized reachability distribution of end-effector transforms, followed by inversion of every reachable transform | 36 task-specific side-up grasp samples: three planar radii by twelve tool yaws, with fixed TCP height/orientation and sampled MoveIt IK/state-validity statistics |
| Inverse transformation | Store every inverse transform as a target-relative inverse-reachability distribution | At runtime, apply the planar inverse relation `base_yaw = brick_yaw - relative_tool_yaw` and subtract the rotated arm-mount/sample offset; no general 6D inverse distribution is stored |
| Candidate generation | Place the inverse distribution at the target and intersect/cut it with the ground `SE(2)` manifold to form a base-placement distribution | Enumerate the checked-in discrete samples above the reachability threshold, then apply frozen Ground collision/path/target-sweep gates and rank by sampled IK ratio, joint margin, travel and turn |

Accordingly, all benchmark-visible identifiers use **Reachability-Based Base
Placement (RBP)**. The internal ROS package/import path remains
`irm_base_placement` only to avoid breaking compatibility; it must not be used
as the scientific method name.

The checked-in map is generated offline by `generate_reachability_map.py` from
the expanded real AUBO i5 URDF. A small C++ service calls MoveIt's
`getPositionIK` directly, so the 32 explicit Halton seeds cannot be replaced by
random restarts; `/check_state_validity` then collision-checks both the side-up
pre-grasp and grasp TCP states. Two independent generations must be
byte-identical. Runtime recomputes a canonical hash of
`aubo_i5_base_link -> gripper_tcp_link`; a URDF or hard-limit change rejects the
map.

Green RViz arrows on `/rbp/reachability_markers` identify the selected pose,
amber arrows are feasible alternatives, and red arrows were rejected by the
common Ground safety layer.

## Directed dynamic evidence

The paper-release smoke was run in full-isolation benchmark mode at repository
commit `bde79745cb961d90dc55d5f7ca33680ae5b81e1c`:

| Scenario | Paper grade | RBP / navigation / refine | Pick / lift |
|---|---:|---:|---:|
| `clear_nominal_side_up` | yes | PASS | PASS, `0.14525 m` |
| `irm_side_obstacle_side_up` (historical ID) | yes | PASS | safe task failure |

The obstacle was observed by the real Ground costmap. The RBP method rejected frontal
candidates for goal, path, or target-sweep collision and selected the lateral
`r720_ym060` candidate. Navigation and D435 refine succeeded in two independent
fresh trials. The unchanged Ground Cartesian arrival check then measured
`10.026 mm` and `10.116 mm` against its `10.000 mm` tolerance, so attachment
and lift were correctly withheld. This is retained as a scientific baseline
failure; no Ground tolerance or RBP score was changed to manufacture success.

The retained evidence predates the terminology correction and therefore
contains `irm` in immutable scenario/result identifiers. It is RBP evidence;
it is not evidence of a classical 6D inverse-reachability distribution.

The compact, hash-bound record is in
[`docs/results/paper-release-bde7974/summary.json`](docs/results/paper-release-bde7974/summary.json).
Full trial archives follow the repository's external artifact policy.
