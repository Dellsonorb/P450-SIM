# IRM base-placement baseline

This isolated package implements the classical comparison requested for the
paper artifact:

```text
P450 coarse Brick pose
  -> offline AUBO i5 inverse-reachability table
  -> BUNKER base-pose candidates
  -> frozen Ground costmap/footprint/make_plan/target-sweep filters
  -> frozen Navigation -> D435 Refine -> Pick -> Lift
```

It deliberately does **not** subscribe to M5 aerial traversability, import the
M4 scorer, evaluate Ground-camera observability, or use the M4 multi-factor
score. Candidate order is lexicographic: MoveIt IK reachability ratio, joint
limit margin, Ground path length, then initial turn.

The checked-in map is generated offline by `generate_reachability_map.py` from
the expanded real AUBO i5 URDF. A small C++ service calls MoveIt's
`getPositionIK` directly, so the 32 explicit Halton seeds cannot be replaced by
random restarts; `/check_state_validity` then collision-checks both the side-up
pre-grasp and grasp TCP states. Two independent generations must be
byte-identical. Runtime recomputes a canonical hash of
`aubo_i5_base_link -> gripper_tcp_link`; a URDF or hard-limit change rejects the
map.

Green RViz arrows on `/irm/reachability_markers` identify the selected pose,
amber arrows are feasible alternatives, and red arrows were rejected by the
common Ground safety layer.

## Directed dynamic evidence

The paper-release smoke was run in full-isolation benchmark mode at repository
commit `bde79745cb961d90dc55d5f7ca33680ae5b81e1c`:

| Scenario | Paper grade | IRM / navigation / refine | Pick / lift |
|---|---:|---:|---:|
| `clear_nominal_side_up` | yes | PASS | PASS, `0.14525 m` |
| `irm_side_obstacle_side_up` | yes | PASS | safe task failure |

The obstacle was observed by the real Ground costmap. IRM rejected frontal
candidates for goal, path, or target-sweep collision and selected the lateral
`r720_ym060` candidate. Navigation and D435 refine succeeded in two independent
fresh trials. The unchanged Ground Cartesian arrival check then measured
`10.026 mm` and `10.116 mm` against its `10.000 mm` tolerance, so attachment
and lift were correctly withheld. This is retained as a scientific baseline
failure; no Ground tolerance or IRM score was changed to manufacture success.

The compact, hash-bound record is in
[`docs/results/paper-release-bde7974/summary.json`](docs/results/paper-release-bde7974/summary.json).
Full trial archives follow the repository's external artifact policy.
