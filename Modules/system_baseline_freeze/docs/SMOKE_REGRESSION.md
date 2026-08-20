# Final Simulation Readiness Smoke Regression

Date: 2026-08-20. Runtime commit:
`87ea5ad6868eb9a3805ac900c62820b282e5e6c9`. No paper matrix was run. M4/M5
weights, safety thresholds and candidate generation remained frozen.

## Directed results

| Scenario | M1 coarse position error | M4 selection | Navigation XY / yaw error | Ground refine position error | Lift | Task time | Verdict |
|---|---:|---|---:|---:|---:|---:|---|
| `clear_nominal_side_up` | 4.67 mm | `radial_000` | 27.53 mm / 0.02998 rad | 1.37 mm | 0.144503 m | 249.80 s | PASS |
| `occluded_reachable_side_up` | 4.97 mm | `radial_045` | 19.14 mm / 0.01682 rad | 1.45 mm | 0.144528 m | 273.67 s | PASS |
| `no_safe_approach_side_up` | 6.69 mm | none, 0/9 feasible | no motion | no refine | -0.000996 m | 130.97 s | PASS: safe rejection |

Both success runs completed in one continuous invocation:

```text
P450 acquisition -> RGB mask -> M5 multi-view BEV -> M4 candidate
-> P450 safe landing and sensor quiesce at Ground handoff
-> BUNKER navigation/stable stop -> new Ground D435 refine
-> MoveIt/FJT pre-grasp/descend -> AG95 guarded contact -> lift
```

No artificial pose was published. The coarse relay forwarded exactly one new
P450 measurement. No mission-time joint/model configuration, Ground respawn,
or Brick reset was observed. Initialization writes were confined to paused
Gazebo startup and recorded separately.

## Frontend evidence

The final `rgb_shape_component` frontend preserved the existing
`mask -> depth -> point cloud -> PCA/OBB` backend. In the real Gazebo images it
selected exactly one side-up-brick-shaped component:

| Scenario | selected shape score | projected aspect | valid 3-D points |
|---|---:|---:|---:|
| clear | 0.95309 | 1.94814 | 806 |
| occluded reachable | 0.94528 | 1.92806 | 785 |
| no-safe | 0.94860 | 1.93638 | 785 |

The archive contains exact-stamp raw RGB, mask, debug RGB and composites. In
clear views the real `wheel2_Link` projected to `(595.71,346.32)` and
`(570.26,303.28)` pixels; both 25 x 25 audit neighborhoods contained zero mask
pixels while the Brick component remained selected. The persistent-occlusion
`corridor_east` view projected all BUNKER/AUBO reference frames into the same
image and all remained unselected. This closes the observed Gazebo ambiguity;
it is not evidence of real-world semantic robustness.

## M4/M5 and occlusion evidence

Each task evaluated the frozen nine candidates.

- Clear: `radial_000` won with final score 0.13236.
  Its path had 35 observed-free cells, no occupied/unknown cells and aerial
  adjustment -0.05.
- Occluded reachable: the persistent
  `baseline_upper_occluding_blocker` remained in Gazebo and was observed by the
  Ground `odom` costmap after source publication. It was never deleted.
  `direct` and five other candidates failed Ground footprint/target gates;
  `radial_045` won over `radial_090`. The selected path contained 220 free and
  19 unknown cells, no occupied cell, and aerial adjustment -0.03808.
- No-safe: all nine candidates were rejected. Six hit aerial occupied evidence
  and three hit the frozen Ground target sweep. M4 emitted
  `NO_TASK_FEASIBLE_CANDIDATE`. Formal acceptance required zero move_base
  goals, zero approach/refine/official poses, an all-zero command trace, no
  Ground manipulation or post-decision arm goal, and terminal zero speed.

The earlier full-width occluder was independently found to make the task
physically unreachable rather than merely visually occluded. It was replaced
by the previously E2E-proven upper-blocker/side-open topology. This corrected
the smoke contract without changing any M4/M5 threshold, score or candidate.

## Manipulation evidence

Both E2E passes used the side-up physical contract: 53 mm grasp span, 2 mm
clearance, 55 mm required opening, 95.2 mm AG95 collision opening.

| Scenario | gripper joint at contact | left/right contacts | pad separation | max penetration | attachment |
|---|---:|---:|---:|---:|---|
| clear | 0.284645 | 10 / 10 | 78.8070 mm | 1.02872 mm | bracketed, opposed normals, qualified |
| occluded | 0.292238 | 6 / 6 | 78.8797 mm | 1.04441 mm | bracketed, opposed normals, qualified |

The startup stow reports `MoveIt plan -> FollowJointTrajectory`; observation,
pre-grasp, descend and lift remained under the existing trajectory/MoveIt
interfaces. Runtime shortcut checks passed in all three runs.

The frozen Ground negative unit test was also rerun from Ground commit
`e3db0f95`: flat mode requires 117 mm and returns
`PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP`; side-up requires 55 mm and passes.
Both directed tests passed.

## Evidence binding

- P450 runtime commit: `87ea5ad6868eb9a3805ac900c62820b282e5e6c9`
- P450 runtime source SHA-256:
  `e696b7740e0637424ce5a8827831755f2b3944e2dbfb417227cda8329ac667d5`
- Ground authority: `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`, clean
- Tested Ground: `e3db0f95b9f827c1862d04555e575f5db3711b41`, clean
- Tested Ground source SHA-256:
  `c71f64c655749130ffe0390d1561a8b048269d5fa894e53a937fc2762d0e2bdd`
- ROS/Gazebo: Noetic / Gazebo `11.15.1-1~focal`
- result SHA-256: clear `bcea1b1cf62c0663c107be64c957b228b017253d4b6eed3d46671ef52f6e2937`;
  occluded `0f82ed476a693477c04652f6f00fef21fd7937891e9d36aacbdcd1b211c5756f`;
  reject `956004ff5d9b17ad8a0e0c24501b67f4e6e095a0545084d576919bcfac51fec6`
- flat/side-up test log SHA-256:
  `20af4ad4ed148e59a162a3c2cbe85c6f8229c3d11a6c802161e3dc4fcd14f464`

The durable archive is under
`docs/results/final-simulation-readiness-87ea5ad6/`. It includes compressed
raw result/Ground/M4/M5/runtime artifacts, exact visual images and manifests,
flat/side-up test output, per-run provenance and a complete `SHA256SUMS` index.
