# M3.2 P450-assisted E2E Stabilization Smoke

This is a targeted functional stabilization result, not a replacement for the
frozen M3.1 paper benchmark.

## Provenance

- P450/M3 code under test: `ff1135ce97386c408b27d467193666416236492e`
- Ground stabilization branch: `f452de316a11abd9259ce1139b37d7edc1625e31`
- Immutable Ground authority: `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`
- M3.1 matrix SHA-256 remains `49769161b33866c39f993ca25ce209faf329e71c5052057dc2558bcbdf9d2543`
- M3.1 result-tree SHA-256 remains `eee057376431016ad3559e0c8564cf73e4041064cf1158065c0dfa553fcc014f`

Every trial directory contains the scenario, world, runtime log, result,
diagnostics, overlay provenance and a manifest binding their SHA-256 values.

## Root-cause classification

1. The two historical O1T0 refine rejections were downstream geometry
   failures. The old short-side global paths physically displaced the low
   brick by about 0.32 m and 0.35 m because the navigation laser did not put
   the brick itself in the costmap. The new target path-sweep guard rejects
   these paths without changing Approach scoring or safety thresholds.
2. The historical yaw=60 deg `98.95 mm` refine error was also caused by the
   brick moving about 98 mm during navigation. The estimator was observing the
   displaced brick, not producing a free-space 99 mm perception error. With a
   target-safe path, the same case refines to `0.882 mm` XY error.
3. The O1T0 and O0T0 `planning_failed` records were Cartesian execution
   failures after 100% path generation. MoveIt originally compressed the
   descent to roughly 0.8 s; retiming it to the configured `0.03 m/s` removed
   the tracking overload.
4. Some side poses still failed after retiming because the TCP target was
   exactly on the brick top surface. Synchronized Gazebo and controller data
   showed brick motion beginning with wrist velocity reversal. A parameterized
   `10 mm` surface clearance removes that hard contact; no controller or
   perception tolerance was relaxed.
5. An independent startup race allowed an old occluder scan to be consumed
   immediately after `clear_costmaps`. Approach now requires a post-input
   `0.8 s` settling horizon and a new, non-stale global costmap frame.

## Targeted runtime results

| Trial | Result | Nav XY / yaw | Refine XY | Lift | Task time |
|---|---:|---:|---:|---:|---:|
| O1T0 far yaw40, repeat 1 | SUCCESS | 23.30 mm / 1.070 deg | 0.899 mm | 0.1281 m | 99.29 s |
| O1T0 far yaw40, repeat 2 | SUCCESS | 24.23 mm / 0.426 deg | 0.886 mm | 0.1281 m | 98.02 s |
| O1T0 edge yaw60 | SUCCESS | 23.03 mm / 1.084 deg | 0.882 mm | 0.1273 m | 101.23 s |
| O1T0 center yaw0 | SUCCESS | 23.17 mm / 0.923 deg | 0.882 mm | 0.1242 m | 94.66 s |
| O0T0 easy yaw20 | SUCCESS | 23.18 mm / 0.068 deg | 0.865 mm | 0.1325 m | 96.14 s |

Positive smoke result: `5/5 E2E`; the O1T0 subset is `4/4`. Mean coarse XY
error is `3.99 mm`, mean navigation XY error is `23.38 mm`, mean refine XY
error is `0.883 mm`, and minimum Lift is `0.1242 m`.

The traversal-barrier control case was safely rejected at Approach. The real
barrier was observed in the costmap, all candidates were rejected by existing
collision/target-sweep/bearing checks, final velocity was zero, no arm goal was
sent and no formal `/brick_pose` was published.

## Code-level verification

- Ground Melodic full build: PASS
- Ground grasp geometry/trajectory suite: 14 tests, 0 failures
- Ground Melodic Gazebo `full_pick.test`: PASS with attachment and Lift
- Ground navigation suite: 64 tests, 0 failures
- M3 benchmark package: 87 tests, 0 failures
- Noetic compatibility overlay: rebuilt and verified by every recorded trial

Conclusion: the existing P450-assisted pipeline is functionally stable for
the targeted executable O1T0/Easy scenes and can stop system-level debugging
before M4 method research. This small smoke is not a paper-scale success-rate
claim.
