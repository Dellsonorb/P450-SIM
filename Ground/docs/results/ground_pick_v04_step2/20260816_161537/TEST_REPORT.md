# Ground-only V0.4 Step 2 Gazebo verification

Source commit: `2e04b632a9bccf7942b6a0197929e9a60b8cc2fc`
Docker image: `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`

The unchanged nine search targets are executed as `MoveIt plan ->
/arm_controller/follow_joint_trajectory -> joint-state stability check ->
D435 sampling`. Gazebo receives one bounded FJT ready motion from its invalid
all-zero startup state before the nine-view search begins.

## Acceptance summary

- Valid discovery: 15/15.
- Safe rejection controls: 3/3; no pose was published.
- Ready motions: 18/18; maximum joint error 0.004917 rad.
- Search-view motions: 96/96 across all nine views; maximum joint error
  0.005110 rad.
- Search time mean/median/max: 41.050 / 24.246 / 69.114 s.
- Coarse position error mean/median/max: 2.071 / 2.257 / 2.990 mm.

| Search view | Attempts | Max arrival error (rad) | Max motion time (s) |
|---|---:|---:|---:|
| center_close | 18 | 0.005009 | 1.089 |
| center_near | 17 | 0.005018 | 1.095 |
| center_far | 16 | 0.005110 | 2.618 |
| left_close | 8 | 0.004986 | 2.834 |
| right_close | 8 | 0.005003 | 3.453 |
| left_near | 8 | 0.004984 | 3.439 |
| right_near | 8 | 0.004979 | 3.428 |
| left_far | 7 | 0.005060 | 3.451 |
| right_far | 6 | 0.005085 | 3.459 |

## Frozen-system regressions

- V0.2 automatic visual pick: perception, planning, grasp, physical lift and
  end-to-end success all true; brick Z changed from 0.0265 m to 0.1722 m.
- V0.3 Approach-Refine-Pick: navigation, post-stop fresh perception,
  planning, grasp, safe stop and end-to-end success all true; terminal state
  `SUCCEEDED`.

The matrix details are in `summary.json`; regression commands and result hashes
are in `regression/manifest.json`.
