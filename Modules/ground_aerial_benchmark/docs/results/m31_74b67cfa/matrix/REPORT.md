# M3.1 O/T-decoupled Ground vs P450 benchmark

Completed: 36/36 exact paired trials.

| Condition | Strategy | Detect | Approach | Nav | Refine | Grasp | E2E | P(Nav|coarse) | P(Grasp|refine) | Coarse XY mean (m) | Total mean (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| O0T0 | ground | 100% | 100% | 100% | 100% | 75% | 75% | 100% | 75% | 0.002 | 75.12 |
| O0T0 | aerial | 100% | 100% | 100% | 100% | 50% | 50% | 100% | 50% | 0.004 | 78.57 |
| O1T0 | ground | 0% | 0% | 0% | 0% | 0% | 0% | n/a | n/a | n/a | 80.92 |
| O1T0 | aerial | 100% | 100% | 100% | 67% | 33% | 33% | 100% | 50% | 0.003 | 85.28 |
| O0T1 | ground | 100% | 0% | 0% | 0% | 0% | 0% | 0% | n/a | 0.002 | 133.43 |
| O0T1 | aerial | 100% | 0% | 0% | 0% | 0% | 0% | 0% | n/a | 0.004 | 138.39 |
| O1T1 | ground | 0% | 0% | 0% | 0% | 0% | 0% | n/a | n/a | n/a | 80.90 |
| O1T1 | aerial | 100% | 0% | 0% | 0% | 0% | 0% | 0% | n/a | 0.004 | 126.65 |

## Failure distribution

- O0T0 ground: planning_failed=1
- O0T0 aerial: planning_failed=2
- O1T0 ground: initial_detection=6
- O1T0 aerial: perception_rejected=2, planning_failed=2
- O0T1 ground: navigation_failed=4
- O0T1 aerial: navigation_failed=4
- O1T1 ground: initial_detection=4
- O1T1 aerial: navigation_failed=4

## Representative pairs

- O0T0 `o0t0_04_far_yaw40`: Ground detection/e2e=True/True, Aerial detection/e2e=True/True; Ground failure=`none`, Aerial failure=`none`.
- O1T0 `o1t0_03_right_yawm20`: Ground detection/e2e=False/False, Aerial detection/e2e=True/True; Ground failure=`initial_detection`, Aerial failure=`none`.
- O0T1 `o0t1_04_far_yaw55`: Ground detection/e2e=True/False, Aerial detection/e2e=True/False; Ground failure=`navigation_failed`, Aerial failure=`navigation_failed`.
- O1T1 `o1t1_04_far_yaw55`: Ground detection/e2e=False/False, Aerial detection/e2e=True/False; Ground failure=`initial_detection`, Aerial failure=`navigation_failed`.

## Measured conclusions

O1T0 task-level benefit: YES.
T1 pose-only insufficiency observed: YES.
