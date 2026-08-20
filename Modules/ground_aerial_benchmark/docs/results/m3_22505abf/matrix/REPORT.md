# M3 Ground-only vs P450-assisted benchmark

Completed: 30/30 exact paired trials.

| Difficulty | Strategy | Detect | Coarse XY mean (m) | Coarse time mean (s) | Nav | Refine | Grasp | E2E |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Easy | ground | 80% | 0.002 | 32.47 | 80% | 80% | 60% | 60% |
| Easy | aerial | 100% | 0.004 | 29.29 | 100% | 100% | 60% | 60% |
| Medium | ground | 20% | 0.097 | 51.29 | 20% | 0% | 0% | 0% |
| Medium | aerial | 100% | 0.004 | 29.20 | 20% | 20% | 0% | 0% |
| Hard | ground | 0% | n/a | 44.72 | 0% | 0% | 0% | 0% |
| Hard | aerial | 100% | 0.004 | 28.92 | 0% | 0% | 0% | 0% |

## Failure distribution

- ground: initial_detection=10, perception_rejected=1, planning_failed=1
- aerial: manipulation_timeout=1, navigation_failed=9, planning_failed=2

## Representative pairs

- Easy `easy_02_left_yaw20`: Ground detection/e2e=False/False, Aerial detection/e2e=True/False; Ground failure=`initial_detection`, Aerial failure=`planning_failed`.
- Medium `medium_05_edge_yawm55`: Ground detection/e2e=False/False, Aerial detection/e2e=True/False; Ground failure=`initial_detection`, Aerial failure=`navigation_failed`.
- Hard `hard_05_edge_yaw85`: Ground detection/e2e=False/False, Aerial detection/e2e=True/False; Ground failure=`initial_detection`, Aerial failure=`navigation_failed`.

## Conclusion

Initial detection benefit: YES.
P450 task-level benefit: NO.
