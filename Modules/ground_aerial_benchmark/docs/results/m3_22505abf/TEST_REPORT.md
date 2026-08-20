# M3 Ground-only vs P450-assisted benchmark

## Scope and result

The automated benchmark completed all 15 canonical Gazebo 11 scenes with both
strategies exactly once (30/30 trials, no retry).  Every trial is marked
`infrastructure_complete=true` and is covered by the nested matrix manifest.

The experiment demonstrates a strong initial-perception benefit, but does not
yet demonstrate an end-to-end task benefit:

- Ground initial detection: 5/15 (33.3%).
- P450 initial detection: 15/15 (100%).
- Ground end-to-end success: 3/15 (20.0%).
- P450-assisted end-to-end success: 3/15 (20.0%).

## Tier comparison

| Tier | Strategy | Initial | Approach | Navigation | Refine | Planning | Grasp | E2E |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Easy | Ground | 4/5 | 4/5 | 4/5 | 4/5 | 4/5 | 3/5 | 3/5 |
| Easy | P450 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | 3/5 | 3/5 |
| Medium | Ground | 1/5 | 1/5 | 1/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| Medium | P450 | 5/5 | 1/5 | 1/5 | 1/5 | 0/5 | 0/5 | 0/5 |
| Hard | Ground | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| Hard | P450 | 5/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |

The P450 detection gain is +20 percentage points on Easy, +80 on Medium, and
+100 on Hard.  Its successful coarse estimates have 3.81 mm mean XY error
(4.92 mm maximum) and 6.68 mrad mean modulo-pi yaw error.  Ground successful
coarse estimates have 1.68 mm median XY error, but the only Medium acceptance
is a 97.3 mm / 334.5 mrad outlier; this raises its mean XY error to 20.7 mm.

For successful arrivals, final navigation error is nearly strategy-independent:
Ground is 23.2 mm / 14.7 mrad mean XY/yaw and P450-assisted is
23.6 mm / 10.0 mrad.  Successful Ground refine reduces mean XY error to
0.869 mm; P450-assisted Ground refine reaches 0.875 mm.  This confirms that the
same frozen downstream implementation was used after initial perception.

P450 acquisition takes 29.14 s mean and adds 23.85 s mean flight time and
4.92 m mean flight distance.  Total task time is 57.64 s mean for Ground and
105.48 s for P450-assisted because Ground often rejects early while P450
continues into the full navigation timeout.

## Failure distribution

- Ground: 10 initial-detection rejections, 1 Ground refine rejection, 1
  planning failure, and 3 successes.
- P450-assisted: 9 navigation failures, 1 manipulation timeout, 2 planning
  failures, and 3 successes.

The Medium/Hard occluders are real collision geometry and laser-visible
obstacles.  They successfully block the low Ground view while leaving the
aerial view clear, but they also make the selected approach path difficult or
unreachable for the frozen navigation stack.  Consequently, improved coarse
perception does not translate to improved E2E success in this 15-scene sample.
The benchmark conclusion is therefore: **clear, quantitative perception
benefit; no demonstrated task-level E2E benefit yet**.

## Representative Gazebo cases

Easy aerial-assisted success (`easy_01_center_yaw0`):

![Easy aerial-assisted success](visual/easy/gazebo_easy_aerial.png)

Medium real partial occlusion (`medium_05_edge_yawm55`): aerial coarse pose is
valid, then frozen navigation times out.

![Medium real partial occlusion](visual/medium/gazebo_medium_aerial.png)

Hard real full low-view occlusion (`hard_02_left_yaw25`): the wide wall blocks
Ground discovery, while the P450 still returns a valid coarse pose; frozen
navigation times out.

![Hard real full occlusion](visual/hard/gazebo_hard_aerial.png)

Each visual directory contains its own `scenario.yaml`, rendered `world.sdf`,
runtime log, result, provenance, and evidence manifest.

## Provenance and regression

- Benchmark source commit: `22505abf5a25154be2adbbd144a0cbcb4882c458`.
- M3 package tree: `8a23ce5b5e9db6eef022ce0349bce0d5ba4dc862`.
- Frozen M2 package tree: `a8e122eaaa75b3395c12e9fc3a5d48dd5b171138`.
- Frozen Ground authority: `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`,
  source SHA-256 `045e7ed5b4ba7ee5f997d71bc026360dc4273c20b5d4f5ad4759752e5f2be6e3`.
- Ubuntu 20.04, ROS Noetic, Gazebo `11.15.1-1~focal`, MoveIt
  `1.1.16-1focal.20250521.021831`.
- Noetic regression: M1 28/28, M2 147/147, M3 54/54.
- Melodic authority regression in image
  `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`:
  eight rostest suites report success and physical full-pick is 5/5.

The complete result is in [matrix/summary.json](matrix/summary.json), the
human-readable generated table is in [matrix/REPORT.md](matrix/REPORT.md), and
all 30 trial identities and hashes are rooted at
[matrix/matrix-manifest.json](matrix/matrix-manifest.json).
