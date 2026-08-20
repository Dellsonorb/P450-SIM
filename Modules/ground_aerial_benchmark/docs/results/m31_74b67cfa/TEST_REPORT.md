# M3.1 O/T-decoupled Ground vs P450 benchmark

## Scope

This is the first paper-oriented pilot after the original M3 Pilot Benchmark.
The original evidence under `../m3_22505abf/` is retained byte-for-byte; its
evidence index SHA-256 is
`dee7b6ad1abb9772ac7c7f4e4a1e508ca93cc6466e2a23db37609863467afde1`.

M3.1 executed 18 immutable scenarios once with each strategy: 4 O0T0, 6 O1T0,
4 O0T1, and 4 O1T1, for 36/36 infrastructure-complete trials without retry.
The Ground and P450 trial in each pair used the same brick pose, obstacle
geometry, Approach/Navigation/Refine/Pick implementation, and frozen downstream
source hash `6840d92c6c5d99a2003445a8ce09db260311e1b63dd3146d04ea12e0d53b1ca2`.

O1 is implemented by a real Gazebo collision screen covering the complete
nine-view Ground search sweep while preserving the P450 line of sight.  The
screen is removed only after coarse perception terminates and the standard
costmaps are cleared and audited before downstream release.  T1 is a separate
real Gazebo barrier spawned only after coarse perception terminates, so it
cannot affect the initial-detection comparison.

## Stage funnel

`Approach` below means that the frozen Approach module produced an
`approach_pose`; it does not mean that the robot arrived.  The raw generated
`matrix/REPORT.md` preserves an older field name where `approach_success` means
arrival/navigation success.  The explicit split below is computed from the raw
`approach_pose` and `navigation_success` fields.

| Class | Strategy | Initial | Approach | Navigation | Refine | Grasp | E2E | P(Nav \| coarse) | P(Grasp \| refine) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| O0T0 | Ground | 4/4 | 4/4 | 4/4 | 4/4 | 3/4 | 3/4 | 4/4 | 3/4 |
| O0T0 | P450 | 4/4 | 4/4 | 4/4 | 4/4 | 2/4 | 2/4 | 4/4 | 2/4 |
| O1T0 | Ground | 0/6 | 0/6 | 0/6 | 0/6 | 0/6 | 0/6 | n/a | n/a |
| O1T0 | P450 | 6/6 | 6/6 | 6/6 | 4/6 | 2/6 | 2/6 | 6/6 | 2/4 |
| O0T1 | Ground | 4/4 | 4/4 | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 | n/a |
| O0T1 | P450 | 4/4 | 4/4 | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 | n/a |
| O1T1 | Ground | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 | n/a | n/a |
| O1T1 | P450 | 4/4 | 4/4 | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 | n/a |

Across all four classes, Ground completed 3/18 tasks and P450-assisted completed
4/18.  The aggregate is intentionally not treated as the primary comparison,
because the four cells test different causal conditions.

## Accuracy, time, and flight cost

| Class | Strategy | Coarse XY mean / max | Coarse time mean | Task time mean | P450 flight time / distance mean |
|---|---|---:|---:|---:|---:|
| O0T0 | Ground | 1.60 / 1.83 mm | 33.75 s | 75.12 s | n/a |
| O0T0 | P450 | 4.25 / 5.52 mm | 28.81 s | 78.57 s | 22.30 s / 4.19 m |
| O1T0 | Ground | n/a | 79.28 s | 80.92 s | n/a |
| O1T0 | P450 | 3.39 / 3.92 mm | 29.14 s | 85.28 s | 22.06 s / 3.92 m |
| O0T1 | Ground | 1.72 / 1.93 mm | 33.86 s | 133.43 s | n/a |
| O0T1 | P450 | 3.91 / 4.25 mm | 28.79 s | 138.39 s | 23.28 s / 4.63 m |
| O1T1 | Ground | n/a | 79.22 s | 80.90 s | n/a |
| O1T1 | P450 | 4.24 / 4.91 mm | 28.98 s | 126.65 s | 22.30 s / 3.99 m |

The worst successful coarse estimate was 5.52 mm XY error
(`o0t0_01_center_yaw0`, P450).  The worst downstream refine estimate was
98.95 mm XY error (`o1t0_06_edge_yaw60`, P450-assisted), followed by a frozen
Cartesian approach failure.  The longest trial was 140.73 s
(`o0t1_02_left_yaw25`, P450-assisted) and terminated at navigation timeout.

## Failure distribution

- O0T0: Ground had one planning failure; P450-assisted had two planning
  failures.  Initial perception, Approach generation, Navigation, and Refine
  were otherwise 100% for both strategies.
- O1T0: all six Ground trials rejected at initial detection after completing
  the nine-view search.  P450-assisted had two successes, two Ground refine
  rejections, and two Cartesian planning failures.
- O0T1: both strategies generated valid coarse and Approach poses, then all
  eight trials failed in frozen Navigation.
- O1T1: Ground rejected all four trials at initial detection.  P450-assisted
  generated all four coarse and Approach poses, then all four failed in frozen
  Navigation.

## Answers to the research questions

1. **O1T0 shows a measurable task-level P450 benefit.** Ground detection,
   navigation, and E2E were 0/6, while P450-assisted detection and navigation
   were 6/6 and E2E was 2/6.  This is a +33.3 percentage-point E2E improvement
   under real low-view occlusion with an otherwise executable path.  Because
   this is only six paired scenes and downstream grasp execution remains
   variable, it is preliminary quantitative evidence rather than a
   publication-scale significance claim (two-sided Fisher exact test on E2E,
   `p = 0.455`).
2. **Pose-only UAV assistance is insufficient in T1.** P450 supplied valid
   coarse poses in 8/8 T1 trials and the frozen Approach generator produced
   8/8 candidates, but Navigation succeeded in 0/8.  A pose message cannot
   make an occupied corridor traversable, choose a task-feasible side of an
   obstacle, or jointly reason about base path and manipulator reachability.

The result provides a concrete M4 motivation: aerial perception already solves
the O1 detection bottleneck, but a future task-aware method must reason about
traversability, approach feasibility, and downstream observation/manipulation
quality.  No such method, fusion, RL, threshold change, or new perception
algorithm is included in M3.1.

## Representative Gazebo evidence

- O0T0 clear scene: `visual/O0T0_aerial/gazebo_o0t0_aerial.png`.
- O1T0 low-view screen with a reachable downstream corridor:
  `visual/O1T0_ground/gazebo_o1t0_ground.png`.
- O0T1 post-perception traversal barrier:
  `visual/O0T1_aerial/gazebo_o0t1_aerial.png`.
- O1T1 initial occlusion and the later, independent traversal restriction:
  `visual/O1T1_aerial/gazebo_o1t1_initial_occlusion.png` and
  `visual/O1T1_aerial/gazebo_o1t1_traversal_restricted.png`.

Each directory also contains its complete result, runtime log, rendered world,
scenario, provenance, and trial manifest tied to source commit `74b67cfa`.

## Verification and provenance

- Benchmark source commit: `74b67cfa4b7f44af62660c0b82f2ae857c36b83f`.
- Benchmark package tree: `9dd5e4489b96d6dcec741aabc4ed027f857ae06e`.
- Frozen Ground authority: `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`,
  SHA-256 `045e7ed5b4ba7ee5f997d71bc026360dc4273c20b5d4f5ad4759752e5f2be6e3`.
- Matrix: 36/36 infrastructure complete, all matrix/trial manifest hashes
  independently rechecked with zero mismatch.
- Noetic regression: M1 28/28, M2 147/147, M3/M3.1 82/82; zero errors or
  failures from `catkin_test_results`.
- Melodic authority regression in Docker image
  `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`:
  eight rostest suites, grasp geometry, and full-pick 5/5 passed from a
  disposable Ground workspace copy.  The authority worktree remained clean.

Raw metrics are rooted at `matrix/matrix-manifest.json`; the generated summary
and comparison table are `matrix/summary.json` and `matrix/comparison.csv`.
