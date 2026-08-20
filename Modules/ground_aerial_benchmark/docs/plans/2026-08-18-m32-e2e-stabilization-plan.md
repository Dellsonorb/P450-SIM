# M3.2 P450-assisted E2E Stabilization Implementation Plan

> Execute with systematic debugging and red-green-refactor.  Never alter
> `config/paper_benchmark_matrix.yaml` or
> `docs/results/m31_74b67cfa/**`.

## Baselines

- P450/M3.2 worktree: `/home/lu/navCarProject_ws/p450-sensors`, branch
  `feature/m3.2-e2e-stabilization`, based on `7c4dc4e9`.
- Immutable Ground authority: `/home/lu/navCarProject_ws/bunker_aubo_ws` at
  `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`.
- Ground fix worktree: `/home/lu/navCarProject_ws/bunker_aubo_m32_fix`, branch
  `feature/m32-approach-pick-stability`.

## Task 1: protect the known target from the navigation sweep

Files in the Ground fix worktree:

- modify `bunker_navigation/src/bunker_navigation/approach_pose.py`;
- modify `bunker_navigation/scripts/approach_pose_node.py`;
- modify `bunker_navigation/config/approach_pose.yaml`;
- modify `bunker_navigation/test/test_approach_pose.py`;
- modify package/install metadata only if the new pure helper requires it.

TDD sequence:

1. Add failing tests for a short-side candidate whose nominal plan sweeps the
   BUNKER footprint through the target, a safe long-side path, interpolation
   between sparse plan poses, and invalid/non-finite input.
2. Run the focused Python test and confirm the expected failures.
3. Implement oriented rectangle intersection plus bounded path interpolation
   using the existing padded footprint.
4. Feed the transformed brick pose and returned plan into the guard.  Reject
   unsafe candidates with `TARGET_SWEEP_COLLISION` while retaining all existing
   scoring and fail-closed behavior.
5. Run focused and full `bunker_navigation` tests.

## Task 2: enforce the existing Cartesian speed contract

Files in the Ground fix worktree:

- add `brick_pick_demo/include/brick_pick_demo/trajectory_timing.h`;
- add `brick_pick_demo/src/trajectory_timing.cpp`;
- add `brick_pick_demo/test/test_trajectory_timing.cpp`;
- modify `brick_pick_demo/src/brick_pick_node.cpp`;
- modify `brick_pick_demo/CMakeLists.txt` and package metadata if required.

TDD sequence:

1. Add failing C++ tests covering duration extension, velocity/acceleration
   scaling, zero terminal derivatives, unchanged already-slow trajectories,
   and malformed/non-finite rejection.
2. Run the focused test in the Melodic container and confirm the expected
   compile/test failure.
3. Implement a ROS-message-only retiming helper compatible with Melodic and
   Noetic.
4. Read and validate the existing `grasp/approach_speed`; retime both vertical
   Cartesian motions before execution and emit structured timing diagnostics.
5. Run focused tests and the Ground package regression in Melodic.

## Task 3: consume the Ground feature through an isolated M3.2 overlay

Files in the P450 worktree:

- add `ground_aerial_benchmark/config/m32_ground_overlay.yaml`;
- add targeted M3.2 launch/runner/config files without changing M3.1 files;
- add unit/contract tests for immutable paths, exact Ground feature commit,
  overlay rebuild-on-source-change, and required diagnostics.

TDD sequence:

1. Add failing contracts proving the M3.2 runner does not refer to the M3.1
   matrix/results and verifies both the immutable authority and Ground feature
   worktree.
2. Add a dedicated overlay path and always compare the expected source hash
   before reuse; rebuild if it differs.
3. Add targeted trial result fields for brick phase snapshots, target-sweep
   rejection, refine image/cloud diagnostics, Cartesian timing/action result,
   and provenance.
4. Run the package unit suite and a Noetic clean build.

## Task 4: targeted runtime loop

Do not invoke `run_m31_matrix.py`.

Run, diagnose, and minimally iterate on:

1. Easy: `o0t0_01_center_yaw0`.
2. O1T0 route/refine: `o1t0_04_far_yaw40` and/or
   `o1t0_05_far_yawm40`.
3. O1T0 controller: `o1t0_01_center_yaw0`.
4. O1T0 edge: `o1t0_06_edge_yaw60`.
5. A synthetic targeted safe-rejection scene whose available route crosses
   the protected brick.

For executable trials require:

- P450 is the only coarse source;
- navigation success and stable zero velocity;
- pre-refine brick displacement within the explicit safety bound;
- a fresh Ground refine pose in `aubo_i5_base_link`;
- Cartesian fraction at least the unchanged threshold;
- controller execution succeeds without tolerance changes;
- guarded grasp and measured lift at least `0.10 m`.

For the rejection trial require `NO_SAFE_CANDIDATE`, zero command, no refine or
pick trigger, and no brick displacement.  Repeat the successful representative
set to distinguish a one-off pass from stability.

## Task 5: verification, provenance, and commits

1. Run Ground Melodic build/tests in `bunker-aubo:melodic` and commit the
   independent Ground feature.
2. Pin that exact commit in the M3.2 overlay config, build Noetic/Gazebo 11,
   and rerun M3.2 unit/contract tests.
3. Run only the targeted smoke/stability set and create an M3.2 evidence
   bundle bound to source trees, overlay binary, commands, and run outputs.
4. Verify the immutable Ground authority is still clean at `72bea5b`, M3.1
   result hashes are unchanged, and no M3.1 scenario/statistics file changed.
5. Commit M3.2 source/evidence locally.  Do not merge or push unless requested.

