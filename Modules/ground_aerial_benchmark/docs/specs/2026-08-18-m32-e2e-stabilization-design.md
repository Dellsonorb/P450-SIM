# M3.2 P450-assisted E2E Stabilization Design

## Scope and invariants

M3.2 stabilizes the existing chain:

`P450 detection -> BUNKER approach/navigation -> stopped base -> Ground D435 refine -> AUBO/AG95 pick -> lift`

The M3.1 benchmark commit `7c4dc4e9`, its 36-trial matrix, scenarios, statistics,
and formal evidence remain immutable.  M3.2 uses only targeted diagnostic/smoke
runs.  The authoritative Ground checkout
`/home/lu/navCarProject_ws/bunker_aubo_ws` remains clean at
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400`.  Generic Ground fixes are made in
the independent `feature/m32-approach-pick-stability` worktree and are then
consumed by a separate Noetic compatibility overlay.

No perception or grasp quality threshold is relaxed.  M1 perception, the M2
bridge, rear-heading safety gate, D435 estimator, and grasp geometry are not
rewritten.

## Evidence-based failure classification

### Refine rejection

The historical `o1t0_04_far_yaw40` and `o1t0_05_far_yawm40` failures are not
camera threshold failures.  In an unmodified targeted replay selecting
`brick_short_positive`, the brick moved continuously during `NAVIGATING` from
`[1.480, 0.080]` to approximately `[2.482, -0.144]` (about `1.03 m`) before
refine began.  The low brick is below the navigation laser's reliable obstacle
height, while the frozen Approach implementation checks the goal footprint and
the costmap plan but does not protect the known target itself.  The selected
route therefore swept the BUNKER footprint through the brick.

The historical `o1t0_06_edge_yaw60` reported about `98.95 mm` refine XY error,
but the refined pose was within about `0.9 mm` of the brick's actual displaced
Gazebo position.  This confirms that the apparent error was pre-refine target
motion, not a D435 estimator bias.

### Cartesian failure

All representative O0T0/O1T0 failures computed `100%` Cartesian paths with
27--28 points.  The failure was controller execution:
`GOAL_TOLERANCE_VIOLATED`, not IK, collision checking, or path fraction.  A
targeted controller trace showed that a `0.15 m` vertical motion was timed at
about `0.825 s`; joint tracking error approached the unchanged `0.08 rad`
controller tolerance.  The existing `grasp/approach_speed: 0.03` configuration
is read nowhere by the pick node.  This creates a compatibility-sensitive fast
trajectory and nondeterministic terminal settling on Gazebo 11.

## Fix 1: known-target swept-path protection

The Ground Approach generator will treat the known brick as protected geometry
even when it is absent from the laser costmap.

For every path returned by `/move_base/make_plan`:

1. Represent the brick as its configured oriented rectangle plus a small,
   explicit safety padding.
2. Interpolate each path segment at bounded translation and yaw increments.
3. Transform the existing padded BUNKER footprint at every intermediate pose.
4. Reject the candidate as `TARGET_SWEEP_COLLISION` if the footprint overlaps
   the protected brick at any sample.

This is a candidate safety filter, not a planner.  `move_base` remains the only
path planner.  Safe candidates keep their existing score/order; if all
candidates are unsafe, the frozen fail-closed `NO_SAFE_CANDIDATE` behavior is
preserved.  The check is portable to Melodic and a real low-profile target
because it uses the already known brick pose rather than Gazebo ground truth.

## Fix 2: enforce configured Cartesian speed

The Ground pick node will honor the existing `grasp/approach_speed` parameter
for vertical approach/lift trajectories.

After MoveIt returns a collision-checked Cartesian trajectory:

1. Compute requested Cartesian travel distance and the minimum duration
   `distance / approach_speed`.
2. If MoveIt's trajectory is faster, scale every point's timestamp,
   velocity, and acceleration consistently.
3. Require strictly increasing finite timestamps and explicitly end with zero
   velocity/acceleration.
4. Log original duration, retimed duration, distance, and requested speed.
5. Fail closed on malformed or non-finite trajectories.

The controller goal/path tolerances and perception/grasp gates remain exactly
unchanged.  The implementation uses only trajectory message fields so it is
compatible with both Melodic and Noetic; it does not depend on the newer Noetic
`max_cartesian_speed` service field.

## M3.2 runtime and evidence

M3.2 adds an isolated targeted runner/config, never changes the M3.1 matrix.
Each trial records:

- selected/rejected Approach candidates and target-sweep reason;
- brick displacement before navigation, at arrival, and before refine;
- brick pose in `aubo_i5_base_link`;
- mask bounding box/border state, point count, depth range, and refine gate
  stability where available;
- Cartesian fraction, original/retimed duration, action outcome, and terminal
  joint error;
- lift and terminal P450/BUNKER state;
- exact P450 repository commit/tree, Ground feature commit/tree, immutable
  Ground authority commit/hash, overlay source hash, binary hash, and commands.

Acceptance uses one Easy scene, three historical O1T0 representatives (short
route/refine, center planning, edge yaw), and one deliberately unsafe target
route.  Executable scenes must complete lift without threshold relaxation; the
unsafe scene must reject before navigation with zero velocity and no target
motion.  Successful cases are then repeated as a small stability loop.  This is
functional stabilization evidence, not a replacement paper benchmark.

