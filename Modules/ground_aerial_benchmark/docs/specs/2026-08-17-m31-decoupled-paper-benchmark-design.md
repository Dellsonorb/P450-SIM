# M3.1 Decoupled Paper Benchmark Design

## Goal

Measure Ground-only and P450-assisted task performance when initial visual
occlusion (`O0/O1`) and Ground traversal/approach difficulty (`T0/T1`) are
controlled independently.  The accepted M3 Pilot evidence under
`docs/results/m3_22505abf/` remains byte-for-byte unchanged and is retained as
the coupled-geometry baseline.

## Chosen architecture

M3.1 is an independent benchmark layer inside `ground_aerial_benchmark`.  It
adds a paper matrix, strict four-condition scenario loader, renderer, metrics,
report, and matrix runner.  A single-trial execution still uses the accepted
M3 orchestrator and the same frozen Ground/P450 launch graph, so neither
perception nor Approach/Navigation/Refine/Pick algorithms or thresholds change.

The alternatives were rejected for these reasons:

- Replacing the Pilot matrix would destroy the accepted comparison baseline.
- Creating a second ROS package would duplicate the complete runtime and make
  downstream equivalence harder to audit.
- The selected independent layer keeps the scientific schema separate while
  reusing the exact runtime at the trial boundary.

## Scenario model

The matrix contains exactly 18 canonical scenarios and runs each exactly once
with `ground` followed by `aerial`, for 36 trials total:

- `O0T0`: 4 visible and normally reachable scenes.
- `O1T0`: 6 Ground-occluded but normally reachable scenes.  This is the core
  causal comparison.
- `O0T1`: 4 visible scenes with an explicitly restricted Ground path or
  approach.
- `O1T1`: 4 scenes with separate occlusion and traversal obstacles.

Every obstacle is a static Gazebo box with both collision and visual geometry.
Each obstacle has one declared role: `occlusion` or `traversal`.  The schema
enforces that O1 scenes contain an occlusion obstacle, T1 scenes contain a
traversal obstacle, and O1T1 uses distinct models for the two roles.  Each O1
screen is 1.40 m wide so it covers the complete nine-view Ground search sweep;
P450 view rays must remain clear in every scene.

The two variables also have an explicit temporal protocol so that geometry
cannot leak from one axis into the other.  Occlusion geometry exists in
Gazebo throughout initial coarse perception, then is removed after the source
measurement is terminal and before coarse-pose release.  Traversal geometry
is absent during initial perception, then is spawned after that same terminal
measurement and before coarse-pose release.  The benchmark waits for both the
Gazebo model transition and a fresh frozen-navigation global costmap update:
after observing a post-removal scan it invokes the standard
`/move_base/clear_costmaps` service, then requires a newer costmap in which the
occluder footprint is clear; the traversal footprint must be occupied.
Ground and aerial trials use the same protocol and canonical obstacle
geometry.  No image, pose, costmap, planner output, or threshold is altered.

Admission checks are deliberately benchmark-only and do not alter runtime
behavior.  They verify initial model clearance, the obstacle/laser height
relationship, a Ground-view occlusion proxy for O1, a collision-free frozen
candidate and route corridor for T0, and a restricted nominal route/approach
for T1.  Actual Ground detection and navigation outcomes remain empirical and
are never synthesized from these labels.

## Fair runtime data flow

For each canonical scenario the runner renders one world and then executes:

1. Ground source or P450 source obtains the initial coarse pose while the O1
   occluder is physically present.
2. The benchmark removes any O1 occluder, spawns any T1 traversal obstacle,
   and audits the corresponding fresh costmap transition.
3. The existing one-shot source gate publishes exactly one coarse pose.
4. The identical frozen Ground downstream performs Approach, Navigation,
   Refine, planning, grasp, and physical lift verification.
5. The trial writes the existing result contract plus the four-condition
   label and scenario hash.

Both strategy records must have identical scenario hashes and a single common
`downstream_source_hash`.  Manual pose publication, expected-result flags,
retries, trial limits, threshold overrides, fusion, YOLO, LiDAR, RL, and
task-aware behavior are forbidden.

For the Noetic/Gazebo 11 stationary-search compatibility model only, gravity
is disabled on the controlled AUBO subtree in the generated URDF.  This limits
unactuated motion during the short interval before ros_control loads; joint
dynamics and real FollowJointTrajectory execution remain enabled.  The frozen
discovery executable is released only after all three controllers are running
and a complete finite six-joint state is available.  The wrapper sends one
seven-second FollowJointTrajectory from that measured state to the frozen
ready target; this is a Noetic/Gazebo 11 compatibility initialization, not a
Gazebo joint-state setter.  The unchanged five-second ready trajectory then
confirms the same target and performs the authoritative stable-arrival check.
The compatibility readiness wait is bounded at 25 wall seconds so a broken
Gazebo/controller startup is classified as infrastructure failure, not as a
scientific initial-detection rejection.
Ground authority, the downstream model, all nine search trajectories, and the
frozen perception/arrival thresholds remain unchanged.

## Metrics

Each condition and strategy reports:

- Initial Detection, Approach, Navigation, Refine, Planning, Grasp, and E2E
  rates.
- `P(Navigation Success | valid coarse pose)` using initial detections as the
  denominator.
- `P(Grasp Success | successful refine)` using successful refine trials as the
  denominator.
- Coarse pose XY/Z/position/yaw error, navigation error, Ground refine error,
  coarse perception time, total task time, P450 flight time/distance, and
  failure-stage counts.

A zero conditional denominator is reported as `null` with numerator and
denominator retained; it is never silently converted to zero.

The two paper questions are answered only from measured paired outcomes:

- O1T0 establishes task benefit only if aerial assistance improves E2E, not
  merely initial detection.
- T1 establishes the Pose-only limitation when a valid aerial coarse pose is
  followed by Approach/Navigation failure or no downstream E2E improvement.

## Failure and evidence policy

An infrastructure-incomplete trial aborts the formal matrix and cannot be
counted as a scientific failure.  Scientific rejection at any frozen stage is
recorded and stops later stages normally.  There are no automatic retries.

The formal result directory contains the copied matrix, all 36 immutable trial
directories, nested SHA-256 manifests, CSV/Markdown/JSON summaries, four GUI
representative cases, exact Git/tree/environment provenance, and regressions.
The final report links the immutable Pilot evidence rather than copying,
renaming, deleting, or overwriting it.

## Verification

TDD covers schema counts and role constraints, pair identity, world collision
geometry, conditionals, stage funnels, failure distributions, no-retry runner
contracts, and evidence hashes.  Runtime verification proceeds from one scene
per condition to the 36-trial headless matrix, then one GUI case per condition.
The milestone finishes with the complete M1/M2/M3/M3.1 Noetic suite and the
frozen Melodic Ground acceptance/full-pick regression.
