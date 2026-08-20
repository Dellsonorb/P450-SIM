# Final Simulation Readiness Design

Date: 2026-08-19  
Branch: `feature/final-simulation-readiness`  
Base commit: `b7636112b96c9751dc350b3ba38404e20c8985c2`

## Objective

Close the two blockers identified by the final baseline audit without changing
the frozen M4/M5 architecture, weights, safety thresholds, Ground navigation,
Ground refine, or manipulation algorithms:

1. replace the M1 all-red-pixels mask with an interchangeable RGB mask
   frontend that distinguishes the side-up Brick from red BUNKER/AUBO parts;
2. define and enforce a physically reproducible side-up placement/stability
   protocol; and
3. obtain one clean, continuous, provenance-bound Gazebo 11 run through
   `P450 -> M5 -> M4 -> Navigation -> Refine -> Pick -> Lift >= 0.10 m`.

This milestone is simulation readiness, not a paper benchmark and not a claim
that the RGB frontend is already robust on real imagery.

## Frozen boundaries

- M4 candidate generation, four base score weights, aerial adjustment,
  footprint checks, Ground make-plan validation and all safety thresholds stay
  byte-identical to the frozen line enforced by the existing smoke runner.
- The M5 mapper, evidence window, occupied/free/unknown semantics and evaluator
  remain unchanged.
- Ground authority `72bea5be3a5d7944ee7413ca2bdcdab51baf6400` and tested
  Ground source `e3db0f95b9f827c1862d04555e575f5db3711b41` remain clean.
- The backend contract remains
  `mono8 mask -> registered depth -> PointCloud2 -> PCA/OBB -> PoseStamped`.
- Brick dimensions stay `0.240 x 0.115 x 0.053 m`; side-up top dimensions are
  `0.240 x 0.053 m`, vertical height is `0.115 m`, grasp span is `0.053 m`.
- AG95 collision opening stays `0.0952 m`; no joint-limit expansion, pose
  teleport, runtime respawn/reset, static Brick, or unguarded attachment is
  permitted.

## Perception frontend alternatives

### Selected: RGB color proposals with brick-shape component selection

The frontend receives only the synchronized RGB image. HSV thresholds produce
independent red proposals, after which each connected component is audited by
rotated-rectangle aspect ratio, rectangularity and pixel area. Exactly one
plausible brick component is converted to the output mask. Zero plausible
components or an ambiguous best pair is rejected rather than guessed.

This is selected because it directly addresses the demonstrated failure—the
old frontend combined every red robot part into one mask—while retaining the
current image interface, deterministic provenance and lightweight Noetic
runtime. It is deliberately a simulation baseline frontend, not a claim of
real-world semantic generalization.

### Deferred: learned semantic segmentation

A compact U-Net/DeepLab-style model would better address real backgrounds, but
requires a labelled simulation/real dataset, training and model provenance.
Those are outside this final simulation-readiness milestone.

### Rejected: Gazebo object-ID or semantic ground-truth mask

An object-ID camera would produce a perfect mask but has no real sensor
counterpart and would make the final E2E evidence simulation-only by
construction.

## Frontend architecture and contract

A pure-Python package module owns the mask interface:

```text
RGB image
  -> MaskFrontend.segment(rgb)
  -> MaskResult(mask, state, reason, candidate audit)
  -> existing aligned-depth/backprojection/PCA path
```

Two configured modes exist:

- `rgb_shape_component`: final baseline mode;
- `hsv_all`: legacy diagnostic mode, retained only for direct comparison.

`rgb_shape_component` performs morphology before component extraction, rejects
components touching image boundaries, normalizes rotated-rectangle aspect ratio
to `long/short >= 1`, and computes rectangularity as contour area divided by
rotated-box area. Thresholds are frontend parameters and are not M4/M5 safety
thresholds. Selection is deterministic: candidates are ranked by a documented
shape score and the top result must exceed the minimum score and ambiguity
margin. The output mask contains only the chosen component.

The M1 node keeps the same RGB-D synchronizer and publishes the same mask,
aligned depth, cloud, pose and exact measurement key. Quality JSON adds
`mask_frontend`, candidate count, selected component metrics and rejection
reason. No downstream subscriber needs to change.

## Side-up physical placement protocol

The Brick remains a dynamic 2.5 kg rigid body. A physically reproducible
four-stop placement jig is spawned as ordinary collision geometry:

- two pairs of low gray stops are placed near the Brick's two long-axis ends;
- the inside gap is wider than the 53 mm Brick thickness by a documented
  placement clearance;
- the central AG95 grasp zone remains completely open;
- the stops are low enough to support only the Brick base and permit a vertical
  extraction; and
- the jig remains in the world for the whole run and is never moved or deleted.

The jig is an experiment fixture, not a target or navigation obstacle. Its
geometry is recorded in provenance and can be manufactured for real bench
tests. Its dimensions must be checked against the AG95 swept collision geometry
before acceptance.

A protocol gate observes Gazebo `ModelStates` but never writes model state. It
requires continuous stability before P450 arming:

- side-up roll/pitch within the configured angular tolerance;
- center height within the configured resting-height tolerance;
- XY within the placement envelope;
- linear and angular speeds below limits; and
- all conditions continuously true for the settle duration.

The same gate remains active until the aerial measurement has been accepted.
Any tip, slide, motion, missing model or stale model-state stream publishes a
terminal rejection, requests the existing P450 abort/landing path, and prevents
coarse-pose release. It does not reset the Brick.

## Runtime integration

The final runner starts in this order:

1. Gazebo world, dynamic side-up Brick and passive placement jig;
2. Ground compatibility overlay and frozen downstream in idle state;
3. Brick stability gate, waiting for a continuous READY window;
4. P450/M1/M5 source only after READY;
5. exact-key M2/M4 coarse handoff;
6. BUNKER navigation and stable stop;
7. AUBO observation through FollowJointTrajectory, fresh Ground D435 refine;
8. MoveIt pre-grasp/descend, AG95 close, bilateral contact-qualified guarded
   attachment and MoveIt lift.

The existing physical mobile-base wrapper may anchor the BUNKER at startup and
after stable navigation stop; it never writes AUBO/AG95 joints. All arm and
gripper motion remains FJT/MoveIt.

## Failure behavior

- Frontend no-candidate/ambiguity: M1 `REJECTED`, no pose.
- Brick not stable before timeout: infrastructure/protocol rejection, P450 does
  not begin sampling and no coarse pose is released.
- Brick destabilizes during aerial sampling: abort/land, no coarse pose.
- M5/M4/Ground failures: existing fail-closed behavior remains authoritative.
- Missing bilateral contact, illegal penetration, insufficient opening or
  inadequate lift: no successful attachment/Lift verdict.

No failure path retries by moving/resetting the Brick or injecting a pose.

## Verification

### TDD/offline

- Demonstrate the legacy union mask includes multiple red structures.
- Demonstrate the selected frontend returns only one brick-shaped component.
- Reject no candidate, boundary component and ambiguous candidate inputs.
- Verify frontend selection does not alter output shape/type or backend call
  order.
- Verify stability gate requires a continuous window and latches tip/slide,
  stale stream and missing-model failures.
- Verify jig dimensions leave the central grasp corridor clear.
- Verify runner/provenance forbids state-writing shortcuts and binds frontend,
  jig, source, Ground and overlay hashes.

### Directed Gazebo checks

1. RGB discrimination check with the Brick and the red BUNKER/AUBO visible in
   the same real Gazebo image: mask overlaps the Brick and excludes robot red
   structures.
2. Placement check over the full aerial sampling duration: Brick stays side-up
   and within the stable envelope; the jig remains fixed.
3. AG95 clearance check: open/pre-grasp/descend/close/lift produces no jig or
   illegal Brick collision and the contact guard remains authoritative.
4. One clean continuous E2E run reaches measured Brick lift `>= 0.10 m` with no
   artificial pose and no runtime shortcut.

## Evidence and completion rule

The run directory records source commit and clean state, Ground commits and
source hash, overlay/source/binary hashes, frontend parameters and audit,
fixture geometry hash, scenario hash, exact source key, stage transitions,
navigation/refine errors, joint trajectory/time history, gripper opening,
contacts/penetration, attachment decision, initial/final Brick poses, lift,
terminal zero-speed state and selected RGB/mask/Gazebo visual evidence.

`FINAL SIMULATION READY` is allowed only when the same clean-commit run passes
all stages and measures lift `>= 0.10 m`. Otherwise the report remains
`NOT READY` with the first genuine blocker; prior subsystem evidence is not
substituted for the missing E2E run.
