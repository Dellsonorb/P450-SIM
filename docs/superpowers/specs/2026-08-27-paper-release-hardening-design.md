# Paper Release Hardening Design

Date: 2026-08-27

## Goal and release boundary

Turn the validated P450-to-side-up-pick simulation into a repository that a
third party can inspect, build, run, and use for controlled paper experiments.
The work improves orchestration, reproducibility, documentation, provenance,
and baseline coverage. It does not change M1/M2 perception and bridge
semantics, M4 scoring or safety thresholds, M5 traversability semantics,
Ground navigation/refine, MoveIt grasp logic, or the AG95 physical gate.

The work is deliberately split into three release cycles so no incomplete
infrastructure is mixed into the stable branch:

1. finish S1 and locally merge it into `main`;
2. create `feature/paper-release-hardening` for portability and repository
   presentation work;
3. create `feature/irm-baseline` for the isolated external comparison (later
   reclassified without algorithm changes as RBP).

No phase pushes, rewrites history, deletes historical evidence, creates a tag,
or uploads artifacts.

## S1 benchmark architecture

`Modules/paper_benchmark` remains the only public experiment entry point. A
strict scenario document and the fixed baseline registry select exactly one
adapter. YAML never supplies an executable command. Every adapter returns a
bounded `ProcessSpec`, an explicit terminal contract, source/runtime identity,
and method-specific runtime-evidence checks.

All four internal methods use the same `clear_nominal_side_up` geometry and
the same physical Ground downstream:

- `ground_only`: nine-view Ground D435 discovery with the existing side-up
  parameter contract, then the frozen Pose-only Approach and downstream;
- `pose_only_uav`: the scenario's three fixed P450 views, M1/M2 pose handoff,
  one frozen Pose-only Approach, and downstream, with M4 and M5 absent;
- `aerial_bev`: the same P450 pose and one frozen Pose-only Approach, with an
  isolated action proxy that applies the existing `AerialEvidenceEvaluator`
  to that one candidate before any real `/move_base` goal is sent;
- `task_aware`: the existing three-view M5/M4 multi-candidate runtime without
  changed parameters or safety logic.

For Aerial-BEV, the frozen Pose-only node publishes to private topics and sends
its goal to a private action name. The paper adapter's action proxy reconstructs
the complete Ground `make_plan` path, applies the actual padded BUNKER footprint
to the exact-stamp aerial grid, and either forwards the unchanged goal to real
`/move_base` or publishes `AERIAL_OCCUPIED` and aborts without navigation. Free
and unknown evidence are audited but do not create alternative candidates and
do not invoke the M4 scorer.

## Lifecycle and provenance correction

The process ownership unit is the recursively observed descendant lineage of
each supervised top-level process, not only its initial process group or POSIX
session. GNU `timeout` creates a child process group, while `roslaunch`, Gazebo,
and individual ROS nodes may create entirely new sessions. A background `/proc`
sampler therefore retains descendant identities as `(pid, start_time)` even
after re-parenting; an inherited per-root ownership token closes the fast-orphan
window, while the start time prevents PID reuse from inheriting ownership.
Snapshots, signals, teardown verification, and remaining-member reports cover
every observed descendant process group and session. This closes both observed
gaps: missing the `timeout`/`roslaunch` group and missing ROS/Gazebo descendants
that call `setsid()`.

Port postflight uses bounded condition polling. TCP `TIME_WAIT` after a clean
PX4/Gazebo close is not silently accepted, but the runner waits a short fixed
envelope for bind availability before declaring infrastructure failure. A
listening process or port that remains unavailable at the deadline still
fails closed. The manifest records every probe and elapsed wait.

Each paper-grade trial records canonical inputs, method, source commit and
source-tree hashes, exact child command and environment, ROS graph, TF,
parameters, method-specific evidence, normalized metrics, lifecycle, process-
lineage teardown, port pre/postflight, manifest, and checksums. Scientific
failure remains separate from infrastructure validity.

## Portable repository hardening

After S1 is locally merged, active launch/config/script files are classified by
an executable-source allowlist. Machine paths in historical evidence, archived
logs, and old plans remain byte-for-byte provenance. Active runtime paths use
environment overrides with defaults derived from the checkout root and a
machine-readable dependency layout. A release test rejects `/home/lu/` in
active runtime sources while explicitly excluding immutable evidence.

The repository gains three small public entry points:

- a read-only environment verifier reporting PASS/WARN/FAIL;
- a dependency bootstrap that initializes declared repositories and prints
  privileged/manual steps without upgrading the host;
- a build script for P450 packages, paper benchmark, and the Noetic Ground
  compatibility overlay.

The root README leads with the task-aware aerial-ground manipulation result,
uses only existing representative images, distinguishes all baseline inputs,
and links Quick Start, architecture, reproduction, results, citation, and
license material. No synthetic GIF is generated without real sequential
frames.

Lightweight CI runs repository integrity, non-ROS unit/contract tests, Python
syntax, XML/YAML parsing, shell syntax, and source-lock checks. It never starts
Gazebo, PX4, or MoveIt. Large future trial data are directed to an external
artifact root; Git retains compact configs, summaries, manifests, checksums,
and representative figures. Existing evidence is never removed.

Third-party license documentation reports only licenses found in vendored
files or authoritative upstream metadata. Unknown cases are marked `TO VERIFY`.
The paper artifact lock records source commits and hashes for the canonical
scenario, baseline config, sensor settings, frozen method parameters, and
runner.

## RBP external baseline (terminology correction)

RBP is isolated under the legacy path `Modules/baselines/irm_base_placement`.
It builds an offline sampled IK/reachability representation from the pinned AUBO i5 robot
model and maps a side-up grasp target to BUNKER base-pose candidates. Runtime
selection is based on manipulation reachability, followed only by the common
Ground footprint/costmap/make-plan safety filters. It consumes neither M5
aerial evidence nor M4 scoring, Ground D435 observability scoring, or any
task-aware multi-factor score.

The RBP adapter emits the same Approach Pose interface as other methods and
uses the same frozen Navigation/Refine/Pick downstream. Acceptance is limited
to unit tests, a reachability visualization, one clear smoke, and one obstacle
smoke. It is added to the strict baseline registry only after those checks.

## Verification and completion rule

Development uses unit, contract, schema, and static tests. Each release cycle
runs one necessary dynamic smoke per newly enabled method. Final verification
checks all five baseline smoke records, portable-path enforcement, clean
checkout Quick Start, lightweight CI commands, source/artifact locks, licenses,
tracked-file size, credentials, clean worktrees, and frozen-source diffs.

The final report says `PAPER REPOSITORY READY FOR FORMAL EXPERIMENTS` only when
every stated gate passes. It remains explicit that real MID360/D435 timing,
BUNKER localization and slip, calibration, AUBO/AG95 force/contact behavior,
time synchronization, and emergency-stop behavior require hardware testing.
