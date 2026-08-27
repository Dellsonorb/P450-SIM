# Pre-submission Repository Audit

Audit date: 2026-08-27

This document separates repository reproducibility from scientific task
success and from real-hardware readiness. Final source-only verification is
recorded after the release-evidence commit is created; dynamic claims below are
bound to the exact clean commits recorded by each trial.

## Reproducibility

- Active benchmark, bootstrap, build, launch, config and wrapper sources derive
  paths from the repository root or documented environment overrides. Historical
  evidence may retain `/home/lu/...` as immutable provenance.
- Benchmark mode creates a private ROS master and Gazebo master, launches an
  independently owned PX4/MAVROS/Ground process tree, forbids Gazebo reset as a
  fresh-trial substitute, and verifies descendant plus fixed-port teardown.
- `world -> map -> odom` calibration is explicit in the frozen runtime; no
  default identity transform is accepted by the aerial-ground bridge.
- `manifests/source-lock.json` locks PX4, `sitl_gazebo`, exported P450 and Ground
  authority/source identities. `manifests/paper-artifact-lock.json` binds the
  runner, adapters, launch files, scenarios, RBP table/generator and critical
  frozen method parameters.
- Bootstrap cannot make undeclared system upgrades. The environment verifier
  reports required failures separately from optional GUI/GPU/submodule warnings.

## Repository quality

- The root README provides clean-checkout bootstrap, environment verification,
  build and paper-grade runner commands.
- Lightweight CI intentionally performs source, schema, syntax, lock and unit
  checks only; GitHub Actions does not pretend to run PX4/Gazebo E2E.
- Third-party provenance and unresolved license declarations are explicit in
  `THIRD_PARTY_LICENSES.md`; `TO VERIFY` is used where the checked source does
  not establish a license conclusively.
- Large raw trials belong outside Git. The repository retains scenarios,
  summaries, representative figures, manifests and cryptographic hashes under
  `docs/ARTIFACT_STORAGE_POLICY.md`.
- Generated build/devel/install/log trees and Python caches are ignored and are
  not tracked release content.

## Paper experiment readiness

The four internal methods used the same clear side-up geometry and common
downstream. All completed paper-grade, fresh-process trials at clean S1 commit
`3de11097e2dfa741d62cfd6f1f387c177ef15155`:

| Baseline | Trial | Navigation | Refine | Grasp/Lift |
|---|---:|---:|---:|---:|
| `ground_only` | SUCCESS | PASS | PASS | PASS / 0.14492 m |
| `pose_only_uav` | SUCCESS | PASS | PASS | PASS / 0.14457 m |
| `aerial_bev` | SUCCESS | PASS | PASS | PASS / 0.14592 m |
| `task_aware` | SUCCESS | PASS | PASS | PASS / 0.14447 m |

The external `rbp` baseline (recorded under the former `irm` label) was dynamically tested at clean commit
`bde79745cb961d90dc55d5f7ca33680ae5b81e1c`:

- Clear: `paper_grade=true`, `SUCCESS`, 36 candidates, selected
  `r670_yp000`, navigation/refine/grasp passed, lift `0.14525 m`.
- Obstacle: `paper_grade=true`, obstacle present in the Ground costmap, frontal
  candidates rejected by Ground collision/path/target-sweep checks, lateral
  `r720_ym060` selected, navigation and refine passed. Two fresh trials then
  failed closed at the unchanged Cartesian arrival tolerance (`10.026 mm` and
  `10.116 mm` measured versus `10.000 mm`). This is a repeatable scientific
  task failure, not an infrastructure/provenance failure, and is reported as
  such rather than tuned away.

Compact evidence and external-archive hashes are stored in the two result
summaries linked from `docs/PAPER_ARTIFACT.md`.

## Source and integration boundaries

- S1 was locally merged to `main` as `ef61670`; its feature branch was retained.
- Paper-release infrastructure is isolated from frozen M1-M5 and Ground
  algorithms. RBP is a separate external baseline and does not consume M4/M5
  scores or Ground D435 observability scoring.
- The Ground authority commit remains
  `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`; the exported Ground snapshot is
  `e3db0f95b9f827c1862d04555e575f5db3711b41` with selected-source SHA-256
  `c71f64c655749130ffe0390d1561a8b048269d5fa894e53a937fc2762d0e2bdd`.
- No remote push, PR, tag, GitHub Release or Zenodo upload is part of this audit.

## Sim-to-Real boundary

Simulation completion is not real-hardware readiness. The following remain
unverified on physical hardware:

- real MID360 and D435i latency, timestamp discipline and extrinsic calibration;
- PX4 estimator behaviour, flight safety and real sensor synchronization;
- BUNKER 2D LiDAR, wheel/track slip, IMU integration and local-costmap tuning;
- AUBO/AG95 controller latency, payload, friction, bilateral contact and force;
- hardware emergency stop, workspace guarding and operator recovery procedures.

## Final verification record

The release content was verified on 2026-08-27 with these results:

- `Scripts/run_lightweight_ci.sh`: 631 tests discovered, 626 executed PASS,
  five documented environment/history-dependent skips, static syntax PASS and
  `git diff --check` PASS.
- `Scripts/build_paper_baseline.sh`: PASS for the pinned PX4 SITL binary,
  Prometheus/common/simulator packages, complete Ground Noetic compatibility
  overlay, M1-M5 consumers, deterministic RBP C++ service and benchmark runner.
- `Scripts/verify_environment.py --json`: 13 PASS, zero FAIL and two WARN.
  Warnings were optional-submodule command status and 7.6 GiB free disk; neither
  is a required runtime failure. PX4 and `sitl_gazebo` commits, ROS packages,
  Ground upstreams, GUI/GPU and fixed ports all passed.
- Portable-path scan: zero active runtime files containing `/home/lu/`; five
  matches remain only in historical test/result provenance.
- Artifact lock: 45 files checked, zero hash mismatch.
- Repository: 4,311 tracked files, 335.598 MiB total; zero file at or above
  100 MiB. Largest tracked file is 28,668,384 bytes.
- Credential scan: zero private-key/token signatures and zero credential-like
  filenames. Tracked generated/build/cache directories: zero.
- Frozen source diff from the paper-hardening base: zero file under Ground,
  M1, M2, M3, M4, M5 or the frozen system baseline.
- Quick Start dry-run bootstrap, runner `--help`, environment verification and
  the full build entry point all executed successfully.

The feature worktree is required to be clean after the evidence/documentation
commit and final verification. Any later source or lock change invalidates this
record until the checks are repeated.
