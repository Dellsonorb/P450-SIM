# P450-SIM GitHub Publication Design

## Goal

Publish one auditable repository containing the locally validated P450 aerial
and BUNKER/AUBO/AG95/D435 Ground simulation sources without publishing build
products, credentials, caches, or unrelated simulator binaries.

## Authoritative inputs

- P450 integrated simulation: commit `c4ad8f94349cd42c4bd3d7b4ea1151857b17b5f2`
  from `feature/final-simulation-readiness`.
- Ground simulation: commit `e3db0f95b9f827c1862d04555e575f5db3711b41`
  from the clean `system-baseline-ground` worktree.
- Prometheus PX4: upstream commit `713814f4ee`; it remains an external
  dependency and is locked in the source manifest rather than vendored with
  its build tree.

## Repository layout

- `Modules/`, `Simulator/gazebo_simulator/`, and the remaining Prometheus
  sources are the P450/Gazebo/M1--M5 implementation.
- `Ground/` is a source-only snapshot of the tested Ground baseline.
- `manifests/` records exact input commits, trees, upstream repositories, and
  exclusions.
- `docs/` explains architecture, provenance, setup, and accepted evidence.
- `tests/` validates the publication contract.

## Publication boundary

Include tracked source, configuration, launch files, models, tests, reports,
and compact evidence required to understand and reproduce the accepted
simulation. Exclude `build/`, `devel/`, `install/`, `log/`, ROS bags, Docker
layers, editor caches, credentials, and the unused 719 MiB AirSim prebuilt
tree. Third-party Ground packages remain reproducible through
`Ground/upstream.repos`.

No M4/M5 weights, safety thresholds, navigation logic, perception algorithm,
or manipulation behavior is changed by this publication.

## Acceptance

The release is acceptable only when:

1. both authoritative commits and tree hashes are recorded;
2. no file is 100 MiB or larger and no known secret signature is present;
3. generated workspace directories and nested Git metadata are absent;
4. repository layout tests and the existing lightweight source test suite pass;
5. the committed `main` branch is pushed and independently read back from
   `Dellsonorb/P450-SIM`.
