# P450-SIM

## Task-Aware Aerial–Ground Mobile Manipulation

[![lightweight-ci](https://github.com/Dellsonorb/P450-SIM/actions/workflows/ci.yml/badge.svg)](https://github.com/Dellsonorb/P450-SIM/actions/workflows/ci.yml)

P450-SIM is a reproducible aerial–ground mobile-manipulation simulation in
which a UAV provides target and aerial traversability evidence to guide a
BUNKER–AUBO mobile manipulator toward task-feasible retrieval poses.

`P450 RGB-D/MID360 → M5 aerial BEV → M4 approach selection → BUNKER navigation → D435 refine → AUBO i5 + AG95 side-up pick → Lift`

| Aerial perception | Aerial BEV | Physical lift |
|---|---|---|
| ![P450 RGB-D](Modules/brick_aerial_perception/docs/results/m1_rviz_694ae6b6.png) | ![M5 BEV](Modules/aerial_traversability/docs/results/20260818_m5_step1/visual/corridor_rviz.png) | ![Gazebo lift](Modules/aerial_ground_bridge/docs/results/m2_step3_visual/bdb18b69/ground_visual_bdb18b69/gazebo_lift_landing.png) |

These are retained acceptance images. No synthetic release GIF is supplied.

## Quick Start

The accepted integrated platform is Ubuntu 20.04, ROS Noetic, Gazebo 11 and
MoveIt 1. A full trial also needs a display-capable Gazebo installation and
the pinned PX4/Ground dependencies.

```bash
git clone https://github.com/Dellsonorb/P450-SIM.git
cd P450-SIM

# Read-only plan first; --apply performs only pinned source checkout/import.
Scripts/bootstrap_dependencies.sh
Scripts/bootstrap_dependencies.sh --apply

# Install missing ROS/apt dependencies only after reviewing the rosdep plan.
Scripts/bootstrap_dependencies.sh --apply --install-rosdeps
Scripts/verify_environment.py
Scripts/build_paper_baseline.sh
```

The bootstrap script does not upgrade Ubuntu, replace ROS, or alter system
configuration. Legacy Prometheus submodules are optional and require the
explicit `--with-optional-submodules` flag. See
[Reproduction Notes](docs/REPRODUCTION.md) for dependency and GUI details.

## Reproduce a Paper-Grade Trial

Paper-grade mode starts a private ROS master and owns the complete
Gazebo/PX4/MAVROS/Ground lifecycle. It never substitutes `gazebo reset` for a
fresh trial. Run from a clean commit:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash

python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --trial-dir clear-task-aware-01 \
  --artifact-root "$PWD/../p450-paper-artifacts" \
  --mode benchmark
```

`--artifact-root` keeps large raw evidence outside Git while preserving the
trial manifest and checksums. Development mode may reuse an existing runtime,
but its manifest is permanently marked non-paper-grade.

## Baselines

All internal baselines use the same downstream navigation, refine and physical
side-up manipulation. They differ only in the initial evidence and base-pose
selection policy.

| Method | UAV Pose | Aerial BEV | Multi-candidate Task Reasoning |
|---|---:|---:|---:|
| Ground-only | No | No | No |
| Pose-only UAV | Yes | No | No |
| Aerial-BEV | Yes | Yes | No |
| Task-aware | Yes | Yes | Yes |

`Aerial-BEV` is a single frozen Pose-only candidate with an aerial collision
gate; it is not M4 multi-candidate task-aware reasoning. The benchmark schema,
metric definitions and output contract are described in
[Paper Artifact](docs/PAPER_ARTIFACT.md).

## Architecture

- `Modules/brick_aerial_perception`: P450 RGB-D coarse brick pose (M1).
- `Modules/aerial_ground_bridge`: timestamp-strict `world → map → odom` bridge.
- `Modules/aerial_traversability`: task-centred MID360 BEV/evidence (M5).
- `Modules/task_aware_approach`: M4 task-feasible approach selection.
- `Ground/`: frozen BUNKER, AUBO i5, AG95, D435, MoveIt and navigation source.
- `Modules/paper_benchmark`: isolated single-trial runner and four adapters.
- `manifests/`: source and paper-artifact locks.

See [Architecture](docs/ARCHITECTURE.md) and
[Source Provenance](docs/SOURCE_PROVENANCE.md) for frame, component and frozen
boundary details.

## Accepted Results

| Scenario | Result | Navigation XY | Refine position | Brick lift |
|---|---:|---:|---:|---:|
| Clear nominal side-up | PASS | 0.0275 m | 0.00137 m | 0.14450 m |
| Occluded reachable side-up | PASS | 0.0191 m | 0.00145 m | 0.14453 m |
| No safe approach | SAFE REJECTION | no goal | manipulator not started | 0 m |

AG95 collision geometry opens to `0.0952 m`. A flat brick needs `0.117 m` and
is rejected as physically infeasible; the side-up target needs `0.055 m` and
is lifted through controlled motion, contact gating and guarded attachment.
Historical evidence remains under module `docs/results/` directories.

## Citation and License

A paper citation is not yet assigned. Until a publication record exists, cite
the repository URL and exact Git commit. Do not cite a planned tag.

The repository root is Apache-2.0, inherited from AMOVLAB Prometheus. Included
and fetched components retain their own terms; FAST-LIO is GPL-2.0 and several
Ground dependencies are BSD/MIT or not conclusively declared. Read
[Third-Party Licenses](THIRD_PARTY_LICENSES.md) before redistribution.

Artifact retention guidance is in
[Artifact Storage Policy](docs/ARTIFACT_STORAGE_POLICY.md). Simulation
acceptance is not a claim of real-hardware readiness.
