# Final Baseline Freeze Report

## Verdict

`SIMULATION BASELINE READY FOR REAL-HARDWARE PREPARATION`

`NOT READY FOR UNSUPERVISED REAL-HARDWARE OPERATION`

The final runtime source was the clean commit
`87ea5ad6868eb9a3805ac900c62820b282e5e6c9`. It completed one clear and one
persistent-occlusion continuous P450-to-lift task, and an explicit no-safe
candidate run failed closed with zero downstream motion. This closes Final
Simulation Readiness. It does not substitute for calibration, driver,
functional-safety, force/contact and staged hardware validation.

## Frozen baseline

- Ubuntu 20.04, ROS Noetic, Gazebo 11.15.1, PX4/Prometheus P450.
- M1 `rgb_shape_component` RGB mask frontend followed by the unchanged
  depth/pointcloud/PCA backend.
- M2 exact-key, measurement-time `world -> odom` bridge.
- M5 multi-view XY-column aerial BEV and frozen M4 task-aware candidate
  evaluator.
- Frozen Ground Approach, move_base/rear-heading safety, D435 refine and
  MoveIt/AG95 side-up manipulation through the Noetic compatibility overlay.
- Ground authority `72bea5be3a5d7944ee7413ca2bdcdab51baf6400` and tested
  Ground `e3db0f95b9f827c1862d04555e575f5db3711b41` remained clean.

No M4/M5 weight, safety threshold, candidate generator or Ground algorithm was
changed during final acceptance.

## Acceptance summary

| Contract | Evidence | Result |
|---|---|---|
| clear continuous E2E | 4.67 mm coarse error, 27.53 mm navigation error, 1.37 mm refine error, 0.144503 m lift | PASS |
| persistent occlusion but reachable | obstacle retained into Ground costmap; `radial_045`; 19.14 mm navigation error, 1.45 mm refine error, 0.144528 m lift | PASS |
| no safe approach | 0/9 candidates; `NO_TASK_FEASIBLE_CANDIDATE`; zero goal/command/downstream pose/manipulation | PASS |
| frontend discrimination | exact-stamp RGB/mask images; visible BUNKER `wheel2_Link` projected outside selected mask | PASS in Gazebo |
| side-up stability | dynamic Brick + passive fixture + read-only continuous stability gate; no runtime reset | PASS |
| physical grasp | pre-open, bilateral contacts, bracketing, opposed normals and bounded penetration before attachment | PASS |
| no arm teleport | paused startup initialization separated from mission; MoveIt/FJT runtime; no runtime joint/model write | PASS |
| flat negative | 117 mm required > 95.2 mm maximum; `PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP` | PASS |

The two successful runs each used a new Ground D435 pose after stable BUNKER
stop; neither used the aerial coarse pose for grasp. P450 landed and its
simulated sensors were quiesced after task-aware approach selection and before
Ground manipulation. The success lift threshold was 0.10 m.

## Scope and honest readiness boundary

This freeze proves a credible Gazebo 11 baseline and makes controlled hardware
bring-up the correct next phase. It does not prove:

- real D435/MID360 segmentation, depth, timing or extrinsic performance;
- PX4 estimator continuity, real `world/map/odom` calibration or time sync;
- BUNKER slip, braking and base compliance under AUBO reaction loads;
- real AUBO driver/controller and protective-stop behavior;
- AG95 force/current-based retention, friction, payload or brick slip; or
- system-level emergency-stop, geofence and operator recovery procedures.

The RGB shape frontend intentionally remains a simulation-calibrated,
replaceable frontend. Real imagery must be collected before deciding whether
it is sufficient or should be replaced by a trained RGB segmentation model.
The downstream mask/depth/pose interface does not need to change.

## Provenance boundary

The runtime result, M4/M5 audits, Ground diagnostics, logs, exact-stamp visual
artifacts and provenance are stored under
`docs/results/final-simulation-readiness-87ea5ad6/`. `SHA256SUMS` covers every
archived artifact except itself. The subsequent freeze documentation/test
commit changes no runtime file; the audited runtime remains
`87ea5ad6868eb9a3805ac900c62820b282e5e6c9`.

The conclusion is therefore: proceed to driver installation, calibration and
staged low-energy real-hardware preparation; do not start an unattended full
air-ground manipulation experiment.
