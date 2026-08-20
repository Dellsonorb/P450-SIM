# Final Simulation Readiness

## Verdict

`FINAL SIMULATION READY`

`NOT READY FOR UNSUPERVISED REAL-HARDWARE OPERATION`

The accepted runtime is clean commit
`87ea5ad6868eb9a3805ac900c62820b282e5e6c9`. It completed the requested
continuous Gazebo 11 chain without an artificial pose, mission-time teleport,
expanded AG95 limits or unqualified attachment:

```text
P450 RGB-D -> M1 Brick Pose -> M5 aerial BEV -> M4 task-aware candidate
-> BUNKER navigation/stable stop -> new Ground D435 refine
-> MoveIt/FJT -> AG95 bilateral guarded contact -> Brick Lift
```

The clear run lifted the Brick by `0.144503 m`; the persistent-occlusion run
selected `radial_045` and lifted by `0.144528 m`. The no-safe run rejected all
nine candidates with `NO_TASK_FEASIBLE_CANDIDATE` and formally verified zero
move_base goal, zero downstream pose, an all-zero navigation command trace,
zero Ground manipulation and terminal zero speed.

The RGB frontend evidence is bound to exact measurement stamps. Raw RGB,
CameraInfo, selected mask and debug RGB were archived together; real BUNKER
URDF frames projected into the same images and their mask neighborhoods were
zero. The backend remained `mask -> depth -> cloud -> PCA/OBB -> pose`.

The physical manipulation contract remains conservative: flat requires
`0.117 m` and is rejected against the real `0.0952 m` AG95 collision opening;
side-up requires `0.055 m`, then requires verified pre-open, bilateral pad
contact, bracketing, opposed normals and penetration below `0.003 m` before
the simulation-only attachment may occur.

All durable artifacts, including M4/M5 audits, Ground diagnostics, runtime
logs, RGB/mask images and provenance, are under
`docs/results/final-simulation-readiness-87ea5ad6/`; `SHA256SUMS` covers every
archived artifact except itself.

This verdict authorizes staged hardware preparation only. Sensor calibration,
time synchronization, PX4 localization, BUNKER slip/braking, real AUBO/AG95
drivers, force/current-based retention, emergency stop and representative
real-image validation remain open and must be closed on hardware.
