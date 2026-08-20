# Publication Verification

Date: 2026-08-20

## Source export

- 3,439 regular P450 tracked files were byte-for-byte compared with commit
  `c4ad8f94` after applying the documented AirSim/root-publication exclusions.
- 759 Ground tracked files were byte-for-byte compared with commit `e3db0f95`.
- Result: zero missing or changed exported source files.
- Four optional Prometheus submodules retain their original gitlink commits and
  URLs through `.gitmodules`.

## Test evidence

The complete affected source suites were run in the original clean P450
worktree, where their build-cache and historical-commit preconditions exist:

| Suite | Tests | Result |
|---|---:|---:|
| brick_aerial_perception | 47 | PASS |
| aerial_ground_bridge | 146 | PASS |
| task_aware_approach | 115 | PASS |
| aerial_traversability | 61 | PASS |
| ground_aerial_benchmark | 88 | PASS |
| system_baseline_freeze | 64 | PASS |
| **Total** | **521** | **PASS** |

The public snapshot's own `tests/test_release_layout.py` passes 6/6. Two
development-only checks are intentionally not claimed as standalone clean-clone
tests: one reads the excluded catkin `CMakeCache.txt`; the other diffs two
historic development commits. Their original source tests were not altered and
both passed in the authoritative worktree above.

## Safety and size checks

- No known private-key, GitHub-token, GitHub PAT, or AWS access-key signature
  was found.
- No credential-like file (`.env`, private key, P12/PFX) was found.
- No published file reaches GitHub's 100 MiB blocking limit; the largest files
  are the existing 27.3 MiB Gazebo sensor meshes.
- No generated `build/devel/install/log`, nested `.git`, Python cache, ROS bag,
  or Docker cache is included.

Dynamic Gazebo claims are not regenerated during publication. They remain tied
to runtime commit `87ea5ad6` and the immutable evidence hashes archived under
`Modules/system_baseline_freeze/docs/results/final-simulation-readiness-87ea5ad6`.
