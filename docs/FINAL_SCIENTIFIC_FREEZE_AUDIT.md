# Final Scientific Freeze Audit

Date: 2026-08-27 (Asia/Shanghai)

This audit is the source-only handoff before the clean SSD build. No formal
paper matrix, Gazebo smoke, parameter tuning, or remote publication was run as
part of this freeze.

## Frozen scientific scope

The parent candidate is `4c8f438b2f25213b6e30c5ae49451d87c3978d91`.
The final-freeze delta is limited to ground-truth information isolation, the
scientific RBP name, paper scenario documents, analysis/plotting tools,
provenance locks, tests, and documentation. It does not change M1 perception,
M4/M5 algorithms or weights, Ground navigation/refine/MoveIt, AG95 limits, or
RBP numerical ranking parameters.

The authoritative Ground snapshot remains read-only:

- declared commit: `e3db0f95b9f827c1862d04555e575f5db3711b41`;
- selected-source SHA-256:
  `c71f64c655749130ffe0390d1561a8b048269d5fa894e53a937fc2762d0e2bdd`;
- all Noetic/Gazebo 11 decision-isolation changes are exact patches or wrappers
  in `Modules/system_baseline_freeze`.

## Ground-truth boundary

The normative policy and complete active consumer table are in
[`GT_INFORMATION_POLICY.md`](GT_INFORMATION_POLICY.md). The lifecycle is

`BOOTSTRAP -> PRE_TRIAL_VALIDATION -> t0 -> ROBOT_EXECUTION -> EVALUATOR`.

The machine inventory scans the active perception, M5, M4, RBP, navigation,
refine, manipulation-wrapper, orchestration, evaluator, and Gazebo-plugin
sources. It classifies all ROS truth interfaces and Gazebo `WorldPose()` uses.
The guarded-attachment and pick C++ sources are additionally checked after
application of their exact compatibility patches.

Decision-isolation changes are:

- startup stow may add a Brick collision guard only from a fresh task/refine
  `PoseStamped` and known dimensions; it never falls back to Gazebo target
  truth;
- the Brick stability and shared-world geometry checks terminate at `t0`;
- post-`t0` obstacle persistence is verified from Ground scan/costmap evidence,
  not model state;
- guarded attachment uses AG95 opening, bilateral pad contacts, opposed
  normals, penetration, and enclosure/contact geometry, never Brick
  `WorldPose()`;
- runtime controller completion and evaluator retrieval outcome are separate;
  the evaluator has no publisher/service and cannot drive the state machine;
- the public clean-build and trial runners both require the scientific Ground
  overlay and its complete patch manifest.

Expected audit result: active `FORBIDDEN = 0`, unclassified matches `= 0`,
missing declarations `= 0`.

## RBP terminology and numerical identity

The scientific method is **Reachability-Based Base Placement (RBP)**. The ROS
package/path `irm_base_placement` is retained only as a legacy implementation
identifier. The method is sampled task-specific reachability/IK base placement,
not a classical inverse reachability map.

| Frozen property | Audit value |
|---|---:|
| sampled candidates | 36 |
| offline map SHA-256 | `915e8a2faf8651d0ec900a3b7594605d169abeac851d6d3e1b0076bb66ed9d82` |
| numerical config projection SHA-256 | `ee5cb0fb1e741f418fcbfc80d6e898468c137ad76789877cf0b6cebac9f23bc6` |

The audit independently reads the former `*_irm` artifacts from parent commit
`4c8f438` and requires byte-identical map and numerical-configuration hashes.

## Scenario freeze

`Modules/paper_benchmark/config/paper_experiments/pilot` contains five
`development` configurations and `formal` contains five `evaluation`
configurations: `O0T0`, `O1T0`, `O0T1`, `O1T1`, and `T2`.

All scenarios declare a world-frame side-up Brick, physical obstacle geometry,
separate occlusion/traversability classes, a frozen sensor identity, three UAV
viewpoints, and a random seed. `O1T0` uses only sightline occlusion geometry;
it contains no traversal-role obstacle. No scenario contains an expected
algorithm result. Evaluation YAML is frozen with the candidate and must not be
used for parameter tuning.

## Analysis and plotting

From the repository root:

```bash
export PYTHONPATH="$PWD/Modules/paper_benchmark/src"

python3 Modules/paper_benchmark/analysis/analyze_benchmark.py \
  /mnt/p450-paper/artifacts/trials \
  --output-dir /mnt/p450-paper/artifacts/analysis/freeze-01

python3 Modules/paper_benchmark/analysis/plot_benchmark.py \
  --analysis-dir /mnt/p450-paper/artifacts/analysis/freeze-01 \
  --output-dir /mnt/p450-paper/artifacts/figures/freeze-01
```

The analyzer emits `summary.csv`, `method_summary.csv`,
`scenario_summary.csv`, `stage_success.csv`, and
`failure_distribution.csv`. Missing values remain empty CSV cells/JSON null.
Infrastructure failures, invalid trials, and non-paper-grade runs remain
auditable but are excluded from algorithm-rate denominators. Counts, valid
totals, and 95% Wilson intervals are emitted for proportions. Grouping is
available by method, scenario, family, and O/T factors.

The plotter reads those tables and writes PDF and PNG for E2E comparison, stage
funnel, scenario-family comparison, failure distribution, and task cost. No
smoke result is hard-coded.

## Storage gate and exact next steps

The current ext4 root has only about 6.8 GiB free. The mounted HIKSEMI device is
exFAT and is explicitly excluded from source/build use. Therefore clean build
and paper-grade smoke remain intentionally deferred.

After the new 1 TB SSD is connected:

```bash
# 1. Identify the new device and mount; do not guess a device name.
lsblk -f
sudo mkdir -p /mnt/p450-paper
sudo mount UUID=<NEW_SSD_EXT4_UUID> /mnt/p450-paper
findmnt -n -o SOURCE,FSTYPE,OPTIONS /mnt/p450-paper
df -BG /mnt/p450-paper

# Required before proceeding: FSTYPE=ext4 and at least 50 GiB available.
test "$(findmnt -n -o FSTYPE /mnt/p450-paper)" = ext4
test "$(df --output=avail -BG /mnt/p450-paper | tail -1 | tr -dc '0-9')" -ge 50

# 2. Create a genuinely fresh checkout on the SSD.
git clone --no-local \
  /home/lu/navCarProject_ws/P450-SIM/.worktrees/paper-release-hardening \
  /mnt/p450-paper/P450-SIM-clean
cd /mnt/p450-paper/P450-SIM-clean
git status --short
git rev-parse HEAD

# 3. Recreate locked dependencies and run source verification.
Scripts/bootstrap_dependencies.sh --apply
Scripts/run_lightweight_ci.sh
Scripts/verify_environment.py --json | tee /mnt/p450-paper/environment.json

# 4. Build only in the clean SSD checkout. This now builds the mandatory
# scientific-isolation Ground overlay, not the unpatched compatibility overlay.
Scripts/build_paper_baseline.sh 2>&1 | tee /mnt/p450-paper/clean-build.log

# 5. Run exactly one isolated paper-grade smoke before any matrix.
PYTHONPATH="$PWD/Modules/paper_benchmark/src" \
python3 Modules/paper_benchmark/scripts/run_benchmark.py \
  --scenario Modules/paper_benchmark/config/demo_scenario.yaml \
  --baselines Modules/paper_benchmark/config/baseline.yaml \
  --artifact-root /mnt/p450-paper/artifacts \
  --trial-dir pre-matrix/task-aware-smoke --mode benchmark

# 6. Recheck the storage floor and sealed smoke artifacts. Start a formal
# matrix only after this smoke, provenance, GT audit, and hashes all pass.
df -BG /mnt/p450-paper
sha256sum -c /mnt/p450-paper/artifacts/pre-matrix/task-aware-smoke/SHA256SUMS
```

If the new SSD is not already ext4, formatting is a destructive provisioning
step and must be performed only after independently confirming its exact device
identity; this repository intentionally does not automate that operation.
