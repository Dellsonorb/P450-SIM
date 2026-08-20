# S1 minimal benchmark verification

## Verified source and runtime

- Publication source under test:
  `de0ab0784597d122a4e32d8136584f678b024b47`
- Branch: `feature/s1-paper-benchmark-infrastructure`
- Authoritative frozen runtime:
  `c4ad8f94349cd42c4bd3d7b4ea1151857b17b5f2`
- Frozen runtime/publication `system_baseline_freeze` source hash:
  `7c00d96285fd18afed60943f38f773761822ae04d32f172c3d384358b89540a9`
- Runtime and publication snapshot source equivalence: verified.

## Paper-grade demo

Scenario `clear_nominal_side_up`, baseline `task_aware`, completed in a fresh
ROS master/process group with fixed PX4/MAVROS network ports preflighted and
released after teardown.

| Metric | Result |
|---|---:|
| Trial status | `SUCCESS` |
| Paper grade | `true` |
| Coarse pose position error | 5.084 mm |
| Aerial BEV observed coverage | 64.778% |
| Aerial BEV free / occupied / unknown | 61.694% / 3.083% / 35.222% |
| M4 candidates / feasible | 9 / 2 |
| Selected candidate | `direct` |
| Navigation XY / yaw error | 26.044 mm / 0.0534 deg |
| Ground refine position error | 1.474 mm |
| Planning / grasp / retrieval | pass / pass / pass |
| Brick lift | 144.881 mm |
| Total task time | 250.994 s |
| Teardown | clean; owned and fixed ports clear |

The selected path contained 36 unique aerial cells, all observed free, so the
audited bounded aerial adjustment was `-0.05`. The frozen acceptance contract
also verified MoveIt/FJT motion, gripper pre-open, bilateral opposed contacts,
guarded attachment, and physical lift.

One prior isolated development attempt reached the real frozen P450 landing
timeout and was correctly treated as infrastructure failure. No timeout or
algorithm threshold was relaxed; that pre-fix artifact is intentionally not
used as accepted evidence. The retained run is the subsequent independent
paper-grade success.

The complete trial and its original artifact checksum set are retained under
[`results/s1-demo-20260820-d`](results/s1-demo-20260820-d/README.md).
