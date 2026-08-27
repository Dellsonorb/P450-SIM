# Ground-Truth Information Policy

This policy is part of the candidate scientific freeze. It applies to every
paper baseline and every canonical scenario.

## Information categories

- `EGO_STATE`: simulator self pose used under the **simulation perfect
  ego-localization assumption**. P450 and BUNKER receive the same assumption
  for every baseline. It never provides Brick or obstacle state.
- `PRE_TRIAL`: model existence, configured initial pose, obstacle existence,
  and Brick settling checks before `t0` only.
- `EVALUATOR`: output-only truth used for pose/navigation error, displacement,
  lift, terminal success, and diagnostics. Evaluator outputs are not subscribed
  by perception, M5, M4, RBP, navigation, manipulation, or the runtime state
  machine.
- `FORBIDDEN`: Brick/obstacle truth in any runtime task decision, or evaluator
  feedback into control.

The one-way lifecycle is:

`BOOTSTRAP -> PRE_TRIAL_VALIDATION -> t0 -> ROBOT_EXECUTION -> EVALUATOR`

`brick_stability_gate` unsubscribes from `/gazebo/model_states` at `t0`.
For aerial methods, `shared_world_preflight_gate` performs its initial geometry
check and latches `t0` before starting the P450 mission. For Ground-only, the
paper orchestrator latches the same service before discovery starts. Configured
obstacles are verified or spawned before `t0` and remain immutable thereafter.
Post-`t0` obstacle evidence comes only from the real Ground scan/costmap.

If evaluator truth later reveals a physical anomaly, the trial is marked
`INVALID_TRIAL`; it cannot publish a target, approach, velocity, trajectory,
attachment decision, or state-machine transition.

## Decision-isolation changes

- Startup stow now creates its optional Brick collision object only from a
  fresh task/perception `PoseStamped` plus known dimensions. Missing task pose
  never falls back to Gazebo truth.
- The Noetic guarded-attachment overlay no longer uses Brick `WorldPose()`.
  It requires verified AG95 opening, bilateral pad contacts, opposed normals,
  penetration limits, and contact/enclosure geometry.
- The pick runtime ends from controller/trajectory/contact-qualified runtime
  completion (`runtime_task_state`). Brick lift and retrieval are computed by
  the output-only evaluator (`evaluator_task_outcome`).
- M5 target exclusion is keyed from the perceived task center and the declared
  Brick dimensions. The target remains owned by M4's target sweep; no Gazebo
  Brick pose or model-state topic enters M5 exclusion.

## Active consumer classification

The source of record is
`Modules/paper_benchmark/config/gt_consumers.yaml`; the audit command scans all
listed active runtime sources, including Gazebo C++ `WorldPose()` calls.

| file/node | interface | information | category | affects decision? |
|---|---|---|---|---|
| `shared_world_preflight_gate.py` / `m2_shared_world_preflight_gate` | `/gazebo/get_model_state` | P450/BUNKER/Brick initial geometry before t0 | PRE_TRIAL | yes |
| `brick_stability_gate_node.py` / `brick_stability_gate` | `/gazebo/model_states` | Brick initial pose and settling before t0 | PRE_TRIAL | yes |
| `world_tf_bridge.py` / `m1_world_tf_bridge` | `/uav1/prometheus/ground_truth` | P450 ego pose for simulation TF | EGO_STATE | yes |
| `uav_estimator.cpp` / `uav_control_main_1` | `/uav1/prometheus/ground_truth` | P450 ego state for simulation flight control | EGO_STATE | yes |
| `m3_trial_orchestrator.py` / `paper_trial_orchestrator` | `/gazebo/get_model_state` | initial model validation | PRE_TRIAL | yes |
| `m3_trial_orchestrator.py` / `paper_trial_orchestrator` | `/gazebo/get_model_state` | P450/BUNKER self pose | EGO_STATE | yes |
| `m3_trial_orchestrator.py` / `paper_trial_orchestrator` | `/gazebo/get_model_state` | terminal metrics after evaluator boundary | EVALUATOR | no |
| `m32_diagnostics.py` / `baseline_ground_diagnostics` | `/gazebo/get_model_state`, `/gazebo/model_states` | output-only diagnostics | EVALUATOR | no |
| `trial_ground_truth_evaluator.py` / `trial_ground_truth_evaluator` | `/gazebo/model_states` | lift/retrieval/invalid-trial metrics | EVALUATOR | no |
| `physical_planar_handoff_plugin.cpp` / BUNKER plugin | Gazebo `Model::WorldPose()` | BUNKER self pose for actuation/odometry | EGO_STATE | yes |

Active `FORBIDDEN` consumer count: **0**.

Run the audit from the repository root:

```bash
PYTHONPATH=Modules/paper_benchmark/src \
  Modules/paper_benchmark/scripts/audit_ground_truth_consumers.py \
  --json-output /tmp/gt-consumers.json
```
