# M2 Step 3A Ground Manipulation Noetic Overlay Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and prove one static ROS Noetic/Gazebo 11 Ground D435 refine-to-pick-to-lift smoke while keeping authoritative Ground commit `72bea5b` byte-for-byte unchanged.

**Architecture:** Add a manipulation-only generated catkin overlay with an exact frozen-package allowlist, then compose the frozen robot, MoveIt, perception, gate, and pick nodes through M2-owned Noetic wrappers. An M2 monitor and evidence writer fail closed unless live RGB-D, quality-gated `/brick_pose`, MoveIt/controller execution, guarded attachment, physical lift, stationary BUNKER, forbidden-node isolation, and provenance all pass.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, MoveIt 1.1, ros_control, Python 3 `unittest`, rospy, C++14 frozen Ground nodes, catkin, XML launch, YAML, Git/SHA-256 provenance.

---

## File Map

- `Modules/aerial_ground_bridge/config/ground_manipulation_overlay.yaml`: exact frozen manipulation package allowlist.
- `Modules/aerial_ground_bridge/launch/frozen_ground_manipulation_noetic.launch`: M2-owned wrapper around frozen model/controllers/MoveIt/refine/pick.
- `Modules/aerial_ground_bridge/launch/m2_step3a_static_smoke.launch`: exactly one Gazebo 11 world plus the static-smoke monitor.
- `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_metrics.py`: ROS-independent stage, pose, drift, and acceptance logic.
- `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_evidence.py`: result/provenance/artifact validation and manifest construction.
- `Modules/aerial_ground_bridge/scripts/m2_step3a_smoke_monitor.py`: bounded ROS/Gazebo observation harness; it never commands manipulation.
- `Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash`: clean build, bounded launch, post-run authority checks, and evidence generation.
- `Modules/aerial_ground_bridge/scripts/write_m2_step3a_manifest.py`: CLI wrapper for the pure evidence builder.
- `Modules/aerial_ground_bridge/test/test_step3a_overlay.py`: allowlist and frozen-source provenance tests.
- `Modules/aerial_ground_bridge/test/test_step3a_metrics.py`: stage/pose/drift/acceptance unit tests.
- `Modules/aerial_ground_bridge/test/test_step3a_launch_contract.py`: exact launch graph and isolation tests.
- `Modules/aerial_ground_bridge/test/test_step3a_monitor_contract.py`: monitor inputs, terminal checks, and installation contract.
- `Modules/aerial_ground_bridge/test/test_step3a_evidence.py`: fail-closed evidence binding tests.
- `Modules/aerial_ground_bridge/CMakeLists.txt`: install Step 3A runner/monitor/writer.
- `Modules/aerial_ground_bridge/package.xml`: declare only direct dependencies newly used by the wrapper/harness.
- `Modules/aerial_ground_bridge/README.md`: reproduce the single static smoke and interpret readiness.

### Task 1: Manipulation-only frozen package allowlist

**Files:**
- Create: `Modules/aerial_ground_bridge/test/test_step3a_overlay.py`
- Create: `Modules/aerial_ground_bridge/config/ground_manipulation_overlay.yaml`

- [ ] **Step 1: Write the failing allowlist test**

```python
#!/usr/bin/env python3
import pathlib
import unittest

from aerial_ground_bridge.ground_overlay import load_overlay_config, verify_ground_repository

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
GROUND = pathlib.Path('/home/lu/navCarProject_ws/bunker_aubo_ws')

class Step3AOverlayTest(unittest.TestCase):
    def test_manipulation_overlay_is_exact_and_excludes_navigation(self):
        config = load_overlay_config(PACKAGE / 'config' / 'ground_manipulation_overlay.yaml')
        self.assertEqual('72bea5be3a5d7944ee7413ca2bdcdab51baf6400', config.expected_commit)
        self.assertEqual({
            'aubo_description', 'bunker_description', 'dh_ag95_description',
            'roboticsgroup_gazebo_plugins', 'bunker_aubo_description',
            'bunker_aubo_gazebo', 'bunker_aubo_moveit_config',
            'brick_rgbd_perception', 'brick_visual_pick', 'brick_pick_demo',
        }, {item.name for item in config.packages})
        self.assertFalse(any(item.name in {
            'bunker_navigation', 'ground_pick_orchestrator',
            'brick_initial_discovery'} for item in config.packages))

    def test_authoritative_ground_matches_exact_commit_and_is_clean(self):
        config = load_overlay_config(PACKAGE / 'config' / 'ground_manipulation_overlay.yaml')
        provenance = verify_ground_repository(GROUND, config)
        self.assertTrue(provenance.clean)
        self.assertEqual(config.expected_commit, provenance.commit)
        self.assertEqual(64, len(provenance.source_sha256))
```

- [ ] **Step 2: Run RED and confirm the missing config is the only failure**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
  python3 -m unittest Modules/aerial_ground_bridge/test/test_step3a_overlay.py -v
```

Expected: `ERROR`/`FAIL` because `ground_manipulation_overlay.yaml` does not exist.

- [ ] **Step 3: Add the exact manipulation overlay configuration**

```yaml
ground_root: /home/lu/navCarProject_ws/bunker_aubo_ws
expected_commit: 72bea5be3a5d7944ee7413ca2bdcdab51baf6400
packages:
  - {name: aubo_description, path: src/third_party/aubo_robot_melodic/aubo_description}
  - {name: bunker_description, path: src/third_party/ugv_gazebo_sim/bunker/bunker_description}
  - {name: dh_ag95_description, path: src/third_party/scout_cobot_sim/dh_ag95_description}
  - {name: roboticsgroup_gazebo_plugins, path: src/third_party/roboticsgroup_gazebo_plugins}
  - {name: bunker_aubo_description, path: src/bunker_aubo_project/bunker_aubo_description}
  - {name: bunker_aubo_gazebo, path: src/bunker_aubo_project/bunker_aubo_gazebo}
  - {name: bunker_aubo_moveit_config, path: src/bunker_aubo_project/bunker_aubo_moveit_config}
  - {name: brick_rgbd_perception, path: src/bunker_aubo_project/brick_rgbd_perception}
  - {name: brick_visual_pick, path: src/bunker_aubo_project/brick_visual_pick}
  - {name: brick_pick_demo, path: src/bunker_aubo_project/brick_pick_demo}
```

- [ ] **Step 4: Run GREEN and the existing 69-test baseline**

Run the targeted command, then:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
  python3 -m unittest discover -s Modules/aerial_ground_bridge/test -p 'test_*.py'
```

Expected: new tests pass and the suite reports 71 tests with zero failures.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_ground_bridge/config/ground_manipulation_overlay.yaml \
        Modules/aerial_ground_bridge/test/test_step3a_overlay.py
git commit -m 'test: define frozen Ground manipulation overlay'
```

### Task 2: Pure Step 3A metrics and acceptance

**Files:**
- Create: `Modules/aerial_ground_bridge/test/test_step3a_metrics.py`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_metrics.py`

- [ ] **Step 1: Write failing tests for wrapped pose error, static-base drift, stage tracking, and acceptance**

```python
#!/usr/bin/env python3
import math
import unittest

from aerial_ground_bridge.step3a_metrics import (
    ManipulationProgress, planar_pose_error, static_base_safe,
    step3a_acceptance_passed)

class Step3AMetricsTest(unittest.TestCase):
    def test_pose_error_wraps_yaw(self):
        error = planar_pose_error((1, 2, math.pi - .01), (1.03, 1.96, -math.pi + .01))
        self.assertAlmostEqual(.05, error['xy'])
        self.assertAlmostEqual(.02, error['yaw'])

    def test_static_base_requires_pose_and_twist_thresholds(self):
        self.assertTrue(static_base_safe((0, 0, 0), (.001, -.001, .002), 0, 0, .005, .01, .01, .02))
        self.assertFalse(static_base_safe((0, 0, 0), (.02, 0, 0), 0, 0, .005, .01, .01, .02))

    def test_progress_requires_refine_plan_grasp_and_lift(self):
        progress = ManipulationProgress()
        for event in ('POSE_PUBLISHED', 'PLAN_EXECUTING', 'BRICK_ATTACHED', 'PICK_SUCCESS'):
            progress.observe(event)
        self.assertEqual({
            'refine_success': True, 'planning_success': True,
            'grasp_success': True, 'manipulation_success': True}, progress.as_dict())

    def test_acceptance_requires_every_static_smoke_condition(self):
        result = {
            'rgb_frames': 3, 'depth_frames': 3, 'camera_info_valid': True,
            'observation_reached': True, 'official_pose_count': 1,
            'official_pose_frame': 'aubo_i5_base_link',
            'refine_success': True, 'planning_success': True,
            'grasp_success': True, 'manipulation_success': True,
            'physical_lift_success': True, 'lift_distance': .14,
            'static_base_safe': True, 'forbidden_nodes': [],
        }
        self.assertTrue(step3a_acceptance_passed(result, .10))
        for key in tuple(result):
            broken = dict(result)
            if isinstance(broken[key], bool): broken[key] = False
            elif key == 'official_pose_count': broken[key] = 2
            elif key == 'official_pose_frame': broken[key] = 'world'
            elif key == 'lift_distance': broken[key] = .01
            elif key == 'forbidden_nodes': broken[key] = ['/move_base']
            else: continue
            self.assertFalse(step3a_acceptance_passed(broken, .10), key)
```

- [ ] **Step 2: Run RED**

Expected: import failure for missing `aerial_ground_bridge.step3a_metrics`.

- [ ] **Step 3: Implement the minimal pure module**

Implement:

```python
import math

def _yaw_error(a, b):
    return abs((float(a) - float(b) + math.pi) % (2.0 * math.pi) - math.pi)

def planar_pose_error(first, second):
    return {'xy': math.hypot(first[0] - second[0], first[1] - second[1]),
            'yaw': _yaw_error(first[2], second[2])}

def static_base_safe(initial, final, linear_speed, angular_speed,
                     max_xy, max_yaw, max_linear, max_angular):
    error = planar_pose_error(initial, final)
    return (error['xy'] <= max_xy and error['yaw'] <= max_yaw and
            abs(linear_speed) <= max_linear and
            abs(angular_speed) <= max_angular)

class ManipulationProgress:
    def __init__(self):
        self.refine_success = self.planning_success = False
        self.grasp_success = self.manipulation_success = False
    def observe(self, event):
        if event == 'POSE_PUBLISHED': self.refine_success = True
        elif event == 'PLAN_EXECUTING': self.planning_success = True
        elif event == 'BRICK_ATTACHED': self.grasp_success = True
        elif event == 'PICK_SUCCESS': self.manipulation_success = True
    def as_dict(self):
        return {name: bool(getattr(self, name)) for name in (
            'refine_success', 'planning_success', 'grasp_success',
            'manipulation_success')}

def step3a_acceptance_passed(result, minimum_lift):
    return (result.get('rgb_frames', 0) > 0 and
            result.get('depth_frames', 0) > 0 and
            result.get('camera_info_valid') is True and
            result.get('observation_reached') is True and
            result.get('official_pose_count') == 1 and
            result.get('official_pose_frame') == 'aubo_i5_base_link' and
            all(result.get(name) is True for name in (
                'refine_success', 'planning_success', 'grasp_success',
                'manipulation_success', 'physical_lift_success',
                'static_base_safe')) and
            result.get('lift_distance', 0.0) >= float(minimum_lift) and
            result.get('forbidden_nodes') == [])
```

- [ ] **Step 4: Run GREEN and full unit suite**

Expected: all tests pass.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_metrics.py \
        Modules/aerial_ground_bridge/test/test_step3a_metrics.py
git commit -m 'feat: define static manipulation smoke acceptance'
```

### Task 3: Noetic/Gazebo 11 static manipulation launch wrapper

**Files:**
- Create: `Modules/aerial_ground_bridge/test/test_step3a_launch_contract.py`
- Create: `Modules/aerial_ground_bridge/launch/frozen_ground_manipulation_noetic.launch`
- Create: `Modules/aerial_ground_bridge/launch/m2_step3a_static_smoke.launch`

- [ ] **Step 1: Write the failing launch contract**

The test must parse both XML files and assert:

```python
combined = wrapper_text + smoke_text
self.assertEqual(1, combined.count('empty_world.launch'))
for token in (
    'noetic_ground_urdf_adapter.py', 'camera_enable_rgbd:=true',
    'mobile_base:=false', 'combined_controllers.yaml',
    'joint_state_controller arm_controller gripper_controller',
    'moveit_planning_execution.launch', 'perception.launch',
    'pose_estimator.launch', 'brick_pick.launch',
    'move_to_camera_observation.py', 'brick_pose_gate.py',
    'm2_step3a_smoke_monitor.py'):
    self.assertIn(token, combined)
for forbidden in ('p450', 'aerial_ground_bridge.launch', 'one_shot_relay',
                  'approach_pose_node.py', 'move_base', 'ground_pick_node.py',
                  'initial_discovery_node.py'):
    self.assertNotIn(forbidden, combined.lower())
self.assertIn('brick_x" default="0.82', combined)
self.assertIn('brick_y" default="0.0', combined)
self.assertIn('brick_yaw" default="0.0', combined)
```

- [ ] **Step 2: Run RED**

Expected: missing launch files.

- [ ] **Step 3: Create the frozen manipulation wrapper**

The wrapper must:

- generate `/robot_description` with `/usr/bin/python3` and the existing
  `noetic_ground_urdf_adapter.py` around the frozen sanitizer;
- pass `camera_enable_rgbd:=true mobile_base:=false navigation_laser:=false`;
- load frozen `combined_controllers.yaml` and spawn the three controllers;
- spawn the frozen Brick at `(0.82, 0, 0.0265, yaw 0)`;
- include frozen MoveIt with `start_gazebo:=false rviz:=false`;
- include frozen RGB-D extraction and estimator;
- include frozen pick with planning frame `aubo_i5_base_link`;
- launch the frozen observation trajectory and visual gate unchanged.

The top-level launch starts Gazebo exactly once, includes the wrapper, and
starts the M2 monitor with `result_file`, `timeout`, and minimum-lift arguments.

- [ ] **Step 4: Run GREEN and XML parse checks**

Run the targeted unit test and:

```bash
source /opt/ros/noetic/setup.bash
PYTHONPATH=Modules/aerial_ground_bridge/src roslaunch --files \
  Modules/aerial_ground_bridge/launch/m2_step3a_static_smoke.launch
```

Expected: contract passes and roslaunch resolves one launch graph after the
manipulation overlay is sourced in Task 6.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_ground_bridge/launch/frozen_ground_manipulation_noetic.launch \
        Modules/aerial_ground_bridge/launch/m2_step3a_static_smoke.launch \
        Modules/aerial_ground_bridge/test/test_step3a_launch_contract.py
git commit -m 'feat: compose frozen Ground manipulation for Noetic'
```

### Task 4: Bounded static-smoke monitor

**Files:**
- Create: `Modules/aerial_ground_bridge/test/test_step3a_monitor_contract.py`
- Create: `Modules/aerial_ground_bridge/scripts/m2_step3a_smoke_monitor.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

- [ ] **Step 1: Write failing monitor/install contract tests**

Assert the source subscribes to or queries all evidence channels:

```python
for token in (
    '/camera/color/image_raw', '/camera/depth/image_rect_raw',
    '/camera/color/camera_info', '/camera/depth/camera_info',
    '/visual_pick/status', '/brick_pose', '/joint_states', '/rosout_agg',
    '/gazebo/get_model_state', '/gazebo/get_joint_properties',
    '/controller_manager/list_controllers'):
    self.assertIn(token, monitor)
for marker in ('[MOVE_PREGRASP]', '[VERIFY_GRASP]', '[SUCCESS]'):
    self.assertIn(marker, monitor)
self.assertIn('m2_step3a_smoke_monitor.py', cmake)
self.assertIn('<depend>controller_manager_msgs</depend>', package_xml)
```

Also require explicit forbidden-node tokens for P450, bridge, Approach,
navigation, discovery, and Ground orchestrator.

- [ ] **Step 2: Run RED**

Expected: monitor missing and CMake/package assertions failing.

- [ ] **Step 3: Implement the monitor without commanding the robot**

The node must only subscribe/query. It records:

```python
result = {
  'success': step3a_acceptance_passed(payload, minimum_lift),
  'rgb_frames': rgb_frames, 'depth_frames': depth_frames,
  'camera_info_valid': camera_info_valid,
  'observation_reached': observation_reached,
  'official_pose_count': official_pose_count,
  'official_pose_frame': official_pose_frame,
  'refine_success': progress.refine_success,
  'planning_success': progress.planning_success,
  'grasp_success': progress.grasp_success,
  'manipulation_success': progress.manipulation_success,
  'initial_brick_z': initial_brick_z,
  'final_brick_z': final_brick_z,
  'lift_distance': final_brick_z - initial_brick_z,
  'physical_lift_success': lift_distance >= minimum_lift,
  'initial_bunker_pose': initial_bunker_pose,
  'final_bunker_pose': final_bunker_pose,
  'static_base_error': static_base_error,
  'static_base_safe': static_base_safe_value,
  'forbidden_nodes': forbidden_nodes,
  'controllers': controllers,
  'timings': timings,
  'failure_stage': failure_stage,
}
```

It writes atomically to `result_file`, exits `0` only on acceptance, exits `2`
on bounded timeout/failed acceptance, and never publishes `/brick_pose`, joint
trajectories, gripper commands, or Gazebo model states.

- [ ] **Step 4: Install the monitor and direct dependencies**

Add the script to `catkin_install_python`. Add direct dependencies used by the
harness/wrapper: `controller_manager_msgs`, `rosgraph_msgs`, and `tf` if not
already declared. Do not add navigation or P450 dependencies for Step 3A.

- [ ] **Step 5: Run GREEN and Python 3 syntax checks**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
  python3 -m unittest Modules/aerial_ground_bridge/test/test_step3a_monitor_contract.py -v
PYTHONDONTWRITEBYTECODE=1 python3 -m py_compile \
  Modules/aerial_ground_bridge/scripts/m2_step3a_smoke_monitor.py
```

Expected: pass with no generated bytecode retained in the source tree.

- [ ] **Step 6: Commit**

```bash
git add Modules/aerial_ground_bridge/scripts/m2_step3a_smoke_monitor.py \
        Modules/aerial_ground_bridge/CMakeLists.txt \
        Modules/aerial_ground_bridge/package.xml \
        Modules/aerial_ground_bridge/test/test_step3a_monitor_contract.py
git commit -m 'test: monitor Noetic refine and pick smoke'
```

### Task 5: Provenance-bound runner and manifest

**Files:**
- Create: `Modules/aerial_ground_bridge/test/test_step3a_evidence.py`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_evidence.py`
- Create: `Modules/aerial_ground_bridge/scripts/write_m2_step3a_manifest.py`
- Create: `Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`

- [ ] **Step 1: Write failing pure evidence tests**

Use temporary result/log/overlay files and require:

```python
manifest = build_step3a_manifest(
    result_path, log_path, overlay_manifest_path,
    expected_source_commit='a' * 40,
    expected_ground_commit='72bea5be3a5d7944ee7413ca2bdcdab51baf6400')
self.assertTrue(manifest['accepted'])
self.assertEqual(64, len(manifest['artifacts']['result']['sha256']))
self.assertEqual('72bea5be3a5d7944ee7413ca2bdcdab51baf6400',
                 manifest['ground']['commit'])
```

Separate tests must reject a false result, wrong source commit/tree hash, wrong
Ground commit/hash, overlay state other than `BUILT`, missing artifact, nonzero
launch exit code, unexpected package allowlist, and post-run dirty Ground tree.

- [ ] **Step 2: Run RED**

Expected: missing `step3a_evidence` import.

- [ ] **Step 3: Implement the pure manifest builder and CLI**

The builder must load JSON without fallback, validate `success is True`, call
`step3a_acceptance_passed`, compare current/audited source and Ground authority,
validate the exact manipulation package set, and hash every artifact with
SHA-256. The CLI writes the manifest atomically only after all checks pass.

- [ ] **Step 4: Implement the bounded runner**

The script must:

```bash
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
python3 scripts/prepare_ground_noetic_overlay.py \
  --config config/ground_manipulation_overlay.yaml \
  --overlay build/m2_ground_manipulation_noetic_overlay \
  --clean-build --build
source /opt/ros/noetic/setup.bash
source build/m2_ground_manipulation_noetic_overlay/devel/setup.bash
timeout --signal=INT --kill-after=20s 150s roslaunch aerial_ground_bridge \
  m2_step3a_static_smoke.launch result_file:="$RESULT" gui:="$GUI" \
  >"$LOG" 2>&1
python3 scripts/write_m2_step3a_manifest.py --result "$RESULT" \
  --log "$LOG" --overlay-manifest "$OVERLAY/manifest.json" \
  --launch-exit-code "$EXIT_CODE" --output "$MANIFEST"
```

Use explicit resolved paths, preserve the roslaunch exit code, require the
result file to be newly created in this run directory, and re-run Ground
commit/clean/source-hash verification after Gazebo exits.

- [ ] **Step 5: Install, shellcheck, and run GREEN**

```bash
shellcheck Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
  python3 -m unittest Modules/aerial_ground_bridge/test/test_step3a_evidence.py -v
```

Expected: all pass.

- [ ] **Step 6: Commit**

```bash
git add Modules/aerial_ground_bridge/src/aerial_ground_bridge/step3a_evidence.py \
        Modules/aerial_ground_bridge/scripts/write_m2_step3a_manifest.py \
        Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash \
        Modules/aerial_ground_bridge/CMakeLists.txt \
        Modules/aerial_ground_bridge/test/test_step3a_evidence.py
git commit -m 'test: bind Ground manipulation smoke provenance'
```

### Task 6: Fresh build, one static Gazebo smoke, and documentation

**Files:**
- Modify if an evidence-driven compatibility test requires it:
  `Modules/aerial_ground_bridge/launch/frozen_ground_manipulation_noetic.launch`
- Modify if an evidence-driven compatibility test requires it:
  `Modules/aerial_ground_bridge/scripts/m2_step3a_smoke_monitor.py`
- Modify if an evidence-driven compatibility test requires it:
  `Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash`
- Modify: `Modules/aerial_ground_bridge/README.md`
- Create: `Modules/aerial_ground_bridge/docs/results/m2_step3a_static_smoke/<run_id>/result.json`
- Create: `Modules/aerial_ground_bridge/docs/results/m2_step3a_static_smoke/<run_id>/manifest.json`
- Create: `Modules/aerial_ground_bridge/docs/results/m2_step3a_static_smoke/<run_id>/runtime.log`

- [ ] **Step 1: Run all unit and contract tests before integration**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
  python3 -m unittest discover -s Modules/aerial_ground_bridge/test -p 'test_*.py' -v
```

Expected: all existing 69 tests and all Step 3A tests pass.

- [ ] **Step 2: Build the fresh manipulation overlay**

```bash
source /opt/ros/noetic/setup.bash
PYTHONPATH=Modules/aerial_ground_bridge/src \
python3 Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py \
  --config Modules/aerial_ground_bridge/config/ground_manipulation_overlay.yaml \
  --overlay build/m2_ground_manipulation_noetic_overlay \
  --clean-build --build
```

Expected: catkin build succeeds for exactly ten packages and manifest state is
`BUILT` with Ground commit
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400`.

- [ ] **Step 3: Run one bounded static smoke**

```bash
Modules/aerial_ground_bridge/scripts/run_m2_step3a_smoke.bash --gui=false
```

Expected: exit `0`; result has `success=true`, one official pose in
`aubo_i5_base_link`, physical lift at least `0.10 m`, static BUNKER safe, and no
forbidden nodes.

- [ ] **Step 4: Apply only evidence-driven compatibility fixes with TDD**

For each failure, first add a focused failing unit/contract test reproducing
the root cause, run it RED, then modify only M2 overlay/wrapper code, run it
GREEN, rebuild from clean, and rerun the single smoke. Do not edit Ground,
weaken frozen perception/pick thresholds, inject `/brick_pose`, or add a second
scenario.

- [ ] **Step 5: Independently verify provenance and frozen authority**

```bash
git -C /home/lu/navCarProject_ws/bunker_aubo_ws rev-parse HEAD
git -C /home/lu/navCarProject_ws/bunker_aubo_ws status --porcelain=v1 --untracked-files=all
sha256sum <run-dir>/result.json <run-dir>/runtime.log
git status --short
```

Expected: Ground is exactly clean
`72bea5be3a5d7944ee7413ca2bdcdab51baf6400`; hashes equal the manifest; M2
contains only intended Step 3A changes/evidence.

- [ ] **Step 6: Document exact dependencies, result, limitations, and readiness**

README must list the ten-package overlay, Noetic system dependencies, launch
and runner commands, actual topics/frames, actual refine/pose/lift metrics,
static-base evidence, known Gazebo/MoveIt warnings, and the precise meaning of
`STEP 3 READY`.

- [ ] **Step 7: Run final verification and commit source plus evidence**

Run the complete unit suite, XML parsing, shellcheck, clean overlay build, and
manifest revalidation from fresh files. Then:

```bash
git add Modules/aerial_ground_bridge
git diff --cached --check
git commit -m 'feat: validate Ground refine and pick on Noetic'
```

Expected: final commit contains no Ground changes and no out-of-scope M2 Step 3
orchestration.
