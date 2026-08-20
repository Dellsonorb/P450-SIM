# M2 Aerial-to-Ground TF-native Bridge Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Convert an exactly correlated, quality-gated P450 brick pose in `world` into the frozen Ground coarse-pose contract in `odom`, while failing closed on stale, invalid, duplicate, untrusted-frame, or TF-unavailable measurements.

**Architecture:** Add an independent ROS Noetic package, `aerial_ground_bridge`, with a pure validation/correlation core, a ROS/TF2 adapter, and a strict audited calibration publisher. Extend M1 only with exact image `(secs,nsecs,seq)` metadata in its existing pose and quality publications. The bridge uses ROS time for every acceptance decision, queries `odom <- world` at the original measurement stamp, and treats `/m1/viewpoint_state` as status-only audit data.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Python 3, rospy, tf2_ros, geometry_msgs, std_msgs, PyYAML, unittest, rostest.

---

### Task 1: Freeze the revised contract and add exact M1 measurement identity

**Files:**
- Modify: `docs/superpowers/specs/2026-08-16-m2-aerial-ground-bridge-design.md`
- Modify: `Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py`
- Modify: `Modules/brick_aerial_perception/test/test_ros_contract.py`

- [ ] **Step 1: Add a failing M1 contract test**

Add assertions that the pose copies `color_message.header.seq` and `stamp`, and that the `VALID` quality JSON contains exact integer `measurement_stamp_secs`, `measurement_stamp_nsecs`, `source_seq`, plus the callback-captured `viewpoint`:

```python
def test_valid_pose_and_quality_share_exact_measurement_identity(self):
    source = (PACKAGE / "scripts" / "aerial_brick_pose_node.py").read_text()
    for token in (
        "measurement_stamp_secs", "measurement_stamp_nsecs",
        "source_seq", "color_message.header.seq",
    ):
        self.assertIn(token, source)
```

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src \
python3 -m unittest \
Modules.brick_aerial_perception.test.test_ros_contract.RosContractTest.test_valid_pose_and_quality_share_exact_measurement_identity
```

Expected: FAIL because the four metadata fields are absent.

- [ ] **Step 3: Implement the minimal backward-compatible metadata extension**

Change `_publish_pose_and_marker` to accept the source header, preserve its stamp and sequence, and pass the following keyword fields only on the existing `VALID` status publication:

```python
measurement_stamp_secs=int(color_message.header.stamp.secs),
measurement_stamp_nsecs=int(color_message.header.stamp.nsecs),
measurement_stamp=float(color_message.header.stamp.to_sec()),
source_seq=int(color_message.header.seq),
```

Keep the existing `viewpoint` field produced inside `_publish_status`; do not alter M1 segmentation, geometry, gating, topic names, or latching.

- [ ] **Step 4: Run M1 tests and verify GREEN**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/brick_aerial_perception/src \
python3 -m unittest discover -s Modules/brick_aerial_perception/test -p 'test_*.py'
```

Expected: 28 tests, 0 failures.

- [ ] **Step 5: Commit the contract and M1 metadata**

```bash
git add docs/superpowers/specs/2026-08-16-m2-aerial-ground-bridge-design.md \
  Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py \
  Modules/brick_aerial_perception/test/test_ros_contract.py
git commit -m "feat: correlate M1 pose and quality metadata"
```

### Task 2: Create the independent package and pure fail-closed core

**Files:**
- Create: `Modules/aerial_ground_bridge/package.xml`
- Create: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Create: `Modules/aerial_ground_bridge/setup.py`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/__init__.py`
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/bridge_core.py`
- Create: `Modules/aerial_ground_bridge/test/test_bridge_core.py`

- [ ] **Step 1: Write failing pure-core tests**

Define tests around this concrete API:

```python
key = measurement_key(secs=12, nsecs=34, seq=5)
quality = parse_quality(json.dumps({
    "state": "VALID", "measurement_stamp_secs": 12,
    "measurement_stamp_nsecs": 34, "source_seq": 5,
    "viewpoint": "view_2", "x": 1.0, "y": 2.0, "z": 0.0265,
    "yaw": 0.4,
}))
validated = validate_pose(
    frame_id="world", secs=12, nsecs=34, seq=5,
    position=(1.0, 2.0, 0.0265), quaternion=(0.0, 0.0, 0.0, 1.0),
    now_secs=12, now_nsecs=100, trusted_frame="world",
    max_pose_age=1.0, future_tolerance=0.05, planar_tolerance=0.02,
)
self.assertEqual(key, quality.key)
self.assertEqual(validated.key, quality.key)
```

Cover exact tuple mismatch, stale, future, zero stamp, wrong frame, NaN/Inf,
zero/non-normalizable quaternion, non-planar quaternion, duplicate key,
quality/pose value mismatch, and confirm an arbitrary audit viewpoint state never
enters the validation API.

- [ ] **Step 2: Run the core test and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
python3 -m unittest Modules/aerial_ground_bridge/test/test_bridge_core.py
```

Expected: import failure for the missing `aerial_ground_bridge.bridge_core`.

- [ ] **Step 3: Implement the minimal pure core**

Implement immutable `MeasurementKey`, `QualityRecord`, and `ValidatedPose`
records plus:

```python
measurement_key(secs, nsecs, seq)
parse_quality(raw_json)
validate_pose(frame_id, secs, nsecs, seq, position, quaternion,
              now_secs, now_nsecs, trusted_frame, max_pose_age,
              future_tolerance, planar_tolerance)
quality_matches_pose(quality, pose, position_tolerance, yaw_tolerance)
validate_planar_transform(translation, quaternion, planar_tolerance)
apply_planar_transform(pose, translation, transform_yaw, target_frame)
```

Use integer nanoseconds for identity and time differences; reject bool-as-int,
out-of-range nanoseconds, all non-finite numeric values, quaternion norm below
`1e-9`, and roll/pitch outside the configured tolerance. Normalize output yaw
to `[-pi, pi)` and output a normalized yaw-only quaternion.

- [ ] **Step 4: Run the core tests and verify GREEN**

Run the command from Step 2. Expected: all core tests pass without warnings.

- [ ] **Step 5: Commit the package core**

```bash
git add Modules/aerial_ground_bridge
git commit -m "feat: add fail-closed aerial bridge core"
```

### Task 3: Add strict, audited `world -> map -> odom` calibration

**Files:**
- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/calibration.py`
- Create: `Modules/aerial_ground_bridge/scripts/calibration_tf_publisher.py`
- Create: `Modules/aerial_ground_bridge/config/shared_gazebo_world_map_odom.yaml`
- Create: `Modules/aerial_ground_bridge/config/smoke_non_identity_world_map_odom.yaml`
- Create: `Modules/aerial_ground_bridge/test/test_calibration.py`

- [ ] **Step 1: Write failing strict-schema tests**

Use this required schema and assert rejection for every missing audit field,
missing transform, wrong chain direction, extra/missing numeric component,
NaN/Inf, non-planar rotation, and invalid quaternion:

```yaml
calibration_id: shared_gazebo_2026-08-16
calibration_source: gazebo_world_and_frozen_bunker_planar_plugin
valid_for: p450_ground_shared_gazebo_only
transforms:
  - parent: world
    child: map
    translation: {x: 0.0, y: 0.0, z: 0.0}
    rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  - parent: map
    child: odom
    translation: {x: 0.0, y: 0.0, z: 0.0}
    rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
```

- [ ] **Step 2: Run calibration tests and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
python3 -m unittest Modules/aerial_ground_bridge/test/test_calibration.py
```

Expected: import failure for the missing calibration module.

- [ ] **Step 3: Implement strict loading and static TF publication**

Implement `load_calibration(path)` with no default path, frame, numeric, or
identity values. The script must exit nonzero on invalid YAML, publish both
validated transforms with `tf2_ros.StaticTransformBroadcaster`, and publish a
latched JSON audit record on `/ground_pick/aerial_bridge/calibration_status`.
The shared-Gazebo YAML explicitly documents why zero transforms are physically
correct; the smoke YAML uses a non-identity chain so runtime assertions prove
the bridge consumed TF rather than silently copying coordinates.

- [ ] **Step 4: Run calibration and core tests and verify GREEN**

Run both test modules. Expected: all tests pass.

- [ ] **Step 5: Commit calibration support**

```bash
git add Modules/aerial_ground_bridge
git commit -m "feat: publish audited ground frame calibration"
```

### Task 4: Implement the ROS/TF2 bridge adapter

**Files:**
- Create: `Modules/aerial_ground_bridge/scripts/aerial_ground_bridge_node.py`
- Create: `Modules/aerial_ground_bridge/config/bridge.yaml`
- Create: `Modules/aerial_ground_bridge/launch/aerial_ground_bridge.launch`
- Create: `Modules/aerial_ground_bridge/launch/m2_smoke.launch`
- Create: `Modules/aerial_ground_bridge/test/test_ros_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

- [ ] **Step 1: Write failing ROS contract tests**

Assert exact inputs and outputs, non-latched Ground pose, latched bridge status,
the original stamp passed to `lookup_transform`, no `rospy.Time(0)`, strict
source/target frames, ROS-time cache decisions, lock-protected caches and
duplicate set, and absence of Ground package/launch dependencies. Assert that
`viewpoint_state` is stored only as an audit field and is not referenced from
any accept/reject predicate.

- [ ] **Step 2: Run the contract test and verify RED**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
python3 -m unittest Modules/aerial_ground_bridge/test/test_ros_contract.py
```

Expected: FAIL because node, config, and launch files do not exist.

- [ ] **Step 3: Implement the ROS adapter**

Implement independent pose and quality callbacks protected by one `RLock`.
Cache by exact `MeasurementKey`; use `rospy.Time.now()` for stale/future,
pair-window, and expiry calculations. Once paired, validate quality agreement,
then call exactly:

```python
transform = self.tf_buffer.lookup_transform(
    self.target_frame,
    pose_message.header.frame_id,
    pose_message.header.stamp,
    rospy.Duration(self.tf_timeout),
)
```

Validate the returned transform, apply it, preserve `header.stamp` and
`header.seq`, set `header.frame_id = "odom"`, and publish once on the
non-latched `/ground_pick/known_brick_pose`. Publish the source quality string
unchanged on `/ground_pick/aerial_perception_quality`. Publish structured
latched states `PUBLISHED` or `REJECTED` with stable reasons including
`STALE`, `FUTURE`, `DUPLICATE`, `INVALID_QUATERNION`, `UNTRUSTED_FRAME`,
`QUALITY_MISMATCH`, and `TF_MISSING`; include wall receipt/publication times
only as audit fields. Never launch any Ground node.

- [ ] **Step 4: Run all unit/contract tests and verify GREEN**

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/aerial_ground_bridge/src \
python3 -m unittest discover -s Modules/aerial_ground_bridge/test -p 'test_*.py'
```

Expected: all M2 tests pass.

- [ ] **Step 5: Commit the ROS adapter**

```bash
git add Modules/aerial_ground_bridge
git commit -m "feat: bridge aerial brick pose through timestamped TF"
```

### Task 5: Add and run bounded four-case ROS smoke verification

**Files:**
- Create: `Modules/aerial_ground_bridge/scripts/m2_smoke_probe.py`
- Create: `Modules/aerial_ground_bridge/test/m2_bridge_smoke.test`
- Create: `Modules/aerial_ground_bridge/test/test_smoke_contract.py`
- Create: `Modules/aerial_ground_bridge/README.md`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`

- [ ] **Step 1: Write a failing smoke-contract test**

Require the runtime probe to publish matching pose/quality pairs and verify:

```python
self.run_case("valid", expect_publish=True, expected_state="PUBLISHED")
self.run_case("stale", expect_publish=False, expected_reason="STALE")
self.run_case("invalid", expect_publish=False,
              expected_reason="INVALID_QUATERNION")
self.run_missing_tf_case(expect_publish=False, expected_reason="TF_MISSING")
```

The valid case must use the non-identity smoke calibration and assert transformed
XYZ/yaw numerically, exact source stamp/sequence, frame `odom`, and one output.
Each rejection case must assert zero new Ground outputs.

- [ ] **Step 2: Run the smoke contract and verify RED**

Run the static test and confirm the missing runtime probe/rostest causes the
expected failure.

- [ ] **Step 3: Implement the bounded runtime probe and rostest launch**

Launch one canonical bridge with audited non-identity calibration and a second
test-only bridge configured `world_missing -> odom_missing` without TF. Use
fresh ROS timestamps for valid/invalid/TF-missing and `now - 5 s` for stale.
Write one JSON result containing the four states, transformed pose, calibration
ID, ROS timestamps, current commit, and package source hash. Exit nonzero on
any timeout, unexpected publication, wrong rejection reason, or coordinate
mismatch.

- [ ] **Step 4: Build and run the bounded smoke**

Run:

```bash
source /opt/ros/noetic/setup.bash
catkin_make --pkg aerial_ground_bridge brick_aerial_perception
source devel/setup.bash
rostest aerial_ground_bridge m2_bridge_smoke.test
```

Expected: valid publish PASS; stale, invalid quaternion, and TF missing all
reject with zero output; rostest exits 0.

- [ ] **Step 5: Run a real M1-to-M2 lightweight launch smoke**

Launch existing M1 headless, then the M2 simulation bridge with the explicit
shared-Gazebo calibration. Stop after the first correlated `VALID` measurement
is converted. Record actual input/output frames, exact matching stamp/sequence,
TF lookup result, quality viewpoint, and bridge status; do not launch any
Ground orchestrator.

- [ ] **Step 6: Commit smoke tests and documentation**

```bash
git add Modules/aerial_ground_bridge
git commit -m "test: verify M2 bridge fail-closed smoke cases"
```

### Task 6: Final verification and branch handoff

**Files:**
- Modify: `Modules/aerial_ground_bridge/README.md`

- [ ] **Step 1: Verify both package test suites and clean build**

Run M1 tests, M2 tests, `catkin_make --pkg aerial_ground_bridge
brick_aerial_perception`, and the M2 rostest from a fresh shell. Expected: all
commands exit 0 with no failures.

- [ ] **Step 2: Verify scope and Ground freeze**

Run:

```bash
git diff e3ecb958..HEAD --check
git diff --name-only e3ecb958..HEAD
git -C /home/lu/navCarProject_ws/bunker_aubo_ws status --short
git -C /home/lu/navCarProject_ws/bunker_aubo_ws rev-parse --short HEAD
```

Expected: only the M1 metadata extension, M2 package, and M2 docs changed;
Ground status is empty and HEAD remains `72bea5b`.

- [ ] **Step 3: Audit requirements and evidence**

Confirm the valid output is non-latched `PoseStamped` in `odom`, stamps and
sequences match exactly, lookup uses measurement time, calibration provenance
is present, viewpoint state is audit-only, and every fail-closed case publishes
no Ground pose. Update README with exact topics, launch commands, TF result,
four-case smoke result, and limitations.

- [ ] **Step 4: Commit final evidence and report the final commit**

```bash
git add Modules/aerial_ground_bridge/README.md
git commit -m "docs: record M2 bridge smoke verification"
```

Do not merge, push, delete the feature branch, or start downstream Ground
nodes. Keep `feature/m2-aerial-ground-bridge` available for user review.
