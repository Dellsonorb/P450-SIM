# M5 Aerial Traversability Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and dynamically verify a conservative P450 Mid360 PointCloud2-to-local-BEV pipeline that publishes independent free/occupied/unknown aerial traversability without changing M4 or Ground behavior.

**Architecture:** A simulation-only adapter preserves the existing Mid360 message header while converting Prometheus Livox returns to a standard PointCloud2 boundary. A ROS-independent geometry library fits a constrained ground plane, classifies point heights, and aggregates bounded XY-column evidence; a thin ROS node performs exact-time TF lookup, lifecycle validation, publishing, and stale invalidation. M5-only launch, scene, RViz, monitor, and provenance files exercise four real Gazebo obstacle geometries without feeding M4.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, Python 3, NumPy, `sensor_msgs/PointCloud2`, `nav_msgs/OccupancyGrid`, `tf2_ros`, Prometheus P450/PX4/Mid360.

---

## File map

- `Modules/aerial_traversability/src/aerial_traversability/plane.py`: deterministic constrained plane fitting and height classification.
- `Modules/aerial_traversability/src/aerial_traversability/grid.py`: bounded evidence frames and conservative XY-column rendering.
- `Modules/aerial_traversability/src/aerial_traversability/validation.py`: pure timestamp, frame, transform, task-center, and parameter validation.
- `Modules/aerial_traversability/scripts/livox_custom_to_pointcloud2_node.py`: simulation-only standard-message adapter.
- `Modules/aerial_traversability/scripts/conditional_lidar_tf_node.py`: reuse an existing calibrated TF, or publish the M5 fallback only after a bounded absence check.
- `Modules/aerial_traversability/scripts/aerial_traversability_node.py`: exact-time ROS/TF wrapper and publishers.
- `Modules/aerial_traversability/scripts/m5_smoke_monitor.py`: scene-specific runtime assertions and result writer.
- `Modules/aerial_traversability/scripts/run_m5_smoke.py`: sequential four-scene launcher and summary/provenance writer.
- `Modules/aerial_traversability/config/*.yaml`: mapper, viewpoint, scenes, and smoke thresholds.
- `Modules/aerial_traversability/launch/*.launch`: isolated demo and smoke composition.
- `Modules/aerial_traversability/worlds/m5_base.world` and `models/*`: Brick plus real Gazebo obstacle geometry.
- `Modules/aerial_traversability/rviz/m5_aerial_traversability.rviz`: BEV and point-cloud visualization.
- `Modules/aerial_traversability/test/test_*.py`: unit and package/launch/runtime contract tests.

### Task 1: Catkin package and frozen-boundary contract

**Files:**
- Create: `Modules/aerial_traversability/package.xml`
- Create: `Modules/aerial_traversability/CMakeLists.txt`
- Create: `Modules/aerial_traversability/setup.py`
- Create: `Modules/aerial_traversability/src/aerial_traversability/__init__.py`
- Create: `Modules/aerial_traversability/test/test_package_contract.py`

- [ ] **Step 1: Write the failing package contract test**

```python
class PackageContractTest(unittest.TestCase):
    def test_package_declares_standard_cloud_and_map_dependencies(self):
        root = ET.parse(str(PACKAGE_ROOT / "package.xml")).getroot()
        dependencies = {
            item.text.strip()
            for tag in ("depend", "exec_depend", "test_depend")
            for item in root.findall(tag) if item.text
        }
        required = {
            "geometry_msgs", "nav_msgs", "prometheus_msgs", "rospy",
            "sensor_msgs", "std_msgs", "std_srvs", "tf2_ros",
            "visualization_msgs", "gazebo_msgs", "rostest",
        }
        self.assertEqual(set(), required - dependencies)

    def test_package_is_new_and_does_not_edit_frozen_modules(self):
        changed = subprocess.check_output(
            ["git", "diff", "--name-only", "dd73bc27..HEAD"],
            cwd=str(REPOSITORY_ROOT), text=True,
        ).splitlines()
        allowed = ("Modules/aerial_traversability/", "docs/superpowers/")
        self.assertTrue(all(path.startswith(allowed) for path in changed))
```

- [ ] **Step 2: Run the test and verify RED**

Run: `PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_package_contract.py -v`

Expected: FAIL because `package.xml`, `CMakeLists.txt`, and `setup.py` do not exist.

- [ ] **Step 3: Add the minimal catkin package**

Declare direct dependencies on `geometry_msgs`, `nav_msgs`, `prometheus_msgs`,
`rospy`, `sensor_msgs`, `std_msgs`, `std_srvs`, `tf2_ros`, and
`visualization_msgs`; add smoke-only `gazebo_msgs`, `gazebo_ros`, `rviz`,
`python3-numpy`, `python3-yaml`, and `rostest` dependencies. Use
`catkin_python_setup()`, install all scripts, and install `config`, `launch`,
`models`, `rviz`, and `worlds` directories.

```python
# setup.py
from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["aerial_traversability"], package_dir={"": "src"}))
```

- [ ] **Step 4: Run the test and verify GREEN**

Run: `PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_package_contract.py -v`

Expected: PASS.

- [ ] **Step 5: Commit the package skeleton**

```bash
git add Modules/aerial_traversability
git commit -m "build(m5): add aerial traversability package"
```

### Task 2: Constrained ground plane and point classification

**Files:**
- Create: `Modules/aerial_traversability/src/aerial_traversability/plane.py`
- Create: `Modules/aerial_traversability/test/test_plane.py`

- [ ] **Step 1: Write failing tests for valid fitting and fail-closed rejection**

```python
class PlaneTest(unittest.TestCase):
    def test_fits_small_tilt_ground_among_obstacles(self):
        ground = make_grid(lambda x, y: 0.01 * x - 0.015 * y)
        obstacles = np.array([[0.3, 0.2, 0.45], [0.3, 0.2, 0.55]] * 20)
        result = fit_ground_plane(np.vstack((ground, obstacles)), (0.0, 0.0), CONFIG)
        self.assertTrue(result.valid)
        self.assertLess(result.tilt, math.radians(5.0))
        self.assertGreater(result.inlier_count, 100)

    def test_rejects_plane_when_tilt_or_inlier_support_is_invalid(self):
        steep = make_grid(lambda x, y: 0.7 * x)
        self.assertEqual("GROUND_TILT", fit_ground_plane(
            steep, (0.0, 0.0), CONFIG).reason)
        self.assertEqual("INSUFFICIENT_GROUND_SUPPORT", fit_ground_plane(
            steep[:5], (0.0, 0.0), CONFIG).reason)

    def test_classifies_ground_obstacle_and_ambiguous_height(self):
        points = np.array([[0, 0, 0.03], [0, 0, 0.07], [0, 0, 0.30]])
        classified = classify_by_height(points, FLAT_PLANE, 0.06, 0.08, 2.0)
        self.assertEqual([0], classified.ground_indices.tolist())
        self.assertEqual([2], classified.obstacle_indices.tolist())
        self.assertEqual([1], classified.ignored_indices.tolist())
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_plane.py -v`

Expected: FAIL importing `aerial_traversability.plane`.

- [ ] **Step 3: Implement deterministic constrained RANSAC**

Implement immutable `PlaneConfig`, `PlaneModel`, `PlaneFitResult`, and
`ClassifiedPoints`. Sample three non-collinear points with
`numpy.random.RandomState(seed)`, orient normals toward +Z, reject excessive
tilt/center height, score inliers by absolute plane distance, refine the best
plane by SVD, then revalidate support, residual, tilt, and finite values.

```python
def classify_by_height(points, plane, ground_tolerance,
                       min_obstacle_height, max_obstacle_height):
    heights = points.dot(plane.normal) + plane.offset
    ground = np.flatnonzero(np.abs(heights) <= ground_tolerance)
    obstacle = np.flatnonzero(
        (heights >= min_obstacle_height) &
        (heights <= max_obstacle_height))
    selected = np.zeros(points.shape[0], dtype=bool)
    selected[ground] = True
    selected[obstacle] = True
    return ClassifiedPoints(ground, obstacle, np.flatnonzero(~selected), heights)
```

- [ ] **Step 4: Run and verify GREEN**

Run the Task 2 test command. Expected: all plane tests PASS.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/src/aerial_traversability/plane.py Modules/aerial_traversability/test/test_plane.py
git commit -m "feat(m5): separate ground and obstacle returns"
```

### Task 3: Conservative XY-column evidence and temporal expiry

**Files:**
- Create: `Modules/aerial_traversability/src/aerial_traversability/grid.py`
- Create: `Modules/aerial_traversability/test/test_grid.py`

- [ ] **Step 1: Write the failing non-ray-carving tests**

```python
class ColumnEvidenceTest(unittest.TestCase):
    def test_only_endpoint_columns_receive_evidence(self):
        grid = ColumnEvidenceGrid(SPEC, min_ground_points=2,
                                  min_obstacle_points=2, window=1.0)
        grid.add(EvidenceFrame(1.0,
            ground=np.array([[2.05, 0.05, 0.0], [2.06, 0.06, 0.0]]),
            obstacle=np.empty((0, 3))))
        values = grid.render(now=1.0, center=(0.0, 0.0)).values
        self.assertEqual(0, cell(values, 2.05, 0.05))
        self.assertEqual(-1, cell(values, 1.05, 0.05))

    def test_point_thresholds_and_occupied_override_free(self):
        grid = ColumnEvidenceGrid(SPEC, min_ground_points=3,
                                  min_obstacle_points=2, window=1.0)
        grid.add(frame_with_same_cell(1.0, ground_count=5, obstacle_count=2))
        self.assertEqual(100, target_cell(grid.render(1.0, (0.0, 0.0))))

    def test_insufficient_points_are_unknown_and_old_frames_expire(self):
        grid = ColumnEvidenceGrid(SPEC, 3, 2, window=0.5)
        grid.add(frame_with_same_cell(1.0, ground_count=2, obstacle_count=0))
        self.assertEqual(-1, target_cell(grid.render(1.0, (0.0, 0.0))))
        grid.add(frame_with_same_cell(1.1, ground_count=1, obstacle_count=0))
        self.assertEqual(0, target_cell(grid.render(1.1, (0.0, 0.0))))
        self.assertEqual(-1, target_cell(grid.render(1.7, (0.0, 0.0))))
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_grid.py -v`

Expected: FAIL importing `aerial_traversability.grid`.

- [ ] **Step 3: Implement the bounded column grid**

Use `floor((coordinate-origin)/resolution)` for in-bounds endpoint columns,
`numpy.bincount` for per-cell ground/obstacle counts, and this exact precedence:

```python
values = np.full(spec.cell_count, -1, dtype=np.int8)
values[ground_counts >= min_ground_points] = 0
values[obstacle_counts >= min_obstacle_points] = 100
```

`add()` stores immutable point arrays by measurement stamp; `render()` first
drops frames older than `now-window`; `reset()` clears all frames when the task
anchor changes. No function accepts a sensor origin or ray endpoints.

- [ ] **Step 4: Run and verify GREEN**

Run the Task 3 test command. Expected: all grid tests PASS.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/src/aerial_traversability/grid.py Modules/aerial_traversability/test/test_grid.py
git commit -m "feat(m5): build conservative column BEV"
```

### Task 4: Standard PointCloud2 adapter and input validation

**Files:**
- Create: `Modules/aerial_traversability/src/aerial_traversability/validation.py`
- Create: `Modules/aerial_traversability/scripts/livox_custom_to_pointcloud2_node.py`
- Create: `Modules/aerial_traversability/test/test_adapter_validation.py`

- [ ] **Step 1: Write failing tests for header preservation and fail-closed age rules**

```python
class AdapterValidationTest(unittest.TestCase):
    def test_filters_zero_and_nonfinite_returns_without_restamping(self):
        xyz = np.array([[1, 2, 3], [0, 0, 0], [np.nan, 1, 1]])
        filtered = finite_nonzero_points(xyz, minimum_range=0.1)
        np.testing.assert_allclose([[1, 2, 3]], filtered)

    def test_measurement_age_rejects_zero_stale_and_future(self):
        self.assertEqual("ZERO_STAMP", validate_stamp(10.0, 0.0, 0.5, 0.05))
        self.assertEqual("STALE", validate_stamp(10.0, 9.0, 0.5, 0.05))
        self.assertEqual("FUTURE", validate_stamp(10.0, 10.2, 0.5, 0.05))
        self.assertEqual("VALID", validate_stamp(10.0, 9.8, 0.5, 0.05))

    def test_node_preserves_source_header(self):
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("output.header = message.header", source)
        self.assertNotIn("output.header.stamp = rospy.Time.now()", source)
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_adapter_validation.py -v`

Expected: FAIL because validation and adapter files are absent.

- [ ] **Step 3: Implement validation and the simulation adapter**

`finite_nonzero_points()` accepts only finite XYZ whose norm meets
`minimum_range`. The adapter subscribes to `/uav1/livox/lidar`, constructs a
`PointCloud2` with XYZ fields, assigns `output.header = message.header`, and
publishes `/m5/aerial_points`. It rejects empty frame/zero stamp messages and
publishes diagnostic JSON; it never transforms or restamps.

```python
def validate_stamp(now, stamp, max_age, future_tolerance):
    if not math.isfinite(stamp) or stamp <= 0.0:
        return "ZERO_STAMP"
    if stamp - now > future_tolerance:
        return "FUTURE"
    if now - stamp > max_age:
        return "STALE"
    return "VALID"
```

- [ ] **Step 4: Run and verify GREEN**

Run the Task 4 test command. Expected: all tests PASS.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/src/aerial_traversability/validation.py Modules/aerial_traversability/scripts/livox_custom_to_pointcloud2_node.py Modules/aerial_traversability/test/test_adapter_validation.py
git commit -m "feat(m5): expose standard aerial point cloud"
```

### Task 5: Exact-time ROS mapper, status, and stale invalidation

**Files:**
- Create: `Modules/aerial_traversability/scripts/aerial_traversability_node.py`
- Create: `Modules/aerial_traversability/config/traversability.yaml`
- Create: `Modules/aerial_traversability/test/test_mapper_contract.py`

- [ ] **Step 1: Write failing mapper contract and pure lifecycle tests**

```python
class MapperContractTest(unittest.TestCase):
    def test_mapper_uses_original_stamp_and_never_time_zero(self):
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("message.header.stamp", source)
        self.assertIn("lookup_transform", source)
        self.assertNotIn("rospy.Time(0)", source)
        for forbidden in ("raytrace", "bresenham", "sensor_origin"):
            self.assertNotIn(forbidden, source.lower())

    def test_interfaces_are_independent_of_m4_and_ground(self):
        source = NODE.read_text(encoding="utf-8")
        for topic in ("/m5/aerial_traversability", "/m5/aerial_ground_points",
                      "/m5/aerial_obstacle_points", "/m5/task_region",
                      "/m5/status"):
            self.assertIn(topic, source)
        for forbidden in ("/bunker/approach_pose", "/move_base",
                          'Publisher("/brick_pose"'):
            self.assertNotIn(forbidden, source)

    def test_config_has_positive_column_evidence_and_brick_policy(self):
        config = yaml.safe_load(CONFIG.read_text())
        self.assertGreater(config["min_ground_points_per_cell"], 0)
        self.assertGreater(config["min_obstacle_points_per_cell"], 0)
        self.assertGreater(config["min_obstacle_height"], config["brick_height"])
        self.assertEqual("target_sweep", config["brick_collision_owner"])
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_mapper_contract.py -v`

Expected: FAIL because node/config are absent.

- [ ] **Step 3: Implement the ROS wrapper**

The cloud callback validates the standard message, snapshots the current task
anchor, calls `lookup_transform(world_frame, source_frame,
message.header.stamp, timeout)`, transforms XYZ with the returned finite rigid
transform, crops the ROI, fits/classifies the plane, appends one evidence frame,
and publishes the map/debug/status outputs. The status JSON contains
measurement stamp/frame/age, task-center source, TF target/source/stamp, plane
coefficients/tilt/residual/support, point counts, grid counts, and state/reason.

A ROS timer rerenders after evidence expiry. If the newest accepted stamp is
older than `max_map_age`, it publishes an unknown-only map and `STALE`. A
rejected cloud does not delete a still-fresh prior map. The task-center callback
transforms the center at its own stamp and resets the evidence buffer only when
the configured XY reset distance is exceeded.

- [ ] **Step 4: Run and verify GREEN**

Run the Task 5 test command and Tasks 2--4 together. Expected: all PASS.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/scripts/aerial_traversability_node.py Modules/aerial_traversability/config/traversability.yaml Modules/aerial_traversability/test/test_mapper_contract.py
git commit -m "feat(m5): publish exact-time aerial traversability"
```

### Task 6: Conditional LiDAR TF, P450 composition, and RViz

**Files:**
- Create: `Modules/aerial_traversability/scripts/conditional_lidar_tf_node.py`
- Create: `Modules/aerial_traversability/launch/p450_m5_existing_gazebo.launch`
- Create: `Modules/aerial_traversability/launch/m5_aerial_traversability.launch`
- Create: `Modules/aerial_traversability/config/viewpoint.yaml`
- Create: `Modules/aerial_traversability/rviz/m5_aerial_traversability.rviz`
- Create: `Modules/aerial_traversability/test/test_launch_contract.py`

- [ ] **Step 1: Write failing launch/TF contract tests**

```python
class LaunchContractTest(unittest.TestCase):
    def test_p450_reuses_combined_sensor_model_without_legacy_tf_parent(self):
        text = P450_LAUNCH.read_text()
        self.assertIn('vehicle" value="p450_D435i_mid360"', text)
        self.assertIn("world_tf_bridge.py", text)
        self.assertIn("conditional_lidar_tf_node.py", text)
        self.assertNotIn("sitl_p450_d435i_mid360.launch", text)

    def test_tf_wrapper_checks_before_publishing_fallback(self):
        source = TF_NODE.read_text()
        self.assertIn("can_transform", source)
        self.assertIn("reuse_wait", source)
        self.assertIn("StaticTransformBroadcaster", source)
        self.assertIn("uav1/base_link_gt", source)
        self.assertIn("uav1/lidar_link", source)

    def test_rviz_displays_map_and_both_classified_clouds(self):
        text = RVIZ.read_text()
        for topic in ("/m5/aerial_traversability", "/m5/aerial_ground_points",
                      "/m5/aerial_obstacle_points"):
            self.assertIn(topic, text)
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_launch_contract.py -v`

Expected: FAIL because launch, TF, and RViz files are absent.

- [ ] **Step 3: Implement M5-only launch and conditional extrinsic**

Include `prometheus_gazebo/launch_basic/sitl_px4_outdoor.launch` directly with
`vehicle=p450_D435i_mid360` and `px4_vehicle=p450`, as M2 does, rather than the
official parent that publishes the legacy unscoped `base_link` TF. Reuse M1
control, `world_tf_bridge.py`, viewpoint mission, and aerial Brick perception.
Launch the adapter and mapper with `/use_sim_time=true`.

The conditional TF node waits up to `reuse_wait` for
`uav1/base_link_gt -> uav1/lidar_link`. If available, it reports `REUSED` and
does not broadcast. Otherwise it publishes exactly the existing mount
translation `(0.13,0,0.23)` and RPY `(0,0.35,0)` as a static transform and
reports `FALLBACK_PUBLISHED`.

- [ ] **Step 4: Run and verify GREEN plus XML validity**

Run the Task 6 test command and:

```bash
python3 - <<'PY'
import glob, xml.etree.ElementTree as ET
for path in glob.glob('Modules/aerial_traversability/launch/*.launch'):
    ET.parse(path)
PY
```

Expected: tests PASS and XML parser exits 0.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/scripts/conditional_lidar_tf_node.py Modules/aerial_traversability/launch Modules/aerial_traversability/config/viewpoint.yaml Modules/aerial_traversability/rviz Modules/aerial_traversability/test/test_launch_contract.py
git commit -m "feat(m5): compose P450 traversability demo"
```

### Task 7: Four real-geometry smoke scenarios and auditable runner

**Files:**
- Create: `Modules/aerial_traversability/worlds/m5_base.world`
- Create: `Modules/aerial_traversability/models/side_obstacle/model.sdf`
- Create: `Modules/aerial_traversability/models/corridor_wall/model.sdf`
- Create: `Modules/aerial_traversability/models/full_barrier/model.sdf`
- Create: `Modules/aerial_traversability/config/smoke_scenarios.yaml`
- Create: `Modules/aerial_traversability/launch/m5_smoke.launch`
- Create: `Modules/aerial_traversability/scripts/m5_smoke_monitor.py`
- Create: `Modules/aerial_traversability/scripts/run_m5_smoke.py`
- Create: `Modules/aerial_traversability/test/test_smoke_contract.py`

- [ ] **Step 1: Write failing scenario and evidence-contract tests**

```python
class SmokeContractTest(unittest.TestCase):
    def test_exact_four_scenarios_and_real_geometry(self):
        data = yaml.safe_load(SCENARIOS.read_text())
        self.assertEqual(["clear", "side_obstacle", "corridor", "fully_blocked"],
                         [item["id"] for item in data["scenarios"]])
        for item in data["scenarios"]:
            self.assertIn("expected", item)
            self.assertNotIn("injected_grid", item)
        for model in MODEL_FILES:
            root = ET.parse(str(model)).getroot()
            self.assertIsNotNone(root.find(".//collision/geometry/box/size"))

    def test_monitor_requires_geometry_map_and_plane_evidence(self):
        source = MONITOR.read_text()
        for token in ("occupied_overlap", "free_probe_ratio",
                      "unknown_count", "plane_inlier_count",
                      "cloud_frame", "source_stamp", "terminal_state"):
            self.assertIn(token, source)

    def test_runner_is_fixed_to_four_and_records_provenance(self):
        source = RUNNER.read_text()
        self.assertNotIn("--limit", source)
        for token in ("git_head", "package_source_sha256", "dirty_paths",
                      "launch_command", "environment", "artifact_sha256"):
            self.assertIn(token, source)
```

- [ ] **Step 2: Run and verify RED**

Run: `PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest Modules/aerial_traversability/test/test_smoke_contract.py -v`

Expected: FAIL because scenario/runtime artifacts are absent.

- [ ] **Step 3: Implement the directed smoke harness**

Embed the red static Brick in `m5_base.world`. Spawn only the selected real
collision boxes through scenario-conditioned launch groups. The smoke monitor
waits for non-zero `/clock`, all expected Gazebo models, the mission service,
M1 task-center pose, PointCloud2 frames, a valid fitted plane, and a fresh map;
only then does it assert scene geometry.

For each known obstacle polygon, compute occupied-cell overlap. For configured
free probe polygons, compute the fraction of cells equal to zero. `clear`
requires no unexplained occupied cluster; `corridor` requires both wall bands
and a free center strip; `fully_blocked` requires continuous occupied coverage
across the configured barrier strip. Results include all map counts and status
payloads. The fixed runner launches exactly four fresh ROS/Gazebo processes,
checks exit codes, rejects stale output files, and hashes every JSON/log/image
artifact.

- [ ] **Step 4: Run and verify GREEN**

Run the Task 7 test command and the entire package unit suite:

`PYTHONPATH=Modules/aerial_traversability/src PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s Modules/aerial_traversability/test -p 'test_*.py' -v`

Expected: all tests PASS.

- [ ] **Step 5: Commit**

```bash
git add Modules/aerial_traversability/worlds Modules/aerial_traversability/models Modules/aerial_traversability/config/smoke_scenarios.yaml Modules/aerial_traversability/launch/m5_smoke.launch Modules/aerial_traversability/scripts/m5_smoke_monitor.py Modules/aerial_traversability/scripts/run_m5_smoke.py Modules/aerial_traversability/test/test_smoke_contract.py
git commit -m "test(m5): add four-scene Gazebo smoke"
```

### Task 8: Noetic build, dynamic smoke, visuals, and final provenance

**Files:**
- Create: `Modules/aerial_traversability/docs/results/20260818_m5_step1/summary.json`
- Create: `Modules/aerial_traversability/docs/results/20260818_m5_step1/manifest.json`
- Create: `Modules/aerial_traversability/docs/results/20260818_m5_step1/*.log`
- Create: `Modules/aerial_traversability/docs/results/20260818_m5_step1/*.png`
- Create: `Modules/aerial_traversability/docs/M5_STEP1_REPORT.md`

- [ ] **Step 1: Build the package in ROS Noetic**

```bash
source /opt/ros/noetic/setup.bash
source /home/lu/P450/prometheus/Prometheus/devel/setup.bash --extend
catkin_make --source Modules/aerial_traversability \
  --build build/aerial_traversability
```

Expected: exit 0, with adapter/mapper/monitor scripts installed in the devel
space and no missing direct dependency.

- [ ] **Step 2: Run the fixed four-scene smoke**

```bash
source /opt/ros/noetic/setup.bash
source /home/lu/P450/prometheus/Prometheus/devel/setup.bash --extend
source devel/setup.bash
source /home/lu/P450/px4/prometheus_px4/Tools/setup_gazebo.bash \
  /home/lu/P450/px4/prometheus_px4 \
  /home/lu/P450/px4/prometheus_px4/build/amovlab_sitl_default
export ROS_PACKAGE_PATH="$PWD/Modules/brick_aerial_perception:$PWD/Simulator/gazebo_simulator:$PWD/Modules/uav_control:/home/lu/P450/px4/prometheus_px4:/home/lu/P450/px4/prometheus_px4/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_MODEL_PATH="$PWD/Simulator/gazebo_simulator/gazebo_models/uav_models:$PWD/Simulator/gazebo_simulator/gazebo_models/ugv_models:$PWD/Simulator/gazebo_simulator/gazebo_models/sensor_models:$GAZEBO_MODEL_PATH"
rosrun aerial_traversability run_m5_smoke.py \
  --output-dir Modules/aerial_traversability/docs/results/20260818_m5_step1
```

Expected: exactly four trials, each with a valid PointCloud2 frame, exact-time
TF evidence, accepted ground plane, matching occupancy geometry, and exit code
0. If a trial fails, use systematic-debugging, add a failing regression test,
and make only the minimum source/compatibility correction; do not change M4,
Ground, or expand the scene set.

- [ ] **Step 3: Capture RViz/Gazebo evidence for all four scenes**

Launch each existing smoke with `gui:=true rviz_enable:=true`, capture one
Gazebo and one RViz frame after the monitor reports valid geometry, and store
the files in the same run directory. Record image SHA256 values in the
manifest; do not accept an image whose scenario ID does not match the terminal
JSON.

- [ ] **Step 4: Run frozen regressions and final checks**

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/task_aware_approach/src \
  python3 -m unittest discover -s Modules/task_aware_approach/test -p 'test_*.py'
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=Modules/ground_aerial_benchmark/src:Modules/task_aware_approach/src \
  python3 -m unittest discover -s Modules/ground_aerial_benchmark/test -p 'test_*.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s Simulator/gazebo_simulator/test -p 'test_p450_sensor_profiles.py'
git diff --check
git status --short
```

Expected: frozen counts remain 53/53, 88/88, and 11/11; no frozen source path
is modified; formatting check exits 0; only intentional M5 evidence/report
files remain before the final commit.

- [ ] **Step 5: Write the evidence-backed report and commit**

The report states the actual source topic/type/frame/rate, PointCloud2 boundary,
plane parameters and observed statistics, BEV dimensions/semantics, per-scene
geometry result, visual artifact paths, rejected/unknown behavior, current
limitations, and the future read-only M4 integration boundary.

```bash
git add Modules/aerial_traversability/docs
git commit -m "test(m5): verify aerial traversability in Gazebo"
```

- [ ] **Step 6: Perform final review**

Review `13c2e47e..HEAD` against the approved design, confirm every new function
has a test that was observed RED before implementation, rerun the complete M5
suite/build/smoke manifest verifier, and report any remaining Critical or
Important issue before claiming M5 Step 1 complete.
