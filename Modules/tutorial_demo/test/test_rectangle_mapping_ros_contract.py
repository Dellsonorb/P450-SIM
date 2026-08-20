#!/usr/bin/env python3

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MISSION_ROOT = PACKAGE_ROOT / "basic/p450_rectangle_mapping"
SCRIPT = MISSION_ROOT / "scripts/p450_rectangle_mapping.py"
MISSION_LAUNCH = MISSION_ROOT / "launch/p450_rectangle_mapping.launch"
DEMO_LAUNCH = PACKAGE_ROOT / "launch/p450_rectangle_mapping_demo.launch"
SENSOR_LAUNCH = PACKAGE_ROOT.parents[1] / (
    "Simulator/gazebo_simulator/launch_uav_with_sensor/sitl_p450_sensor_mapping.launch"
)
CONTROL_LAUNCH = PACKAGE_ROOT.parents[1] / "Modules/uav_control/launch/uav_control_main_outdoor.launch"


class RectangleMappingRosContractTest(unittest.TestCase):
    def test_node_imports_core_from_its_source_directory(self):
        source = SCRIPT.read_text()
        path_setup = 'sys.path.insert(0, str(Path(__file__).resolve().parent))'
        self.assertIn(path_setup, source)
        self.assertLess(source.index(path_setup), source.index("from rectangle_mission_core import"))

    def test_takeoff_completion_publishes_waypoint_state(self):
        source = SCRIPT.read_text()
        self.assertIn('MissionState.WAYPOINT, "takeoff_complete"', source)

    def test_metrics_use_only_the_closed_route_segment(self):
        source = SCRIPT.read_text()
        self.assertIn("self.mission.waypoint_index >= 1", source)
        self.assertIn("self.route_px4_track", source)
        self.assertIn(
            "compute_metrics(self.route_px4_track, self.route_fast_lio_track,",
            source,
        )

    def test_waypoint_timeout_uses_the_same_safe_abort_path(self):
        source = SCRIPT.read_text()
        self.assertIn("self._begin_abort(self.mission.failure_reason)", source)

    def test_flight_health_requires_primary_mapping_chain(self):
        source = SCRIPT.read_text()
        health = source[source.index("def _flight_health_ok"):source.index("def _publish_setup")]
        self.assertIn("self.last_fast_lio", health)
        self.assertIn("self.last_lidar", health)
        self.assertIn("self._command_control_available(now)", health)

    def test_setup_phases_timeout_and_landing_never_finalizes_armed(self):
        source = SCRIPT.read_text()
        self.assertIn('self._begin_abort("arming_timeout")', source)
        self.assertIn('self._begin_abort("command_control_timeout")', source)
        self.assertIn('px4_mode="AUTO.LAND"', source)
        landing = source[source.index("if self.mission.state == MissionState.LANDING"):
                         source.index("def _save_fast_lio_pcd")]
        self.assertNotIn('_start_saving("landing_timeout")', landing)
        self.assertIn("landing_timeout_reported", landing)

    def test_disarm_requires_fresh_dual_source_confirmation(self):
        source = SCRIPT.read_text()
        confirmation = source[source.index("def _confirmed_disarmed"):
                              source.index("def _publish_setup")]
        self.assertIn("self.uav_state.armed", confirmation)
        self.assertIn("self.mavros_state.armed", confirmation)
        self.assertIn("self.last_uav_state", confirmation)
        self.assertIn("self.last_mavros_state", confirmation)
        self.assertIn("disarm_confirm_started", confirmation)
        self.assertGreaterEqual(source.count("self._confirmed_disarmed(now)"), 2)

    def test_stale_command_control_cache_uses_px4_land(self):
        source = SCRIPT.read_text()
        command_control = source[source.index("def _command_control_available"):
                                 source.index("def _record_trajectory")]
        self.assertIn("self._fresh(self.last_control_state, now)", command_control)
        self.assertGreaterEqual(source.count("self._command_control_available(now)"), 3)

    def test_trajectory_samples_are_fresh_and_time_synchronized(self):
        source = SCRIPT.read_text()
        record = source[source.index("def _record_trajectory"):source.index("def _begin_abort")]
        self.assertIn("sample_sync_tolerance", record)
        self.assertIn("max(measurement_times) - min(measurement_times)", record)
        self.assertIn("receive_times", record)
        self.assertIn("self.fast_lio_stamp", source)
        self.assertIn("self.ground_truth_stamp", source)
        self.assertIn("self.uav_state_stamp", source)
        self.assertIn("self.stamp_offsets", source)
        self.assertIn("value + offset", source)
        self.assertIn("abs(receive_time - value) > 3600.0", source)

    def test_required_artifact_failure_marks_mission_failed(self):
        source = SCRIPT.read_text()
        self.assertIn("required_artifacts", source)
        self.assertIn('failure_reason = "artifact_save_failed"', source)

    def test_node_uses_prometheus_control_boundary_and_health_inputs(self):
        source = SCRIPT.read_text()
        for required in (
            "prometheus/command",
            "prometheus/setup",
            "prometheus/state",
            "prometheus/control_state",
            "mavros/state",
            "/Odometry",
            "prometheus/ground_truth",
            "livox/lidar",
        ):
            with self.subTest(required=required):
                self.assertIn(required, source)
        self.assertIn("UAVCommand.XYZ_POS", source)
        self.assertIn("UAVSetup.ARMING", source)
        self.assertIn('Service("~abort"', source)

    def test_node_records_expected_artifacts(self):
        source = SCRIPT.read_text()
        for filename in (
            "mission.yaml",
            "mission_events.csv",
            "trajectory.csv",
            "metrics.yaml",
            "rectangle_mapping.bag",
            "mid360_map.pcd",
            "mid360_octomap.bt",
            "d435i_octomap.bt",
        ):
            with self.subTest(filename=filename):
                self.assertIn(filename, source)
        self.assertIn("rosbag", source)
        self.assertIn("octomap_saver", source)
        self.assertIn("save_pcd", source)
        self.assertIn('"/octomap_full:=" + topic', source)

    def test_launch_exposes_safe_rectangle_defaults(self):
        root = ET.parse(MISSION_LAUNCH).getroot()
        args = {node.attrib["name"]: node.attrib.get("default") for node in root.findall("arg")}
        self.assertEqual("1", args["uav_id"])
        self.assertEqual("4.0", args["side_length"])
        self.assertEqual("-1.0", args["route_origin_y"])
        self.assertEqual("1.5", args["flight_height"])
        self.assertEqual("0.5", args["cruise_speed"])
        self.assertEqual("0.30", args["arrival_tolerance"])
        self.assertEqual("2.0", args["corner_hover_time"])
        self.assertEqual("30.0", args["waypoint_timeout"])
        self.assertEqual("false", args["record_raw_d435i"])

    def test_catkin_installs_mission_scripts_and_tests(self):
        cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text()
        self.assertIn("p450_rectangle_mapping.py", cmake)
        self.assertIn("rectangle_mission_core.py", cmake)
        self.assertIn("catkin_add_nosetests(test)", cmake)
        self.assertIn("basic/p450_rectangle_mapping/launch/", cmake)
        manifest = (PACKAGE_ROOT / "package.xml").read_text()
        self.assertIn("python3-numpy", manifest)
        self.assertIn("python3-yaml", manifest)

    def test_one_command_launch_composes_mapping_control_and_mission(self):
        root = ET.parse(DEMO_LAUNCH).getroot()
        includes = [node.attrib["file"] for node in root.findall("include")]
        self.assertTrue(any("sitl_p450_sensor_mapping.launch" in item for item in includes))
        self.assertTrue(any("uav_control_main_outdoor.launch" in item for item in includes))
        self.assertTrue(any("p450_rectangle_mapping.launch" in item for item in includes))
        text = DEMO_LAUNCH.read_text()
        self.assertIn('name="pcd_save_en" value="true"', text)
        self.assertIn('name="command_xy_vel_max" value="$(arg cruise_speed)"', text)
        self.assertIn('name="px4_xy_vel_max" value="$(arg cruise_speed)"', text)

    def test_sensor_mapping_passes_pcd_options_to_fast_lio(self):
        root = ET.parse(SENSOR_LAUNCH).getroot()
        args = {node.attrib["name"]: node.attrib.get("default") for node in root.findall("arg")}
        self.assertEqual("false", args["pcd_save_en"])
        mapping = next(
            node for node in root.findall("include")
            if "mapping_mid360_gazebo.launch" in node.attrib["file"]
        )
        passed = {node.attrib["name"]: node.attrib.get("value") for node in mapping.findall("arg")}
        self.assertEqual("$(arg pcd_save_en)", passed["pcd_save_en"])
        self.assertEqual("$(arg pcd_save_path)", passed["pcd_save_path"])

    def test_outdoor_control_supports_mission_speed_overrides(self):
        root = ET.parse(CONTROL_LAUNCH).getroot()
        args = {node.attrib["name"]: node.attrib.get("default") for node in root.findall("arg")}
        self.assertEqual("1.0", args["command_xy_vel_max"])
        self.assertEqual("3.0", args["px4_xy_vel_max"])
        node = root.find("node")
        params = {item.attrib["name"]: item.attrib.get("value") for item in node.findall("param")}
        self.assertEqual("$(arg command_xy_vel_max)", params["control/COMMAND_MPC_XY_VEL_MAX"])
        self.assertEqual("$(arg px4_xy_vel_max)", params["px4_params/MPC_XY_VEL_MAX"])


if __name__ == "__main__":
    unittest.main()
