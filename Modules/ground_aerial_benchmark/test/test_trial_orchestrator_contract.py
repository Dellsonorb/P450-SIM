import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class TrialOrchestratorContractTest(unittest.TestCase):
    def setUp(self):
        self.source = (PACKAGE / "scripts" /
                       "m3_trial_orchestrator.py").read_text()

    def test_strategy_sources_converge_on_one_fail_closed_gate(self):
        self.assertIn("SourceGate", self.source)
        self.assertIn('"/m3/raw_ground_coarse"', self.source)
        self.assertIn('"/m3/raw_aerial_coarse"', self.source)
        self.assertIn('"/m3/coarse_pose"', self.source)
        self.assertIn("_publish_coarse_once", self.source)
        self.assertIn("forwarded_count", self.source)
        self.assertIn("DUPLICATE_IGNORED", self.source)

    def test_ground_resets_fixed_search_model_before_common_downstream(self):
        start = self.source.index("    def _run_ground_source")
        end = self.source.index("    def _run_aerial_source")
        section = self.source[start:end]
        self.assertLess(section.index("_stop_child"),
                        section.index("_delete_search_model"))
        self.assertLess(section.index("_delete_search_model"),
                        section.index("_start_downstream"))
        self.assertIn("_wait_search_runtime_quiescent", section)
        self.assertLess(section.index("_start_downstream"),
                        section.index("_publish_coarse_once"))
        self.assertNotIn("set_model_configuration", section)

    def test_common_downstream_waits_for_navigation_runtime_before_release(self):
        start = self.source.index("    def _start_downstream")
        end = self.source.index("    def _publish_coarse_once")
        section = self.source[start:end]
        self.assertIn("rospy.Time.now().to_sec() > 0.0", section)
        self.assertIn('rospy.wait_for_service("/move_base/make_plan"', section)
        self.assertIn('"/move_base/global_costmap/costmap"', section)
        self.assertIn("OccupancyGrid", self.source)

    def test_staged_traversal_is_real_and_observed_by_frozen_costmap(self):
        self.assertIn("SpawnModel", self.source)
        self.assertIn('"/gazebo/spawn_sdf_model"', self.source)
        self.assertIn("_spawn_traversal_obstacle", self.source)
        self.assertIn("_costmap_contains_obstacle", self.source)
        self.assertIn("_wait_traversal_costmap", self.source)
        self.assertIn('"TRAVERSAL_READY"', self.source)

    def test_occlusion_is_real_during_source_and_audited_clear_downstream(self):
        self.assertIn("_remove_occlusion_obstacles", self.source)
        self.assertIn("_wait_occlusion_costmap_clear", self.source)
        self.assertIn('"/move_base/clear_costmaps"', self.source)
        self.assertIn('"clear_costmaps_called": True', self.source)
        self.assertIn('"OCCLUSION_CLEARED"', self.source)
        self.assertIn('"occlusion_obstacle_audit"', self.source)

    def test_aerial_requires_exact_relay_key_and_safe_landing_before_release(self):
        start = self.source.index("    def _run_aerial_source")
        end = self.source.index("    def _run_downstream")
        section = self.source[start:end]
        self.assertIn("_accepted_aerial_pose", section)
        self.assertIn("forwarded_bridge_status", self.source)
        self.assertLess(section.index("_abort_and_land_p450"),
                        section.index("_publish_coarse_once"))
        self.assertIn("p450_flight_distance", self.source)
        self.assertIn("p450_flight_time", self.source)

    def test_aerial_audit_joins_bridge_and_relay_by_immutable_source_key(self):
        self.assertIn('"/ground_pick/known_brick_pose"', self.source)
        self.assertIn("self.bridge_poses_by_key", self.source)
        self.assertIn("self.bridge_status_by_key", self.source)
        self.assertIn("_accepted_aerial_pose", self.source)
        self.assertIn("forwarded_source_key", self.source)

    def test_aerial_coarse_time_stops_at_measurement_not_after_landing(self):
        start = self.source.index("    def _run_aerial_source")
        end = self.source.index("    def _run_downstream")
        section = self.source[start:end]
        self.assertLess(section.index("self.source_finished = time.monotonic()"),
                        section.index("_abort_and_land_p450"))

    def test_records_required_metrics_and_never_generates_a_manual_pose(self):
        for field in (
                "initial_detection_success", "coarse_pose_error",
                "coarse_perception_time", "approach_success",
                "navigation_success", "refine_success", "planning_success",
                "grasp_success", "end_to_end_success", "total_task_time",
                "failure_stage", "p450_flight_time",
                "p450_flight_distance"):
            self.assertIn('"{}"'.format(field), self.source)
        self.assertNotIn("manual_brick_pose", self.source)
        self.assertNotIn("set_model_state", self.source)

    def test_all_children_are_stopped_on_shutdown_or_failure(self):
        self.assertIn("rospy.on_shutdown(self._cleanup)", self.source)
        self.assertIn("os.killpg", self.source)
        self.assertIn("signal.SIGINT", self.source)
        self.assertIn("signal.SIGKILL", self.source)
        self.assertIn("self.zero_pub.publish(Twist())", self.source)


if __name__ == "__main__":
    unittest.main()
