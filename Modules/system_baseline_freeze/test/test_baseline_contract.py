#!/usr/bin/env python3
import gzip
import hashlib
import json
import pathlib
import unittest
import xml.etree.ElementTree as ET

import yaml

from system_baseline_freeze.visual_evidence import validate_visual_manifest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class BaselineContractTest(unittest.TestCase):
    def test_side_up_contract_is_single_source_of_truth(self):
        contract = yaml.safe_load((ROOT / "config/brick_contract.yaml").read_text())
        self.assertEqual("side_up", contract["orientation_mode"])
        self.assertEqual([0.240, 0.115, 0.053], contract["nominal_dimensions"])
        self.assertEqual([0.240, 0.053], contract["effective_top_dimensions"])
        self.assertAlmostEqual(0.115, contract["vertical_height"])
        self.assertAlmostEqual(0.053, contract["grasp_span"])
        self.assertAlmostEqual(0.0575, contract["resting_center_z"])
        self.assertAlmostEqual(0.0952, contract["ag95_max_collision_opening"])
        self.assertAlmostEqual(0.055, contract["required_opening"])

    def test_occluded_reachable_scene_is_a_persistent_side_open_obstacle(self):
        matrix = yaml.safe_load(
            (ROOT / "config/smoke_scenarios.yaml").read_text())
        scenario = next(item for item in matrix["scenarios"]
                        if item["id"] == "occluded_reachable_side_up")
        self.assertEqual(1, len(scenario["obstacles"]))
        obstacle = scenario["obstacles"][0]
        # The immutable M3 schema requires this compatibility label for O1T0.
        # Baseline orchestration below independently requires persistence and
        # Ground-costmap evidence, so the model is not a temporary fixture.
        self.assertEqual("occlusion", obstacle["role"])

        # The Ground reference ray to the Brick centre crosses the real box:
        # this is geometric occlusion, not a modified perception result.
        start = scenario["ground_view_origin"]
        brick = scenario["brick_pose"]
        center = obstacle["pose"]
        size = obstacle["size"]
        fraction = (center[0] - start[0]) / (brick[0] - start[0])
        ray_y = start[1] + fraction * (brick[1] - start[1])
        ray_z = start[2] + fraction * (brick[2] - start[2])
        self.assertGreater(fraction, 0.0)
        self.assertLess(fraction, 1.0)
        self.assertLessEqual(abs(ray_y - center[1]), size[1] * 0.5)
        self.assertLessEqual(abs(ray_z - center[2]), size[2] * 0.5)

        # Preserve the independently E2E-validated upper-blocker/lower-side
        # topology while extending only its inner face across the sightline.
        self.assertEqual([1.80, 0.00, 0.0575, 0.349066], brick)
        self.assertEqual([0.55, 0.65, 1.05], start)
        self.assertEqual([1.40, 0.40, 0.40, 0.0], center)
        self.assertEqual([0.18, 0.42, 0.80], size)

        source = (ROOT / "scripts/baseline_trial_orchestrator.py").read_text()
        release = source.split("def _publish_coarse_once", 1)[1].split(
            "def _start_child", 1
        )[0]
        self.assertIn("_wait_persistent_occlusion_evidence", release)
        self.assertNotIn("_remove_occlusion_obstacles", release)
        evidence = source.split(
            "def _wait_persistent_occlusion_evidence", 1)[1].split(
                "def _publish_coarse_once", 1)[0]
        self.assertNotIn("_model_state", evidence)
        self.assertIn("_costmap_contains", evidence)
        self.assertIn('"evidence_source": "GROUND_COSTMAP"', evidence)

        ground_body = source.split("def _run_ground_source", 1)[1].split(
            "\n    def ", 1)[0]
        self.assertLess(ground_body.index("_prepare_static_environment"),
                        ground_body.index("_mark_information_t0"))
        aerial_body = source.split("def _run_aerial_source", 1)[1].split(
            "\n    def ", 1)[0]
        self.assertIn("_prepare_static_environment", aerial_body)
        self.assertNotIn("_mark_information_t0", aerial_body)
        self.assertIn("shared_world_preflight", source)
        self.assertIn("def _remove_occlusion_obstacles", source)
        self.assertIn('"removed": False', source)
        self.assertIn("def _spawn_traversal_obstacle", source)

    def test_ground_launch_uses_physical_side_up_chain_without_teleport_relay(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        task_launch = (ROOT / "launch/baseline_m5_downstream.launch").read_text()
        self.assertIn('brick_orientation_mode" value="side_up', launch)
        self.assertIn('brick_width" value="0.053', task_launch)
        self.assertIn('formal_pose_topic" value="/brick_pose', launch)
        self.assertIn('name="mobile_manipulation_startup" default="true"', launch)
        self.assertIn('if="$(arg mobile_manipulation_startup)"', launch)
        self.assertNotIn("controller_stable_pose_relay", launch)
        self.assertNotIn("controller_handoff_node", launch)
        self.assertNotIn("set_model_configuration", launch)
        # The paused initialization barrier owns the one pre-mission state
        # write and verifies it before physics/controller release.  The spawn
        # process itself carries no asynchronous -J shortcut.
        for token in (
                'param="target_positions">[0.7040, -0.9584, 1.7778',
                '1.0000, 1.5710, 0.2038, 0.0]'):
            self.assertIn(token, launch)
        self.assertNotIn(" -J ", launch)
        self.assertNotIn("m2_ground_manipulation_description", launch)
        self.assertIn("--ag95-joint-damping 0.05", launch)
        self.assertNotIn("pid_gains/shoulder_pan_joint", launch)
        self.assertNotIn("pid_gains/left_outer_knuckle_joint", launch)

    def test_refine_gate_wrapper_outlives_physical_navigation_handoff(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        gate = launch.split('name="brick_pose_gate"', 1)[1].split(
            "</node>", 1
        )[0]
        # This is an infrastructure process-lifetime bound, not a perception
        # or navigation acceptance threshold.  A physically actuated BUNKER
        # can legitimately need more than the old 150 wall seconds after the
        # paused MoveIt/FJT startup and three-view P450 acquisition.
        self.assertIn(
            "--topic /ground_pick/status --state REFINING --timeout 300.0",
            gate,
        )
        self.assertNotIn("/m2/step3/phase", gate)

    def test_refine_gate_does_not_own_downstream_lifecycle_on_safe_rejection(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        gate = launch.split('name="brick_pose_gate"', 1)[1].split(
            "</node>", 1
        )[0]
        # Before REFINING, the frozen Ground state machine can legitimately
        # fail closed because M4 found no safe approach.  The phase wrapper
        # then exits with its explicit failure code, but must not tear down
        # the Ground status publisher while P450 completes fail-safe landing.
        self.assertNotIn('required="true"', gate)
        self.assertIn('type="run_ground_node_after_phase.py"', gate)

    def test_noetic_runtime_allows_slow_gazebo_observation_without_relaxing_gates(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        node = launch.split('name="ground_pick_orchestrator"', 1)[1].split(
            "</node>", 1
        )[0]
        # Gazebo 11 runs below real time while executing the unchanged 8.7 s
        # MoveIt trajectory.  Only the compatibility wall-clock envelope is
        # extended; target, endpoint and settling tolerances stay frozen.
        self.assertIn('name="observation_timeout" value="75.0"', node)
        self.assertNotIn('name="observation_goal_tolerance"', node)
        self.assertNotIn('name="observation_position_delta_tolerance"', node)
        self.assertNotIn('name="observation_settle_duration"', node)

    def test_ground_log_contract_is_adapted_without_editing_frozen_source(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        self.assertIn('type="pick_log_contract_adapter.py"', launch)
        self.assertNotIn('<remap from="/rosout"', launch)
        adapter = (ROOT / "scripts" / "pick_log_contract_adapter.py").read_text()
        self.assertIn("normalize_pick_log_message", adapter)
        self.assertIn('message.name != "/brick_pick_node"', adapter)
        self.assertIn('rospy.Publisher("/rosout", Log', adapter)

    def test_overlay_is_bound_to_physical_ground_baseline(self):
        config = yaml.safe_load((ROOT / "config/ground_overlay.yaml").read_text())
        self.assertEqual(
            "e3db0f95b9f827c1862d04555e575f5db3711b41",
            config["expected_commit"],
        )
        self.assertEqual(
            "../../../Ground", config["ground_root"])
        self.assertEqual(
            "c71f64c655749130ffe0390d1561a8b048269d5fa894e53a937fc2762d0e2bdd",
            config["expected_source_sha256"],
        )

    def test_contract_metadata_is_audit_not_a_second_pose_quality_gate(self):
        source = (ROOT / "scripts/baseline_trial_orchestrator.py").read_text()
        method = source.split("def _accepted_aerial_pose", 1)[1].split(
            "def _start_child", 1
        )[0]
        self.assertIn("return pose, status", method)
        self.assertNotIn("quality is None", method)
        self.assertIn('"/m1_aerial_brick_pose/quality_status"', source)
        callback = source.split("def _baseline_quality_cb", 1)[1].split(
            "@staticmethod", 1
        )[0]
        self.assertLess(callback.index("_valid_side_up_contract"),
                        callback.index('payload["measurement_stamp_secs"]'))

    def test_noetic_mobile_plugin_never_switches_manipulator_physics(self):
        plugin = (ROOT / "compat/noetic/physical_planar_handoff_plugin.cpp").read_text()
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        self.assertIn("AnchorStartupBase", plugin)
        self.assertIn("ReleaseStartupAnchor", plugin)
        self.assertIn("CreateJoint(", plugin)
        self.assertIn('"baseline_world_anchor", "fixed"', plugin)
        self.assertIn("physics::LinkPtr(), base_link_", plugin)
        self.assertNotIn("model_->SetWorldPose", plugin)
        self.assertNotIn("model_->SetLinearVel", plugin)
        self.assertNotIn("model_->SetAngularVel", plugin)
        self.assertIn("CommandPhysicalBase", plugin)
        self.assertIn(
            "base_link_->SetWorldTwist(world_velocity, world_angular_velocity, true)",
            plugin,
        )
        self.assertIn("pose_ = model_->WorldPose()", plugin)
        self.assertIn("base_link_->WorldLinearVel()", plugin)
        self.assertIn("base_link_->WorldAngularVel()", plugin)
        self.assertIn("odom.twist.twist.linear.x =", plugin)
        self.assertIn("odom.twist.twist.angular.z = measured_angular.Z()", plugin)
        self.assertNotIn("odom.twist.twist = command", plugin)
        self.assertIn("ConfigurePlanarBaseFriction", plugin)
        self.assertIn("friction->SetMuPrimary(planar_friction_)", plugin)
        self.assertIn("friction->SetMuSecondary(planar_friction_)", plugin)
        self.assertIn('"planarFriction", 0.0', plugin)
        self.assertIn('PublishStatus("STARTUP_ANCHORED")', plugin)
        self.assertIn('PublishStatus("NAVIGATION_ACTIVE")', plugin)
        self.assertIn('PublishStatus("ANCHORED_RELEASED")', plugin)
        self.assertIn('PublishStatus("ACTIVE_READY")', plugin)
        self.assertNotIn("base_link_->SetLinearVel", plugin)
        self.assertNotIn("base_link_->SetAngularVel", plugin)
        for forbidden in (
                "SetKinematic", "SetGravityMode", "SetCollideBits",
                "SetPosition", "SetJoint", "SetModelConfiguration"):
            self.assertNotIn(forbidden, plugin)
        self.assertIn("--bunker-mobile-manipulation-plugin", runner)
        self.assertIn("physical_planar_handoff_plugin.cpp", runner)
        self.assertNotIn("--frozen-ground-mobile-plugin-patch", runner)
        self.assertNotIn("--use-frozen-ground-mobile-plugin", runner)

    def test_handoff_audits_controllers_without_lifecycle_reset_or_joint_shortcut(self):
        source = (ROOT / "scripts/controller_reset_handoff_node.py").read_text()
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        self.assertNotIn("SwitchController", source)
        self.assertNotIn("stop_controllers", source)
        self.assertNotIn("start_controllers", source)
        self.assertIn("_wait_controllers_running", source)
        self.assertIn("_wait_joints_stable", source)
        release = source.split("    def _release(self, deadline):", 1)[1].split(
            "    def _activate", 1)[0]
        self.assertLess(
            release.index('self.command_pub.publish(String(data="RELEASE"))'),
            release.index("self._wait_joints_stable(deadline)"))
        self.assertLess(
            release.index('self._wait_plugin("ANCHORED_RELEASED", deadline)'),
            release.index("self._recover_travel_stow(deadline)"))
        self.assertLess(
            release.index("self._recover_travel_stow(deadline)"),
            release.index("self._wait_joints_stable(deadline)"))
        self.assertIn("FollowJointTrajectoryAction", source)
        self.assertIn('"/arm_controller/follow_joint_trajectory"', source)
        self.assertIn('"/gripper_controller/follow_joint_trajectory"', source)
        self.assertIn("self.gripper_action.send_goal(gripper_goal)", source)
        self.assertIn("gripper_recovery_required", source)
        self.assertIn("GRIPPER_ALREADY_AT_RECOVERY_TARGET", source)
        self.assertIn("self.arm_action.send_goal(arm_goal)", source)
        self.assertIn('"FollowJointTrajectory recovery -> stability audit"',
                      source)
        self.assertIn('data="RESTABILIZING"', source)
        self.assertIn("trajectory_point_count=2", source)
        self.assertIn('"STARTUP_ANCHORED"', source)
        self.assertIn("physical controllers stayed running", source)
        for forbidden in ("SetModelConfiguration", "SetJoint", "SetPosition",
                          "SpawnModel", "DeleteModel"):
            self.assertNotIn(forbidden, source)
        self.assertIn('name="baseline_controller_handoff"', launch)
        self.assertIn('to="/baseline/handoff/request"', launch)
        self.assertIn('to="/baseline/handoff/status"', launch)
        self.assertIn(
            'param="recovery_positions">[0.0, -0.3, -0.6, 0.0, 1.5, 0.0]',
            launch)
        self.assertIn('name="recovery_duration" value="1.0"', launch)
        self.assertIn('name="gripper_recovery_position" value="0.01"', launch)
        self.assertIn('name="gripper_recovery_tolerance" value="0.005"', launch)
        orchestrator = (ROOT / "scripts/baseline_trial_orchestrator.py").read_text()
        self.assertIn('"/baseline/handoff/audit"', orchestrator)
        self.assertIn('result["handoff_audit_history"]', orchestrator)

    def test_runner_pins_current_m1_executable_not_stale_devel_wrapper(self):
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        self.assertIn('SOURCE_LIBEXEC="${RUN_ROOT}/source-libexec"', runner)
        self.assertIn('touch "${SOURCE_LIBEXEC}/.catkin"', runner)
        self.assertIn("roslib.packages.find_node", runner)
        self.assertIn('"m1_executable_target"', runner)

    def test_runner_keeps_prometheus_libexec_when_sensor_overlay_is_same_checkout(self):
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        self.assertIn('PROMETHEUS_DEVEL="$(realpath "${PROMETHEUS_ROOT}/devel")"',
                      runner)
        self.assertIn('P450_BASE_DEVEL_REAL="$(realpath "${P450_BASE_DEVEL}")"',
                      runner)
        self.assertIn('if [[ "${P450_BASE_DEVEL_REAL}" != "${PROMETHEUS_DEVEL}" ]]',
                      runner)

    def test_freeze_deliverables_record_the_honest_readiness_boundary(self):
        docs = ROOT / "docs"
        expected = (
            "BASELINE_ARCHITECTURE.md",
            "SMOKE_REGRESSION.md",
            "SIM_TO_REAL_GAP.md",
            "REAL_DEPLOYMENT_CHECKLIST.md",
            "BASELINE_FREEZE_REPORT.md",
            "FINAL_SIMULATION_READINESS.md",
        )
        for name in expected:
            self.assertTrue((docs / name).is_file(), name)
        report = (docs / "BASELINE_FREEZE_REPORT.md").read_text()
        self.assertIn("SIMULATION BASELINE READY FOR REAL-HARDWARE PREPARATION",
                      report)
        self.assertIn("NOT READY FOR UNSUPERVISED REAL-HARDWARE OPERATION",
                      report)
        self.assertIn("87ea5ad6868eb9a3805ac900c62820b282e5e6c9", report)
        smoke = (docs / "SMOKE_REGRESSION.md").read_text()
        self.assertIn("NO_TASK_FEASIBLE_CANDIDATE", smoke)
        self.assertIn("PHYSICALLY_INFEASIBLE_WITH_CURRENT_GRASP", smoke)
        self.assertIn("clear_nominal_side_up", smoke)
        self.assertIn("occluded_reachable_side_up", smoke)
        self.assertIn("0.144503", smoke)
        self.assertIn("0.144528", smoke)

    def test_final_archive_is_complete_hash_bound_and_replayable(self):
        archive = (ROOT / "docs/results/"
                   "final-simulation-readiness-87ea5ad6")
        manifest = json.loads(
            (archive / "acceptance-manifest.json").read_text())
        self.assertEqual(
            "87ea5ad6868eb9a3805ac900c62820b282e5e6c9",
            manifest["runtime_commit"])
        self.assertEqual({"clear", "occluded", "reject"},
                         set(manifest["scenarios"]))

        listed = {}
        for line in (archive / "SHA256SUMS").read_text().splitlines():
            digest, relative = line.split("  ", 1)
            listed[relative] = digest
        actual = set()
        for path in archive.rglob("*"):
            if not path.is_file() or path.name == "SHA256SUMS":
                continue
            relative = str(path.relative_to(archive))
            actual.add(relative)
            self.assertIn(relative, listed)
            self.assertEqual(
                listed[relative], hashlib.sha256(path.read_bytes()).hexdigest(),
                relative)
        self.assertEqual(actual, set(listed))

        for name in ("clear", "occluded", "reject"):
            scenario = archive / name
            expected = manifest["scenarios"][name]
            acceptance = json.loads((scenario / "acceptance.json").read_text())
            provenance = json.loads((scenario / "provenance.json").read_text())
            self.assertTrue(acceptance["passed"], name)
            self.assertEqual(expected["scenario_id"], acceptance["scenario_id"])
            self.assertEqual(expected["raw_result_sha256"],
                             acceptance["result_sha256"])
            self.assertEqual(manifest["runtime_commit"], provenance["git_head"])
            evidence_records = {}
            for evidence in ("result.json.gz", "ground-diagnostics.json.gz",
                             "m4-audit.json.gz", "m5-audit.json.gz"):
                with gzip.open(scenario / evidence, "rt") as stream:
                    evidence_records[evidence] = json.load(stream)
                    self.assertIsInstance(evidence_records[evidence], dict)
            summary = acceptance["summary"]
            m4_audit = evidence_records["m4-audit.json.gz"]
            if name != "reject":
                self.assertAlmostEqual(expected["brick_lift_m"],
                                       summary["brick_lift"])
                self.assertAlmostEqual(expected["task_time_s"],
                                       summary["total_task_time"])
                self.assertEqual(expected["selected_candidate"],
                                 m4_audit["selected_candidate"]["id"])
                self.assertEqual(1, m4_audit["move_base_goal_count"])
            else:
                for check in ("explicit_no_safe_candidate_rejection",
                              "no_navigation_goal", "no_downstream_pose",
                              "zero_navigation_command_trace",
                              "no_ground_manipulation",
                              "no_post_decision_arm_goal",
                              "terminal_zero_speed"):
                    self.assertTrue(acceptance["checks"][check], check)
                self.assertEqual(0, m4_audit["move_base_goal_count"])
                self.assertIsNone(m4_audit["selected_candidate"])
            visual = json.loads((scenario / "visual/manifest.json").read_text())
            checks = validate_visual_manifest(
                visual, scenario / "visual", require_distractor=name != "reject")
            self.assertTrue(all(checks.values()), (name, checks))
        self.assertIn("[  PASSED  ] 2 tests.",
                      (archive / "flat-side-up.log").read_text())

    def test_runtime_archives_exact_key_rgb_mask_visual_evidence(self):
        launch = (ROOT / "launch/baseline_trial.launch").read_text()
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        recorder = (ROOT / "scripts/frontend_visual_evidence_node.py").read_text()
        self.assertIn('name="frontend_visual_evidence"', launch)
        self.assertIn('name="output_dir"', launch)
        self.assertIn(
            '<param name="camera_optical_frame" '
            'value="uav1/camera_color_optical_frame"/>', launch)
        for topic in (
                '"/uav1/camera/color/image_raw"',
                '"/uav1/camera/color/camera_info"',
                '"/m1_aerial_brick_pose/brick_mask"',
                '"/m1_aerial_brick_pose/brick_debug_rgb"',
                '"/m1_aerial_brick_pose/quality_status"'):
            self.assertIn(topic, recorder)
        self.assertIn("TimeSynchronizer", recorder)
        self.assertIn("measurement_stamp_ns", recorder)
        self.assertIn('"aubo_i5_base_link"', recorder)
        self.assertIn('"forearm_link"', recorder)
        self.assertIn('"wheel1_Link"', recorder)
        self.assertIn('"uav1/camera_color_optical_frame"', recorder)
        self.assertIn("lookup_transform", recorder)
        self.assertIn('"raw_frame_id"', recorder)
        self.assertIn("self.camera_frame", recorder)
        self.assertIn("robot_references", recorder)
        self.assertIn("validate_visual_manifest", runner)
        self.assertIn('"frontend_visual_discrimination"', runner)

    def test_safe_rejection_acceptance_audits_zero_downstream_motion(self):
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        acceptance = (
            ROOT / "src/system_baseline_freeze/acceptance.py").read_text()
        self.assertIn("safe_rejection_checks", runner)
        for key in (
                "explicit_no_safe_candidate_rejection",
                "no_navigation_goal", "no_downstream_pose",
                "zero_navigation_command_trace",
                "no_ground_manipulation", "no_post_decision_arm_goal",
                "terminal_zero_speed"):
            self.assertIn(key, acceptance)

    def test_passive_fixture_is_static_and_leaves_center_grasp_corridor(self):
        fixture = ROOT / "models" / "side_up_fixture" / "model.sdf"
        tree = ET.parse(str(fixture))
        model = tree.getroot().find("model")
        self.assertIsNotNone(model)
        self.assertEqual("true", model.findtext("static"))
        links = model.findall("link")
        self.assertEqual(4, len(links))
        y_inner_faces = []
        x_inner_edges = []
        for link in links:
            pose = [float(item) for item in link.findtext("pose").split()]
            size = [float(item) for item in
                    link.find("collision/geometry/box/size").text.split()]
            self.assertLessEqual(size[2], 0.015)
            contact = link.find("collision/surface/contact/ode")
            self.assertIsNotNone(contact)
            self.assertLessEqual(float(contact.findtext("kp")), 100000.0)
            self.assertGreaterEqual(float(contact.findtext("kd")), 50.0)
            self.assertLessEqual(float(contact.findtext("max_vel")), 0.005)
            y_inner_faces.append(abs(pose[1]) - size[1] * 0.5)
            x_inner_edges.append(abs(pose[0]) - size[0] * 0.5)
        # At least 6 mm total placement clearance keeps the nominal resting
        # Brick out of continuous ODE contact, while the stops catch a slide
        # before the independent 8 mm stability gate can release a pose.
        self.assertGreaterEqual(2.0 * min(y_inner_faces), 0.059)
        self.assertLess(2.0 * min(y_inner_faces), 0.069)
        self.assertGreater(2.0 * min(x_inner_edges), 0.10)

    def test_stability_monitor_is_pretrial_only_and_closes_at_t0(self):
        source = (ROOT / "scripts" / "brick_stability_gate_node.py").read_text()
        launch = (ROOT / "launch" / "baseline_trial.launch").read_text()
        for token in (
                "ModelStates", "BrickStabilityGate", "latch=True",
                '"/baseline/brick_stability/mark_t0"',
                "mark_t0", "subscriber.unregister()", "Trigger"):
            self.assertIn(token, source)
        self.assertNotIn('"/m1_aerial_viewpoint_mission/abort"', source)
        self.assertNotIn('"/m3/coarse_pose"', source)
        for forbidden in (
                "SetModelState", "SetModelConfiguration", "SpawnModel",
                "DeleteModel", "SetJoint", "SetPosition"):
            self.assertNotIn(forbidden, source)
        self.assertIn("side_up_fixture/model.sdf", launch)
        self.assertIn('name="brick_stability_gate"', launch)
        self.assertIn('name="spawn_side_up_fixture"', launch)

    def test_orchestrator_enforces_stability_and_exact_frontend_before_release(self):
        source = (ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        for token in (
                '"/baseline/brick_stability/status"',
                "brick_stability_preflight", "BRICK_STABILITY_FAILED",
                "def _run_aerial_source", "def _publish_coarse_once",
                "accepted_frontend_audit", "brick_stability_at_release",
                '"side_up_fixture"'):
            self.assertIn(token, source)
        release = source.split("def _publish_coarse_once", 1)[1].split(
            "def _build_result", 1)[0]
        self.assertLess(release.index("_require_frontend_audit"),
                        release.index("super()._publish_coarse_once"))
        self.assertIn("brick_stability_at_release", release)
        self.assertNotIn("_require_stability_ready()", release)
        self.assertIn("_mark_information_t0", source)

    def test_orchestrator_records_exact_aerial_occupied_cell_coordinates(self):
        source = (ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        for token in (
                "OccupancyGrid", '"/m5/aerial_traversability"',
                "aerial_grid_audit_by_stamp", "occupied_cell_centers",
                "approach_aerial_grid_audits"):
            self.assertIn(token, source)
        self.assertIn("header.stamp.to_nsec()", source)
        self.assertNotIn("Publisher(\n            \"/m5/aerial_traversability\"", source)

    def test_startup_stow_is_real_moveit_fjt_and_precedes_aerial_sampling(self):
        node = (ROOT / "scripts" / "startup_stow_node.py").read_text()
        launch = (ROOT / "launch" / "baseline_ground_downstream.launch").read_text()
        orchestrator = (ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        for token in (
                "MoveGroupCommander", "PlanningSceneInterface",
                "FollowJointTrajectoryAction", "send_goal",
                "JointSettleWindow", '"/baseline/startup_stow/status"',
                "baseline_startup_brick_guard", "ApplyPlanningScene",
                "GetPlanningScene", "compatibility_allowed_pairs",
                '"/gripper_controller/follow_joint_trajectory"',
                "JointTrajectoryPoint", "gripper_preopen",
                '"controller_start": start_audit',
                '"travel_stow_projection": self.travel_stow_projection',
                '"post_action_settle_timeout": '
                'self.post_action_settle_timeout',
                "settle_diagnostic=self._settle_diagnostic()"):
            self.assertIn(token, node)
        self.assertIn(
            '("left_finger_pad", "right_finger")', node)
        self.assertIn(
            '("right_finger_pad", "left_finger")', node)
        self.assertIn(
            '("right_finger_pad", "left_outer_knuckle")', node)
        self.assertIn(
            '("left_finger_pad", "right_outer_knuckle")', node)
        self.assertNotIn("default_entry_values.append(True)", node)
        for forbidden in (
                "SetModelConfiguration", "SetModelState", "SetJoint",
                "SetPosition", "SpawnModel", "DeleteModel"):
            self.assertNotIn(forbidden, node)
        self.assertIn('name="baseline_startup_stow"', launch)
        self.assertIn('type="startup_stow_node.py"', launch)
        # Navigation starts only after a vertical, chassis-contained travel
        # stow.  The former [0,-0.5,1,0,1,0] pose projected the articulated
        # arm roughly 0.95 m ahead of the base and made the aerial BEV either
        # reject the robot's own body or hide a real target-collision risk.
        self.assertIn(
            'target_positions">[0.0, -0.3, -0.6, 0.0, 1.5, 0.0]',
                      launch)
        self.assertIn('travel_stow_projection" value="CHASSIS_CONTAINED"',
                      launch)
        self.assertIn('post_action_settle_timeout" value="10.0"', launch)
        self.assertIn("time.monotonic() + self.post_action_settle_timeout",
                      node)
        self.assertIn('reference_frame" value="base_link"', launch)
        self.assertIn(
            'task_brick_pose_topic"\n           '
            'value="/ground_pick/refined_brick_pose"', launch)
        self.assertIn('velocity_tolerance" value="0.05"', launch)
        self.assertIn('startup_timeout" value="75.0"', launch)
        self.assertIn('gripper_joint_lower" value="0.0"', launch)
        self.assertIn('gripper_joint_upper" value="0.93"', launch)
        self.assertIn('gripper_limit_tolerance" value="0.005"', launch)
        node_run = node.split("def run(self):", 1)[1].split(
            "\ndef main():", 1)[0]
        self.assertIn("validate_gripper_preopen_start", node_run)
        self.assertNotIn("_wait_gripper_capture", node_run)
        self.assertNotIn("GetModelState", node)
        self.assertNotIn("/gazebo/get_model_state", node)
        self.assertIn("self.latest_task_brick_pose", node)
        self.assertIn('self.audit["brick_guard_source"] = "TASK_POSE"', node)
        self.assertIn('"TASK_POSE_UNAVAILABLE"', node)
        self.assertNotIn('bunker_aubo::aubo_i5_base_link', node)
        self.assertIn('"/baseline/startup_stow/status"', orchestrator)
        start = orchestrator.split("def _start_downstream", 1)[1].split(
            "def _run_aerial_source", 1)[0]
        self.assertLess(start.index("super()._start_downstream()"),
                        start.index("startup_stow_ready"))
        self.assertNotIn("_require_stability_ready", start)
        self.assertIn("T0_LATCHED_BY_SHARED_WORLD_PREFLIGHT", orchestrator)

    def test_baseline_records_bounded_raw_m1_frontend_history(self):
        orchestrator = (
            ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        for token in (
                "self.aerial_quality_history = []",
                "self.aerial_quality_history.append(copy.deepcopy(payload))",
                "if len(self.aerial_quality_history) > 1024:",
                'result["aerial_quality_history"] =',
                '"/m1_aerial_brick_pose/quality_status"'):
            self.assertIn(token, orchestrator)

    def test_ground_spawn_is_configured_while_paused_then_released_once(self):
        barrier = (ROOT / "scripts" / "paused_spawn_barrier_node.py").read_text()
        launch = (ROOT / "launch" / "baseline_ground_downstream.launch").read_text()
        orchestrator = (ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        runner = (ROOT / "scripts" / "run_baseline_smoke.bash").read_text()
        for token in (
                "GetJointProperties", "SetModelConfiguration",
                "ListControllers", "subprocess.run",
                '[self.gazebo_cli, "world", "--step"]',
                '"/gazebo/pause_physics"', '"/gazebo/unpause_physics"',
                "validate_initial_joint_positions",
                '"physics_paused_during_initialization": True',
                '"runtime_write_interfaces": []'):
            self.assertIn(token, barrier)
        for forbidden in (
                "SetModelState", "SetJoint", "SetPosition"):
            self.assertNotIn(forbidden, barrier)
        spawn = launch.split('name="spawn_bunker_aubo"', 1)[1].split(
            "/>\n", 1)[0]
        self.assertNotIn(" -J ", spawn)
        run = barrier.split("def run(self):", 1)[1].split(
            "\ndef main():", 1)[0]
        self.assertLess(run.index("self.set_configuration("),
                        run.index("self._step_paused_world()"))
        self.assertLess(run.index("self._step_paused_world()"),
                        run.index("validate_initial_joint_positions("))
        self.assertLess(run.index("validate_initial_joint_positions("),
                        run.index(
                            "_controller_states_with_paused_steps(deadline)"))
        self.assertLess(run.index(
                            "_controller_states_with_paused_steps(deadline)"),
                        run.index("self.unpause()"))
        self.assertIn("threading.Thread", barrier)
        failure = run.split("except Exception as error:", 1)[1]
        self.assertIn("self.pause()", failure)
        self.assertIn("last_observed_positions=last_observed", failure)
        self.assertIn("expected_positions=self.expected", failure)
        self.assertIn('name="baseline_paused_spawn_barrier"', launch)
        self.assertIn('type="paused_spawn_barrier_node.py"', launch)
        start = orchestrator.split("def _start_downstream", 1)[1].split(
            "def _run_aerial_source", 1)[0]
        self.assertLess(start.index('"/gazebo/pause_physics"'),
                        start.index("super()._start_downstream()"))
        self.assertIn("paused_spawn_ready", start)
        for token in (
                '"paused_spawn_initialization_audited"',
                '"paused_spawn_source_sha256"',
                '"simulation_start_status"'):
            self.assertIn(token, runner)

    def test_acceptance_requires_startup_stow_audit(self):
        runner = (ROOT / "scripts" / "run_baseline_smoke.bash").read_text()
        for token in (
                '"startup_stow_ready"', '"startup_stow_source_sha256"',
                '"startup_stow_status"', '"gripper_preopen_verified"'):
            self.assertIn(token, runner)

    def test_runner_binds_frontend_fixture_stability_and_contact_evidence(self):
        runner = (ROOT / "scripts" / "run_baseline_smoke.bash").read_text()
        for token in (
                "mask_frontend.py", "config/perception.yaml",
                "models/side_up_fixture/model.sdf",
                "src/system_baseline_freeze/stability.py",
                '"m1_frontend_sha256"', '"m1_perception_config_sha256"',
                '"fixture_sha256"', '"stability_source_sha256"',
                '"rgb_shape_frontend"', '"brick_stability_complete"',
                '"contact_qualified_attachment"',
                '"pick_log_contract_audited"',
                '"persistent_occlusion_audited"'):
            self.assertIn(token, runner)
        self.assertIn("contact-qualified brick attachment", runner)
        self.assertIn("left_contact=1", runner)
        self.assertIn("right_contact=1", runner)

    def test_runner_applies_and_audits_only_the_ag95_physics_compatibility_step(self):
        runner = (ROOT / "scripts" / "run_baseline_smoke.bash").read_text()
        for token in (
                "stabilize_world_physics.py",
                'RAW_WORLD="${RUN_ROOT}/world.sdf"',
                'STABLE_WORLD="${RUN_ROOT}/world-stable.sdf"',
                'world:="${STABLE_WORLD}"',
                '"physics_compatibility"',
                '"physics_compatibility_audited"',
                '"raw_world_sha256"',
                '"stable_world_sha256"'):
            self.assertIn(token, runner)
        self.assertNotIn("world:=\"${RUN_ROOT}/world.sdf\"", runner)

    def test_navigation_filters_dynamic_robot_self_returns_before_costmap(self):
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text()
        orchestrator = (ROOT / "scripts/baseline_trial_orchestrator.py").read_text()
        runner = (ROOT / "scripts/run_baseline_smoke.bash").read_text()
        config = yaml.safe_load(
            (ROOT / "config/navigation_self_filter.yaml").read_text())
        package = ET.parse(str(ROOT / "package.xml")).getroot()
        dependencies = {item.text for item in package.findall("exec_depend")}

        self.assertIn('pkg="laser_filters"', launch)
        self.assertIn('type="scan_to_scan_filter_chain"', launch)
        self.assertIn('from="scan" to="/scan"', launch)
        self.assertIn(
            'from="scan_filtered" to="/navigation/scan_self_filtered"',
            launch)
        move_base = launch.split('name="move_base"', 1)[1].split(
            "</node>", 1)[0]
        self.assertIn(
            'from="/scan" to="/navigation/scan_self_filtered"', move_base)

        chain = config["scan_filter_chain"]
        self.assertEqual(1, len(chain))
        self.assertEqual(
            "robot_body_filter/RobotBodyFilterLaserScan", chain[0]["type"])
        params = chain[0]["params"]
        self.assertEqual("odom", params["frames/fixed"])
        self.assertEqual("navigation_laser_link", params["frames/sensor"])
        self.assertEqual("/robot_description",
                         params["body_model/robot_description_param"])
        self.assertTrue(params["filter/do_contains_test"])
        self.assertTrue(params["filter/do_shadow_test"])
        self.assertIn("aubo_mount_link", params["only_links"])
        self.assertIn("left_finger_pad", params["only_links"])
        self.assertIn("right_finger_pad", params["only_links"])
        self.assertIn("laser_filters", dependencies)
        self.assertIn("robot_body_filter", dependencies)
        for token in (
                "LaserScan", '"/scan"',
                '"/navigation/scan_self_filtered"',
                "navigation_scan_filter_audit",
                'result["navigation_scan_self_filter"]'):
            self.assertIn(token, orchestrator)
        for token in (
                'NAVIGATION_SELF_FILTER_CONFIG=',
                '"navigation_self_filter_sha256"',
                '"robot_body_filter_version"',
                '"navigation_self_filter_audited"'):
            self.assertIn(token, runner)

    def test_navigation_trace_audits_raw_gate_and_measured_odom_without_commands(self):
        orchestrator = (
            ROOT / "scripts" / "baseline_trial_orchestrator.py").read_text()
        for token in (
                '"/navigation/raw_cmd_vel"', '"/heading_gate/state"',
                "navigation_trace", "raw_command", "gated_command",
                "measured_odom_twist", 'result["navigation_trace"]'):
            self.assertIn(token, orchestrator)
        self.assertIn("message.header.stamp.to_nsec()", orchestrator)
        self.assertIn("self.navigation_trace_maximum", orchestrator)
        for forbidden in (
                "SetModelState", "SetModelConfiguration", "SetJoint",
                "SetPosition"):
            self.assertNotIn(forbidden, orchestrator)


if __name__ == "__main__":
    unittest.main()
