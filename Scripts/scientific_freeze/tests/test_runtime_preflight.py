import pathlib
import tempfile
import unittest


from hermetic_runtime.runtime_entry import build_environment_preflight
from tests.test_process_audit import PAPER_ROOT, REPO, RUNTIME


def clean_environment():
    return {
        "PATH": "/opt/ros/noetic/bin:/usr/bin:/bin",
        "HOME": str(RUNTIME / "home"),
        "ROS_HOME": str(RUNTIME / "ros-home"),
        "ROS_LOG_DIR": str(RUNTIME / "ros-log"),
        "XDG_CACHE_HOME": str(RUNTIME / "xdg-cache"),
        "TMPDIR": str(RUNTIME / "tmp"),
        "GAZEBO_LOG_PATH": str(RUNTIME / "gazebo/log"),
        "PYTHONUSERBASE": str(RUNTIME / "python-user"),
        "PYTHONPATH": (
            str(PAPER_ROOT / "workspaces/clean-6809c15/devel/lib/"
                "python3/dist-packages") +
            ":/opt/ros/noetic/lib/python3/dist-packages"),
        "ROS_PACKAGE_PATH": str(REPO / "Modules") + ":/opt/ros/noetic/share",
        "CMAKE_PREFIX_PATH": (
            str(PAPER_ROOT / "workspaces/clean-6809c15/devel") +
            ":/opt/ros/noetic"),
        "LD_LIBRARY_PATH": "/opt/ros/noetic/lib:/usr/lib",
        "GAZEBO_MODEL_PATH": str(REPO / "Simulator/gazebo_simulator/"
                                 "gazebo_models") +
                              ":/usr/share/gazebo-11/models",
        "GAZEBO_PLUGIN_PATH": "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
        "GAZEBO_RESOURCE_PATH": "/usr/share/gazebo-11",
        "P450_HERMETIC_PAPER_ROOT": str(PAPER_ROOT),
        "P450_HERMETIC_RUNTIME_ROOT": str(RUNTIME),
        "P450_HERMETIC_REPO_ROOT": str(REPO),
        "P450_HERMETIC_CLEAN_DEVEL": str(
            PAPER_ROOT / "workspaces/clean-6809c15/devel"),
        "P450_HERMETIC_TOOLS_ROOT": str(
            PAPER_ROOT / "workspaces/runtime-tools"),
        "P450_PX4_ROOT": str(PAPER_ROOT / "workspaces/dependencies/px4"),
        "P450_INTERLOCK_TARGET": str(
            PAPER_ROOT / "workspaces/clean-6809c15/devel/lib/"
            "aerial_ground_bridge/shared_world_preflight_gate.py"),
        "P450_INTERLOCK_SENTINEL": str(
            RUNTIME / "audit/interlock-stopped.json"),
        "P450_INTERLOCK_RELEASE_TOKEN": str(
            RUNTIME / "audit/interlock-release.json"),
        "P450_INTERLOCK_RESUME_ACK": str(
            RUNTIME / "audit/interlock-resume.json"),
        "P450_RUNTIME_AUDIT_PATH": str(
            RUNTIME / "audit/runtime-environment.json"),
        "P450_ENVIRONMENT_PREFLIGHT": str(
            RUNTIME / "audit/environment-preflight.json"),
        "P450_HERMETIC_FORBIDDEN_ROOTS": (
            "/home/lu/navCarProject_ws:/home/lu/catkin_ws"),
    }


class RuntimeEnvironmentPreflightTest(unittest.TestCase):
    def test_clean_explicit_environment_has_zero_historical_hits(self):
        report = build_environment_preflight(clean_environment())
        self.assertTrue(report["complete"])
        self.assertEqual(0, report["historical_path_hit_count"])
        self.assertEqual([], report["historical_path_hits"])
        self.assertNotIn("P450_HERMETIC_FORBIDDEN_ROOTS",
                         report["recorded_environment"])

    def test_unknown_variable_cannot_smuggle_historical_path(self):
        environment = clean_environment()
        environment["UNEXPECTED_OLD_CACHE"] = (
            "/home/lu/navCarProject_ws/build/generated")
        report = build_environment_preflight(environment)
        self.assertFalse(report["complete"])
        self.assertEqual(1, report["historical_path_hit_count"])
        self.assertEqual("UNEXPECTED_OLD_CACHE",
                         report["historical_path_hits"][0]["key"])

    def test_historical_working_directory_is_rejected(self):
        report = build_environment_preflight(
            clean_environment(),
            working_directory=pathlib.Path("/home/lu/navCarProject_ws"))
        self.assertFalse(report["complete"])
        self.assertEqual("FORBIDDEN_ROOT", report["working_directory"][
            "reason"])

    def test_conda_or_disabled_user_site_is_forbidden(self):
        for key in ("CONDA_PREFIX", "PYTHONHOME", "PYTHONNOUSERSITE"):
            environment = clean_environment()
            environment[key] = "/home/lu/miniconda" if key != (
                "PYTHONNOUSERSITE") else "1"
            report = build_environment_preflight(environment)
            self.assertFalse(report["complete"], key)
            self.assertIn(key, report["present_forbidden_keys"])

    def test_release_and_resume_paths_are_both_mandatory(self):
        for key in ("P450_INTERLOCK_RELEASE_TOKEN",
                    "P450_INTERLOCK_RESUME_ACK"):
            environment = clean_environment()
            del environment[key]
            report = build_environment_preflight(environment)
            self.assertFalse(report["complete"], key)
            self.assertIn(key, report["missing_required_keys"])


if __name__ == "__main__":
    unittest.main()
