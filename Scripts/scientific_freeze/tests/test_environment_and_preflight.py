import pathlib
import tempfile
import unittest


from hermetic_runtime.environment import RuntimeLayout, build_base_environment
from hermetic_runtime.paths import PathPolicy
from hermetic_runtime.preflight import (
    EnvironmentPreflightPolicy,
    evaluate_environment_preflight,
    require_unused_trial_directory,
)


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")


class EnvironmentConstructionTest(unittest.TestCase):
    def make_layout(self, root):
        return RuntimeLayout(
            paper_root=PAPER_ROOT,
            runtime_root=root,
            repo_root=PAPER_ROOT / "source/P450-SIM",
            clean_devel=PAPER_ROOT / "workspaces/clean-6809c15/devel",
            px4_root=PAPER_ROOT / "workspaces/dependencies/px4",
        )

    def test_build_starts_from_allowlisted_session_values_only(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            layout = self.make_layout(pathlib.Path(temp))
            environment = build_base_environment(
                {
                    "USER": "lu", "LOGNAME": "lu", "LANG": "C.UTF-8",
                    "DISPLAY": ":0",
                    "XAUTHORITY": "/run/user/1000/gdm/Xauthority",
                    "DBUS_SESSION_BUS_ADDRESS": "unix:path=/run/user/1000/bus",
                    "XDG_RUNTIME_DIR": "/run/user/1000",
                    "ROS_PACKAGE_PATH": "/home/lu/navCarProject_ws/src",
                    "PYTHONPATH": "/home/lu/old/devel/lib/python3/dist-packages",
                    "CONDA_PREFIX": "/home/lu/miniconda",
                    "SECRET_SHOULD_NOT_COPY": "hidden",
                },
                layout,
            )
        self.assertNotIn("ROS_PACKAGE_PATH", environment)
        self.assertNotIn("PYTHONPATH", environment)
        self.assertNotIn("CONDA_PREFIX", environment)
        self.assertNotIn("SECRET_SHOULD_NOT_COPY", environment)
        self.assertEqual(
            "/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:"
            "/usr/sbin:/usr/bin:/sbin:/bin",
            environment["PATH"],
        )
        self.assertEqual(":0", environment["DISPLAY"])
        self.assertEqual("C.UTF-8", environment["LANG"])

    def test_layout_rejects_relative_inputs_before_resolution(self):
        with self.assertRaisesRegex(ValueError, "runtime_root must be absolute"):
            RuntimeLayout(
                paper_root=PAPER_ROOT,
                runtime_root=pathlib.Path("relative-runtime"),
                repo_root=PAPER_ROOT / "source/P450-SIM",
                clean_devel=PAPER_ROOT / "workspaces/clean-6809c15/devel",
                px4_root=PAPER_ROOT / "workspaces/dependencies/px4",
            )

    def test_all_mutable_runtime_state_is_under_trial_runtime_root(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            runtime_root = pathlib.Path(temp)
            environment = build_base_environment(
                {"USER": "lu", "LOGNAME": "lu", "LANG": "C.UTF-8"},
                self.make_layout(runtime_root),
            )
        for key in (
                "HOME", "ROS_HOME", "ROS_LOG_DIR", "XDG_CACHE_HOME",
                "TMPDIR", "TEMP", "TMP", "GAZEBO_LOG_PATH",
                "PYTHONUSERBASE", "PYTHONPYCACHEPREFIX",
                "__GL_SHADER_DISK_CACHE_PATH", "CUDA_CACHE_PATH",
                "MESA_SHADER_CACHE_DIR", "PX4_LOG_DIR"):
            value = pathlib.Path(environment[key])
            self.assertTrue(value.is_absolute(), key)
            try:
                value.relative_to(runtime_root)
            except ValueError:
                self.fail(f"{key} escaped runtime root: {value}")
        self.assertEqual(
            str(PAPER_ROOT / "workspaces/dependencies/px4"),
            environment["P450_PX4_ROOT"],
        )
        self.assertEqual(
            str(PAPER_ROOT / "workspaces/clean-6809c15/devel/lib/"
                "aerial_ground_bridge/shared_world_preflight_gate.py"),
            environment["P450_INTERLOCK_TARGET"],
        )
        self.assertEqual(
            str(runtime_root / "audit/interlock-release.json"),
            environment["P450_INTERLOCK_RELEASE_TOKEN"],
        )
        self.assertEqual(
            str(runtime_root / "audit/interlock-resume.json"),
            environment["P450_INTERLOCK_RESUME_ACK"],
        )
        self.assertEqual(str(PAPER_ROOT),
                         environment["P450_HERMETIC_PAPER_ROOT"])
        self.assertIn("/home/lu",
                      environment["P450_HERMETIC_FORBIDDEN_ROOTS"])


class EnvironmentPreflightTest(unittest.TestCase):
    def setUp(self):
        self.policy = EnvironmentPreflightPolicy(
            required_keys=("HOME", "PATH", "ROS_HOME", "PYTHONUSERBASE"),
            forbidden_keys=(
                "CONDA_PREFIX", "CONDA_DEFAULT_ENV", "PYTHONHOME",
                "PYTHONNOUSERSITE",
            ),
            colon_path_keys=("PATH", "PYTHONPATH"),
            scalar_path_keys=("HOME", "ROS_HOME", "PYTHONUSERBASE"),
            path_policy=PathPolicy(
                project_root=PAPER_ROOT,
                system_roots=(pathlib.Path("/opt/ros/noetic"),
                              pathlib.Path("/usr"), pathlib.Path("/lib")),
                forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),),
            ),
        )

    def test_fails_closed_for_missing_forbidden_and_historical_values(self):
        report = evaluate_environment_preflight(
            {
                "HOME": str(PAPER_ROOT / "workspaces/runtime/t1/home"),
                "PATH": "/usr/bin",
                "PYTHONUSERBASE": str(
                    PAPER_ROOT / "workspaces/runtime/t1/python-user"),
                "PYTHONPATH": "/home/lu/navCarProject_ws/devel/lib/python3",
                "CONDA_PREFIX": "/home/lu/miniconda",
            },
            self.policy,
        )
        self.assertFalse(report["complete"])
        self.assertEqual(["ROS_HOME"], report["missing_required_keys"])
        self.assertEqual(["CONDA_PREFIX"], report["present_forbidden_keys"])
        self.assertEqual(1, len(report["path_audit"]["forbidden_hits"]))

    def test_accepts_a_complete_clean_environment(self):
        report = evaluate_environment_preflight(
            {
                "HOME": str(PAPER_ROOT / "workspaces/runtime/t1/home"),
                "PATH": "/opt/ros/noetic/bin:/usr/bin",
                "ROS_HOME": str(PAPER_ROOT / "workspaces/runtime/t1/ros-home"),
                "PYTHONUSERBASE": str(
                    PAPER_ROOT / "workspaces/runtime/t1/python-user"),
                "PYTHONPATH": (
                    str(PAPER_ROOT / "workspaces/clean-6809c15/devel/lib/"
                        "python3/dist-packages") +
                    ":/opt/ros/noetic/lib/python3/dist-packages"
                ),
            },
            self.policy,
        )
        self.assertTrue(report["complete"])

    def test_one_shot_guard_refuses_any_existing_trial_path(self):
        with tempfile.TemporaryDirectory() as temp:
            new_path = pathlib.Path(temp) / "new-trial"
            require_unused_trial_directory(new_path)
            new_path.mkdir()
            with self.assertRaises(FileExistsError):
                require_unused_trial_directory(new_path)


if __name__ == "__main__":
    unittest.main()
