import json
import pathlib
import tempfile
import unittest


from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.paths import PathPolicy, audit_environment_paths


class PathPolicyTest(unittest.TestCase):
    def setUp(self):
        self.paper_root = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
        self.policy = PathPolicy(
            project_root=self.paper_root,
            system_roots=(
                pathlib.Path("/opt/ros/noetic"),
                pathlib.Path("/usr"),
                pathlib.Path("/lib"),
            ),
            forbidden_roots=(
                pathlib.Path("/home/lu/navCarProject_ws"),
                pathlib.Path("/home/lu/P450-SIM"),
            ),
        )

    def test_accepts_only_project_or_system_descendants(self):
        report = audit_environment_paths(
            {
                "PATH": "/opt/ros/noetic/bin:/usr/bin:/bin",
                "PYTHONPATH": (
                    "/media/lu/P450_PAPER/P450-PAPER/"
                    "workspaces/clean-6809c15/devel/lib/python3/dist-packages:"
                    "/opt/ros/noetic/lib/python3/dist-packages"
                ),
            },
            colon_path_keys=("PATH", "PYTHONPATH"),
            scalar_path_keys=(),
            policy=self.policy,
        )
        self.assertTrue(report["complete"])
        self.assertEqual([], report["forbidden_hits"])

    def test_rejects_historical_root_symlink_and_empty_path_entry(self):
        with tempfile.TemporaryDirectory(
                dir="/media/lu/P450_PAPER/P450-PAPER/workspaces") as temp:
            temp_path = pathlib.Path(temp)
            link = temp_path / "history-link"
            link.symlink_to("/home/lu/navCarProject_ws")
            report = audit_environment_paths(
                {
                    "PYTHONPATH": f"{link}::/opt/ros/noetic/lib/python3/dist-packages",
                },
                colon_path_keys=("PYTHONPATH",),
                scalar_path_keys=(),
                policy=self.policy,
            )
        self.assertFalse(report["complete"])
        reasons = {item["reason"] for item in report["violations"]}
        self.assertIn("FORBIDDEN_ROOT", reasons)
        self.assertIn("EMPTY_PATH_ENTRY", reasons)
        self.assertTrue(any(
            hit["resolved"].startswith("/home/lu/navCarProject_ws")
            for hit in report["forbidden_hits"]
        ))

    def test_rejects_relative_and_unapproved_absolute_paths(self):
        report = audit_environment_paths(
            {
                "GAZEBO_MODEL_PATH": "relative/models:/var/tmp/models",
                "HOME": "/home/lu",
            },
            colon_path_keys=("GAZEBO_MODEL_PATH",),
            scalar_path_keys=("HOME",),
            policy=self.policy,
        )
        self.assertFalse(report["complete"])
        reasons = [item["reason"] for item in report["violations"]]
        self.assertIn("RELATIVE_PATH", reasons)
        self.assertIn("UNAPPROVED_ABSOLUTE_PATH", reasons)


class AtomicJsonTest(unittest.TestCase):
    def test_atomic_write_creates_canonical_durable_json(self):
        with tempfile.TemporaryDirectory() as temp:
            target = pathlib.Path(temp) / "nested" / "evidence.json"
            atomic_write_json(target, {"z": 2, "a": [1, 3]})
            self.assertEqual(
                {"a": [1, 3], "z": 2},
                json.loads(target.read_text(encoding="utf-8")),
            )
            self.assertEqual(
                '{\n  "a": [\n    1,\n    3\n  ],\n  "z": 2\n}\n',
                target.read_text(encoding="utf-8"),
            )
            self.assertEqual([], list(target.parent.glob(".*.tmp-*")))

    def test_atomic_write_refuses_to_overwrite_when_requested(self):
        with tempfile.TemporaryDirectory() as temp:
            target = pathlib.Path(temp) / "evidence.json"
            atomic_write_json(target, {"first": True})
            with self.assertRaises(FileExistsError):
                atomic_write_json(target, {"second": True}, overwrite=False)
            self.assertEqual(
                {"first": True},
                json.loads(target.read_text(encoding="utf-8")),
            )


if __name__ == "__main__":
    unittest.main()
