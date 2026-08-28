import os
import pathlib
import signal
import subprocess
import tempfile
import time
import unittest


from hermetic_runtime.environment import RuntimeLayout
from hermetic_runtime.launcher import (
    prepare_runtime_state,
    sitecustomize_user_site,
)
from hermetic_runtime.runtime_entry import derive_runtime_requirements
from hermetic_runtime.runtime_entry import build_startup_probe
from tests.test_process_audit import (
    CLEAN_DEVEL,
    GATE,
    GZSERVER_PAYLOAD,
    GZSERVER_WRAPPER,
    GZSERVER_WRAPPER_EXECUTABLE,
    PAPER_ROOT,
    PX4,
    REPO,
    RUNTIME,
    TRIAL,
    WORLD,
    valid_snapshots,
)


TOOLS = PAPER_ROOT / "workspaces/runtime-tools"


class RuntimeStatePreparationTest(unittest.TestCase):
    def layout(self, runtime_root):
        return RuntimeLayout(
            paper_root=PAPER_ROOT, runtime_root=runtime_root,
            repo_root=REPO, clean_devel=CLEAN_DEVEL,
            px4_root=PX4.parents[3])

    def test_creates_new_ssd_state_and_installs_only_external_startup_hook(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "unique-runtime"
            layout = self.layout(runtime)
            prepared = prepare_runtime_state(layout, python_version="3.8")
            user_site = sitecustomize_user_site(
                runtime / "python-user", "3.8")
            hook = user_site / "usercustomize.py"
            self.assertTrue(hook.is_file())
            self.assertEqual(hook, prepared["startup_hook"])
            for relative in (
                    "home", "ros-home", "ros-log", "tmp", "gazebo/log",
                    "audit", "shader-cache/gl", "px4-log"):
                self.assertTrue((runtime / relative).is_dir(), relative)
            self.assertFalse((REPO / "usercustomize.py").exists())

    def test_existing_runtime_root_is_never_reused(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "already-used"
            runtime.mkdir()
            with self.assertRaises(FileExistsError):
                prepare_runtime_state(self.layout(runtime), python_version="3.8")

    def test_installed_startup_hook_is_inert_for_non_target_python(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "python-probe"
            layout = self.layout(runtime)
            prepare_runtime_state(layout, python_version="3.8")
            environment = {
                "PATH": "/usr/bin:/bin",
                "PYTHONUSERBASE": str(runtime / "python-user"),
                "P450_HERMETIC_RUNTIME_ROOT": str(runtime),
                "P450_HERMETIC_TOOLS_ROOT": str(TOOLS),
                "P450_INTERLOCK_TARGET": str(GATE),
                "P450_INTERLOCK_SENTINEL": str(
                    runtime / "audit/interlock-stopped.json"),
            }
            result = subprocess.run(
                ("/usr/bin/python3", "-c",
                 "import usercustomize; print(usercustomize.__file__)"),
                env=environment, text=True, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, timeout=5, check=False)
            self.assertEqual(0, result.returncode, result.stderr)
            self.assertEqual(
                str(sitecustomize_user_site(
                    runtime / "python-user", "3.8") / "usercustomize.py"),
                result.stdout.strip(),
            )
            self.assertFalse(
                (runtime / "audit/interlock-stopped.json").exists())

    def test_logical_gate_from_non_clean_path_stops_then_exits_78(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "impostor-probe"
            layout = self.layout(runtime)
            prepare_runtime_state(layout, python_version="3.8")
            impostor = runtime / GATE.name
            impostor.write_text("print('MUST_NOT_RUN')\n", encoding="utf-8")
            environment = {
                "PATH": "/usr/bin:/bin",
                "PYTHONUSERBASE": str(runtime / "python-user"),
                "P450_HERMETIC_RUNTIME_ROOT": str(runtime),
                "P450_HERMETIC_TOOLS_ROOT": str(TOOLS),
                "P450_INTERLOCK_TARGET": str(GATE),
            }
            process = subprocess.Popen(
                ("/usr/bin/python3", str(impostor),
                 "__name:=m2_shared_world_preflight_gate"),
                env=environment, text=True, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE)
            stopped = False
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and process.poll() is None:
                    stat = pathlib.Path(f"/proc/{process.pid}/stat")
                    if stat.is_file():
                        fields = stat.read_text(encoding="utf-8").split()
                        if len(fields) > 2 and fields[2] in ("T", "t"):
                            stopped = True
                            break
                    time.sleep(0.01)
                if stopped:
                    os.kill(process.pid, signal.SIGCONT)
                stdout, stderr = process.communicate(timeout=2.0)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2.0)
            self.assertTrue(stopped, "logical gate impostor was not stopped")
            self.assertEqual(78, process.returncode, stderr)
            self.assertNotIn("MUST_NOT_RUN", stdout)

    def test_exact_hook_helper_restores_sys_path_byte_for_byte(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "path-probe"
            layout = self.layout(runtime)
            prepare_runtime_state(layout, python_version="3.8")
            user_site = sitecustomize_user_site(
                runtime / "python-user", "3.8")
            script = (
                "import json,sys,usercustomize\n"
                "before=list(sys.path)\n"
                "seen=[]\n"
                "usercustomize._run_exact(lambda: seen.append(sys.path[0]))\n"
                "print(json.dumps({'restored':sys.path==before,'seen':seen}))\n"
            )
            environment = {
                "PATH": "/usr/bin:/bin",
                "PYTHONUSERBASE": str(runtime / "python-user"),
                "P450_HERMETIC_RUNTIME_ROOT": str(runtime),
                "P450_HERMETIC_TOOLS_ROOT": str(TOOLS),
                "P450_INTERLOCK_TARGET": str(GATE),
            }
            result = subprocess.run(
                ("/usr/bin/python3", "-c", script), env=environment,
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                timeout=5.0, check=False)
            self.assertEqual(0, result.returncode, result.stderr)
            payload = __import__("json").loads(result.stdout)
            self.assertTrue(payload["restored"])
            self.assertEqual([str(TOOLS)], payload["seen"])


class RuntimeRequirementsDerivationTest(unittest.TestCase):
    def test_derives_private_master_and_exact_clean_artifacts_from_snapshot(self):
        environment = {
            "P450_HERMETIC_RUNTIME_ROOT": str(RUNTIME),
            "P450_HERMETIC_REPO_ROOT": str(REPO),
            "P450_HERMETIC_CLEAN_DEVEL": str(CLEAN_DEVEL),
            "P450_PX4_ROOT": str(PX4.parents[3]),
            "P450_INTERLOCK_TARGET": str(GATE),
        }
        result = derive_runtime_requirements(
            TRIAL, valid_snapshots(), environment)
        self.assertEqual("http://127.0.0.1:32101", result.ros_master_uri)
        self.assertEqual("http://127.0.0.1:32102", result.gazebo_master_uri)
        self.assertEqual(PX4, result.px4_executable)
        self.assertEqual(WORLD, result.stable_world)
        self.assertEqual(GATE, result.gate_target)
        self.assertEqual(GZSERVER_WRAPPER, result.gzserver_wrapper)
        self.assertEqual(
            GZSERVER_WRAPPER_EXECUTABLE,
            result.gzserver_wrapper_executable)
        self.assertEqual(GZSERVER_PAYLOAD, result.gzserver_payload)

    def test_conflicting_master_uris_in_adapter_lineage_fail_closed(self):
        snapshots = valid_snapshots()
        snapshots[1] = dict(snapshots[1])
        snapshots[1]["environment"] = dict(snapshots[1]["environment"])
        snapshots[1]["environment"]["ROS_MASTER_URI"] = (
            "http://127.0.0.1:11311")
        with self.assertRaisesRegex(RuntimeError, "ROS_MASTER_URI"):
            derive_runtime_requirements(
                TRIAL, snapshots, {
                    "P450_HERMETIC_RUNTIME_ROOT": str(RUNTIME),
                    "P450_HERMETIC_REPO_ROOT": str(REPO),
                    "P450_HERMETIC_CLEAN_DEVEL": str(CLEAN_DEVEL),
                    "P450_PX4_ROOT": str(PX4.parents[3]),
                    "P450_INTERLOCK_TARGET": str(GATE),
                })

    def test_startup_probe_requires_loaded_hook_and_first_find_node_exact(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as parent:
            runtime = pathlib.Path(parent) / "probe"
            layout = RuntimeLayout(
                paper_root=PAPER_ROOT, runtime_root=runtime,
                repo_root=REPO, clean_devel=CLEAN_DEVEL,
                px4_root=PX4.parents[3])
            prepared = prepare_runtime_state(layout, python_version="3.8")
            environment = {
                "PYTHONUSERBASE": str(runtime / "python-user"),
                "P450_INTERLOCK_TARGET": str(GATE),
            }
            report = build_startup_probe(
                environment,
                usercustomize_path=prepared["startup_hook"],
                find_node=lambda package, node: [str(GATE)],
                python_version="3.8")
            self.assertTrue(report["complete"])
            bad = build_startup_probe(
                environment,
                usercustomize_path=pathlib.Path(
                    "/usr/lib/python3.8/usercustomize.py"),
                find_node=lambda package, node: [
                    "/home/lu/navCarProject_ws/devel/lib/" + node,
                    str(GATE),
                ],
                python_version="3.8")
            self.assertFalse(bad["complete"])
            self.assertFalse(bad["checks"]["find_node_first_exact"])



if __name__ == "__main__":
    unittest.main()
