import pathlib
import subprocess
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class HermeticCliContractTest(unittest.TestCase):
    def test_launcher_and_inner_shell_are_present_and_syntax_valid(self):
        launcher = ROOT / "bin/hermetic_launch.py"
        inner = ROOT / "bin/hermetic_inner.bash"
        entry = ROOT / "bin/run_hermetic_benchmark.py"
        for path in (launcher, inner, entry):
            self.assertTrue(path.is_file(), path)
        self.assertEqual(0, subprocess.run(
            ("/bin/bash", "-n", str(inner)), check=False).returncode)
        text = inner.read_text(encoding="utf-8")
        self.assertIn("source /opt/ros/noetic/setup.bash", text)
        self.assertIn('source "${P450_HERMETIC_CLEAN_DEVEL}/setup.bash"', text)
        self.assertIn("set +u", text)
        self.assertIn("set -u", text)
        self.assertLess(text.index("set +u"),
                        text.index("source /opt/ros/noetic/setup.bash"))
        self.assertLess(
            text.index('source "${P450_HERMETIC_CLEAN_DEVEL}/setup.bash"'),
            text.rindex("set -u"))
        self.assertIn("--noprofile", launcher.read_text(encoding="utf-8"))
        self.assertIn("os.execve", launcher.read_text(encoding="utf-8"))
        self.assertIn("os.chdir(layout.repo_root)",
                      launcher.read_text(encoding="utf-8"))
        self.assertIn("runtime_entry.main", entry.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
