import pathlib
import tempfile
import unittest

from hermetic_runtime.elf_audit import audit_shared_library


FILE_OK = "libx.so: ELF 64-bit LSB shared object, x86-64, dynamically linked"
HEADER_OK = """ELF Header:
  Class:                             ELF64
  Type:                              DYN (Shared object file)
  Machine:                           Advanced Micro Devices X86-64
"""
DYNAMIC_OK = """Dynamic section at offset 0x1 contains 2 entries:
 0x0000000000000001 (NEEDED)             Shared library: [libc.so.6]
 0x000000000000001d (RUNPATH)            Library runpath: [/media/paper/lib]
"""
LDD_OK = """linux-vdso.so.1 (0x0000)
libc.so.6 => /lib/x86_64-linux-gnu/libc.so.6 (0x0000)
/lib64/ld-linux-x86-64.so.2 (0x0000)
"""


class FakeRunner:
    def __init__(self, file_output=FILE_OK, header=HEADER_OK,
                 dynamic=DYNAMIC_OK, ldd=LDD_OK):
        self.outputs = {
            "file": file_output,
            "readelf-h": header,
            "readelf-d": dynamic,
            "ldd": ldd,
        }

    def __call__(self, command):
        if command[0].endswith("file"):
            return self.outputs["file"]
        if command[0].endswith("readelf") and command[1] == "-h":
            return self.outputs["readelf-h"]
        if command[0].endswith("readelf") and command[1] == "-d":
            return self.outputs["readelf-d"]
        if command[0].endswith("ldd"):
            return self.outputs["ldd"]
        raise AssertionError(command)


class ElfAuditTest(unittest.TestCase):
    def _library(self, root):
        library = root / "lib/libx.so"
        library.parent.mkdir(parents=True)
        library.write_bytes(b"fixture")
        return library

    def test_allowed_system_and_paper_dependencies_pass(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            library = self._library(paper)
            dynamic = DYNAMIC_OK.replace("/media/paper", str(paper))
            ldd = LDD_OK + f"liblocal.so => {paper}/lib/liblocal.so (0x0)\n"
            report = audit_shared_library(
                library, paper, runner=FakeRunner(dynamic=dynamic, ldd=ldd))
            self.assertTrue(report["complete"], report)

    def test_not_found_dependency_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            library = self._library(paper)
            report = audit_shared_library(
                library, paper,
                runner=FakeRunner(ldd=LDD_OK + "libbad.so => not found\n"))
            self.assertFalse(report["complete"])
            self.assertEqual(["libbad.so"], report["not_found"])

    def test_forbidden_rpath_and_resolved_dependency_fail_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            library = self._library(paper)
            old = "/home/lu/navCarProject_ws/devel/lib"
            report = audit_shared_library(
                library, paper,
                forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),),
                runner=FakeRunner(
                    dynamic=DYNAMIC_OK.replace("/media/paper/lib", old),
                    ldd=LDD_OK + f"libold.so => {old}/libold.so (0x0)\n"))
            self.assertFalse(report["complete"])
            self.assertIn(old, report["forbidden_path_hits"])

    def test_non_elf_or_wrong_architecture_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            library = self._library(paper)
            report = audit_shared_library(
                library, paper,
                runner=FakeRunner(file_output="ASCII text"))
            self.assertFalse(report["complete"])
            self.assertIn("NOT_X86_64_ELF_SHARED_OBJECT", report["failures"])

    def test_dependency_outside_system_and_paper_roots_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            library = self._library(paper)
            report = audit_shared_library(
                library, paper,
                runner=FakeRunner(
                    dynamic=DYNAMIC_OK.replace("/media/paper", str(paper)),
                    ldd=LDD_OK +
                    "libalien.so => /srv/random/libalien.so (0x0)\n"))
            self.assertFalse(report["complete"])
            self.assertEqual(
                ["/srv/random/libalien.so"],
                report["dependency_paths_outside_allowed_roots"])


if __name__ == "__main__":
    unittest.main()
