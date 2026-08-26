#!/usr/bin/env python3

import pathlib
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from dataclasses import replace

import yaml

from aerial_ground_bridge.ground_overlay import (
    add_revolute_joint_damping,
    decode_legacy_bytes_output,
    GroundOverlayError,
    hash_selected_sources,
    installed_debian_version,
    load_overlay_config,
    replace_mobile_plugin_filename,
    verify_ground_repository,
)


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
GROUND = pathlib.Path("/home/lu/navCarProject_ws/bunker_aubo_ws")


class GroundOverlayTest(unittest.TestCase):
    def test_noetic_adapter_decodes_python3_repr_from_frozen_sanitizer(self):
        raw_xml = b"<robot name='bunker_aubo'><link name='base_link'/></robot>"
        legacy = repr(raw_xml).encode("utf-8") + b"\n"
        self.assertEqual(raw_xml, decode_legacy_bytes_output(legacy))
        self.assertEqual(raw_xml, decode_legacy_bytes_output(raw_xml))

    def test_noetic_adapter_can_select_unique_m2_mobile_plugin(self):
        raw_xml = (
            b'<robot><gazebo><plugin name="bunker_planar_drive" '
            b'filename="libbunker_planar_drive_plugin.so"/></gazebo></robot>')
        adapted = replace_mobile_plugin_filename(
            raw_xml, "libm2_bunker_mobile_manipulation_plugin.so")
        self.assertIn(
            b'filename="libm2_bunker_mobile_manipulation_plugin.so"',
            adapted)
        self.assertNotIn(b'filename="libbunker_planar_drive_plugin.so"', adapted)
        with self.assertRaisesRegex(GroundOverlayError, "exactly one"):
            replace_mobile_plugin_filename(b"<robot/>", "libm2.so")

    def test_noetic_adapter_adds_only_missing_ag95_joint_damping(self):
        raw_xml = (
            b'<robot><transmission><joint name="left_outer_knuckle_joint"/>'
            b'</transmission><joint name="left_outer_knuckle_joint" type="revolute">'
            b'<limit lower="0" upper="0.93" effort="50" velocity="2"/>'
            b'</joint><joint name="right_outer_knuckle_joint" type="revolute">'
            b'<limit lower="-0.01" upper="0.94" effort="50" velocity="2"/>'
            b'</joint></robot>')
        adapted = add_revolute_joint_damping(
            raw_xml,
            ["left_outer_knuckle_joint", "right_outer_knuckle_joint"],
            0.05)
        document = ET.fromstring(adapted)
        for name in ("left_outer_knuckle_joint", "right_outer_knuckle_joint"):
            joint = document.find("./joint[@name='{}']".format(name))
            self.assertEqual("0.05", joint.find("dynamics").get("damping"))
        self.assertEqual(
            "0", document.find(
                "./joint[@name='left_outer_knuckle_joint']/limit").get("lower"))
        with self.assertRaisesRegex(GroundOverlayError, "missing joint"):
            add_revolute_joint_damping(raw_xml, ["missing"], 0.05)
        with self.assertRaisesRegex(GroundOverlayError, "damping"):
            add_revolute_joint_damping(raw_xml, ["left_outer_knuckle_joint"], 0.0)

    def test_gazebo_version_is_read_from_package_metadata(self):
        try:
            version = installed_debian_version("gazebo11")
        except GroundOverlayError:
            self.skipTest("gazebo11 package metadata is unavailable")
        self.assertTrue(version.startswith("11."), version)

    def test_builder_selects_overlay_as_catkin_base_directory(self):
        source = (PACKAGE / "scripts" / "prepare_ground_noetic_overlay.py").read_text()
        self.assertIn("catkin_make -C '{}'", source)
        self.assertNotIn("catkin_make --workspace", source)

    def test_builder_isolates_catkin_from_conda_toolchain(self):
        source = (PACKAGE / "scripts" / "prepare_ground_noetic_overlay.py").read_text()
        self.assertIn("/usr/bin/python3", source)
        self.assertIn("--noprofile", source)
        self.assertIn("CONDA_PREFIX", source)
        self.assertIn("SYSTEM_PATH", source)

    def test_builder_installs_audited_mobile_manipulation_plugin_replacement(self):
        source = (PACKAGE / "scripts" / "prepare_ground_noetic_overlay.py").read_text()
        for token in (
                "--bunker-mobile-manipulation-plugin",
                "_install_compatibility_copy",
                '"compatibility_replacement"',
                '"replacement_sha256"',
                "libm2_bunker_mobile_manipulation_plugin.so",
                '"runtime_binary_sha256"'):
            self.assertIn(token, source)

        plugin = (PACKAGE / "compat" / "noetic" /
                  "bunker_planar_drive_plugin.cpp").read_text()
        self.assertIn("GetChildJointsLinks", plugin)
        self.assertIn('model_->GetLink("shoulder_link")', plugin)
        self.assertIn('model_->GetLink(base_frame_)', plugin)
        self.assertIn("const bool manipulator =", plugin)
        self.assertIn("link->SetKinematic(true)", plugin)
        self.assertIn("link->SetGravityMode(false)", plugin)
        self.assertIn('/m2/mobile_manipulation/command', plugin)
        self.assertIn('ENABLE_GRAVITY', plugin)
        self.assertIn('CreateJoint(', plugin)
        self.assertIn('"m2_world_anchor", "fixed"', plugin)
        self.assertIn('physics::LinkPtr(), base_link_', plugin)
        self.assertIn("base_link_->SetKinematic(false)", plugin)
        self.assertIn("ReleaseAnchoredManipulator", plugin)
        self.assertIn("link->SetKinematic(false)", plugin)
        self.assertIn("if (!manipulator_released_ || moving)", plugin)

    def test_configuration_selects_only_minimum_frozen_runtime_set(self):
        config = load_overlay_config(PACKAGE / "config" / "ground_overlay.yaml")
        self.assertEqual(
            "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
            config.expected_commit,
        )
        names = {item.name for item in config.packages}
        self.assertEqual(
            {
                "aubo_description",
                "bunker_description",
                "dh_ag95_description",
                "roboticsgroup_gazebo_plugins",
                "bunker_aubo_description",
                "bunker_aubo_gazebo",
                "bunker_navigation",
            },
            names,
        )
        forbidden = ("brick", "ground_pick", "moveit")
        for item in config.packages:
            self.assertFalse(any(token in item.name.lower() for token in forbidden))
            self.assertFalse(pathlib.Path(item.relative_path).is_absolute())

    def test_authoritative_ground_repository_matches_and_hash_is_deterministic(self):
        config = replace(
            load_overlay_config(PACKAGE / "config" / "ground_overlay.yaml"),
            ground_root=str(GROUND.resolve()),
        )
        provenance = verify_ground_repository(GROUND, config)
        self.assertEqual(config.expected_commit, provenance.commit)
        self.assertTrue(provenance.clean)
        first = hash_selected_sources(GROUND, config.packages)
        second = hash_selected_sources(GROUND, config.packages)
        self.assertEqual(first, second)
        self.assertEqual(64, len(first))

    def test_wrong_commit_and_dirty_repository_fail_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            subprocess.run(["git", "-C", str(root), "config", "user.name", "test"], check=True)
            subprocess.run(["git", "-C", str(root), "config", "user.email", "test@example.com"], check=True)
            (root / "README").write_text("frozen\n", encoding="utf-8")
            subprocess.run(["git", "-C", str(root), "add", "README"], check=True)
            subprocess.run(["git", "-C", str(root), "commit", "-q", "-m", "init"], check=True)
            document = yaml.safe_load((PACKAGE / "config" / "ground_overlay.yaml").read_text())
            document["ground_root"] = str(root)
            document["expected_commit"] = "0" * 40
            local_path = root / "overlay.yaml"
            local_path.write_text(yaml.safe_dump(document), encoding="utf-8")
            config = load_overlay_config(local_path)
            with self.assertRaisesRegex(GroundOverlayError, "commit"):
                verify_ground_repository(root, config)

            actual = subprocess.check_output(
                ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
            ).strip()
            document["expected_commit"] = actual
            local_path.write_text(yaml.safe_dump(document), encoding="utf-8")
            local_config = load_overlay_config(local_path)
            (root / "README").write_text("dirty\n", encoding="utf-8")
            with self.assertRaisesRegex(GroundOverlayError, "clean"):
                verify_ground_repository(root, local_config)

    def test_missing_or_escaping_package_path_is_rejected(self):
        document = {
            "ground_root": str(GROUND),
            "expected_commit": "0" * 40,
            "packages": [{"name": "bad", "path": "../outside"}],
        }
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as stream:
            yaml.safe_dump(document, stream)
            stream.flush()
            with self.assertRaises(GroundOverlayError):
                load_overlay_config(stream.name)

    def test_relative_ground_root_is_resolved_from_config_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            config_dir = root / "repository" / "Modules" / "bridge" / "config"
            config_dir.mkdir(parents=True)
            document = {
                "ground_root": "../../../../.external/ground-authority",
                "expected_commit": "0" * 40,
                "packages": [{"name": "example", "path": "src/example"}],
            }
            config_path = config_dir / "overlay.yaml"
            config_path.write_text(yaml.safe_dump(document), encoding="utf-8")
            config = load_overlay_config(config_path)
            self.assertEqual(
                str((root / ".external" / "ground-authority").resolve()),
                config.ground_root,
            )

    def test_locked_non_git_snapshot_is_verified_by_selected_source_hash(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            package = root / "src" / "example"
            package.mkdir(parents=True)
            (package / "package.xml").write_text(
                "<package><name>example</name></package>", encoding="utf-8")
            (package / "payload.txt").write_text("frozen\n", encoding="utf-8")
            packages = (type("Package", (), {
                "name": "example", "relative_path": "src/example"})(),)
            digest = hash_selected_sources(root, packages)
            config = type("Config", (), {
                "ground_root": str(root),
                "expected_commit": "1" * 40,
                "expected_source_sha256": digest,
                "packages": packages,
            })()
            provenance = verify_ground_repository(root, config)
            self.assertEqual(digest, provenance.source_sha256)
            (package / "payload.txt").write_text("changed\n", encoding="utf-8")
            with self.assertRaisesRegex(GroundOverlayError, "hash mismatch"):
                verify_ground_repository(root, config)


if __name__ == "__main__":
    unittest.main()
