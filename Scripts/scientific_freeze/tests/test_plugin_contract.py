import pathlib
import tempfile
import unittest


from hermetic_runtime.plugin_contract import (
    FrozenRuntimeInputs,
    LibrarySpec,
    PluginContractError,
    audit_frozen_runtime_plugins,
    build_plugin_contract,
    extract_active_plugin_consumers,
    extract_gzserver_plugin_consumers,
    extract_jinja_plugin_consumers,
    extract_model_plugin_closure,
)


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
CANDIDATE_ROOT = PAPER_ROOT / "source/P450-SIM"
CLEAN_ROOT = PAPER_ROOT / "workspaces/clean-6809c15"
PX4_ROOT = PAPER_ROOT / "workspaces/dependencies/px4"
EXPECTED_CANDIDATE_HEAD = "6809c15e3919d1aa3acb6518ad61c49e4150435f"


class ActivePluginExtractionTest(unittest.TestCase):
    def test_commented_and_unselected_jinja_plugins_are_excluded(self):
        template = """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='fixture'>
    <!-- <plugin name='commented' filename='libcommented.so'/> -->
    {% if selected %}
    <plugin name='selected' filename='libselected.so'/>
    {% else %}
    <plugin name='unselected' filename='libunselected.so'/>
    {% endif %}
  </model>
</sdf>
"""
        consumers = extract_jinja_plugin_consumers(
            template,
            context={"selected": True},
            source_path=pathlib.Path("fixture.sdf.jinja"),
            model="fixture_0",
        )
        self.assertEqual(["libselected.so"], [
            item["library"] for item in consumers
        ])
        self.assertEqual(6, consumers[0]["line"])
        self.assertEqual("fixture_0", consumers[0]["model"])

    def test_active_model_includes_are_followed(self):
        with tempfile.TemporaryDirectory() as temp:
            root = pathlib.Path(temp)
            models = root / "models"
            child = models / "child"
            child.mkdir(parents=True)
            parent = root / "parent.sdf"
            parent.write_text(
                """<sdf version='1.6'><model name='parent'>
<include><uri>model://child</uri><name>selected_child</name></include>
</model></sdf>\n""",
                encoding="utf-8",
            )
            (child / "model.config").write_text(
                """<!-- model metadata -->
<?xml version='1.0'?>
<model><name>child</name><version>1</version>
<sdf version='1.6'>child.sdf</sdf></model>\n""",
                encoding="utf-8",
            )
            child_sdf = child / "child.sdf"
            child_sdf.write_text(
                """<sdf version='1.6'><model name='child'>
<plugin name='included' filename='libincluded.so'/>
</model></sdf>\n""",
                encoding="utf-8",
            )

            closure = extract_model_plugin_closure(
                parent, model_roots=(models,), root_model="parent_0")

        self.assertEqual(["libincluded.so"], [
            item["library"] for item in closure["consumers"]
        ])
        self.assertEqual(str(child_sdf),
                         closure["consumers"][0]["path"])
        self.assertEqual("selected_child", closure["consumers"][0]["model"])
        self.assertEqual("model://child", closure["includes"][0]["uri"])
        self.assertEqual(str(child_sdf),
                         closure["includes"][0]["resolved_path"])

    def test_installed_gzserver_ext_variable_plugins_are_extracted(self):
        with tempfile.TemporaryDirectory() as temp:
            wrapper = pathlib.Path(temp) / "gzserver"
            wrapper.write_text(
                "EXT=so\n"
                "final=\"$final -s `catkin_find --first-only "
                "libgazebo_ros_paths_plugin.$EXT`\"\n"
                "final=\"$final -s `catkin_find --first-only "
                "libgazebo_ros_api_plugin.$EXT`\"\n",
                encoding="utf-8",
            )

            consumers = extract_gzserver_plugin_consumers(wrapper)

        self.assertEqual([
            "libgazebo_ros_paths_plugin.so",
            "libgazebo_ros_api_plugin.so",
        ], [item["library"] for item in consumers])
        self.assertEqual(1, len({item["logical_group"] for item in consumers}))


class PluginContractClassificationTest(unittest.TestCase):
    @staticmethod
    def _spec(root, library, runtime_class):
        return LibrarySpec(
            library=library,
            source_package="fixture_package",
            build_target="fixture_target",
            expected_output=root / library,
            search_roots=(root,),
            runtime_class=runtime_class,
            reason="fixture classification",
        )

    def test_duplicate_consumers_collapse_to_one_library_but_are_preserved(self):
        xml = """<sdf version='1.6'><model name='quad'>
<plugin name='motor_0' filename='libmotor.so'/>
<plugin name='motor_1' filename='libmotor.so'/>
</model></sdf>"""
        consumers = extract_active_plugin_consumers(
            xml, source_path=pathlib.Path("quad.sdf"), model="quad_0")
        with tempfile.TemporaryDirectory() as temp:
            root = pathlib.Path(temp)
            report = build_plugin_contract(
                consumers,
                {"libmotor.so": self._spec(root, "libmotor.so", "OPTIONAL")},
            )

        self.assertEqual(1, report["unique_library_count"])
        self.assertEqual(2, report["active_plugin_occurrence_count"])
        self.assertEqual(1, report["logical_consumer_group_count"])
        self.assertEqual(2, len(report["libraries"][0]["consumers"]))
        self.assertEqual(
            ["motor_0", "motor_1"],
            [item["plugin_name"]
             for item in report["libraries"][0]["consumers"]],
        )

    def test_only_required_missing_libraries_block(self):
        xml = """<sdf version='1.6'><model name='fixture'>
<plugin name='required' filename='librequired.so'/>
<plugin name='optional' filename='liboptional.so'/>
<plugin name='unused' filename='libunused.so'/>
</model></sdf>"""
        consumers = extract_active_plugin_consumers(
            xml, source_path=pathlib.Path("fixture.sdf"), model="fixture")
        with tempfile.TemporaryDirectory() as temp:
            root = pathlib.Path(temp)
            specs = {
                name: self._spec(root, name, runtime_class)
                for name, runtime_class in (
                    ("librequired.so", "REQUIRED"),
                    ("liboptional.so", "OPTIONAL"),
                    ("libunused.so", "UNUSED"),
                )
            }
            report = build_plugin_contract(consumers, specs)

        self.assertFalse(report["runtime_ready"])
        self.assertTrue(report["blocking"])
        self.assertEqual(1, report["required_missing_count"])
        self.assertEqual(
            ["librequired.so"], report["blocking_missing_libraries"])
        by_name = {item["library"]: item for item in report["libraries"]}
        self.assertTrue(by_name["librequired.so"]["blocking"])
        self.assertFalse(by_name["liboptional.so"]["blocking"])
        self.assertFalse(by_name["libunused.so"]["blocking"])

    def test_every_active_consumer_must_be_classified(self):
        consumers = extract_active_plugin_consumers(
            """<sdf version='1.6'><model name='fixture'>
<plugin name='unknown' filename='libunknown.so'/>
</model></sdf>""",
            source_path=pathlib.Path("fixture.sdf"),
            model="fixture",
        )
        with self.assertRaisesRegex(
                PluginContractError, "UNCLASSIFIED_ACTIVE_PLUGIN"):
            build_plugin_contract(consumers, {})


class FrozenRuntimePluginContractTest(unittest.TestCase):
    def test_exact_frozen_closure_has_expected_postbuild_contract(self):
        inputs = FrozenRuntimeInputs(
            candidate_root=CANDIDATE_ROOT,
            clean_devel=CLEAN_ROOT / "devel",
            ground_overlay=(
                CLEAN_ROOT / "build/system_baseline_ground_noetic_overlay"),
            px4_root=PX4_ROOT,
            expected_candidate_head=EXPECTED_CANDIDATE_HEAD,
        )

        report = audit_frozen_runtime_plugins(inputs)

        self.assertEqual(EXPECTED_CANDIDATE_HEAD,
                         report["candidate"]["head"])
        self.assertTrue(report["candidate"]["clean"])
        self.assertEqual("clear_nominal_side_up", report["scenario_id"])
        self.assertEqual(22, report["unique_library_count"])
        self.assertEqual(25, report["active_plugin_occurrence_count"])
        self.assertEqual(21, report["logical_consumer_group_count"])
        self.assertEqual(25, report["classified_active_consumer_count"])
        self.assertEqual([], report["unclassified_active_consumers"])
        self.assertEqual(0, report["required_missing_count"])
        self.assertEqual([], report["blocking_missing_libraries"])
        self.assertTrue(report["runtime_ready"])

        libraries = {item["library"]: item for item in report["libraries"]}
        self.assertEqual(4, len(
            libraries["libgazebo_motor_model.so"]["consumers"]))
        self.assertTrue(libraries["libgazebo_gps_plugin.so"][
            "consumers"][0]["path"].endswith("/models/gps/gps.sdf"))
        self.assertEqual(1, len(
            libraries["libgazebo_ros_imu_sensor.so"]["consumers"]))
        self.assertNotIn("libbunker_planar_drive_plugin.so", libraries)
        self.assertTrue(all(
            item["runtime_class"] == "REQUIRED"
            for item in report["libraries"]
        ))
        self.assertTrue(all(
            item["source_package"] and item["build_target"] and
            item["expected_output"] and item["reason"]
            for item in report["libraries"]
        ))


if __name__ == "__main__":
    unittest.main()
