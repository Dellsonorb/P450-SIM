"""Derive the exact, active Gazebo runtime-plugin contract without launching it."""

from __future__ import annotations

import os
import pathlib
import re
import struct
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, Iterable, Mapping, Optional, Sequence, Tuple

import jinja2


RUNTIME_CLASSES = ("REQUIRED", "OPTIONAL", "UNUSED")
EXACT_SCENARIO_ID = "clear_nominal_side_up"
_PLUGIN_TAG = re.compile(r"<\s*plugin\b[^<>]*>", re.IGNORECASE | re.DOTALL)
_XML_COMMENT = re.compile(r"<!--.*?-->", re.DOTALL)
_XML_DECLARATION = re.compile(r"<\?xml\s+[^?]*\?>", re.IGNORECASE)
_SERVER_PLUGIN = re.compile(
    r"catkin_find\s+--first-only\s+"
    r"(lib[A-Za-z0-9_+.-]+(?:\.so|\.\$EXT))(?=[\s`'\"])")
_ELF_MACHINES = {
    3: "x86",
    40: "ARM",
    62: "x86-64",
    183: "AArch64",
    243: "RISC-V",
}


class PluginContractError(RuntimeError):
    """Raised when the selected closure cannot be classified exactly."""


def _resolved(path: pathlib.Path) -> pathlib.Path:
    return pathlib.Path(os.path.realpath(str(path)))


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _without_xml_comments(text: str) -> str:
    """Blank XML comments while retaining byte positions and line numbers."""
    return _XML_COMMENT.sub(
        lambda match: "".join(
            "\n" if character == "\n" else " " for character in match.group(0)),
        text,
    )


def _parseable_active_xml(text: str) -> str:
    """Remove inactive comments and an XML declaration without moving lines."""
    active_text = _without_xml_comments(text)
    return _XML_DECLARATION.sub(
        lambda match: "".join(
            "\n" if character == "\n" else " " for character in match.group(0)),
        active_text,
        count=1,
    )


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _logical_group(path: str, model: str, library: str) -> str:
    return "xml:{}:{}:{}".format(path, model, library)


@dataclass(frozen=True)
class LibrarySpec:
    library: str
    source_package: str
    build_target: str
    expected_output: pathlib.Path
    search_roots: Sequence[pathlib.Path]
    runtime_class: str
    reason: str
    source_path: Optional[pathlib.Path] = None
    component_target: Optional[str] = None

    def __post_init__(self) -> None:
        if (not self.library or pathlib.PurePath(self.library).name != self.library
                or not self.library.endswith(".so")):
            raise ValueError("library must be one .so basename")
        if self.runtime_class not in RUNTIME_CLASSES:
            raise ValueError("unknown runtime class: " + self.runtime_class)
        if not self.source_package or not self.build_target or not self.reason:
            raise ValueError("source package, build target and reason are required")
        object.__setattr__(self, "expected_output",
                           pathlib.Path(self.expected_output))
        object.__setattr__(self, "search_roots", tuple(
            pathlib.Path(root) for root in self.search_roots))
        if self.source_path is not None:
            object.__setattr__(self, "source_path", pathlib.Path(self.source_path))


@dataclass(frozen=True)
class FrozenRuntimeInputs:
    candidate_root: pathlib.Path
    clean_devel: pathlib.Path
    ground_overlay: pathlib.Path
    px4_root: pathlib.Path
    expected_candidate_head: str
    ros_root: pathlib.Path = pathlib.Path("/opt/ros/noetic")
    gazebo_system_plugin_root: pathlib.Path = pathlib.Path(
        "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins")
    scenario_id: str = EXACT_SCENARIO_ID
    stable_world: Optional[pathlib.Path] = None

    def __post_init__(self) -> None:
        for field_name in (
                "candidate_root", "clean_devel", "ground_overlay", "px4_root",
                "ros_root", "gazebo_system_plugin_root"):
            object.__setattr__(
                self, field_name, _resolved(pathlib.Path(getattr(self, field_name))))
        if self.stable_world is None:
            stable = self.candidate_root / (
                "Modules/system_baseline_freeze/docs/results/"
                "final-simulation-readiness-87ea5ad6/clear/world-stable.sdf")
        else:
            stable = pathlib.Path(self.stable_world)
        object.__setattr__(self, "stable_world", _resolved(stable))
        if self.scenario_id != EXACT_SCENARIO_ID:
            raise ValueError("only the exact frozen clear_nominal_side_up closure is valid")

    @property
    def clean_lib(self) -> pathlib.Path:
        return self.clean_devel / "lib"

    @property
    def ground_lib(self) -> pathlib.Path:
        return self.ground_overlay / "devel/lib"

    @property
    def px4_build_lib(self) -> pathlib.Path:
        return self.px4_root / "build/amovlab_sitl_default/build_gazebo"

    @property
    def ros_lib(self) -> pathlib.Path:
        return self.ros_root / "lib"

    @property
    def dependency_roots(self) -> Tuple[pathlib.Path, ...]:
        return (
            self.gazebo_system_plugin_root,
            self.ros_lib,
            self.clean_lib,
            self.ground_lib,
            self.px4_build_lib,
        )


def _plugin_models(root: ET.Element, default_model: Optional[str]):
    models = []

    def visit(element: ET.Element, context: Optional[str]) -> None:
        tag = _local_name(element.tag)
        if tag in ("model", "robot", "world"):
            context = context or element.attrib.get("name")
        if tag == "plugin":
            models.append(context or "UNSCOPED")
        for child in element:
            visit(child, context)

    visit(root, default_model)
    return models


def extract_active_plugin_consumers(
        xml_text: str, *, source_path: pathlib.Path,
        model: Optional[str] = None, source_kind: str = "XML"):
    """Return active plugin tags; XML comments have no consumer semantics."""
    path = str(pathlib.Path(source_path))
    active_text = _parseable_active_xml(xml_text)
    try:
        root = ET.fromstring(active_text)
    except ET.ParseError as error:
        raise PluginContractError(
            "ACTIVE_XML_PARSE_FAILED:{}:{}".format(path, error)) from error
    elements = [item for item in root.iter()
                if _local_name(item.tag) == "plugin"]
    matches = list(_PLUGIN_TAG.finditer(active_text))
    if len(elements) != len(matches):
        raise PluginContractError(
            "PLUGIN_SOURCE_LOCATION_MISMATCH:{}:{}:{}".format(
                path, len(elements), len(matches)))
    contexts = _plugin_models(root, model)
    consumers = []
    for element, match, context in zip(elements, matches, contexts):
        library = str(element.attrib.get("filename", "")).strip()
        if (not library or pathlib.PurePath(library).name != library or
                not library.endswith(".so")):
            raise PluginContractError(
                "INVALID_ACTIVE_PLUGIN_FILENAME:{}:{}".format(path, library))
        line = active_text.count("\n", 0, match.start()) + 1
        plugin_name = str(element.attrib.get("name", ""))
        consumers.append({
            "library": library,
            "path": path,
            "line": line,
            "model": context,
            "plugin_name": plugin_name,
            "source_kind": source_kind,
            "consumer_type": "XML_PLUGIN",
            "logical_group": _logical_group(path, context, library),
            "occurrence": "{}:{}:{}".format(path, line, plugin_name),
        })
    return consumers


def extract_jinja_plugin_consumers(
        template_text: str, *, context: Mapping[str, object],
        source_path: pathlib.Path, model: Optional[str] = None):
    environment = jinja2.Environment(
        undefined=jinja2.StrictUndefined, keep_trailing_newline=True)
    rendered = environment.from_string(template_text).render(dict(context))
    return extract_active_plugin_consumers(
        rendered, source_path=source_path, model=model,
        source_kind="JINJA_RENDERED_XML")


def _model_file(model_directory: pathlib.Path) -> pathlib.Path:
    config_path = model_directory / "model.config"
    if not config_path.is_file():
        raise PluginContractError("MODEL_CONFIG_MISSING:" + str(config_path))
    try:
        config = ET.fromstring(_parseable_active_xml(
            config_path.read_text(encoding="utf-8")))
    except (OSError, UnicodeDecodeError, ET.ParseError) as error:
        raise PluginContractError(
            "MODEL_CONFIG_INVALID:{}:{}".format(config_path, error)) from error
    choices = [item for item in config.iter()
               if _local_name(item.tag) == "sdf" and (item.text or "").strip()]
    if not choices:
        raise PluginContractError("MODEL_SDF_UNDECLARED:" + str(config_path))
    target = _resolved(model_directory / choices[0].text.strip())
    if not _within(target, _resolved(model_directory)) or not target.is_file():
        raise PluginContractError("MODEL_SDF_INVALID:" + str(target))
    return target


def _resolve_model_uri(uri: str, roots: Sequence[pathlib.Path]) -> pathlib.Path:
    if not uri.startswith("model://"):
        raise PluginContractError("UNSUPPORTED_MODEL_URI:" + uri)
    relative = uri[len("model://"):].strip("/")
    if not relative or "/" in relative or relative in (".", ".."):
        raise PluginContractError("INVALID_MODEL_URI:" + uri)
    matches = []
    for root in roots:
        directory = _resolved(pathlib.Path(root) / relative)
        resolved_root = _resolved(pathlib.Path(root))
        if _within(directory, resolved_root) and directory.is_dir():
            matches.append(_model_file(directory))
    unique = list(dict.fromkeys(matches))
    if len(unique) != 1:
        raise PluginContractError(
            "MODEL_URI_RESOLUTION_COUNT:{}:{}".format(uri, len(unique)))
    return unique[0]


def extract_model_plugin_closure(
        root_path: pathlib.Path, *, model_roots: Sequence[pathlib.Path],
        root_model: Optional[str] = None, root_text: Optional[str] = None,
        root_source_kind: str = "SDF"):
    """Extract a selected model and recursively follow active model:// includes."""
    root_path = pathlib.Path(root_path)
    roots = tuple(pathlib.Path(path) for path in model_roots)
    consumers = []
    includes = []
    files = []

    def visit(path: pathlib.Path, model: Optional[str], text: Optional[str],
              source_kind: str, stack: Tuple[pathlib.Path, ...]) -> None:
        resolved_path = _resolved(path)
        if resolved_path in stack:
            raise PluginContractError("MODEL_INCLUDE_CYCLE:" + str(resolved_path))
        if text is None:
            text = resolved_path.read_text(encoding="utf-8")
        if str(resolved_path) not in files:
            files.append(str(resolved_path))
        consumers.extend(extract_active_plugin_consumers(
            text, source_path=resolved_path, model=model,
            source_kind=source_kind))
        active_text = _parseable_active_xml(text)
        try:
            document = ET.fromstring(active_text)
        except ET.ParseError as error:
            raise PluginContractError(
                "ACTIVE_XML_PARSE_FAILED:{}:{}".format(resolved_path, error)) from error
        cursor = 0
        for include in (item for item in document.iter()
                        if _local_name(item.tag) == "include"):
            uri_element = next((child for child in include
                                if _local_name(child.tag) == "uri"), None)
            uri = ((uri_element.text or "").strip()
                   if uri_element is not None else "")
            if not uri.startswith("model://"):
                continue
            name_element = next((child for child in include
                                 if _local_name(child.tag) == "name"), None)
            instance = ((name_element.text or "").strip()
                        if name_element is not None else uri[len("model://"):])
            target = _resolve_model_uri(uri, roots)
            position = active_text.find(uri, cursor)
            if position < 0:
                position = active_text.find(uri)
            cursor = max(cursor, position + len(uri))
            includes.append({
                "from_path": str(resolved_path),
                "line": active_text.count("\n", 0, max(0, position)) + 1,
                "uri": uri,
                "model": instance,
                "resolved_path": str(target),
            })
            visit(target, instance, None, "MODEL_INCLUDE",
                  stack + (resolved_path,))

    visit(root_path, root_model, root_text, root_source_kind, ())
    return {"consumers": consumers, "includes": includes, "files": files}


def extract_gzserver_plugin_consumers(wrapper_path: pathlib.Path):
    path = pathlib.Path(wrapper_path)
    text = path.read_text(encoding="utf-8")
    consumers = []
    for match in _SERVER_PLUGIN.finditer(text):
        library = match.group(1).replace(".$EXT", ".so")
        line = text.count("\n", 0, match.start()) + 1
        consumers.append({
            "library": library,
            "path": str(path),
            "line": line,
            "model": "gzserver",
            "plugin_name": "gzserver_system_plugin",
            "source_kind": "GAZEBO_ROS_LAUNCH_COMMAND",
            "consumer_type": "SERVER_COMMAND_PLUGIN",
            "logical_group": "launch:gzserver-system-plugins",
            "occurrence": "{}:{}:{}".format(path, line, library),
        })
    if not consumers:
        raise PluginContractError("GZSERVER_SYSTEM_PLUGINS_MISSING:" + str(path))
    return consumers


def _elf_identity(path: pathlib.Path):
    header = path.read_bytes()[:64]
    if len(header) < 20 or header[:4] != b"\x7fELF":
        return {"elf_arch": None, "elf_class": None, "elf_machine": None,
                "elf_status": "NOT_ELF"}
    elf_class = {1: "ELF32", 2: "ELF64"}.get(header[4], "UNKNOWN")
    endian = {1: "<", 2: ">"}.get(header[5])
    if endian is None:
        return {"elf_arch": None, "elf_class": elf_class,
                "elf_machine": None, "elf_status": "INVALID_ENDIAN"}
    machine_number = struct.unpack(endian + "H", header[18:20])[0]
    machine = _ELF_MACHINES.get(machine_number, "EM_{}".format(machine_number))
    return {
        "elf_arch": "{}/{}".format(elf_class, machine),
        "elf_class": elf_class,
        "elf_machine": machine,
        "elf_status": "ELF",
    }


def _dependency_audit(path: pathlib.Path, roots: Sequence[pathlib.Path]):
    environment = {
        "PATH": "/usr/bin:/bin",
        "LC_ALL": "C",
        "LD_LIBRARY_PATH": os.pathsep.join(str(root) for root in roots),
    }
    try:
        result = subprocess.run(
            ("/usr/bin/ldd", str(path)), stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, encoding="utf-8",
            errors="replace", env=environment, timeout=15, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        return {"dependency_status": "LDD_ERROR", "dependencies": [],
                "dependency_error": str(error)}
    dependencies = []
    unresolved = []
    for raw_line in result.stdout.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        match = re.match(r"(\S+)\s+=>\s+(\S+)", line)
        if match:
            name, resolved_path = match.groups()
            status = "MISSING" if resolved_path == "not" and "not found" in line \
                else "RESOLVED"
            if status == "MISSING":
                unresolved.append(name)
                resolved_path = None
            dependencies.append({
                "name": name, "resolved_path": resolved_path, "status": status})
        elif line.startswith("/"):
            dependencies.append({
                "name": pathlib.Path(line.split()[0]).name,
                "resolved_path": line.split()[0], "status": "RESOLVED"})
    if unresolved:
        status = "UNRESOLVED"
    elif result.returncode == 0:
        status = "RESOLVED"
    else:
        status = "LDD_ERROR"
    return {
        "dependency_status": status,
        "dependencies": dependencies,
        "unresolved_dependencies": unresolved,
        "ldd_returncode": result.returncode,
    }


def _resolve_library(spec: LibrarySpec):
    roots = tuple(_resolved(root) for root in spec.search_roots)
    expected = _resolved(spec.expected_output)
    if not any(_within(expected, root) for root in roots):
        raise PluginContractError(
            "EXPECTED_OUTPUT_OUTSIDE_SEARCH_ROOTS:" + spec.library)
    candidates = []
    for raw in (spec.expected_output,) + tuple(
            pathlib.Path(root) / spec.library for root in spec.search_roots):
        raw = pathlib.Path(raw)
        if raw.is_file():
            resolved = _resolved(raw)
            if not any(_within(resolved, root) for root in roots):
                raise PluginContractError(
                    "RESOLVED_LIBRARY_OUTSIDE_SEARCH_ROOTS:" + str(raw))
            if resolved not in candidates:
                candidates.append(resolved)
    return expected, candidates


def build_plugin_contract(
        consumers: Iterable[Mapping[str, object]],
        specs: Mapping[str, LibrarySpec], *,
        dependency_roots: Sequence[pathlib.Path] = ()):
    """Collapse occurrences by library and classify every active consumer."""
    occurrences = [dict(item) for item in consumers]
    active_libraries = sorted({str(item.get("library", ""))
                               for item in occurrences})
    unclassified = sorted(set(active_libraries) - set(specs))
    if unclassified:
        raise PluginContractError(
            "UNCLASSIFIED_ACTIVE_PLUGIN:" + ",".join(unclassified))
    libraries = []
    blocking_libraries = []
    missing_by_class = {runtime_class: [] for runtime_class in RUNTIME_CLASSES}
    for library in active_libraries:
        spec = specs[library]
        expected, candidates = _resolve_library(spec)
        existence = len(candidates) == 1
        resolved_path = candidates[0] if existence else None
        if not existence:
            identity = {"elf_arch": None, "elf_class": None,
                        "elf_machine": None,
                        "elf_status": "MISSING" if not candidates else "AMBIGUOUS"}
            dependency = {"dependency_status": "MISSING", "dependencies": [],
                          "unresolved_dependencies": []}
            missing_by_class[spec.runtime_class].append(library)
        else:
            identity = _elf_identity(resolved_path)
            dependency = _dependency_audit(
                resolved_path, tuple(dependency_roots) or spec.search_roots)
        invalid_required = bool(
            spec.runtime_class == "REQUIRED" and (
                not existence or identity["elf_status"] != "ELF" or
                dependency["dependency_status"] != "RESOLVED"))
        if invalid_required:
            blocking_libraries.append(library)
        record = {
            "library": library,
            "consumers": sorted(
                (item for item in occurrences if item["library"] == library),
                key=lambda item: (
                    str(item["path"]), int(item["line"]),
                    str(item.get("plugin_name", "")))),
            "source_package": spec.source_package,
            "source_path": str(spec.source_path) if spec.source_path else None,
            "build_target": spec.build_target,
            "component_target": spec.component_target,
            "expected_output": str(spec.expected_output),
            "expected_search_roots": [str(root) for root in spec.search_roots],
            "resolved_path": str(resolved_path) if resolved_path else None,
            "resolution_candidates": [str(path) for path in candidates],
            "existence": existence,
            "runtime_class": spec.runtime_class,
            "reason": spec.reason,
            "blocking": invalid_required,
        }
        record.update(identity)
        record.update(dependency)
        libraries.append(record)
    required_missing = missing_by_class["REQUIRED"]
    logical_groups = {str(item["logical_group"]) for item in occurrences}
    return {
        "schema_version": 1,
        "schema": {
            "primary_object": "unique shared-object library",
            "active_plugin_occurrence_count": (
                "all active XML plugin tags plus launch-injected server plugins"),
            "logical_consumer_group_count": (
                "same library/path/model tags collapse; both gzserver libraries "
                "share their one launch-command group"),
        },
        "contract_complete": True,
        "runtime_ready": not blocking_libraries,
        "blocking": bool(blocking_libraries),
        "libraries": libraries,
        "unique_library_count": len(libraries),
        "active_plugin_occurrence_count": len(occurrences),
        "logical_consumer_group_count": len(logical_groups),
        "classified_active_consumer_count": len(occurrences),
        "unclassified_active_consumers": [],
        "required_missing_count": len(required_missing),
        "optional_missing_count": len(missing_by_class["OPTIONAL"]),
        "unused_missing_count": len(missing_by_class["UNUSED"]),
        "blocking_missing_libraries": required_missing,
        "blocking_libraries": sorted(blocking_libraries),
    }


def _run_static(command: Sequence[str], *, environment: Mapping[str, str],
                description: str) -> bytes:
    try:
        result = subprocess.run(
            tuple(command), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            env=dict(environment), timeout=30, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise PluginContractError(
            "{}_FAILED:{}".format(description, error)) from error
    if result.returncode != 0:
        raise PluginContractError(
            "{}_FAILED:{}:{}".format(
                description, result.returncode,
                result.stderr.decode("utf-8", errors="replace").strip()))
    return result.stdout


def _git_candidate_identity(inputs: FrozenRuntimeInputs):
    environment = {"PATH": "/usr/bin:/bin", "LC_ALL": "C"}
    head = _run_static(
        ("/usr/bin/git", "-C", str(inputs.candidate_root), "rev-parse", "HEAD"),
        environment=environment, description="CANDIDATE_HEAD").decode().strip()
    status = _run_static(
        ("/usr/bin/git", "-C", str(inputs.candidate_root), "status",
         "--porcelain=v1", "--untracked-files=all"),
        environment=environment, description="CANDIDATE_STATUS").decode().splitlines()
    if head != inputs.expected_candidate_head:
        raise PluginContractError(
            "CANDIDATE_HEAD_MISMATCH:{}:{}".format(
                inputs.expected_candidate_head, head))
    if status:
        raise PluginContractError("CANDIDATE_NOT_CLEAN")
    return {"path": str(inputs.candidate_root), "head": head,
            "clean": True, "status_lines": 0}


def _specs(inputs: FrozenRuntimeInputs):
    candidate = inputs.candidate_root
    px4_source = inputs.px4_root / "Tools/sitl_gazebo"
    ground_source = inputs.ground_overlay / "src"
    ros_share = inputs.ros_root / "share"
    specs: Dict[str, LibrarySpec] = {}

    def add(library, package, target, output, roots, reason, source,
            component=None):
        specs[library] = LibrarySpec(
            library=library, source_package=package, build_target=target,
            expected_output=output, search_roots=roots,
            runtime_class="REQUIRED", reason=reason,
            source_path=source, component_target=component)

    add("librealsense_gazebo_plugin.so", "realsense_gazebo_plugin",
        "realsense_gazebo_plugin", inputs.clean_lib /
        "librealsense_gazebo_plugin.so", (inputs.clean_lib,),
        "The selected P450 D435i include actively publishes RGB-D data.",
        candidate / "Simulator/realsense_gazebo_plugin")
    add("liblivox_laser_gazebo_plugins.so", "livox_laser_gazebo_plugins",
        "livox_laser_gazebo_plugins", inputs.clean_lib /
        "liblivox_laser_gazebo_plugins.so", (inputs.clean_lib,),
        "The selected P450 MID360 ray sensor actively publishes the M5 cloud.",
        candidate / "Simulator/livox_laser_gazebo_plugins")
    for library, component in (
            ("libgazebo_gps_plugin.so", "gazebo_gps_plugin"),
            ("libgazebo_multirotor_base_plugin.so",
             "gazebo_multirotor_base_plugin"),
            ("libgazebo_motor_model.so", "gazebo_motor_model"),
            ("libgazebo_groundtruth_plugin.so", "gazebo_groundtruth_plugin"),
            ("libgazebo_magnetometer_plugin.so", "gazebo_magnetometer_plugin"),
            ("libgazebo_barometer_plugin.so", "gazebo_barometer_plugin"),
            ("libgazebo_mavlink_interface.so", "gazebo_mavlink_interface"),
            ("libgazebo_imu_plugin.so", "gazebo_imu_plugin")):
        add(library, "PX4/Tools/sitl_gazebo", "sitl_gazebo",
            inputs.px4_build_lib / library, (inputs.px4_build_lib,),
            "The exact P450 SITL model actively consumes this PX4 Gazebo plugin.",
            px4_source / "src/{}.cpp".format(component), component)
    for library, target in (
            ("libgazebo_ros_imu_sensor.so", "gazebo_ros_imu_sensor"),
            ("libgazebo_ros_p3d.so", "gazebo_ros_p3d"),
            ("libgazebo_ros_camera.so", "gazebo_ros_camera"),
            ("libgazebo_ros_openni_kinect.so", "gazebo_ros_openni_kinect"),
            ("libgazebo_ros_laser.so", "gazebo_ros_laser")):
        add(library, "gazebo_plugins", target, inputs.ros_lib / library,
            (inputs.ros_lib,),
            "An active selected sensor/model plugin is provided by Noetic.",
            ros_share / "gazebo_plugins")
    add("libgazebo_ros_control.so", "gazebo_ros_control",
        "gazebo_ros_control", inputs.ros_lib / "libgazebo_ros_control.so",
        (inputs.ros_lib,),
        "The rendered Ground robot requires its active controller bridge.",
        ros_share / "gazebo_ros_control")
    add("libguarded_brick_attachment.so", "bunker_aubo_gazebo",
        "guarded_brick_attachment", inputs.ground_lib /
        "libguarded_brick_attachment.so", (inputs.ground_lib,),
        "The rendered Ground robot actively uses guarded physical attachment.",
        ground_source / "bunker_aubo_gazebo/src/guarded_brick_attachment.cpp")
    add("libag95_effort_coupling_plugin.so", "bunker_aubo_gazebo",
        "ag95_effort_coupling_plugin", inputs.ground_lib /
        "libag95_effort_coupling_plugin.so", (inputs.ground_lib,),
        "The exact adapter arguments select the AG95 effort-coupled branch.",
        ground_source / "bunker_aubo_gazebo/src/ag95_effort_coupling_plugin.cpp")
    add("libm2_bunker_mobile_manipulation_plugin.so",
        "system_baseline_freeze+bunker_navigation",
        "bunker_planar_drive_plugin", inputs.ground_lib /
        "libm2_bunker_mobile_manipulation_plugin.so", (inputs.ground_lib,),
        "The actual Noetic adapter replaces the active mobile-base plugin filename.",
        candidate / "Modules/system_baseline_freeze/compat/noetic/"
        "physical_planar_handoff_plugin.cpp")
    add("libm5_aerial_sensor_quiescer.so", "task_aware_approach",
        "m5_aerial_sensor_quiescer", inputs.clean_lib /
        "libm5_aerial_sensor_quiescer.so", (inputs.clean_lib,),
        "The rendered stable clear_nominal_side_up world contains this plugin.",
        candidate / "Modules/task_aware_approach/src/"
        "m5_aerial_sensor_quiescer.cpp")
    for library, target in (
            ("libgazebo_ros_paths_plugin.so", "gazebo_ros_paths_plugin"),
            ("libgazebo_ros_api_plugin.so", "gazebo_ros_api_plugin")):
        add(library, "gazebo_ros", target, inputs.ros_lib / library,
            (inputs.ros_lib,),
            "The exact Noetic gzserver wrapper injects this server plugin.",
            ros_share / "gazebo_ros")
    return specs


def _render_p450(inputs: FrozenRuntimeInputs):
    candidate = inputs.candidate_root
    generator = candidate / "Simulator/gazebo_simulator/scripts/jinja_gen.py"
    template = candidate / (
        "Simulator/gazebo_simulator/gazebo_models/uav_models/"
        "p450_D435i_mid360/p450_D435i_mid360.sdf.jinja")
    environment = {
        "PATH": "/usr/bin:/bin", "LC_ALL": "C.UTF-8",
        "PYTHONDONTWRITEBYTECODE": "1",
        "PYTHONPATH": str(inputs.ros_root / "lib/python3/dist-packages"),
    }
    output = _run_static(
        ("/usr/bin/python3", str(generator), "--stdout", "--mavlink_id=1",
         "--mavlink_udp_port=14560", "--mavlink_tcp_port=4560",
         str(template), str(candidate / "Simulator/gazebo_simulator")),
        environment=environment, description="P450_JINJA_RENDER")
    roots = (
        candidate / "Simulator/gazebo_simulator/gazebo_models/uav_models",
        candidate / "Simulator/gazebo_simulator/gazebo_models/ugv_models",
        candidate / "Simulator/gazebo_simulator/gazebo_models/sensor_models",
        inputs.px4_root / "Tools/sitl_gazebo/models",
    )
    return extract_model_plugin_closure(
        template, model_roots=roots, root_model="p450_D435i_mid360_0",
        root_text=output.decode("utf-8"),
        root_source_kind="JINJA_RENDERED_SDF")


def _render_ground(inputs: FrozenRuntimeInputs):
    source_root = inputs.ground_overlay / "src"
    adapter = inputs.clean_devel / (
        "lib/aerial_ground_bridge/noetic_ground_urdf_adapter.py")
    package = source_root / "bunker_aubo_description"
    sanitizer = package / "scripts/sanitize_urdf_names.py"
    xacro = package / "urdf/bunker_aubo.urdf.xacro"
    python_path = os.pathsep.join((
        str(inputs.clean_devel / "lib/python3/dist-packages"),
        str(inputs.ros_root / "lib/python3/dist-packages"),
    ))
    environment = {
        "PATH": "{}/bin:/usr/bin:/bin".format(inputs.ros_root),
        "LC_ALL": "C.UTF-8", "PYTHONDONTWRITEBYTECODE": "1",
        "PYTHONPATH": python_path,
        "ROS_PACKAGE_PATH": "{}:{}".format(source_root, inputs.ros_root / "share"),
    }
    command = (
        "/usr/bin/python3", str(adapter),
        "--mobile-plugin-filename", "libm2_bunker_mobile_manipulation_plugin.so",
        "--ag95-joint-damping", "0.05", str(sanitizer), str(xacro),
        "camera_enable_rgbd:=true", "mobile_base:=true",
        "navigation_laser:=true", "ag95_effort_coupled:=true",
        "brick_width:=0.115", "brick_height:=0.053",
        "brick_orientation_mode:=side_up", "brick_opening_clearance:=0.002",
    )
    output = _run_static(
        command, environment=environment, description="GROUND_URDF_ADAPTER")
    consumers = extract_active_plugin_consumers(
        output.decode("utf-8"), source_path=xacro, model="bunker_aubo",
        source_kind="ACTUAL_ADAPTER_RENDERED_URDF")
    origins = {
        "libgazebo_ros_camera.so": (package / "urdf/d435_visual.xacro", 60),
        "libgazebo_ros_openni_kinect.so": (
            package / "urdf/d435_visual.xacro", 84),
        "libgazebo_ros_laser.so": (xacro, 94),
        "libgazebo_ros_control.so": (xacro, 104),
        "libguarded_brick_attachment.so": (xacro, 107),
        "libag95_effort_coupling_plugin.so": (xacro, 126),
        "libm2_bunker_mobile_manipulation_plugin.so": (xacro, 138),
    }
    for consumer in consumers:
        rendered_line = consumer["line"]
        origin, line = origins[consumer["library"]]
        consumer.update({
            "path": str(origin), "line": line,
            "rendered_line": rendered_line, "rendered_via": str(adapter),
            "logical_group": _logical_group(
                str(origin), "bunker_aubo", consumer["library"]),
            "occurrence": "{}:{}:{}".format(
                origin, line, consumer["plugin_name"]),
        })
    return consumers, command


def audit_frozen_runtime_plugins(inputs: FrozenRuntimeInputs):
    """Audit the one selected frozen launch/SDF/URDF closure."""
    candidate = _git_candidate_identity(inputs)
    p450 = _render_p450(inputs)
    ground, ground_command = _render_ground(inputs)
    stable_world = pathlib.Path(inputs.stable_world)
    world = extract_active_plugin_consumers(
        stable_world.read_text(encoding="utf-8"), source_path=stable_world,
        model="m3_benchmark_world", source_kind="RENDERED_STABLE_WORLD")
    wrapper = inputs.ros_root / "lib/gazebo_ros/gzserver"
    server = extract_gzserver_plugin_consumers(wrapper)
    consumers = p450["consumers"] + ground + world + server
    report = build_plugin_contract(
        consumers, _specs(inputs), dependency_roots=inputs.dependency_roots)
    report.update({
        "scenario_id": inputs.scenario_id,
        "candidate": candidate,
        "closure": {
            "selected_launch": str(inputs.candidate_root /
                "Modules/system_baseline_freeze/launch/baseline_trial.launch"),
            "selected_aerial_launch": str(inputs.candidate_root /
                "Modules/task_aware_approach/launch/m5_step3_aerial_source.launch"),
            "p450_rendered_model": "p450_D435i_mid360_0",
            "p450_files": p450["files"],
            "model_includes": p450["includes"],
            "ground_adapter_command": list(ground_command),
            "ground_adapter_executed": True,
            "stable_world": str(stable_world),
            "gzserver_wrapper": str(wrapper),
        },
        "search_policy": {
            "ambient_library_paths_used": False,
            "roots": [str(root) for root in inputs.dependency_roots],
        },
    })
    expected = (22, 25, 21)
    actual = (report["unique_library_count"],
              report["active_plugin_occurrence_count"],
              report["logical_consumer_group_count"])
    if actual != expected:
        raise PluginContractError(
            "FROZEN_PLUGIN_CLOSURE_COUNT_MISMATCH:{}:{}".format(expected, actual))
    return report
