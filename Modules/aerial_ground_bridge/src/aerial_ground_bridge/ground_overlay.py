"""Fail-closed provenance helpers for the generated Ground Noetic overlay."""

from dataclasses import dataclass
import ast
import hashlib
import math
import pathlib
import subprocess
import xml.etree.ElementTree as ET

import yaml


class GroundOverlayError(RuntimeError):
    pass


@dataclass(frozen=True)
class OverlayPackage:
    name: str
    relative_path: str


@dataclass(frozen=True)
class OverlayConfig:
    ground_root: str
    expected_commit: str
    packages: tuple
    expected_source_sha256: str = ""


@dataclass(frozen=True)
class GroundProvenance:
    root: str
    commit: str
    clean: bool
    source_sha256: str


def decode_legacy_bytes_output(output):
    """Decode the Python 3 bytes repr emitted by the frozen Melodic helper."""
    if not isinstance(output, bytes):
        raise GroundOverlayError("sanitizer output must be bytes")
    stripped = output.strip()
    if stripped.startswith((b"b'", b'b"')):
        try:
            decoded = ast.literal_eval(stripped.decode("utf-8"))
        except (SyntaxError, ValueError, UnicodeDecodeError) as error:
            raise GroundOverlayError(
                "invalid frozen sanitizer bytes representation: {}".format(error))
        if not isinstance(decoded, bytes):
            raise GroundOverlayError("frozen sanitizer representation is not bytes")
        stripped = decoded
    if not stripped.startswith(b"<robot"):
        raise GroundOverlayError("frozen sanitizer did not emit a robot XML document")
    return stripped


def replace_mobile_plugin_filename(xml, filename):
    """Select the M2-only Gazebo plugin without editing frozen Ground Xacro."""
    if not isinstance(xml, bytes):
        raise GroundOverlayError("robot XML must be bytes")
    if (not isinstance(filename, str) or not filename or "/" in filename or
            not filename.endswith(".so")):
        raise GroundOverlayError("mobile plugin filename must be a shared-library basename")
    original = b'filename="libbunker_planar_drive_plugin.so"'
    if xml.count(original) != 1:
        raise GroundOverlayError(
            "robot XML must contain exactly one frozen mobile plugin")
    replacement = ('filename="{}"'.format(filename)).encode("utf-8")
    return xml.replace(original, replacement, 1)


def add_revolute_joint_damping(xml, joint_names, damping):
    """Add Gazebo-only physics realism without changing hardware limits.

    The frozen AG95 description omits URDF dynamics on its lightweight closed
    linkage.  ODE 11 then reports high-frequency master-joint velocity chatter
    after mobile-base transport even though position stays at the commanded
    target.  The Noetic adapter may fill in that missing physical damping, but
    it must never overwrite an existing dynamics contract or a joint limit.
    """
    if not isinstance(xml, bytes):
        raise GroundOverlayError("robot XML must be bytes")
    names = list(joint_names)
    if (not names or len(names) != len(set(names)) or
            any(not isinstance(name, str) or not name for name in names)):
        raise GroundOverlayError("joint damping names must be unique")
    try:
        value = float(damping)
    except (TypeError, ValueError):
        raise GroundOverlayError("joint damping must be numeric")
    if not math.isfinite(value) or value <= 0.0 or value > 1.0:
        raise GroundOverlayError("joint damping must be finite in (0, 1]")
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as error:
        raise GroundOverlayError("invalid robot XML: {}".format(error))
    for name in names:
        # A ros_control transmission repeats the commanded joint name in its
        # own metadata.  Select exactly one physical URDF joint, never that
        # metadata element.
        matches = [joint for joint in root.findall(
            ".//joint[@name='{}']".format(name))
                   if joint.get("type") in ("revolute", "continuous")]
        if len(matches) != 1:
            raise GroundOverlayError(
                "missing joint or duplicate joint for damping: {}".format(name))
        joint = matches[0]
        if joint.find("dynamics") is not None:
            raise GroundOverlayError(
                "joint already defines dynamics; refusing override: {}".format(name))
        ET.SubElement(joint, "dynamics", damping=format(value, ".12g"))
    return ET.tostring(root, encoding="utf-8")


def installed_debian_version(package_name):
    """Return an installed package version without invoking a GUI executable."""
    if not isinstance(package_name, str) or not package_name:
        raise GroundOverlayError("Debian package name is required")
    try:
        version = subprocess.check_output(
            ["dpkg-query", "-W", "-f=${Version}\\n", package_name],
            text=True,
            stderr=subprocess.STDOUT,
        ).strip()
    except (OSError, subprocess.CalledProcessError) as error:
        raise GroundOverlayError(
            "cannot inspect installed package {}: {}".format(package_name, error))
    if not version:
        raise GroundOverlayError("installed package version is empty: {}".format(package_name))
    return version


def _git(root, *arguments):
    try:
        return subprocess.check_output(
            ["git", "-C", str(root)] + list(arguments),
            text=True,
            stderr=subprocess.STDOUT,
        ).strip()
    except (OSError, subprocess.CalledProcessError) as error:
        raise GroundOverlayError("Ground git inspection failed: {}".format(error))


def _validate_relative_path(value):
    path = pathlib.PurePosixPath(value)
    if not value or path.is_absolute() or ".." in path.parts or "." in path.parts:
        raise GroundOverlayError("package path must remain below Ground root: {}".format(value))
    return str(path)


def load_overlay_config(path):
    config_path = pathlib.Path(path).resolve()
    try:
        with open(config_path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise GroundOverlayError("cannot load overlay configuration: {}".format(error))
    if not isinstance(document, dict) or set(document) not in ({
            "ground_root", "expected_commit", "packages"}, {
            "ground_root", "expected_commit", "packages",
            "expected_source_sha256"}):
        raise GroundOverlayError("overlay configuration keys are invalid")
    ground_root = document["ground_root"]
    expected_commit = document["expected_commit"]
    raw_packages = document["packages"]
    expected_source_sha256 = document.get("expected_source_sha256", "")
    if not isinstance(ground_root, str) or not ground_root:
        raise GroundOverlayError("ground_root must be a non-empty path")
    root_path = pathlib.Path(ground_root).expanduser()
    if not root_path.is_absolute():
        root_path = config_path.parent / root_path
    ground_root = str(root_path.resolve())
    if (not isinstance(expected_commit, str) or len(expected_commit) != 40 or
            any(character not in "0123456789abcdef" for character in expected_commit)):
        raise GroundOverlayError("expected_commit must be a full lowercase Git SHA")
    if (expected_source_sha256 and
            (not isinstance(expected_source_sha256, str) or
             len(expected_source_sha256) != 64 or
             any(character not in "0123456789abcdef"
                 for character in expected_source_sha256))):
        raise GroundOverlayError(
            "expected_source_sha256 must be a lowercase SHA-256")
    if not isinstance(raw_packages, list) or not raw_packages:
        raise GroundOverlayError("packages must be a non-empty list")
    packages = []
    names = set()
    paths = set()
    for index, item in enumerate(raw_packages):
        if not isinstance(item, dict) or set(item) != {"name", "path"}:
            raise GroundOverlayError("package[{}] keys are invalid".format(index))
        name = item["name"]
        if not isinstance(name, str) or not name or name in names:
            raise GroundOverlayError("package names must be unique non-empty strings")
        relative_path = _validate_relative_path(item["path"])
        if relative_path in paths:
            raise GroundOverlayError("package paths must be unique")
        names.add(name)
        paths.add(relative_path)
        packages.append(OverlayPackage(name, relative_path))
    return OverlayConfig(
        ground_root, expected_commit, tuple(packages), expected_source_sha256)


def _included_files(package_root):
    ignored_parts = {".git", "__pycache__", "build", "devel"}
    for path in sorted(package_root.rglob("*")):
        if not path.is_file() or path.is_symlink():
            continue
        relative = path.relative_to(package_root)
        if any(part in ignored_parts for part in relative.parts):
            continue
        if path.suffix in (".pyc", ".pyo"):
            continue
        yield relative, path


def hash_selected_sources(root, packages):
    root = pathlib.Path(root).resolve()
    digest = hashlib.sha256()
    for package in sorted(packages, key=lambda item: item.name):
        package_root = (root / package.relative_path).resolve()
        try:
            package_root.relative_to(root)
        except ValueError:
            raise GroundOverlayError("package escapes Ground root: {}".format(package.name))
        manifest = package_root / "package.xml"
        if not manifest.is_file():
            raise GroundOverlayError("package.xml missing for {}".format(package.name))
        try:
            manifest_name = ET.parse(str(manifest)).getroot().findtext("name")
        except ET.ParseError as error:
            raise GroundOverlayError("invalid package.xml for {}: {}".format(package.name, error))
        if manifest_name != package.name:
            raise GroundOverlayError(
                "package name mismatch: configured {} manifest {}".format(
                    package.name, manifest_name))
        digest.update(("PACKAGE\0" + package.name + "\0" +
                       package.relative_path + "\0").encode("utf-8"))
        for relative, path in _included_files(package_root):
            digest.update((relative.as_posix() + "\0").encode("utf-8"))
            with path.open("rb") as stream:
                while True:
                    block = stream.read(1024 * 1024)
                    if not block:
                        break
                    digest.update(block)
            digest.update(b"\0")
    return digest.hexdigest()


def verify_ground_repository(root, config):
    root = pathlib.Path(root).resolve()
    configured_root = pathlib.Path(config.ground_root).resolve()
    if root != configured_root:
        raise GroundOverlayError(
            "Ground root does not match audited configuration: {} != {}".format(
                root, configured_root))
    if not (root / ".git").exists():
        if not config.expected_source_sha256:
            raise GroundOverlayError(
                "Ground snapshot requires expected_source_sha256")
        source_sha256 = hash_selected_sources(root, config.packages)
        if source_sha256 != config.expected_source_sha256:
            raise GroundOverlayError(
                "Ground snapshot hash mismatch: expected {} got {}".format(
                    config.expected_source_sha256, source_sha256))
        return GroundProvenance(
            str(root), config.expected_commit, True, source_sha256)
    commit = _git(root, "rev-parse", "HEAD")
    if commit != config.expected_commit:
        raise GroundOverlayError(
            "Ground commit mismatch: expected {} got {}".format(
                config.expected_commit, commit))
    status = _git(root, "status", "--porcelain=v1", "--untracked-files=all")
    if status:
        raise GroundOverlayError("Ground worktree must be clean")
    source_sha256 = hash_selected_sources(root, config.packages)
    return GroundProvenance(str(root), commit, True, source_sha256)
