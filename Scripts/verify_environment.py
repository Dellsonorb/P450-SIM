#!/usr/bin/env python3
"""Read-only environment preflight for the P450-SIM paper baseline."""

import argparse
import json
import os
import pathlib
import platform
import shutil
import socket
import subprocess
import sys


LEVELS = {"PASS": 0, "WARN": 1, "FAIL": 2}
FIXED_PORTS = (
    ("tcp", 4560, "PX4 Gazebo"),
    ("udp", 14540, "MAVROS"),
    ("udp", 14560, "Gazebo MAVLink"),
    ("udp", 14580, "PX4 offboard"),
    ("udp", 18570, "PX4 GCS"),
    ("udp", 14280, "PX4 payload"),
    ("udp", 13030, "PX4 gimbal"),
)


def _run(command, cwd=None):
    try:
        result = subprocess.run(
            command, cwd=cwd, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, timeout=10, check=False)
        return result.returncode, result.stdout.strip()
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 127, str(exc)


def _result(name, level, detail, required=True):
    return {"name": name, "status": level, "required": required,
            "detail": str(detail)}


def _git_head(path):
    code, output = _run(("git", "-C", str(path), "rev-parse", "HEAD"))
    return output if code == 0 else None


def _port_available(protocol, port):
    kind = socket.SOCK_STREAM if protocol == "tcp" else socket.SOCK_DGRAM
    with socket.socket(socket.AF_INET, kind) as probe:
        try:
            probe.bind(("0.0.0.0", port))
        except OSError:
            return False
    return True


def inspect_environment(repo_root):
    repo_root = pathlib.Path(repo_root).resolve()
    lock = json.loads((repo_root / "manifests/source-lock.json").read_text())
    checks = []

    os_release = {}
    try:
        for line in pathlib.Path("/etc/os-release").read_text().splitlines():
            if "=" in line:
                key, value = line.split("=", 1)
                os_release[key] = value.strip('"')
    except OSError as exc:
        checks.append(_result("ubuntu", "FAIL", exc))
    else:
        version = os_release.get("VERSION_ID", "unknown")
        checks.append(_result(
            "ubuntu", "PASS" if version == "20.04" else "FAIL",
            "VERSION_ID={} (paper baseline requires 20.04)".format(version)))

    ros_distro = os.environ.get("ROS_DISTRO")
    noetic_setup = pathlib.Path("/opt/ros/noetic/setup.bash")
    ros_ok = ros_distro in (None, "noetic") and noetic_setup.is_file()
    checks.append(_result(
        "ros_noetic", "PASS" if ros_ok else "FAIL",
        "ROS_DISTRO={!r}, setup={}".format(ros_distro, noetic_setup)))

    code, gazebo = _run(("gazebo", "--version"))
    checks.append(_result(
        "gazebo11", "PASS" if "11." in gazebo else "FAIL",
        gazebo or "gazebo executable unavailable"))
    code, moveit = _run(("dpkg-query", "-W", "-f=${Version}",
                         "ros-noetic-moveit"))
    checks.append(_result(
        "moveit1", "PASS" if code == 0 and moveit else "FAIL",
        moveit or "ros-noetic-moveit is not installed"))
    py_ok = sys.version_info >= (3, 8)
    checks.append(_result(
        "python", "PASS" if py_ok else "FAIL", platform.python_version()))

    px4_python_modules = ("toml",)
    missing_python_modules = []
    for module in px4_python_modules:
        code, _ = _run(("/usr/bin/python3", "-c", "import " + module))
        if code != 0:
            missing_python_modules.append(module)
    checks.append(_result(
        "px4_python_modules",
        "PASS" if not missing_python_modules else "FAIL",
        "interpreter=/usr/bin/python3, missing={}".format(
            ",".join(missing_python_modules) or "none")))

    code, submodules = _run(("git", "submodule", "status", "--recursive"),
                            cwd=repo_root)
    missing = [line for line in submodules.splitlines() if line.startswith("-")]
    drift = [line for line in submodules.splitlines() if line.startswith("+")]
    level = "WARN" if code != 0 or missing or drift else "PASS"
    checks.append(_result(
        "git_submodules", level,
        "optional modules: missing={}, drift={}".format(
            len(missing), len(drift)), False))

    px4_root = pathlib.Path(os.environ.get(
        "P450_PX4_ROOT", str(repo_root / ".external" / "px4"))).resolve()
    px4_head = _git_head(px4_root)
    expected_px4 = lock["px4"]["commit"]
    checks.append(_result(
        "px4_source", "PASS" if px4_head == expected_px4 else "FAIL",
        "expected={}, actual={}, root={}".format(
            expected_px4, px4_head, px4_root)))
    sitl_root = px4_root / "Tools" / "sitl_gazebo"
    sitl_head = _git_head(sitl_root)
    expected_sitl = lock["px4"]["sitl_gazebo_commit"]
    checks.append(_result(
        "sitl_gazebo", "PASS" if sitl_head == expected_sitl else "FAIL",
        "expected={}, actual={}".format(expected_sitl, sitl_head)))

    ros_packages = (
        "gazebo_ros", "mavros", "moveit_ros_move_group", "cv_bridge",
        "tf2_ros", "xacro")
    missing_packages = []
    for package in ros_packages:
        code, _ = _run(("bash", "-lc",
                        "source /opt/ros/noetic/setup.bash && rospack find " +
                        package))
        if code != 0:
            missing_packages.append(package)
    checks.append(_result(
        "required_ros_packages",
        "PASS" if not missing_packages else "FAIL",
        "missing={}".format(",".join(missing_packages) or "none")))

    try:
        import yaml
        upstream = yaml.safe_load(
            (repo_root / "Ground/upstream.repos").read_text())["repositories"]
        absent = [name for name in upstream
                  if not (repo_root / "Ground/src/third_party" / name).is_dir()]
        checks.append(_result(
            "ground_upstreams", "PASS" if not absent else "FAIL",
            "missing={}".format(",".join(absent) or "none")))
    except (OSError, KeyError, ImportError, ValueError) as exc:
        checks.append(_result("ground_upstreams", "FAIL", exc))

    display = os.environ.get("DISPLAY")
    checks.append(_result(
        "display_x11", "PASS" if display else "WARN",
        display or "DISPLAY is unset; GUI screenshots unavailable", False))
    code, gpu = _run(("nvidia-smi", "--query-gpu=name", "--format=csv,noheader"))
    checks.append(_result(
        "gpu", "PASS" if code == 0 else "WARN",
        gpu or "NVIDIA GPU unavailable; CPU rendering may be used", False))

    unavailable = ["{}:{} ({})".format(protocol, port, role)
                   for protocol, port, role in FIXED_PORTS
                   if not _port_available(protocol, port)]
    checks.append(_result(
        "runtime_ports", "PASS" if not unavailable else "FAIL",
        "occupied={}".format(", ".join(unavailable) or "none")))

    free_gib = shutil.disk_usage(repo_root).free / (1024.0 ** 3)
    disk_level = "PASS" if free_gib >= 15.0 else (
        "WARN" if free_gib >= 5.0 else "FAIL")
    checks.append(_result(
        "disk_space", disk_level, "{:.1f} GiB free".format(free_gib)))
    return checks


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=pathlib.Path,
                        default=pathlib.Path(__file__).resolve().parents[1])
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--strict-warnings", action="store_true")
    args = parser.parse_args(argv)
    checks = inspect_environment(args.repo_root)
    counts = {level: sum(item["status"] == level for item in checks)
              for level in LEVELS}
    payload = {"checks": checks, "summary": counts}
    if args.json:
        print(json.dumps(payload, indent=2, sort_keys=True))
    else:
        for item in checks:
            print("{:<4} {:<24} {}".format(
                item["status"], item["name"], item["detail"]))
        print("SUMMARY PASS={PASS} WARN={WARN} FAIL={FAIL}".format(**counts))
    return 2 if counts["FAIL"] or (args.strict_warnings and counts["WARN"]) else 0


if __name__ == "__main__":
    raise SystemExit(main())
