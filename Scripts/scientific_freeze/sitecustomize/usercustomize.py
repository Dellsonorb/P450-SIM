"""SSD-only CPython pre-script hook for the exact PRE_TRIAL gate."""

import os
import pathlib
import signal
import sys


def _gate_classification():
    target = os.environ.get("P450_INTERLOCK_TARGET", "")
    argv = list(sys.argv)
    expected_name = pathlib.PurePath(target).name if target else (
        "shared_world_preflight_gate.py")
    logical = bool(
        (argv and pathlib.PurePath(argv[0]).name == expected_name) or
        "__name:=m2_shared_world_preflight_gate" in argv)
    exact = bool(target and argv and
                 os.path.realpath(argv[0]) == os.path.realpath(target))
    if exact:
        return "EXACT"
    if logical:
        return "LOGICAL_IMPOSTOR"
    return "NON_GATE"


def _run_exact(arm_callable=None):
    tools_root = os.environ.get("P450_HERMETIC_TOOLS_ROOT", "")
    original_sys_path = list(sys.path)
    try:
        if not tools_root:
            raise RuntimeError("P450_HERMETIC_TOOLS_ROOT is missing")
        resolved_tools = pathlib.Path(tools_root).resolve()
        runtime_root = pathlib.Path(
            os.environ["P450_HERMETIC_RUNTIME_ROOT"]).resolve()
        paper_root = runtime_root.parents[2]
        resolved_tools.relative_to(paper_root)
        sys.path.insert(0, str(resolved_tools))
        if arm_callable is None:
            from hermetic_runtime.interlock import arm_from_environment
            arm_callable = arm_from_environment
        arm_callable()
    finally:
        sys.path[:] = original_sys_path


_classification = _gate_classification()
if _classification == "LOGICAL_IMPOSTOR":
    os.kill(os.getpid(), signal.SIGSTOP)
    os._exit(78)
elif _classification == "EXACT":
    try:
        _run_exact()
    except BaseException:
        # CPython also ignores usercustomize import failures.  Stop and exit
        # after any accidental continuation so the authority cannot reach t0.
        os.kill(os.getpid(), signal.SIGSTOP)
        os._exit(78)
