# Hermetic Final Scientific Freeze Design

## Scope and immutable inputs

This design exists outside the publication source tree.  It must not alter
candidate `6809c15e3919d1aa3acb6518ad61c49e4150435f`, M1/M2/M4/M5, Ground,
RBP ranking, weights, thresholds, or benchmark scenarios.  The prior failed
trial remains immutable.  Exactly one new dynamic trial may be started, and
only after every eligibility check passes.

## Runtime boundary

The launcher starts from `env -i` through `bash --noprofile --norc`.  It keeps
only the required user/session/X11 values and constructs all ROS, Gazebo, PX4,
library, Python, cache, home, and temporary paths explicitly.  Project paths
must be descendants of `/media/lu/P450_PAPER/P450-PAPER`; system paths must be
under `/opt/ros/noetic`, `/usr`, or `/lib`.

The launch sequence explicitly sources `/opt/ros/noetic/setup.bash` and the
SSD clean devel setup.  Runtime `HOME`, `ROS_HOME`, `ROS_LOG_DIR`,
`XDG_CACHE_HOME`, `TMPDIR`, Gazebo logs, shader caches, and Python user base all
live under one SSD runtime directory.  The real home, historical worktrees,
and old build/devel/cache paths are forbidden.

## Preflight and provenance

Before `roscore`, a pure preflight validates:

- exact candidate HEAD, clean worktree, source artifact lock, GT audit, and
  RBP audit evidence;
- canonical scenario and baseline hashes;
- analysis-environment lock;
- allow-listed path variables with zero historical/unapproved project hits;
- no stale ROS/Gazebo/PX4 processes and all private/fixed ports bindable;
- root and SSD free space.

It writes `environment-preflight.json` first to the runtime state and then,
through an external runner hook, into the newly created trial directory before
any master is started.  The frozen runner therefore hashes it into the sealed
manifest and `SHA256SUMS`.

## Pre-t0 runtime interlock

The frozen aerial task has one authority that crosses the scientific boundary:
`shared_world_preflight_gate.py` performs relay arm, `mark_t0`, and M1 mission
start.  An isolated Python user-site `usercustomize.py`, injected only from the
SSD runtime Python user base, runs in the same CPython pre-script startup phase.
Ubuntu already owns `/usr/lib/python3.8/sitecustomize.py`, so a user-site module
with that name would be shadowed; `usercustomize` is the reliable supported hook
immediately following it.  The hook checks the exact clean wrapper.  A logical
gate name (`shared_world_preflight_gate.py` or its ROS `__name`) from any other
path is fail-stopped and exits 78.  It does not modify Gazebo/PX4 binaries and
is inert for all other Python processes.

An external runtime auditor, started under the frozen runner's supervisor,
waits for the stopped gate and audits the actual `/proc` identities of:

- private `roscore`, which embeds `rosmaster` in the same Noetic process;
- Gazebo `gzserver` running the rendered stable world;
- the exact SSD PX4 binary;
- Noetic MAVROS on the private master;
- the frozen system-baseline orchestrator.

For every role it records PID/start ticks, executable, argv, selected
environment, cwd, and loaded mappings.  `/proc` selection requires the exact
private ROS master URI, Gazebo master URI, and runtime marker.  `HOME` remains
under the SSD runtime root; `ROS_HOME` and `ROS_LOG_DIR` may also be under the
owned trial (including `trial/raw`) because the frozen wrapper deliberately
relocates its child ROS logs there.

The runner hook is two phase.  Its first audit runs at the existing adapter
snapshot point and deliberately leaves the gate stopped.  A second audit runs
only at entry to the frozen `_wait_for_terminal`, after READY, runtime
snapshots, and RUNNING.  It requires sentinel, first-audit, and second-audit
gate identities to agree on PID/start ticks/target; every critical role must
retain identity and the gate must still be stopped.  It then writes immutable,
atomic, fsynced `runtime-environment.json` and a release token bound to the
sentinel and audit SHA-256 values before sending `SIGCONT`.

On resume, `usercustomize` re-reads PID/start ticks, target, sentinel, audit,
token, and hashes before returning to candidate code, then writes a separate
immutable acknowledgement.  A missing/bad token exits 78 and the temporarily
inserted tools path is restored exactly.  Failed audits never release the gate.
Final acceptance compares t0 with this ordering.  This is an engineering-grade
gate for the controlled single-user host; it does not claim a kernel pidfd
security boundary.

## Analysis environment

The independent prefix is
`/media/lu/P450_PAPER/P450-PAPER/workspaces/analysis-venv`.  It is created from
a clean Conda prefix, not cloned from the contaminated base environment.
Python and the actually imported plotting stack are exact-pinned.  Wheels are
binary-only, hashed, and installed offline with `--require-hashes`; interpreter
and imported versions, file origins, `sys.path`, `pip check`, and package
metadata are recorded.  NumPy's imported and metadata versions must both be
`2.5.0` with exactly one dist-info directory.

Analysis verification uses another `env -i`, never sources ROS, and writes
only `TEST_ONLY` CSV/PDF/PNG artifacts under the SSD workspace.  These are
explicitly not paper results.

## One-shot acceptance

After all static/offline checks pass, the launcher creates one unique trial for
`task_aware / clear_nominal_side_up / benchmark`.  No automatic retry exists.
Acceptance independently validates the frozen manifest, hashes, source and
input identities, preflight/runtime audit, paper grade, E2E retrieval, physical
lift, teardown, ports, process remnants, SSD-only artifacts, disk deltas, and
absence of a clean-environment Gazebo crash.  Any failure yields `BLOCKER` and
does not start another trial.
