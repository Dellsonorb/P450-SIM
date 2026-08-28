# Clean Reproduction Infrastructure Repair Design

## Scope and invariants

This repair is external to the frozen scientific candidate
`6809c15e3919d1aa3acb6518ad61c49e4150435f`.  The candidate checkout,
canonical scenario, Ground source, M1/M2/M4/M5 algorithms, RBP semantics,
metrics, weights and safety thresholds remain byte-for-byte unchanged.

All mutable source, build products and evidence live below
`/media/lu/P450_PAPER/P450-PAPER`.  The failed paper trial and all of its
checksums remain immutable.  This phase may run one gate-held infrastructure
bootstrap, but it must not release t0 or run a paper smoke, Pilot or Formal
matrix.

The runtime/evidence tools used by the failed attempt are also retained at
their original paths because that attempt records their hashes.  Repairs are
made in the versioned external tool root
`workspaces/runtime-tools-infrastructure-repair-20260828` and versioned
operator/verifier files inside this repair evidence directory.  A future
smoke, if separately authorized, must bind those new paths and hashes.

## A. Logical Gazebo process contract

The Noetic `gazebo_ros/gzserver` executable is a shell wrapper whose final
command starts, but does not `exec`, the native Gazebo server.  One valid
logical server therefore contains exactly:

1. one trial-owned wrapper with the exact canonical wrapper script and stable
   world argument;
2. one trial-owned native payload whose `/proc/<pid>/exe` resolves to the
   canonical `/usr/bin/gzserver` payload and whose argv contains the exact
   stable world;
3. a payload ancestry chain reaching the wrapper identity;
4. equal non-zero process group and session identifiers; and
5. wrapper start ticks no later than payload start ticks.

The auditor records both identities but counts only the native payload as the
`gzserver` runtime role.  It also scans the unfiltered host process set for
native Gazebo payloads.  A second native payload, a foreign/stale native
payload, a missing wrapper or a broken ancestry/PGID/SID relationship blocks
release.  Text in argv never establishes native payload identity.

## B. Runtime plugin contract

The plugin contract is derived from the actual frozen launch chain and model
inputs, not from a repository-wide filename search.  It records active
`<plugin filename=...>` consumers from:

- the P450+D435i+MID360 Jinja model and its active GPS/D435i includes;
- the exact Ground URDF produced by the frozen Noetic adapter arguments;
- the rendered stable world used by `clear_nominal_side_up`; and
- the Gazebo/PX4 launch command itself for server/system plugins.

Each unique library is classified as `REQUIRED`, `OPTIONAL` or `UNUSED` with
consumer evidence, source package, build target, expected search roots,
resolved path, ELF identity, dependencies and runtime requirement rationale.
Only active consumers in the exact launch/model closure are `REQUIRED`.

## C. Clean plugin builds

Missing PX4 plugins are built through the existing clean SSD PX4 CMake target
`sitl_gazebo`, producing under
`workspaces/dependencies/px4/build/amovlab_sitl_default/build_gazebo`.
The Livox plugin is configured directly from the frozen package source into a
new SSD build directory and writes its devel-space library into
`workspaces/clean-6809c15/devel/lib`.  Ambient ROS/Conda/build variables are
discarded before both builds.  No library may be copied or linked from a
historical home-directory workspace.

## D. ELF and path verification

For every `REQUIRED` library the audit records `file`, ELF class/machine,
`DT_NEEDED`, `ldd`, RPATH and RUNPATH.  Acceptance requires zero unresolved
dependencies and zero project-specific resolved paths/RPATH entries below a
forbidden historical root.  System dependencies under `/lib`, `/usr` and
`/opt/ros/noetic`, and project outputs under the paper root, are allowed.

## E. Gate-held dynamic bootstrap

The bootstrap uses the same env-i-equivalent allow-list and exact frozen
wrapper as the paper runner, but an external infrastructure supervisor keeps
the sole t0 authority stopped.  It waits only for roscore, gzserver, P450,
PX4, MAVROS, active required plugin load, and the basic D435/MID360 sensor
topics.  It never writes a release token.  On success or failure it terminates
the owned process group and independently verifies process and port teardown.
Any task state beyond pre-trial, P450 arming/takeoff, navigation, refine,
planning, pick or lift is a bootstrap failure.

## F. Evidence-tool contracts

Pipeline logging snapshots the whole `PIPESTATUS` array atomically before any
assignment.  The producer exit status remains authoritative when `tee`
succeeds; a logging failure also fails the wrapper.

Artifact indexing follows the frozen producer contract: regular files are
hashed, symlinks are audited separately.  Every symlink must resolve, remain
inside the declared paper/clean root and point at the expected candidate
source.  The manifest adapter value is the schema adapter (`task_aware`), not
the process-record name (`task_aware_frozen_baseline`).  The adapter command
must resolve inside the declared clean SSD candidate root.

## G. Readiness decision

`READY_FOR_ONE_PAPER_SMOKE` is emitted only if infrastructure tests, plugin
contract, all required builds, ELF/ldd/RPATH, hermetic preflight, host history,
GT, RBP, candidate/source locks, the gate-held bootstrap and teardown all
pass.  Otherwise the only state is `BLOCKER`.  This phase never consumes that
future paper smoke authorization.
