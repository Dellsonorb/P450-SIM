# Clean Reproduction Infrastructure Repair Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove the two verified clean-reproduction infrastructure blockers and produce a fail-closed, gate-held readiness decision without running a paper smoke.

**Architecture:** Keep candidate `6809c15` and the prior attempt's tool paths immutable; fork the external tools to `workspaces/runtime-tools-infrastructure-repair-20260828`.  Model Gazebo wrapper/payload identities explicitly, derive and build the exact runtime plugin closure, verify every shared object, then run one mission-gated bootstrap and aggregate immutable readiness evidence.

**Tech Stack:** Python 3.8 `unittest`, Linux `/proc`, Bash, ROS Noetic, Gazebo 11, PX4 CMake/Ninja, catkin/CMake, ELF `file`/`readelf`/`ldd`, JSON/SHA-256.

---

### Task 1: Seal the pre-repair state and fix Gazebo process identity

**Files:**
- Modify: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/process_audit.py`
- Modify: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/runtime_entry.py`
- Modify: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/runner_hooks.py`
- Modify: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_process_audit.py`
- Modify: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_runner_hooks.py`
- Test: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_launcher.py`

- [ ] Record candidate HEAD/status, old failed-trial tree digest, current tool lock and disk state in the new evidence directory.
- [ ] Add failing tests for wrapper+one payload, two native payloads, foreign native payload, argv-only impostor, and broken ancestry/PGID/SID.
- [ ] Run `PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.test_process_audit tests.test_runner_hooks tests.test_launcher -v` and confirm the new tests fail for the intended classifier defects.
- [ ] Add exact wrapper/payload paths to `RuntimeRequirements`, classify them only by canonical `/proc` executable/script identity plus exact world, and retain both candidate lists in audit evidence.
- [ ] Pass both trial-filtered and host-wide process snapshots into the audit; enforce unique native payload, no foreign payload, ancestry, PGID, SID and start-tick contracts.
- [ ] Re-run the focused tests and the entire runtime-tools suite; require zero failures.

### Task 2: Derive the actual runtime plugin contract

**Files:**
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/plugin_contract.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/bin/audit_runtime_plugins.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_plugin_contract.py`
- Output: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/runtime-plugin-contract.json`

- [ ] Add failing fixture tests proving commented/unused plugins are excluded, active includes are followed, duplicate consumers collapse to one library, and missing `REQUIRED` libraries block while `OPTIONAL`/`UNUSED` do not.
- [ ] Implement active XML/Jinja plugin extraction and explicit launch-closure inputs for the frozen P450, Ground URDF and stable world.
- [ ] Resolve libraries against only system, clean devel, Ground overlay and clean PX4 build roots; record consumer line, source package, CMake target and requirement class.
- [ ] Run the contract against the exact scenario and atomically write the JSON; require every active consumer to be classified.

### Task 3: Build missing required plugins on the SSD

**Files:**
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/bin/build_required_plugins.bash`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_build_contract.py`
- Output: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/plugin-build-manifest.json`

- [ ] Add failing static tests that reject output/build/source paths outside the paper root, historical library copies/symlinks, and a build manifest without exact source SHA/target/compiler/output SHA.
- [ ] Build PX4 `sitl_gazebo` from the pinned SSD PX4 source/build tree with a clean allow-listed environment.
- [ ] Configure and build `livox_laser_gazebo_plugins` from the frozen candidate source in a new SSD build directory, targeting the existing clean devel space.
- [ ] Record commands, toolchain versions, source/submodule SHA, build target, output path and SHA-256; do not modify either source tree.
- [ ] Re-run the plugin contract and require `required_missing_count == 0`.

### Task 4: Audit shared-library closure

**Files:**
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/elf_audit.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_elf_audit.py`
- Output: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/shared-library-audit.json`

- [ ] Add failing tests for unresolved `ldd` entries, forbidden RPATH/RUNPATH, forbidden resolved project dependencies, non-ELF output and allowed system/SSD dependencies.
- [ ] Implement bounded `file`, `readelf -h/-d` and `ldd` collection for every required resolved library.
- [ ] Run the audit and require x86-64 ELF identity, zero `not found`, and zero historical project path hits.

### Task 5: Repair pipeline and provenance contracts

**Files:**
- Create: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/operator/run_one_paper_smoke_v2.bash`
- Create: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/verifier/postflight_verifier_v2.py`
- Create: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/tests/test_postflight_verifier_v2.py`
- Create: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/tests/test_pipeline_status.bash`

- [ ] Add RED tests for producer failure with successful `tee`, producer success, broken symlink, escaping symlink, adapter outside the candidate root and adapter inside the candidate root.
- [ ] Snapshot `PIPESTATUS` atomically and make producer or logger failure authoritative.
- [ ] Align regular-file hashing with the frozen producer, add an independent strict symlink audit, use schema adapter `task_aware`, and bind the process command to the declared clean candidate root.
- [ ] Run Bash syntax/tests and the complete postflight verifier suite.

### Task 6: Implement and run the gate-held dry bootstrap

**Files:**
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/bootstrap.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/bin/run_infrastructure_bootstrap.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_bootstrap.py`
- Output: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/bootstrap-runtime-audit.json`

- [ ] Add failing tests proving no release token is written, mission-state/takeoff/navigation/manipulation evidence blocks, required topics and plugin-load evidence are mandatory, and teardown failure blocks.
- [ ] Start the exact frozen baseline wrapper under the hermetic SSD environment in a new process/session while the existing pre-t0 hook keeps the sole gate stopped.
- [ ] Verify roscore, logical gzserver, P450 model, PX4, MAVROS, D435 RGB/depth/camera-info and MID360 topics; scan native Gazebo logs for loader errors.
- [ ] Terminate only the owned session, verify all owned processes/private and fixed ports are gone, and atomically seal the bootstrap audit.

### Task 7: Aggregate the pre-smoke readiness gate

**Files:**
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/hermetic_runtime/readiness.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/bin/verify_pre_smoke_readiness.py`
- Create: `workspaces/runtime-tools-infrastructure-repair-20260828/tests/test_readiness.py`
- Output: `workspaces/final-freeze-evidence/infrastructure-repair-6809c15-20260828/pre-smoke-readiness.json`

- [ ] Add RED tests that independently fail each required input: logical duplicate, plugin missing, unresolved dependency, history hit, GT consumer, source/lock drift, dirty candidate, bootstrap/task-boundary violation and teardown residue.
- [ ] Aggregate only immutable JSON/hash evidence, emit exactly `READY_FOR_ONE_PAPER_SMOKE` or `BLOCKER`, and seal the evidence bundle with SHA-256.
- [ ] Run the complete runtime/evidence test suites, candidate 656-test regression, GT/RBP/source-lock checks, disk/status checks and an independent code review.
- [ ] Confirm the old failed trial digest is unchanged and no paper smoke/Pilot/Formal artifact was created.
