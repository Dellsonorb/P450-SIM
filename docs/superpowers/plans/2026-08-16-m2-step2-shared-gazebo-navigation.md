# M2 Step 2 Shared-Gazebo P450-to-BUNKER Implementation Plan

> **For Codex:** Follow this plan task-by-task with red-green-refactor.  Do not
> modify `/home/lu/navCarProject_ws/bunker_aubo_ws`; it is the frozen Ground
> authority at `72bea5b`.

**Goal:** Prove one real P450 RGB-D measurement can drive the frozen Ground
Approach and navigation stack to a stable stop in one Noetic/Gazebo 11 world.

**Architecture:** Extend only `aerial_ground_bridge` with a generated Noetic
Ground compatibility overlay, an exact-key one-shot relay, a sampling/preflight
gate, a shared-world launch composition, and an evidence monitor.  The relay is
armed before the M1 mission starts.  M1 mission state is remapped through the
gate so `SAMPLING` reaches frozen M1 perception only after actual D435
visibility and geometry checks pass.

**Tech Stack:** Ubuntu 20.04, ROS Noetic, Gazebo 11, Prometheus/PX4 SITL,
Python 3, rospy/tf2, move_base, frozen Ground Python/C++ sources, unittest,
rostest.

---

## Task 1: Freeze and overlay provenance contract

**Files:**

- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/ground_overlay.py`
- Create: `Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py`
- Create: `Modules/aerial_ground_bridge/config/ground_overlay.yaml`
- Test: `Modules/aerial_ground_bridge/test/test_ground_overlay.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

1. Write failing tests requiring exact Ground path/commit, clean worktree,
   selected-package allowlist, deterministic source hash, and fail-closed
   provenance errors.
2. Run:

   ```bash
   PYTHONDONTWRITEBYTECODE=1 python3 -m unittest \
     Modules/aerial_ground_bridge/test/test_ground_overlay.py
   ```

   Confirm the new module is missing.
3. Implement pure provenance and allowlist helpers.  The selected set is only
   the resource/plugin packages needed for BUNKER+AUBO+AG95, planar drive,
   Approach, move_base, and rear-heading gate.
4. Implement the builder so it creates symlinks only under ignored
   `build/m2_ground_noetic_overlay`, initializes a Noetic catkin workspace, and
   never writes into the Ground repository.
5. Re-run the unit test and verify a dry-run manifest records Ground HEAD,
   selected paths, hashes, Noetic/Gazebo versions, and intended build command.

## Task 2: Exact-key, post-arm one-shot relay

**Files:**

- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/one_shot.py`
- Create: `Modules/aerial_ground_bridge/scripts/one_shot_relay_node.py`
- Create: `Modules/aerial_ground_bridge/config/one_shot_relay.yaml`
- Test: `Modules/aerial_ground_bridge/test/test_one_shot.py`
- Test: `Modules/aerial_ground_bridge/test/test_one_shot_ros_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

1. Write failing pure tests for `DISARMED -> ARMED -> FORWARDED`, exact
   `(secs,nsecs,source_seq)` pairing, pre-arm rejection, wrong state/reason,
   wrong calibration/frame, expiry, out-of-order pose/status, exactly one
   forward, and later `DUPLICATE_IGNORED` records.
2. Run both tests and confirm failure before implementation.
3. Implement a pure state machine with bounded caches and immutable forwarded
   source key.
4. Implement the ROS adapter:
   - input `/ground_pick/known_brick_pose`;
   - status input `/ground_pick/aerial_bridge/status`;
   - output `/m2/approach_known_brick_pose`, non-latched;
   - audit `/m2/one_shot_relay/status`, latched;
   - arm service `/m2/one_shot_relay/arm`.
5. Ensure the arm call clears caches and uses ROS time.  The published pose is
   a deep copy retaining source frame, timestamp, sequence, and pose.
6. Re-run tests until green.

## Task 3: Geometry and sampling preflight gate

**Files:**

- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/preflight.py`
- Create: `Modules/aerial_ground_bridge/scripts/shared_world_preflight_gate.py`
- Create: `Modules/aerial_ground_bridge/config/m2_step2_scenario.yaml`
- Test: `Modules/aerial_ground_bridge/test/test_preflight.py`
- Test: `Modules/aerial_ground_bridge/test/test_preflight_ros_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

1. Write failing tests for model separation, BUNKER-to-Brick range, positive
   optical depth, image projection with margins, depth limits, relay-armed
   requirement, and fail-closed status.
2. Implement pure geometry helpers and scenario parsing for the single
   `front_clear_3m` scene.
3. Implement the gate to:
   - consume remapped raw M1 state `/m2/raw_viewpoint_state`;
   - pass non-sampling audit states;
   - on raw `SAMPLING:center_low`, query current Gazebo model states, camera
     info, camera TF, and relay state;
   - publish `SAMPLING:center_low` on `/m1/viewpoint_state` only after all
     checks pass;
   - otherwise publish explicit `FAILED` status and never enable sampling.
4. Add a coordinator service/path that completes initial geometry checks,
   arms the relay, waits for `ARMED`, and only then calls the frozen M1 mission
   start service.
5. Re-run tests until green.

## Task 4: Shared Gazebo 11 world and frozen Ground launch wrapper

**Files:**

- Create: `Modules/aerial_ground_bridge/worlds/m2_step2_shared.world`
- Create: `Modules/aerial_ground_bridge/launch/m2_step2_shared_world.launch`
- Create: `Modules/aerial_ground_bridge/launch/frozen_ground_navigation_noetic.launch`
- Create: `Modules/aerial_ground_bridge/launch/p450_m1_existing_gazebo.launch`
- Create: `Modules/aerial_ground_bridge/config/m2_step2_viewpoint.yaml`
- Test: `Modules/aerial_ground_bridge/test/test_shared_launch_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

1. Write failing XML/source contract tests that require exactly one
   `empty_world.launch`, one ROS master assumption, Gazebo 11 world with Brick
   at `(3,0)`, frozen Ground node executables/config, Approach input remapped to
   `/m2/approach_known_brick_pose`, explicit calibration publisher, M1 mission
   state remap, and relay/preflight ordering.
2. Assert forbidden packages/nodes are absent: Ground discovery/perception,
   `ground_pick_orchestrator`, MoveIt, refine gate, and brick pick.
3. Implement the world and launch wrappers.  Start Prometheus/PX4/P450 through
   the official underlying `sitl_px4_outdoor.launch` with
   `vehicle:=p450_D435i`, omitting the parent launch's legacy unscoped
   `base_link` camera TF publishers that conflict with BUNKER.  Start Gazebo
   once in the M2 launch; the frozen M1 `world_tf_bridge` remains the sole UAV
   camera TF authority.
4. Spawn the frozen BUNKER+AUBO model at the origin with navigation laser and
   mobile-base plugin enabled, controllers disabled, and camera disabled.
5. Load frozen move_base and safety-gate configs and run frozen Approach with
   only its existing `input_topic` parameter overridden.
6. Re-run contract tests and `roslaunch --files`/XML checks until green.

## Task 5: Evidence monitor and acceptance logic

**Files:**

- Create: `Modules/aerial_ground_bridge/src/aerial_ground_bridge/step2_metrics.py`
- Create: `Modules/aerial_ground_bridge/scripts/m2_step2_smoke_monitor.py`
- Create: `Modules/aerial_ground_bridge/launch/m2_step2_smoke.launch`
- Test: `Modules/aerial_ground_bridge/test/test_step2_metrics.py`
- Test: `Modules/aerial_ground_bridge/test/test_step2_monitor_contract.py`
- Modify: `Modules/aerial_ground_bridge/CMakeLists.txt`
- Modify: `Modules/aerial_ground_bridge/package.xml`

1. Write failing tests for wrapped yaw error, TF output comparison, continuous
   stop-window evaluation, stage timing, exactly-one-forward acceptance, at
   least one duplicate ignored, and required evidence fields.
2. Implement the pure metrics and acceptance result.
3. Implement the monitor to record M1 pose/quality, bridge pose/status,
   calibration, source key, relay history/counts, Approach pose/history,
   `/cmd_vel`, `/odom`, Gazebo final model states, TF at measurement time, and
   timings.
4. On `ARRIVED`, require both commanded and measured speeds under thresholds
   for the complete settle interval.  Write JSON atomically and exit nonzero on
   any missing evidence or mismatch.
5. Add provenance: current M2 commit/tree hash, frozen Ground HEAD/source hash,
   overlay manifest hash, environment versions, command, and artifact hashes.
6. Re-run tests until green.

## Task 6: Build and diagnose the Noetic compatibility overlay

**Files:**

- Modify only M2 overlay/wrapper files if compatibility failures occur.
- Do not modify any file under `/home/lu/navCarProject_ws/bunker_aubo_ws`.

1. Snapshot Ground HEAD/status/hash before build.
2. Generate the overlay and build the allowlisted packages under Noetic with
   tests disabled for the compatibility build.
3. Inspect all compiler/plugin errors using root-cause-first debugging.
4. Apply the smallest wrapper/overlay-only compatibility adjustment and add a
   regression test before each fix.
5. Verify plugin loading with Gazebo 11 and validate `/odom`, `/scan`,
   `/move_base`, costmaps, and heading-gate state.
6. Recheck Ground HEAD/status/hash is unchanged.

## Task 7: Run the single real shared-world smoke

**Files:**

- Create: `Modules/aerial_ground_bridge/scripts/run_m2_step2_smoke.bash`
- Create evidence under:
  `Modules/aerial_ground_bridge/docs/results/m2_step2_shared_world/<run_id>/`
- Modify: `Modules/aerial_ground_bridge/README.md`

1. Run all M1 and M2 focused unit/contract tests; do not run Ground matrices or
   full Ground regression.
2. Launch the one shared-world smoke headlessly first.
3. Confirm the topic chain contains no manual coarse-pose publisher and no
   forbidden Ground downstream nodes.
4. Require real RGB-D frames, M1 `VALID`, bridge `PUBLISHED`, one relay forward,
   later duplicate audit, Approach generation/navigation/`ARRIVED`, and stable
   stop.
5. If the smoke fails, diagnose and make only minimal M2 wrapper/overlay fixes;
   do not weaken acceptance thresholds.
6. Run once with Gazebo GUI when rendering/display is available and capture
   P450, Brick, and BUNKER in the same world.
7. Generate summary/manifest with artifact hashes and verify every result is
   bound to the tested source and overlay.

## Task 8: Final verification and commit

1. Run focused tests again from a clean process.
2. Verify:

   ```bash
   git -C /home/lu/navCarProject_ws/bunker_aubo_ws rev-parse HEAD
   git -C /home/lu/navCarProject_ws/bunker_aubo_ws status --short
   git diff --check
   git status --short
   ```

3. Inspect the launch graph and evidence for forbidden Refine/Pick/MoveIt or
   Ground-perception activity.
4. Review the complete diff for accidental M1/M2 Step 1 changes.
5. Commit source/tests first, then commit the fresh evidence if it is generated
   from that exact source commit or record the dirty source hash explicitly.
6. Report actual topics, source key, TF, poses, errors, stop window, timings,
   visualization evidence, commits, and `READY`/blocker for M2 Step 3.
