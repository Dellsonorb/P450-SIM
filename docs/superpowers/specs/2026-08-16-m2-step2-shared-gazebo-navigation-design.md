# M2 Step 2 P450-to-BUNKER Shared-Gazebo Navigation Design

## Goal

Run one auditable, safe simulation chain in one ROS master and one Gazebo 11
world:

```text
P450 RGB-D -> M1 Brick Pose(world) -> M2 TF Bridge
  -> one-shot relay -> frozen Approach generator
  -> frozen move_base/navigation -> ARRIVED -> stable stop
```

The P450 perception result is the only coarse brick-pose source.  The trial
ends after the BUNKER reaches the generated Approach pose and is stably stopped.
Ground refine, picking, MoveIt, Ground D435 perception, fusion, and learning are
out of scope.

## Frozen Baselines and Authority

- M1 and M2 Step 1 remain frozen on the current
  `feature/m2-aerial-ground-bridge` history.
- `/home/lu/navCarProject_ws/bunker_aubo_ws` at commit `72bea5b` is the
  authoritative Ground implementation.
- Ground source files must remain byte-for-byte unchanged and the Ground
  worktree must remain clean.
- A generated Noetic compatibility overlay may reference the frozen Ground
  source and build it for this M2 shared-world simulation.  It is test
  infrastructure, not a Ground migration or a new Ground baseline.
- Any Gazebo 11 compatibility adjustment must live in M2 overlay or wrapper
  files.  It must not be written back to the Ground repository.

The runner fails closed before build or launch unless the expected Ground
commit, clean worktree, and recorded source hash all match.

## Chosen Architecture

One Noetic ROS master owns one Gazebo 11 server.  The world contains all three
physical entities:

- one P450 with the existing Prometheus D435i model;
- one BUNKER carrying the existing AUBO i5 and AG95 visual/physical model;
- one static red Brick in a clear navigation area.

The Noetic compatibility overlay selects only the frozen Ground runtime
packages and resource packages needed by:

- the BUNKER/AUBO/AG95 description;
- the BUNKER planar-drive Gazebo plugin and odometry;
- the navigation laser;
- move_base and its global/local costmaps;
- the rear-goal heading safety gate;
- the Approach pose generator.

It does not include the Ground perception, initial discovery, Ground mission
orchestrator, MoveIt configuration, visual refine, or picking packages.

M2 owns the shared-world launch composition.  Gazebo is started exactly once.
The P450 launch is decomposed so the Prometheus vehicle, PX4, MAVROS, control,
M1 viewpoint mission, and M1 perception attach to that existing Gazebo rather
than starting a second server.  Frozen Ground nodes are launched through M2
wrappers with their original parameters and code.

## Scenario Geometry and Preflight

The single scenario uses the already validated, unobstructed Ground
`front_center` geometry:

- BUNKER initial pose: `(0.0, 0.0, 0.0)` in `world`;
- Brick nominal pose: `(2.0, 0.0, 0.0265)`, yaw `0.0`;
- P450 observation: a translation of M1 `center_low` that keeps the same
  camera-to-brick geometry, nominally world `(1.30, 0.0, 1.26)`, yaw `0.0`.
  Because Prometheus accepts viewpoint commands in local ENU relative to the
  spawned takeoff origin `(1.30, -1.50)`, the command is explicitly recorded
  as `(0.0, 1.50, 1.05)` rather than silently treating it as a world pose.
  The lower observation height keeps the brick comfortably inside the D435
  image instead of merely visible at the lower border.

Before the viewpoint mission may enter sampling, a preflight check uses Gazebo
model states and the camera model to verify:

- P450, BUNKER, and Brick models all exist;
- initial model footprints/bounding clearances do not overlap;
- the P450 takeoff/viewpoint path has adequate separation from the BUNKER and
  Brick;
- the Brick centre projects inside the D435 color image with a configurable
  pixel margin and positive depth;
- the Brick is within the configured D435 depth range;
- the BUNKER-to-Brick geometry is within the known safe Approach scenario.

Failure leaves the relay unarmed, does not start M1 sampling, publishes an
explicit failure status, and sends no navigation input.

## Calibration and TF

The existing M2 TF-native bridge remains authoritative.  M2 explicitly
publishes and audits:

```text
world -> map -> odom
```

For this shared Gazebo scenario the configured transforms are explicit
identity transforms because the frozen planar-drive plugin defines `odom` from
the same Gazebo world plane.  Identity is a calibrated value with a calibration
ID and provenance, never an implicit fallback.

For every accepted measurement:

- M1 publishes `PoseStamped` in `world` and matching quality metadata;
- the M2 bridge pairs them by `(secs, nsecs, source_seq)`;
- the bridge queries `odom <- world` at the original RGB-D measurement stamp,
  never `Time(0)`;
- the output retains that measurement stamp and is published non-latched on
  `/ground_pick/known_brick_pose` in `odom`.

The smoke monitor independently looks up and records both calibration
transforms and recomputes the expected transformed pose.  Frame, position,
yaw, source key, and timestamp must match the bridge output within configured
tolerances.

## One-Shot Relay

The relay is an independent M2 node between the frozen bridge output and the
frozen Approach input.  It does not change M1, M2 Step 1, or Ground code.

### Arming

- The relay starts in `DISARMED`.
- Preflight completion records an arming ROS time and clears all cached data.
- The relay enters `ARMED` before the M1 viewpoint mission is allowed to start
  or publish a sampling state.
- Inputs with measurement stamps at or before the arming time are rejected as
  pre-arm data.

### Exact Bridge association

The relay listens to both:

- `/ground_pick/known_brick_pose`;
- `/ground_pick/aerial_bridge/status`.

It only forwards a pose when a `PUBLISHED` status with reason `VALID` has the
same exact source key `(measurement_stamp_secs, measurement_stamp_nsecs,
source_seq)` as the pose header.  The status calibration ID, source frame, and
target frame must also match the configured trusted values.  Unpaired inputs
expire and fail closed.

### One-shot behaviour

The first valid post-arm pair is copied once to an M2 relay output consumed by
the frozen Approach node.  Its pose, frame, timestamp, and source sequence are
preserved.  The relay then latches internally into `FORWARDED` for the lifetime
of the run.

Every later valid post-arm pair is not forwarded and produces a
`DUPLICATE_IGNORED` audit record containing its source key.  No timeout or
terminal navigation event rearms the relay.  Rearming requires a new process or
an explicit preflight-controlled arm cycle before sampling.

The frozen Approach node is configured through its existing `input_topic`
parameter to subscribe to the relay output.  No human/manual publisher exists
in the launch graph.

## Lifecycle and Safety

The high-level smoke lifecycle is:

1. verify frozen-source provenance and build the compatibility overlay;
2. start one ROS master and one Gazebo world;
3. spawn Brick, BUNKER, and P450;
4. wait for Gazebo, TF, P450 control, costmaps, move_base, and Approach readiness;
5. perform geometry and D435 visibility preflight;
6. arm the relay and verify `ARMED`;
7. start the single fixed P450 viewpoint mission;
8. wait for M1 `VALID`, bridge `PUBLISHED`, and one relay forward;
9. let the frozen Approach generator select and publish a safe candidate;
10. let frozen move_base and rear-heading safety gate navigate;
11. require Approach `ARRIVED`;
12. require a continuous stable-stop window using both `/cmd_vel` and `/odom`;
13. record evidence and terminate without starting any downstream manipulation.

Any preflight, M1, bridge, relay, Approach, move_base, TF, timeout, or stop
failure makes the smoke fail.  Navigation failures retain the frozen Approach
node's cancel behaviour.  The harness additionally publishes no substitute
pose and never proceeds to another stage after failure.

## Evidence and Metrics

One machine-readable result and a human summary record:

- M1 pose, quality payload, viewpoint, and source key;
- bridge output and `PUBLISHED` status;
- `world -> map -> odom` calibration values and calibration ID;
- independent measurement-time TF lookup and recomputed output;
- relay arming time, forwarded key/count, ignored keys/count, and all relay
  state transitions;
- generated Approach pose, candidate ID, and Approach state history;
- final BUNKER pose from Gazebo and odometry;
- Approach-target XY and yaw error;
- final commanded and measured speed over the stable-stop window;
- preflight geometry/visibility measurements;
- time spent in preflight, aerial acquisition, bridge/relay, navigation, and
  the complete task;
- Git commits, Ground source hash, overlay source hash, environment versions,
  command, and artifact hashes;
- Gazebo evidence showing P450, BUNKER, and Brick in the same world.

The result passes only when there is exactly one relay forward, at least one
later valid measurement is audited as `DUPLICATE_IGNORED`, the Approach state
reaches `ARRIVED`, and both commanded and measured motion remain below the
configured thresholds for the entire settle window.

## Testing Strategy

Development is test-driven:

1. unit tests for source-key parsing, post-arm freshness, exact
   pose/status association, one-shot latching, duplicate audit, and expiry;
2. contract tests for the shared launch graph, forbidden nodes/topics,
   explicit calibration, frozen package selection, and provenance checks;
3. pure metric tests for TF comparison, yaw wrapping, stop-window evaluation,
   and result acceptance;
4. Noetic compatibility overlay build of the minimal Ground set;
5. one headless shared-Gazebo smoke trial;
6. one GUI evidence run if rendering is available, without expanding to a
   scenario matrix or Ground regression suite.

The final readiness statement for M2 Step 3 is `READY` only if the single
shared-world chain passes, evidence is bound to the tested sources, no frozen
source changed, and no Refine/Pick/MoveIt/Ground-perception process was started.
