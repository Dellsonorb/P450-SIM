# M2 P450-to-Ground TF-native Bridge Design

## Scope

M2 Step 1 converts a quality-gated P450 brick estimate into the existing
Ground coarse-pose contract:

`P450 Brick Pose(world) -> timestamped TF lookup -> Brick Pose(odom) -> /ground_pick/known_brick_pose`

The implementation is a new independent ROS Noetic package. All Ground-only
packages under `/home/lu/navCarProject_ws/bunker_aubo_ws` remain byte-for-byte
unchanged. The bridge does not launch or trigger Approach, Navigation, Refine,
Pick, fusion, LiDAR processing, or RL.

## Interfaces

Inputs:

- `/m1_aerial_brick_pose/brick_pose`, `geometry_msgs/PoseStamped`, required
  frame `world`;
- `/m1_aerial_brick_pose/quality_status`, JSON `std_msgs/String`;
- `/m1/viewpoint_state`, `std_msgs/String`, audit/debug input only; it never
  gates publication.

Outputs:

- `/ground_pick/known_brick_pose`, `geometry_msgs/PoseStamped`, frame `odom`,
  non-latched;
- `/ground_pick/aerial_perception_quality`, the source quality JSON forwarded
  unchanged;
- `/ground_pick/aerial_bridge/status`, JSON `std_msgs/String`, latched, with
  `state`, `reason`, source stamp/sequence, reception time, publication time,
  source frame, target frame, and calibration identifier.

The output type, topic, and `odom` frame match the frozen Ground orchestrator's
existing coarse-pose input. M2 smoke tests use a passive subscriber and never
start the Ground orchestrator.

## Measurement correlation

The existing M1 pose and quality are emitted from the same synchronized RGB-D
callback, but the quality JSON does not yet expose the image identity. M2 adds
only backward-compatible metadata to M1:

- `PoseStamped.header.stamp` remains the synchronized color measurement stamp;
- `PoseStamped.header.seq` is the sequence assigned by `rospy` when that pose
  is serialized; `quality_status.source_seq` records that exact emitted value.
  The original synchronized color sequence is retained separately as
  `quality_status.source_image_seq` for audit;
- `quality_status.measurement_stamp_secs` and
  `quality_status.measurement_stamp_nsecs` are copied from that exact ROS
  timestamp (`measurement_stamp` may also be retained as a human-readable
  floating-point convenience field);
- `quality_status.source_seq` is the exact received PoseStamped sequence
  integer.
- `quality_status.viewpoint` is captured in that same RGB-D callback and is
  therefore the authoritative view identity.

The bridge stores pose and quality messages by the exact tuple
`(stamp.secs, stamp.nsecs, source_seq)`. It publishes only when one `VALID`
quality entry and one pose have the same tuple and their reception times are
within the configured pairing window. Arrival order is irrelevant. Unmatched
entries expire without publication. Position/yaw values in `VALID` quality
must also agree with the pose within small configured tolerances, preventing a
forged or incorrectly paired identity from passing.

## Frame model and calibration

The TF chain is explicit:

`world -> map -> odom -> base_link`

- `world` is the P450/Gazebo global frame.
- `map` is the shared aerial-ground global localization frame.
- `odom` is the Ground navigation frame already used by its costmaps and
  coarse-pose input.
- The bridge calls `lookup_transform(target='odom', source='world',
  time=brick_pose.header.stamp)`; it never requests `Time(0)`.

No transform defaults are embedded in the bridge. A separate static calibration
publisher requires a YAML file containing all frame names, both transforms,
and non-empty audit metadata: `calibration_id`, `calibration_source`, and
`valid_for`. Missing fields, non-finite values, non-normalizable quaternions,
or non-planar roll/pitch are fatal.

The shared-Gazebo smoke file explicitly records zero translations/yaws for
`world -> map` and `map -> odom`, because the frozen BUNKER planar plugin
publishes Gazebo world XY/yaw directly as `odom`. This is an explicit audited
simulation calibration, not an implicit identity fallback. Real deployment
must replace this file with transforms supplied by the localization system.

## Validation and rejection

A candidate is rejected without publishing `/ground_pick/known_brick_pose` if
any of the following is true:

- source frame is missing or not exactly the configured trusted `world` frame;
- stamp is zero, older than `max_pose_age`, or farther in the future than
  `future_tolerance`;
- stamp/sequence has already been published;
- position or quaternion contains NaN/Inf;
- quaternion norm is invalid, or input roll/pitch exceeds the planar tolerance;
- no matching `VALID` quality tuple exists or quality values disagree with
  pose;
- timestamped `odom <- world` TF lookup fails;
- the returned transform is non-finite, non-normalizable, or non-planar.

The valid output preserves the source measurement timestamp. ROS assigns the
output `PoseStamped.header.seq` as the bridge publisher's transport sequence;
bridge status records both the original `source_seq` and the actual
`output_seq` so the conversion remains auditable without misusing ROS Header
semantics. Its orientation is normalized to a yaw-only quaternion in `odom`. Receipt and
publication wall times appear only in bridge status, never in the measurement
header. Staleness, future tolerance, pairing, and cache expiry use ROS time;
wall time is never an acceptance input. The latest `/m1/viewpoint_state` is
copied into status solely for audit/debug and cannot reject a measurement.

## Implementation units

- `bridge_core.py`: pure tuple correlation, finite/quaternion checks, staleness,
  planar yaw transformation, and rejection decisions.
- `aerial_ground_bridge_node.py`: ROS subscribers, bounded timestamped TF2
  lookup, output/status publishers, and cache expiry timer.
- `calibration.py`: strict YAML schema and planar transform validation.
- `calibration_tf_publisher.py`: audited static `world -> map -> odom`
  publication.
- launch/config files: production bridge launch has no calibration fallback;
  simulation smoke launch explicitly loads the audited shared-Gazebo file.
- unit and ROS runtime tests: valid transform plus stale, invalid, and missing-TF
  rejection cases.

## Smoke acceptance

Only lightweight smoke verification is required:

1. Launch M1 and the M2 bridge with explicit shared-Gazebo calibration.
2. Stop after the first quality-gated P450 brick pose.
3. Verify one `/ground_pick/known_brick_pose` message has frame `odom`, the
   exact source stamp/sequence, finite normalized yaw, and the expected TF
   transformed coordinates.
4. In a bounded runtime test, verify stale pose, invalid pose, and missing TF
   each produce a named rejection status and no Ground pose publication.
5. Confirm the frozen Ground workspace remains clean at commit `72bea5b`.
