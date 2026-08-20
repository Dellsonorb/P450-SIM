# Sim-to-Real Gap Audit

Freeze date: 2026-08-20. The final Gazebo baseline passed; every item below is
an intentionally open real-hardware validation item, not a simulation failure.

## P450

| Area | Simulation | Real validation still required |
|---|---|---|
| state estimate | Gazebo ground truth drives the dynamic UAV TF | PX4 EKF origin, drift, yaw observability, estimator reset and local/global frame continuity |
| command | Prometheus/PX4 SITL waypoint command | offboard-loss handling, flight mode transitions, geofence, RC override and landing behavior |
| RGB-D | ideal Gazebo D435 RGB/depth with known TF and deterministic registration | exposure, sunlight/IR interference, rolling latency, depth holes, calibration and clock synchronization |
| MID360 | simulated PointCloud2 in `uav1/lidar_link` | Livox packet/PointCloud2 conversion, per-point timing, IMU synchronization, motion distortion and extrinsic calibration |
| latency | mostly ROS/Gazebo scheduling | timestamp source, transport delay, TF cache horizon and end-to-end stale rejection under load |

TF and topic names are isolated behind ROS interfaces. The final M1 frontend
resolved the observed Gazebo red-distractor ambiguity using connected-component
shape selection, but it is calibrated only for the simulated brick appearance.
Real lighting, texture and red distractors still require a labelled-image
evaluation; the frontend may need replacement while retaining the same mask
interface.

## BUNKER

| Area | Simulation | Real validation still required |
|---|---|---|
| odometry | ideal planar plugin integration | track slip, uneven terrain, odom covariance and map localization drift |
| obstacle sensing | Gazebo laser feeds `costmap_2d::ObstacleLayer` | real `/scan` timing, minimum range, self-filtering, blind zones and vibration |
| motion | direct planar response to `/cmd_vel` | controller lag, acceleration limits, braking distance and rear-motion tracking |
| parked manipulation | fixed Gazebo world anchor after stable stop | mechanical brake/track compliance and base movement under AUBO reaction load |

The move_base/rear-heading/costmap boundary is reusable. The world anchor is
simulation-only and must be replaced by a measured stationary condition plus
the real base's braking behavior.

## AUBO i5 and AG95

| Area | Simulation | Real validation still required |
|---|---|---|
| trajectory | MoveIt -> FollowJointTrajectory -> ros_control | driver goal/result semantics, controller latency, protective stop and joint calibration |
| collision | URDF/SRDF + Gazebo contact | cell survey, cable/fixture geometry and safety-rated limits |
| grasp | bounded jaw geometry and bilateral Gazebo contacts | fingertip material, friction, force/current threshold, object compliance and payload torque |
| attachment | simulation-only fixed joint after strict contact guard | no real equivalent; retention must be inferred from force/current/contact and verified after lift |
| load | ideal rigid Brick | mass distribution, payload, wrist torque, acceleration and slip margins |

The 53 mm side-up span is geometrically compatible with the 95.2 mm collision
opening. Two continuous system smokes demonstrated simulation physical
consistency and 0.145 m lifts, not real force or payload qualification. The
four-stop presentation fixture is deliberately manufacturable, but its
tolerances, material and operator loading protocol still need a bench trial.

## What is already isolated

- All perception products use standard Image, CameraInfo, PointCloud2,
  PoseStamped, OccupancyGrid and TF2 boundaries.
- M2 rejects stale/future/invalid/missing-TF input and transforms at the
  original measurement timestamp.
- M5 map and Ground costmap remain independent.
- M4 score evidence cannot override Ground collision hard gates.
- Arm/gripper execution uses trajectory actions rather than Gazebo joint
  configuration services.

## What cannot be closed without hardware

- time synchronization and measured sensor-to-body extrinsics;
- PX4/Ground localization covariance and map alignment;
- MID360/D435 latency and failure behavior;
- BUNKER slip/braking under payload;
- AUBO/AG95 force, contact, payload and emergency-stop behavior;
- durable side-up object presentation using a measured physical fixture; and
- target discrimination on representative real RGB-D recordings.
