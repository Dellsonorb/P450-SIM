# P450 Rectangle Mapping Demo Design

## Goal

Provide a repeatable single-UAV simulation mission in which a P450 flies one 4 m by 4 m ENU rectangle at 1.5 m, uses PX4/GPS for flight control, treats Mid360 plus FAST-LIO as the primary mapping chain, treats the D435i OctoMap as an auxiliary comparison, returns to the start, lands, and saves evaluation artifacts.

## Architecture

The existing `sitl_p450_sensor_mapping.launch` remains the sensor and mapping composition root. A new `p450_rectangle_mapping` ROS node publishes only official Prometheus `UAVSetup` and `UAVCommand` messages; `uav_control_main` remains responsible for converting those commands into MAVROS/PX4 setpoints. FAST-LIO never feeds the flight controller in this first baseline.

The complete demo launch composes four existing boundaries:

1. Gazebo, PX4 SITL, MAVROS, P450 D435i/Mid360 model, FAST-LIO and both OctoMap servers.
2. `uav_control_main_outdoor.launch` with mission-specific 0.5 m/s limits.
3. The rectangle mission node.
4. Per-run recording and map-save logic owned by the mission node.

## Mission State Machine

The route is `(0,-1,1.5) -> (4,-1,1.5) -> (4,3,1.5) -> (0,3,1.5) -> (0,-1,1.5)` in ENU with yaw zero. It remains exactly 4 m by 4 m, while the configurable `route_origin_y=-1` default keeps the aircraft clear of the official `planning_easy.world` cylinder at `(3,0)`. The node waits for MAVROS connection, valid Prometheus odometry, GPS 3D fix, control-state messages, recent Mid360 messages and recent FAST-LIO odometry before arming.

States are `PREFLIGHT`, `ARMING`, `ENTER_COMMAND_CONTROL`, `TAKEOFF`, `WAYPOINT`, `LANDING`, `SAVING`, `COMPLETE`, and `ABORTED`. Arrival requires position error no greater than 0.30 m continuously for 2 seconds. Takeoff, each waypoint and landing have 30-second timeouts. Loss of connection, localization or control during flight stops new waypoint progression, commands a hover when control is still available, and then requests landing. A private `~abort` Trigger service requests the same safe termination path.

## Outputs

Each run creates `~/.ros/p450_rectangle_mapping/<timestamp>/` containing:

- `mission.yaml`: resolved mission parameters.
- `mission_events.csv`: state transitions and reasons.
- `trajectory.csv`: synchronized Prometheus/PX4, FAST-LIO and Gazebo positions.
- `metrics.yaml`: completion, timing, closure errors and aligned FAST-LIO trajectory RMSE.
- `rectangle_mapping.bag`: selected state, trajectory, command, registered point-cloud and OctoMap topics.
- `mid360_map.pcd`: FAST-LIO accumulated cloud saved through a new Trigger service.
- `mid360_octomap.bt` and `d435i_octomap.bt`: maps saved with `octomap_saver`.

Raw D435i depth cloud recording is disabled by default to control disk use. It can be enabled by launch argument.

## FAST-LIO Save Interface

FAST-LIO gains a `~save_pcd` Trigger service. When PCD accumulation is enabled, the service reads the current `pcd_save_path` parameter and writes the accumulated registered cloud without stopping FAST-LIO. Existing shutdown saving remains supported. File-system errors return a failed service response instead of terminating the mapper.

## Evaluation

The mission records route start and return samples. PX4, Gazebo and FAST-LIO closure errors are the Euclidean distance between their respective start and return positions. FAST-LIO versus Gazebo RMSE uses timestamp-nearest samples and rigid SE(3) alignment without scale. Metrics also include completed waypoints, mission duration, timeout/health failure reason, and whether each requested artifact was saved.

## Verification

Pure Python unit tests cover waypoint construction, continuous dwell arrival, timeout/abort transitions, rigid trajectory alignment and metric generation. Static tests cover launch composition and parameter wiring. Catkin builds validate the Python installation and the modified FAST-LIO service. Runtime acceptance requires one complete automated flight, safe disarm, nonzero sensor rates, five completed route points and all required artifacts.
