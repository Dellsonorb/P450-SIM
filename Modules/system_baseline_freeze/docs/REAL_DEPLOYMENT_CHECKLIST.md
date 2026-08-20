# Real Hardware Interface Audit and Checklist

No real hardware was started. Package discovery was performed in the current
ROS Noetic environment and re-audited for the 2026-08-20 simulation freeze.

## Driver replacement map

| Subsystem | Simulation input/output | Intended real boundary | Current host state |
|---|---|---|---|
| P450 localization | `/uav1/prometheus/ground_truth` -> UAV TF | PX4/MAVROS local odometry plus audited global alignment | `mavros` installed; real localization wrapper/calibration not configured |
| P450 D435i | `/uav1/camera/{color,depth}/*` | `realsense2_camera`, remap raw RGB/depth/CameraInfo and optical TF | `realsense2_camera` installed; device/calibration not tested |
| P450 MID360 | `/m5/aerial_points` PointCloud2, `uav1/lidar_link` | Livox driver PointCloud2 with per-measurement TF to world | neither `livox_ros_driver` nor `livox_ros_driver2` installed |
| BUNKER | `/cmd_vel`, `/odom`, `/scan` | AgileX BUNKER base/UGV driver and 2-D LiDAR | `bunker_base`/`bunker_msgs` not installed |
| Ground D435i | `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, CameraInfo | RealSense topics or remaps preserving encodings and optical frames | RealSense ROS package installed; device not tested |
| AUBO i5 | `arm_controller/follow_joint_trajectory` | AUBO driver exposing a compatible trajectory controller/action | `aubo_driver`/`aubo_msgs` not installed |
| AG95 | `gripper_controller/follow_joint_trajectory` plus Gazebo contacts | DH driver/action plus position, force/current and fault feedback adapter | no AG95 driver package discovered |

FAST-LIO configs in this tree expect `/livox/lidar` and `/livox/imu`, but the
M5 mapper itself requires `sensor_msgs/PointCloud2`. Confirm the selected Livox
driver mode or add a format adapter; do not feed a Livox Custom message into
M5 by remap alone.

## Preflight checklist

- [ ] Install and pin Livox, BUNKER, AUBO and AG95 drivers.
- [ ] Record firmware, driver commits and ROS message types.
- [ ] Calibrate `base_link -> camera/lidar` extrinsics and store calibration IDs.
- [ ] Establish PTP/PPS or a measured time-sync policy; test stale/future gates.
- [ ] Define and audit `world/map/odom` origins; never default to identity.
- [ ] Confirm D435 RGB/depth intrinsics, encodings and depth registration.
- [ ] Record representative real RGB-D data with the Brick, BUNKER and AUBO in
      view; measure frontend false-positive/rejection behavior before motion.
- [ ] Confirm MID360 PointCloud2 frame, point timestamps and minimum rate.
- [ ] Confirm BUNKER `/scan`, `/odom`, `/cmd_vel`, covariances and braking.
- [ ] Confirm AUBO trajectory action names, joint order, limits and protective stop.
- [ ] Confirm AG95 maximum physical opening and implement real contact/force qualification.
- [ ] Survey the real collision scene and update only environment geometry/parameters.
- [ ] Add operator E-stop, RC override, geofence and per-stage abort procedures.

## Required staged experiments

1. Sensors and TF only, motors disabled.
2. P450 restrained/offboard bench test, then empty-area takeoff/land.
3. BUNKER navigation without the arm moving.
4. Fixed BUNKER AUBO observation trajectories without an object.
5. Validate the four-stop side-up fixture, then run an AG95 grasp at low speed
   with an instrumented/lightweight target.
6. Ground refine-to-lift with P450 absent.
7. P450 coarse pose to BUNKER approach, no manipulation.
8. Full system only after all prior stages pass with recorded provenance.

At present the replacement is not only topic/parameter work: missing hardware
drivers, time/extrinsic calibration, contact feedback and real-image frontend
validation require implementation. The downstream algorithm interfaces are
reusable and the simulation baseline is ready for this staged preparation, but
the system is not plug-and-play or unattended-operation ready.
