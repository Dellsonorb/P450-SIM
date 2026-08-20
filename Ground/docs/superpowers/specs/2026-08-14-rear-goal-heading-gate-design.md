# Rear-goal heading gate design

## Scope

Improve the isolated BUNKER navigation demo so a distant goal behind the
vehicle causes an initial in-place turn instead of a long reverse departure.
Reverse motion remains available for nearby manoeuvres and for DWA after the
initial gate releases. Ground-only V0.2 perception/manipulation is unchanged.

## Selected behaviour

A ROS node sits between the existing `move_base` velocity output and the
BUNKER `/cmd_vel` input. `move_base` publishes to a private raw command topic;
the gate alone publishes `/cmd_vel`.

For each active goal, expressed in `odom`, the gate computes distance and the
shortest signed bearing from `base_link` to the goal position.

- Enter `ALIGNING` when distance is greater than 0.5 m and absolute bearing is
  greater than 100 degrees.
- In `ALIGNING`, publish zero linear velocity and rotate along the shortest
  angular direction with bounded proportional control.
- Leave `ALIGNING` when absolute bearing is below 30 degrees, then pass DWA
  commands through unchanged.
- Do not re-enter for the same goal after release. A newly received goal is
  evaluated independently.
- Goals at or below 0.5 m and goals within 100 degrees bypass the gate, so
  reverse remains possible.
- Keep `DWAPlannerROS/min_vel_x` at `-0.20 m/s`.

The 100/30-degree hysteresis avoids switching near the entry boundary. The
gate does not plan a path and does not replace `move_base`; it only performs a
deterministic initial-heading manoeuvre.

## Interfaces and configuration

The node subscribes to the active move_base goal, odometry/TF, and the remapped
raw DWA command. It publishes the standard `/cmd_vel` topic and a latched state
topic containing `IDLE`, `ALIGNING`, `PASS_THROUGH`, or `FAILED` for diagnosis.

Parameters are namespaced and configurable, with defaults:

- entry bearing: 100 degrees;
- release bearing: 30 degrees;
- minimum gated distance: 0.5 m;
- proportional angular gain: 1.5;
- angular speed range: 0.25 to 0.8 rad/s;
- alignment timeout: 15 s;
- command watchdog: 0.5 s.

Both RViz `2D Nav Goal` and action-client goals continue to use the normal
`move_base` interfaces.

## Safety and lifecycle

Missing/stale TF, stale raw commands, goal cancellation, or alignment timeout
causes zero velocity. Cancellation clears the gate state. A replacement goal
atomically resets and re-evaluates the gate. The gate must be running before
`move_base`; its launch process is required so failure stops the demo rather
than exposing an unfiltered command path.

## Verification

Unit tests cover wrapped-angle calculation, entry/release thresholds, shortest
turn direction, reverse-preserving bypass, cancellation, and stale-input stop.
Launch/configuration tests verify the raw command remap, sole `/cmd_vel`
publisher contract, required gate process, and unchanged negative DWA minimum
velocity.

Gazebo tests include rear-left and rear-right distant goals, goals near both
thresholds, a nearby rear goal, and normal forward/side goals. Acceptance
requires:

- distant rear trials begin with zero linear speed and correct-sign rotation;
- forward translation begins only after bearing is below 30 degrees;
- nearby rear trials retain the ability to command negative linear speed;
- navigation reaches the existing XY/yaw tolerances and stops;
- BUNKER remains level and AUBO/AG95/D435 relative transforms remain fixed.
