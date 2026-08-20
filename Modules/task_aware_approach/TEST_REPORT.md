# M4 Verification Report

Date: 2026-08-18

## Completed checks

- ROS Noetic isolated catkin build with `/usr/bin/python3` 3.8.10: PASS.
- `task_aware_approach` catkin nosetests: 38/38 PASS.
- frozen `ground_aerial_benchmark` Python regression: 88/88 PASS.
- Git whitespace validation, Python byte compilation, launch XML parsing and
  shell syntax validation: PASS at the final source commit recorded below.
- Ground authority and M3.2 stable worktrees remain clean at
  `72bea5be3a5d7944ee7413ca2bdcdab51baf6400` and
  `f452de316a11abd9259ce1139b37d7edc1625e31` respectively.

## Dynamic verification boundary

The four directed Gazebo/ROS smokes are **not executed in this sandbox**.
Creating an IPv4 stream socket with `/usr/bin/python3` fails immediately with
`PermissionError: [Errno 1] Operation not permitted`; `roslaunch` therefore
cannot create or contact a ROS master. This is an environment permission
blocker, not runtime pass evidence.

Consequently no M4 Gazebo success rate or visual artifact is claimed here.
The source is statically/build verified, but M4 remains dynamically unverified
until the same fixed four-scenario harness is run in an environment that permits
local ROS sockets.

## Required runtime acceptance

Run `scripts/run_m4_smoke.py` once. The manifest requires:

- one and only one approach pose and move_base goal for positive trials;
- exact frame/geometry agreement among selected candidate, approach pose and
  action goal;
- restored source key agreement across aerial result, relay and lifecycle;
- Lift `>= 0.10 m` for the two complete-chain scenarios;
- zero approach pose, move_base goal and arm goal for the barrier rejection.

Dynamic artifacts must record and match the eventual review-fix commit rather
than relying on this report alone.
