# Reproduction Notes

## Required platform

The integrated baseline was accepted on Ubuntu 20.04 with ROS Noetic, Gazebo
11.15.1 and MoveIt 1.1.16. Ground's original authority was developed under
Ubuntu 18.04/ROS Melodic/Gazebo 9; the integrated run uses the repository's
Noetic/Gazebo 11 compatibility overlay.

## External dependencies

1. Clone this repository with its optional Prometheus submodules:

   ```bash
   git clone --recurse-submodules git@github.com:Dellsonorb/P450-SIM.git
   ```

2. Obtain Prometheus PX4 at commit
   `713814f4eea5990e49dd776a38a36ad53e171f60` and initialize
   `Tools/sitl_gazebo` at
   `9566172e7c0760f66681304b963d675c5b120daf`.
3. Import Ground third-party ROS dependencies from `Ground/upstream.repos` in a
   separate dependency workspace. Do not copy generated dependency workspaces
   back into this repository.
4. Build the P450 packages and the selected Ground compatibility overlay in
   separate catkin build/devel directories.

Several historic acceptance runners intentionally record the original absolute
local paths because those paths are part of their provenance contract. For a
new machine, set the runner's documented `*_ROOT` environment variables where
available, or reproduce the directory layout before re-running a historical
acceptance script. Do not edit archived evidence to reflect a new host.

## Final baseline entry point

The final source, scenarios, runner, validator, and evidence are under
`Modules/system_baseline_freeze`. Read that package's README and configuration
before launching. A full run requires PX4 SITL, Gazebo GUI/rendering, ROS socket
access, and the Ground overlay; it is not a unit-only demo.

## Verification boundary

Publication verification checks repository integrity and the existing
lightweight source tests. The archived dynamic results remain tied to runtime
commit `87ea5ad6`; copying them into this clean publication commit does not
claim that a new Gazebo matrix was executed during upload.
