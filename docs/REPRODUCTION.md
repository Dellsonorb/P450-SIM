# Reproduction Notes

## Required platform

The integrated baseline was accepted on Ubuntu 20.04 with ROS Noetic, Gazebo
11.15.1 and MoveIt 1.1.16. Ground's original authority was developed under
Ubuntu 18.04/ROS Melodic/Gazebo 9; the integrated run uses the repository's
Noetic/Gazebo 11 compatibility overlay.

## External dependencies

1. Clone this repository with its optional Prometheus submodules:

   ```bash
   git clone https://github.com/Dellsonorb/P450-SIM.git
   ```

2. Run `Scripts/bootstrap_dependencies.sh` to inspect the exact plan, then
   `Scripts/bootstrap_dependencies.sh --apply`. This checks out PX4 at
   `713814f4eea5990e49dd776a38a36ad53e171f60`, initializes `sitl_gazebo` at
   `9566172e7c0760f66681304b963d675c5b120daf`, and imports the Ground repos
   locked by `Ground/upstream.repos` into an ignored source directory.
3. Run `Scripts/verify_environment.py`. Resolve every required `FAIL` before a
   paper-grade trial; DISPLAY/GPU warnings only affect GUI/rendering choices.
4. Run `Scripts/build_paper_baseline.sh`. Build/devel and the generated Ground
   compatibility overlay remain ignored by Git.

The legacy swarm/Matlab/search submodules are not used by the paper baseline.
Initialize them only when needed with
`Scripts/bootstrap_dependencies.sh --apply --with-optional-submodules`; some
upstream Gitee URLs may require separate access.

Historical evidence intentionally records original absolute paths as
provenance. Active runners derive defaults from the repository root and permit
documented `P450_*` environment overrides. Do not edit archived evidence to
reflect a new host.

## Final baseline entry point

The final source, scenarios, runner, validator, and evidence are under
`Modules/system_baseline_freeze`. Read that package's README and configuration
before launching. A full run requires PX4 SITL, Gazebo GUI/rendering, ROS socket
access, and the Ground overlay; it is not a unit-only demo.

## Verification boundary

Run `Scripts/run_lightweight_ci.sh` for the same source-only checks used by
GitHub Actions. Archived dynamic results remain tied to their recorded runtime
commit; copying them into a publication commit does not claim a new Gazebo
matrix was executed.
