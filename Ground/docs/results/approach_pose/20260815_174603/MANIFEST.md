# Evidence manifest

Tested branch: `feature/rear-goal-heading-gate`

Tested source commit: `dce87307b9bf779a3d69183dbe7060c70cab603a`

Source-tree SHA-256 recorded independently by both the Approach and navigation runners: `14585b4a2052dbcf88dabe3ae562429ed0bb26b2b7e86cad28c01e879789f6ca`

Docker image ID: `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`

The worktree was source-clean while testing; runner provenance reports dirty only because this evidence directory was intentionally untracked during the run.

## Primary artifact hashes

```text
51cbd2a97b26be02c199b2441ae5f3b05b3d009234b28e7e150be133723bf20b  approach_matrix/summary.json
9226e27bb3b11e6a359136c05a429a24009ed30b519986a37328fc09bd2c9449  navigation_matrix/summary.json
d3760ab6f966c6e1b83ecad3d810de1adb08d4103c51b9215a9c73f71cb16bc2  visual_pick_matrix/summary.json
929971fa80b44c9c5063375e74395e5cac75761b911b8f911f878293d07e28f6  build_and_navigation_tests.log
eafdd27a7e3aac1e995fb0153ab50511c5789383a077bc94677fbe77515a57e3  v01_acceptance.log
0f26626ec75773d374309be8e92a57c272eb0f30b0e837b57e2bcae7a154df46  visual/rviz.png
```

Every matrix trial also has its own JSON result and complete ROS/Gazebo log in the corresponding directory. All recorded container exit codes are zero.
