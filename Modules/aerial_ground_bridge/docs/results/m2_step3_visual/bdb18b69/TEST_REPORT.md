# M2 Step 3 GUI smoke report

Both GUI runs completed the full state sequence through `SUCCESS` in one
Ubuntu 20.04 / ROS Noetic / Gazebo 11 world.  Both are bound to M2 commit
`bdb18b69b05ab2ff1b9782e54aa75023e3562bde` and the unchanged Ground authority
commit `72bea5be3a5d7944ee7413ca2bdcdab51baf6400`.

| Run | Aerial position error | Ground refine position error | Navigation XY error | Lift | Task time |
|---|---:|---:|---:|---:|---:|
| complete_gui_bdb18b69 | 0.00421 m | 0.000882 m | 0.02287 m | 0.13334 m | 80.97 s |
| ground_visual_bdb18b69 | 0.00458 m | 0.000883 m | 0.02288 m | 0.13395 m | 75.59 s |

The first pair of images shows the P450, BUNKER/AUBO and brick in the shared
Gazebo world plus the M1 RGB, aligned depth, mask and aerial brick point cloud
in RViz.  The second pair shows the physically lifted brick while the P450 is
landing, plus the Ground D435 brick point cloud and pose marker in RViz.

The accidentally late, empty Ground RViz capture from the first run is excluded
from this directory and from `visual_manifest.json`.
