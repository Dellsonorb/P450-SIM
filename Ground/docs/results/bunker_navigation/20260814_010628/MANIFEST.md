# BUNKER Navigation Verification Manifest

- Baseline Git HEAD: `be30180340d5ea620d971c55fa4d4fde7f11beb9`
- Tested source-tree SHA256: `1337034b5a87353d87368d25fe3512fbee558a65ab139353705dfe3860893256`
- Docker image: `bunker-aubo:melodic`
- Docker image ID: `sha256:b948b322e7c7afa88ec2066a2fa7774d76854875b488250a1367627878be497f`
- Navigation matrix command: `src/bunker_aubo_project/bunker_navigation/scripts/run_navigation_matrix.py --timeout 55`
- Navigation matrix exit code: `0`
- Frozen V0.1 regression command: `./scripts/run_full_pick_5x.sh`
- Frozen V0.1 regression exit code: `0`
- GUI command: `roslaunch bunker_navigation navigation_demo.launch gui:=true rviz:=true`
- GUI goal command: `rosrun bunker_navigation send_approach_pose.py 0.9 0.35 25`

The navigation matrix command builds the current mounted source before running
each fresh Gazebo trial. `summary.json` also records the full dirty path list,
scenario configuration, source-tree hash, Git HEAD, and image ID.

## Artifact SHA256

```text
072b73d42b9796bfef719909976976b940cdbcb14dbec2263e53f8fa6eb11695  summary.json
d64b7de5280000b8d9f85673c4d50a51eec5c4e212dc894e12d5432cb5e59e44  visual/gazebo.png
95d877e414fb81204b1fd90eb3dc4c6b6a78ff3fbdeb10a20cc1db250239f65d  visual/rviz.png
6f3f85e2004a38faaf0f40330af1ef67dbe1090ca89a119a4975d00aafacadca  full_pick_regression.log
49cd8580e3cea3676cfdeaf1ee992aa40c750617f51039f44127d0592be7f2f7  full_pick_logs/trial_1.log
2fc752c7550fbc048995b83294c61cb89f44dec361d60186a19284951e480f5d  full_pick_logs/trial_2.log
8aa6125c6537cf30139f9dd927fd0667fb0838d7700df25d5fc084f8911ba544  full_pick_logs/trial_3.log
e98bdea6e1110b64740e80c6ff02cf475f576d9acc180110c48007e75d66e3cf  full_pick_logs/trial_4.log
4af20bb2836920f56d3c39827482a545a87e73c5a8c2679f1ade749b17bbf5b9  full_pick_logs/trial_5.log
```
