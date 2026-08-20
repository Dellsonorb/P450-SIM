# M4 Task-Aware Approach

This ROS Noetic overlay ranks deterministic BUNKER approach candidates using
navigation, footprint/collision, AUBO reachability, Ground D435 observability,
and travel/turn evidence. It does not modify the frozen Ground algorithms.

The M4-only launch is:

```bash
roslaunch task_aware_approach m4_ground_downstream.launch
```

The input identity chain is deliberately explicit:

```text
/m3/coarse_pose (original M1/M2 key)
        + frozen Ground /m2/approach_known_brick_pose (restamped request)
        -> /m4/keyed_approach_known_brick_pose
        + /ground_pick/aerial_perception_quality (original exact key)
        -> task-aware candidate evaluation
```

The relay restores the original key only when frame, sequence and all seven
pose values are unchanged and the Ground request follows within the configured
ROS-time bound. Unrelated quality records remain diagnostics and cannot abort
the frozen Ground mission.

Outputs remain wire-compatible:

- `/bunker/approach_pose`: selected `PoseStamped` in `odom`;
- `/bunker/approach_status`: Ground lifecycle status;
- `/m4/task_feasibility`: complete candidate and rejection audit;
- `/m4/candidate_markers`: RViz candidate markers;
- `/m4/source_key_relay_status`: source/restamp association audit.

`run_m4_smoke.py` defines exactly four directed functional smokes and no paper
matrix. See `TEST_REPORT.md` for the current verification boundary.
