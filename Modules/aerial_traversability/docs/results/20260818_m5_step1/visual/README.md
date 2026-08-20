# M5 Step 1 GUI evidence

These Gazebo and RViz window captures were produced on source commit
`94cba6bb857290cb9372f8d812f3f47048c34578` in a separate visualization
session after the fixed four-scene numeric smoke passed.

The clear world was launched with `m5_aerial_traversability.launch`; side,
corridor, and blocked SDF models were then spawned at the exact poses declared
in `m5_smoke.launch`, allowing all four displays to be captured without
changing source, thresholds, or scene geometry.

RViz shows the P450 RGB image, raw aerial points, classified ground/obstacle
evidence, Brick task region, and `nav_msgs/OccupancyGrid` from a top-down view.
Gazebo images provide the corresponding physical geometry.
