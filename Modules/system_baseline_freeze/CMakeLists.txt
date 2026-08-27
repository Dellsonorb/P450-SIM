cmake_minimum_required(VERSION 3.0.2)
project(system_baseline_freeze)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  control_msgs
  controller_manager_msgs
  cv_bridge
  gazebo_msgs
  geometry_msgs
  moveit_msgs
  nav_msgs
  rospy
  rosgraph_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2_ros
  trajectory_msgs
)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/baseline_trial_orchestrator.py
  scripts/brick_stability_gate_node.py
  scripts/controller_reset_handoff_node.py
  scripts/frontend_visual_evidence_node.py
  scripts/ground_pick_node_scientific.py
  scripts/paused_spawn_barrier_node.py
  scripts/pick_log_contract_adapter.py
  scripts/stabilize_world_physics.py
  scripts/startup_stow_node.py
  scripts/trial_ground_truth_evaluator.py
  scripts/prepare_scientific_ground_overlay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS scripts/run_baseline_smoke.bash
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config docs launch models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
