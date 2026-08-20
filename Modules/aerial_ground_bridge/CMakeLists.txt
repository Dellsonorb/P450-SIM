cmake_minimum_required(VERSION 3.0.2)
project(aerial_ground_bridge)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  control_msgs
  gazebo_msgs
  geometry_msgs
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
  trajectory_msgs
)

catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/aerial_ground_bridge_node.py
  scripts/calibration_tf_publisher.py
  scripts/controller_handoff_node.py
  scripts/m2_smoke_probe.py
  scripts/m2_step2_smoke_monitor.py
  scripts/m2_step3a_smoke_monitor.py
  scripts/m2_step3_orchestrator.py
  scripts/noetic_ground_urdf_adapter.py
  scripts/one_shot_relay_node.py
  scripts/prepare_ground_noetic_overlay.py
  scripts/run_ground_node_after_phase.py
  scripts/run_m2_step3a_smoke.bash
  scripts/run_m2_step3_single.bash
  scripts/run_m2_step3_matrix.py
  scripts/run_m2_step2_smoke.bash
  scripts/shared_world_preflight_gate.py
  scripts/wait_for_m2_phase_then_exec.py
  scripts/wait_for_controller_then_exec.py
  scripts/write_m2_step2_manifest.py
  scripts/write_m2_step3a_manifest.py
  scripts/write_m2_step3_manifest.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_nosetests(test)
  add_rostest(test/m2_bridge_smoke.test)
endif()
