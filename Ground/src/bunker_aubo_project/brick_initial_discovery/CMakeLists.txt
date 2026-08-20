cmake_minimum_required(VERSION 3.0.2)
project(brick_initial_discovery)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/coarse_pose_estimator_node.py
  scripts/build_stationary_search_urdf.py
  scripts/initial_discovery_node.py
  scripts/initial_discovery_trial_monitor.py
  scripts/run_discovery_matrix.py
  scripts/write_visual_manifest.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_coarse_gate.py)
  catkin_add_nosetests(test/test_coarse_estimation.py)
  catkin_add_nosetests(test/test_image_gate.py)
  catkin_add_nosetests(test/test_search_state.py)
  catkin_add_nosetests(test/test_validation.py)
  catkin_add_nosetests(test/test_configuration.py)
  catkin_add_nosetests(test/test_bounded_gazebo.py)
  catkin_add_nosetests(test/test_trajectory_execution.py)
  catkin_add_nosetests(test/test_stationary_urdf.py)
endif()
