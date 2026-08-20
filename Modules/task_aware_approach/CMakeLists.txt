cmake_minimum_required(VERSION 3.0.2)
project(task_aware_approach)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  aerial_ground_bridge
  bunker_navigation
  gazebo_msgs
  geometry_msgs
  move_base_msgs
  nav_msgs
  rospy
  roscpp
  std_msgs
  std_srvs
  tf
  visualization_msgs
)
find_package(gazebo REQUIRED)

catkin_python_setup()
catkin_package(
  LIBRARIES m5_aerial_sensor_quiescer
  CATKIN_DEPENDS roscpp std_srvs
)

include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(m5_aerial_sensor_quiescer src/m5_aerial_sensor_quiescer.cpp)
target_link_libraries(m5_aerial_sensor_quiescer
  ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/task_aware_approach_node.py")
  catkin_install_python(PROGRAMS
    scripts/dense_feasibility_sweep_node.py
    scripts/m41_benefit_monitor.py
    scripts/m4_smoke_monitor.py
    scripts/m5_step2_smoke_monitor.py
    scripts/m5_step3_smoke_monitor.py
    scripts/m5_step2_trial_orchestrator.py
    scripts/m5_step3_trial_orchestrator.py
    scripts/m5_approach_status_barrier_node.py
    scripts/render_m5_step2_trial_inputs.py
    scripts/render_m5_step3_trial_inputs.py
    scripts/restamped_source_key_relay_node.py
    scripts/run_m41_benefit_smoke.py
    scripts/run_m4_smoke.py
    scripts/run_m5_step2_smoke.py
    scripts/run_m5_step3_smoke.py
    scripts/task_aware_approach_node.py
    scripts/task_aware_approach_multiview_node.py
    scripts/write_m41_manifest.py
    scripts/write_m41_summary.py
    scripts/write_m4_manifest.py
    scripts/write_m5_step2_manifest.py
    scripts/write_m5_step3_manifest.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()

install(PROGRAMS
  scripts/run_dense_feasibility_sweep.bash
  scripts/run_m41_single.bash
  scripts/run_m4_single.bash
  scripts/run_m5_step2_single.bash
  scripts/run_m5_step3_single.bash
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS m5_aerial_sensor_quiescer
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

install(DIRECTORY config docs launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
