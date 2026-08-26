cmake_minimum_required(VERSION 3.0.2)
project(irm_base_placement)

find_package(catkin REQUIRED COMPONENTS
  moveit_core
  moveit_msgs
  moveit_ros_planning
  roscpp
)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS moveit_core moveit_msgs moveit_ros_planning roscpp)
include_directories(${catkin_INCLUDE_DIRS})

add_executable(deterministic_ik_service
  src/deterministic_ik_service.cpp)
target_link_libraries(deterministic_ik_service ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/generate_reachability_map.py
  scripts/irm_base_placement_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(TARGETS deterministic_ik_service
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
