cmake_minimum_required(VERSION 3.0.2)
project(aerial_traversability)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  nav_msgs
  prometheus_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)

catkin_python_setup()
catkin_package()

file(GLOB M5_PYTHON_SCRIPTS scripts/*.py)
if(M5_PYTHON_SCRIPTS)
  catkin_install_python(PROGRAMS
    ${M5_PYTHON_SCRIPTS}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()

install(DIRECTORY config launch models rviz worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)

install(DIRECTORY docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
