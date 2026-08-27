cmake_minimum_required(VERSION 3.0.2)
project(paper_benchmark)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/run_benchmark.py
  scripts/paper_trial_orchestrator.py
  scripts/aerial_bev_action_gate_node.py
  scripts/audit_ground_truth_consumers.py
  scripts/audit_rbp_naming.py
  analysis/analyze_benchmark.py
  analysis/plot_benchmark.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/run_internal_baseline.bash
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
