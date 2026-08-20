cmake_minimum_required(VERSION 3.0.2)
project(ground_aerial_benchmark)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/controller_stable_pose_relay.py
  scripts/ground_discovery_runtime_gate.py
  scripts/m3_trial_orchestrator.py
  scripts/m32_diagnostics.py
  scripts/noetic_stationary_search_urdf.py
  scripts/render_m3_trial_inputs.py
  scripts/render_m32_trial_inputs.py
  scripts/run_m3_matrix.py
  scripts/run_m31_matrix.py
  scripts/write_m3_manifest.py
  scripts/verify_m32_overlay.py
  scripts/write_m32_manifest.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(PROGRAMS scripts/run_m3_single.bash scripts/run_m32_single.bash
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_scenarios.py)
  catkin_add_nosetests(test/test_paper_scenarios.py)
  catkin_add_nosetests(test/test_paper_runner_contract.py)
  catkin_add_nosetests(test/test_paper_metrics.py)
  catkin_add_nosetests(test/test_paper_matrix_report.py)
  catkin_add_nosetests(test/test_paper_evidence.py)
  catkin_add_nosetests(test/test_paper_matrix_runner_contract.py)
  catkin_add_nosetests(test/test_source_gate.py)
  catkin_add_nosetests(test/test_metrics.py)
  catkin_add_nosetests(test/test_ground_overlay.py)
  catkin_add_nosetests(test/test_ground_discovery_startup_gate.py)
  catkin_add_nosetests(test/test_launch_contracts.py)
  catkin_add_nosetests(test/test_shared_runtime_contract.py)
  catkin_add_nosetests(test/test_trial_orchestrator_contract.py)
  catkin_add_nosetests(test/test_evidence.py)
  catkin_add_nosetests(test/test_controller_stability_gate.py)
  catkin_add_nosetests(test/test_matrix_report.py)
  catkin_add_nosetests(test/test_runner_contract.py)
  catkin_add_nosetests(test/test_runtime_quiescence.py)
  catkin_add_nosetests(test/test_m32_stabilization_contract.py)
endif()
