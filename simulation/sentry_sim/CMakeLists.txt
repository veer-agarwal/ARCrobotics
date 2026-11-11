cmake_minimum_required(VERSION 3.8)
project(sentry_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_auto_aim_interfaces REQUIRED)
find_package(rm_decision_interfaces REQUIRED)
add_executable(sentry_tree src/sentry_tree.cpp)
target_compile_features(sentry_tree PRIVATE cxx_std_17)
target_compile_options(sentry_tree PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(sentry_tree PRIVATE include)
ament_target_dependencies(sentry_tree ament_index_cpp behaviortree_cpp_v3 rclcpp
  rclcpp_action nav2_msgs geometry_msgs std_msgs cv_auto_aim_interfaces rm_decision_interfaces)
install(TARGETS sentry_tree DESTINATION lib/${PROJECT_NAME})
option(ARC_BUILD_SHOOTER "Build the optional RMOSS practice shooter" OFF)
if(ARC_BUILD_SHOOTER)
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)

  # RoboMaster OSS's physical projectile/contact plugin, ported from Fortress.
  add_library(ProjectileShooter SHARED third_party/rmoss_projectile/ProjectileShooter.cc)
  target_compile_features(ProjectileShooter PRIVATE cxx_std_17)
  target_link_libraries(ProjectileShooter PRIVATE gz-sim8::gz-sim8 gz-plugin2::gz-plugin2)
  install(TARGETS ProjectileShooter LIBRARY DESTINATION lib)
  install(DIRECTORY third_party/rmoss_projectile DESTINATION share/${PROJECT_NAME}/third_party)
endif()

# pure-python helper module sentry_sim/swerve_kinematics.py (import sentry_sim.swerve_kinematics)
ament_python_install_package(${PROJECT_NAME})

# meshes/ holds the procedural wheel meshes (meshes/wheels) and the Onshape CAD export (meshes/cad,
# filled by scripts/import_cad_meshes.py; meshes/cad/.gitkeep keeps the dir so this install works before an import)
install(DIRECTORY launch worlds models urdf config rviz test meshes behavior_trees
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/odin_output_emulator.py
  scripts/odin1_cloud_relay.py
  scripts/swerve_controller.py
  scripts/wheel_odometry.py
  scripts/wasd_teleop.py
  scripts/drive_teleop.py
  scripts/build_model.py
  scripts/chase_cam.py
  scripts/diagnose.sh
  scripts/import_cad_meshes.py
  scripts/gen_visuals.py
  scripts/gen_wheel_meshes.py
  scripts/check_part2_interfaces.py
  scripts/check_odin1_cloud.py
  scripts/smoke_check.py
  DESTINATION lib/${PROJECT_NAME})

# Model checks run without a ROS graph; ./arc test runs the package test suite.
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(test_strategy test/test_strategy.cpp)
  target_compile_features(test_strategy PRIVATE cxx_std_17)
  target_include_directories(test_strategy PRIVATE include)
  ament_target_dependencies(test_strategy behaviortree_cpp_v3)
  add_test(NAME test_strategy COMMAND test_strategy
    ${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_match.xml
    ${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sentry_rules.xml
    ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/sentry_match_before_rules.xml)
  ament_add_pytest_test(test_strategy_config test/test_strategy_config.py TIMEOUT 60)
  ament_add_pytest_test(test_strategy_ros test/test_strategy_ros.py TIMEOUT 90
    ENV SENTRY_TREE_BIN=$<TARGET_FILE:sentry_tree>)
  ament_add_pytest_test(test_odin1_mount test/test_odin1_mount.py TIMEOUT 120)
  ament_add_pytest_test(test_odin1_cloud test/test_odin1_cloud.py TIMEOUT 60)
  ament_add_pytest_test(test_drive_teleop test/test_drive_teleop.py TIMEOUT 60)
  # standalone / enable_* resolution and the sensor toggles, from the rules and the xacro (no Gazebo).
  ament_add_pytest_test(test_components test/test_components.py TIMEOUT 60)
  ament_add_pytest_test(test_sensor_toggles test/test_sensor_toggles.py TIMEOUT 120)
  ament_add_pytest_test(test_namespacing test/test_namespacing.py TIMEOUT 60)
  ament_add_pytest_test(test_smoke_check test/test_smoke_check.py TIMEOUT 60)
  ament_add_test(check_model
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/check_model.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300)
endif()

ament_package()
