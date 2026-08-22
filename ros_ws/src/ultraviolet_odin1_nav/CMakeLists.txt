cmake_minimum_required(VERSION 3.8)
project(ultraviolet_odin1_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OCTOMAP REQUIRED)
find_package(octomap_ros REQUIRED)
find_package(octomap_server REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(calibrated_octomap_server_lib
  src/calibrated_octomap_server.cpp
)
target_include_directories(calibrated_octomap_server_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(calibrated_octomap_server_lib
  geometry_msgs
  octomap_ros
  octomap_server
  pcl_conversions
  pcl_ros
  rcl_interfaces
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)
target_link_libraries(calibrated_octomap_server_lib
  ${OCTOMAP_LIBRARIES}
)

add_executable(calibrated_octomap_server
  src/calibrated_octomap_server_main.cpp
)
target_link_libraries(calibrated_octomap_server
  calibrated_octomap_server_lib
)
ament_target_dependencies(calibrated_octomap_server
  rclcpp
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS calibrated_octomap_server_lib calibrated_octomap_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  FILES LICENSE THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/activate_navigation.py
    scripts/activate_planner.py
    scripts/capture_deployment_goal.py
    scripts/deployment_profile.py
    scripts/filter_mapping_cloud.py
    scripts/filter_obstacle_cloud.py
    scripts/foxglove_nav_goal.py
    scripts/goal_pose_planner.py
    scripts/map_cloud_recorder.py
    scripts/map_cloud_viewer.py
    scripts/mcu_velocity_adapter.py
    scripts/planar_robot_frame.py
    scripts/pcd_to_occupancy.py
    scripts/relay_mapping_occupancy.py
    scripts/request_path.py
    scripts/restamp_cloud.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/latest_sample.py
    scripts/mcu_velocity_protocol.py
    scripts/mount_geometry.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    test_capture_deployment_goal
    test/test_capture_deployment_goal.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_deployment_profile
    test/test_deployment_profile.py
  )
  ament_add_pytest_test(
    test_mcu_velocity_protocol
    test/test_mcu_velocity_protocol.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_mount_geometry
    test/test_mount_geometry.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_latest_sample
    test/test_latest_sample.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_map_cloud_recorder_shutdown
    test/test_map_cloud_recorder_shutdown.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_planar_robot_frame_shutdown
    test/test_planar_robot_frame_shutdown.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_mapping_cloud_filter
    test/test_mapping_cloud_filter.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_foxglove_nav_goal
    test/test_foxglove_nav_goal.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_preview_behavior_tree
    test/test_preview_behavior_tree.py
  )
  ament_add_gtest(
    test_calibrated_octomap_server
    test/test_calibrated_octomap_server.cpp
  )
  target_link_libraries(
    test_calibrated_octomap_server
    calibrated_octomap_server_lib
  )
  ament_target_dependencies(
    test_calibrated_octomap_server
    rclcpp
  )
endif()

ament_package()
