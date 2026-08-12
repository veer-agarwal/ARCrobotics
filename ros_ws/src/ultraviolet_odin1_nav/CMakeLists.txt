cmake_minimum_required(VERSION 3.8)
project(ultraviolet_odin1_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  PROGRAMS
    scripts/activate_navigation.py
    scripts/activate_planner.py
    scripts/filter_mapping_cloud.py
    scripts/filter_obstacle_cloud.py
    scripts/goal_pose_planner.py
    scripts/map_cloud_recorder.py
    scripts/map_cloud_viewer.py
    scripts/planar_robot_frame.py
    scripts/pcd_to_occupancy.py
    scripts/relay_mapping_occupancy.py
    scripts/request_path.py
    scripts/restamp_cloud.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES scripts/mount_geometry.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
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
    test_mount_geometry
    test/test_mount_geometry.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_mapping_cloud_filter
    test/test_mapping_cloud_filter.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
  )
  ament_add_pytest_test(
    test_preview_behavior_tree
    test/test_preview_behavior_tree.py
  )
endif()

ament_package()
