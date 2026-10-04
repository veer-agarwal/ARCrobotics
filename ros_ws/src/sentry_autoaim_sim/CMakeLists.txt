cmake_minimum_required(VERSION 3.8)
project(sentry_autoaim_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python-only package: cv_auto_aim_interfaces and yolo_cpp (CV_Detection) are needed at run time,
# not to build, so the rest of the workspace builds without CV_Detection.
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/aim_target_driver.py
  scripts/gt_armor_detector.py
  scripts/typec_gimbal_emulator.py
  scripts/aim_metrics.py
  scripts/check_plate_frame.py
  scripts/check_gt_detections.py
  scripts/measure_target_speed.py
  scripts/save_camera_frame.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_geometry test/test_geometry.py TIMEOUT 60)
  ament_add_pytest_test(test_typec_fixture test/test_typec_fixture.py TIMEOUT 120)
endif()

ament_package()
