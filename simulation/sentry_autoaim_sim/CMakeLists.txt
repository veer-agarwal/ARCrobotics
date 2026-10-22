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
  scripts/armor_truth_publisher.py
  scripts/aim_truth_eval.py
  scripts/check_camera_info.py
  scripts/autoaim_control.py
  scripts/check_plate_frame.py
  scripts/check_gt_detections.py
  scripts/measure_target_speed.py
  scripts/save_camera_frame.py
  scripts/check_robot_target.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_geometry test/test_geometry.py TIMEOUT 60)
  ament_add_pytest_test(test_typec_serial test/test_typec_serial.py TIMEOUT 120)
  ament_add_pytest_test(test_typec_fixture test/test_typec_fixture.py TIMEOUT 120)
  # No Gazebo and no ROS graph: the ground-truth maths, the launch component rules and the camera
  # calibration are all checked from the model and config files.
  ament_add_pytest_test(test_truth test/test_truth.py TIMEOUT 60)
  ament_add_pytest_test(test_components test/test_components.py TIMEOUT 60)
  ament_add_pytest_test(test_camera_calibration test/test_camera_calibration.py TIMEOUT 60)
  ament_add_pytest_test(test_control test/test_control.py TIMEOUT 60)
  ament_add_pytest_test(test_target_motion test/test_target_motion.py TIMEOUT 60)
  ament_add_pytest_test(test_layout test/test_layout.py TIMEOUT 60)
  ament_add_pytest_test(test_combined_launch test/test_combined_launch.py TIMEOUT 60)
  ament_add_pytest_test(test_keys test/test_keys.py TIMEOUT 60)
  ament_add_pytest_test(test_robot_model test/test_robot_model.py TIMEOUT 60)
  ament_add_pytest_test(test_robot_motion test/test_robot_motion.py TIMEOUT 60)
endif()

ament_package()
