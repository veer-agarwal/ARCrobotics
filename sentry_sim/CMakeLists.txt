cmake_minimum_required(VERSION 3.8)
project(sentry_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# pure-python helper module sentry_sim/swerve_kinematics.py (import sentry_sim.swerve_kinematics)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch worlds urdf config rviz test
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/swerve_controller.py
  scripts/wheel_odometry.py
  scripts/wasd_teleop.py
  scripts/demo_drive.py
  scripts/build_model.py
  scripts/diagnose.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
