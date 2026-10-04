cmake_minimum_required(VERSION 3.8)
project(sentry_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# pure-python helper module sentry_sim/swerve_kinematics.py (import sentry_sim.swerve_kinematics)
ament_python_install_package(${PROJECT_NAME})

# meshes/ holds the procedural wheel meshes (meshes/wheels) and the Onshape CAD export (meshes/cad,
# filled by scripts/import_cad_meshes.py; meshes/cad/.gitkeep keeps the dir so this install works before an import)
install(DIRECTORY launch worlds urdf config rviz test meshes
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/swerve_controller.py
  scripts/wheel_odometry.py
  scripts/wasd_teleop.py
  scripts/demo_drive.py
  scripts/build_model.py
  scripts/chase_cam.py
  scripts/diagnose.sh
  scripts/import_cad_meshes.py
  scripts/gen_visuals.py
  scripts/gen_wheel_meshes.py
  scripts/check_part2_interfaces.py
  scripts/check_odin1_cloud.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
