cmake_minimum_required(VERSION 3.8)
project(rm_decision_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AllRobotHP.msg"
  "msg/FriendLocation.msg"
  "msg/GameStatus.msg"
  "msg/RFID.msg"
  "msg/RobotControl.msg"
  "msg/RobotStatus.msg"
)

install(
  FILES LICENSE THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_interface_contract
    test/test_interface_contract.py
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
