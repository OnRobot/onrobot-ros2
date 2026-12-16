cmake_minimum_required(VERSION 3.8)

project(onrobot_gripper_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Rg2FtState.msg"
  "msg/Rg2FtImuState.msg"
  "msg/Rg2FtSensorHealth.msg"
  "msg/Rg2FtForceTorque.msg"
  "msg/Rg2FtProximity.msg"
  "msg/Rg2FtSensorSettings.msg"
  "srv/SetRg2FtProximityOffsets.srv"
  "msg/GripperState.msg"
  "msg/ContactSpans.msg"
  "msg/RealtimeCommand.msg"
  "msg/RealtimeState.msg"
  "msg/RecoveryState.msg"
  "msg/ThreeFingerState.msg"
  "msg/VacuumState.msg"
  "srv/VacuumCommand.srv"
  "msg/Vgp20State.msg"
  "srv/Vgp20Command.srv"
  "msg/ConventionalSimCommand.msg"
  "msg/ConventionalSimState.msg"
  "msg/IsaacJointDriveCommand.msg"
  "msg/IsaacJointDriveStopState.msg"
  "msg/ThreeFingerSimCommand.msg"
  "msg/ThreeFingerSimState.msg"
  "action/ThreeFingerCommand.action"
  DEPENDENCIES builtin_interfaces std_msgs action_msgs
)

install(DIRECTORY include/onrobot_gripper_msgs/
        DESTINATION include/onrobot_gripper_msgs/onrobot_gripper_msgs
        PATTERN "__pycache__" EXCLUDE
        PATTERN "*.pyc" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
