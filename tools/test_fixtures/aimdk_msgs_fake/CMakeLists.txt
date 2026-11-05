cmake_minimum_required(VERSION 3.8)
project(aimdk_msgs)
# LAPTOP-ONLY TEST FAKE (see package.xml). Never deploy.
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/MessageHeader.msg msg/McLocomotionVelocity.msg msg/RequestHeader.msg msg/CommonRequest.msg
  msg/ResponseHeader.msg msg/McAction.msg msg/McActionStatus.msg msg/McActionInfo.msg srv/GetMcAction.srv
  DEPENDENCIES builtin_interfaces)
ament_package()
