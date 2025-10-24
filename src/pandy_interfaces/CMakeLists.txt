cmake_minimum_required(VERSION 3.16)
project(pandy_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ParamRead.srv"
  "srv/ParamWrite.srv"
  "srv/SystemOrder.srv"
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

# extra services
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/RawCommand.srv"
  "srv/SetVelocity.srv"
  "srv/SetTorque.srv"
)

# advanced msgs & srvs
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ImpedanceCmd.msg"
  "msg/HybridCmd.msg"
  "msg/FaultState.msg"
  "srv/ResetFault.srv"
)
