cmake_minimum_required(VERSION 3.8)
project(puppypi_lab_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Fold.action"
  "srv/ConfigureSpeaker.srv"
  "srv/SetChannel.srv"
  "srv/SetNacelleAngles.srv"
  "srv/SetScanPeriod.srv"
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
