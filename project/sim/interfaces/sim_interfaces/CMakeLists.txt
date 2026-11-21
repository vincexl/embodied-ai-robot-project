# Service types for the simulation's object insertion (SM-7). Claude-written, 2026-11-20.
cmake_minimum_required(VERSION 3.8)
project(sim_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/InsertObject.srv"
  "srv/RemoveObject.srv"
  "srv/LidarDropout.srv"
)
ament_package()
