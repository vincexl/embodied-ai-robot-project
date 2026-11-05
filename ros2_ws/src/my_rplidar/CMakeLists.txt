cmake_minimum_required(VERSION 3.8)
project(my_rplidar)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# --- The vendor SDK, compiled once as a static library ---
set(SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/sdk)
file(GLOB SDK_SRC
  ${SDK_DIR}/src/*.cpp
  ${SDK_DIR}/src/hal/*.cpp
  ${SDK_DIR}/src/arch/linux/*.cpp
  ${SDK_DIR}/src/dataunpacker/*.cpp
  ${SDK_DIR}/src/dataunpacker/unpacker/*.cpp
)
add_library(rplidar_sdk STATIC ${SDK_SRC})
target_include_directories(rplidar_sdk PUBLIC ${SDK_DIR}/include ${SDK_DIR}/src)
target_compile_options(rplidar_sdk PRIVATE -w)   # vendor code: silence its warnings
target_link_libraries(rplidar_sdk PUBLIC pthread)

add_executable(sdk_probe src/sdk_probe.cpp)
target_link_libraries(sdk_probe rplidar_sdk)

add_executable(lidar_node src/lidar_node.cpp)
target_link_libraries(lidar_node rplidar_sdk)
ament_target_dependencies(lidar_node rclcpp sensor_msgs std_srvs)

install(TARGETS sdk_probe lidar_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
