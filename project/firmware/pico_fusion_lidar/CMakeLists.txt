# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(pico_fusion C CXX ASM)

pico_sdk_init()

add_executable(pico_fusion
  battery.c
  bno055.c
  lidar_bridge.c
  net_diag.c
  cyw43_ll_stall.c
  pid.c
  wheel_control.c
  encoders.c
  microros_time.c
  pico_fusion.c
  picow_udp_transport.c
  tb6612.c
  pen_stage.c
)

# Added: import the Cortex-M33 micro-ROS archive and headers.
add_library(micro_ros STATIC IMPORTED)
set_target_properties(micro_ros PROPERTIES
  IMPORTED_LOCATION
    "${CMAKE_CURRENT_LIST_DIR}/libmicroros/libmicroros.a"
  INTERFACE_INCLUDE_DIRECTORIES
    "${CMAKE_CURRENT_LIST_DIR}/libmicroros/include"
)

# cyw43_ll_stall.c is the SDK's cyw43_ll.c with an adjustable send-stall timeout and counters
# (see the note at its top). Build it instead of the SDK's copy, never both.
get_target_property(cyw43_sdk_sources cyw43_driver INTERFACE_SOURCES)
set(cyw43_kept_sources "")
set(cyw43_removed 0)
foreach(source ${cyw43_sdk_sources})
  if(source MATCHES "/cyw43_ll\\.c$")
    math(EXPR cyw43_removed "${cyw43_removed} + 1")
  else()
    list(APPEND cyw43_kept_sources ${source})
  endif()
endforeach()
if(NOT cyw43_removed EQUAL 1)
  message(FATAL_ERROR "Expected exactly one cyw43_ll.c in the SDK's cyw43_driver sources, found ${cyw43_removed}")
endif()
set_target_properties(cyw43_driver PROPERTIES INTERFACE_SOURCES "${cyw43_kept_sources}")

pico_set_program_name(pico_fusion "pico_fusion")
pico_set_program_version(pico_fusion "0.1")

pico_enable_stdio_uart(pico_fusion 0)
pico_enable_stdio_usb(pico_fusion 1)

target_include_directories(pico_fusion PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}
)

# Updated: one link block contains the Pico SDK, Wi-Fi, and micro-ROS.
target_link_libraries(pico_fusion
  pico_stdlib
  pico_cyw43_arch_lwip_threadsafe_background
  hardware_adc
  hardware_gpio
  hardware_i2c
  hardware_pwm
  hardware_uart
  micro_ros
)

pico_add_extra_outputs(pico_fusion)
