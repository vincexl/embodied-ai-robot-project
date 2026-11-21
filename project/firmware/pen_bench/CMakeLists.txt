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
# pen_bench: bench firmware for the pen-lift stage (Claude-written, 2026-11-19).
# Serves a control page over Wi-Fi and takes the same commands over USB serial.
# Shares wifi_config.h, lwipopts.h and pen_config.h with the main firmware.
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(pen_bench C CXX ASM)

pico_sdk_init()

set(MAIN_FIRMWARE ${CMAKE_CURRENT_LIST_DIR}/../pico_fusion_lidar)

# Embed page.html in the firmware as a byte array. Editing page.html makes the
# next build re-run this step.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/page.html)
file(READ ${CMAKE_CURRENT_LIST_DIR}/page.html PAGE_HEX HEX)
string(LENGTH "${PAGE_HEX}" PAGE_HEX_LENGTH)
math(EXPR PAGE_LENGTH "${PAGE_HEX_LENGTH} / 2")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," PAGE_BYTES "${PAGE_HEX}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/generated/page_html.h
  "// Generated from page.html by CMakeLists.txt. Edit page.html, not this file.\n"
  "#pragma once\n#include <stdint.h>\n"
  "static const uint8_t PAGE_HTML[] = {${PAGE_BYTES}};\n"
  "#define PAGE_HTML_LENGTH ${PAGE_LENGTH}\n")

add_executable(pen_bench
  pen_bench.c
  bench_stage.c
  bench_cmd.c
  bench_log.c
  bench_web.c
)

pico_set_program_name(pen_bench "pen_bench")
pico_set_program_version(pen_bench "0.1")

pico_enable_stdio_uart(pen_bench 0)
pico_enable_stdio_usb(pen_bench 1)

# The name the Pico gives the router, and its mDNS name: http://pen-bench.local
target_compile_definitions(pen_bench PRIVATE "CYW43_HOST_NAME=\"pen-bench\"")

# This folder first, so its lwipopts.h (which adds mDNS) wins.
target_include_directories(pen_bench PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_BINARY_DIR}/generated
  ${MAIN_FIRMWARE}
)

target_link_libraries(pen_bench
  pico_stdlib
  pico_cyw43_arch_lwip_threadsafe_background
  pico_lwip_mdns
  hardware_gpio
  hardware_pwm
)

pico_add_extra_outputs(pen_bench)
