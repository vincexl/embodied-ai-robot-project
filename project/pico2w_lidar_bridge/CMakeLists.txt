cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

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
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(pico2w_lidar_bridge C CXX ASM)

pico_sdk_init()

add_executable(pico2w_lidar_bridge
    lidar_bridge.c
    main.c
)

pico_set_program_name(pico2w_lidar_bridge "pico2w_lidar_bridge")
pico_set_program_version(pico2w_lidar_bridge "0.1")

# UART0 (GP0/GP1) belongs to the lidar: the console must stay on USB.
pico_enable_stdio_uart(pico2w_lidar_bridge 0)
pico_enable_stdio_usb(pico2w_lidar_bridge 1)

target_include_directories(pico2w_lidar_bridge PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_compile_definitions(pico2w_lidar_bridge PRIVATE
    CYW43_HOST_NAME="pico-lidar"
)

target_link_libraries(pico2w_lidar_bridge
    pico_stdlib
    hardware_uart
    pico_cyw43_arch_lwip_threadsafe_background
)

pico_add_extra_outputs(pico2w_lidar_bridge)
