cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

project(CarrotCup LANGUAGES C CXX ASM)

add_executable(CarrotCup
    Core/Src/rw.c
    Core/Src/dj.c
    Core/Src/zx.c
    Core/Src/yk.c
    Core/Src/dp.c
    Core/Src/pz.c
    Core/Src/pid.c
    Core/Src/xj.c
    Core/Src/jl.c
    Core/Src/car_radio.c
    Core/Src/rc_rx.c
    Core/Src/comp_grayscale.c
    Core/Src/comp_PID.c
    Core/Src/bsp_grayscale.c
    Core/Src/comp_state.c
    Core/Src/comp_chassis.c
    Core/Src/bsp_motor.c
    Core/Src/bsp_encoder.c
    Core/Src/bsp_imu.c
    Core/Src/comp_imu.c
    Core/Src/usart_user.c
    Core/Src/board.c
)

# 保留原遥控业务，用新板 UART5。灰度和麦轮由 board.c 转接。
set_property(SOURCE Core/Src/car_radio.c APPEND PROPERTY COMPILE_DEFINITIONS huart2=huart5)
set_property(SOURCE Core/Src/bsp_grayscale.c APPEND PROPERTY COMPILE_DEFINITIONS Gray_GetState=Board_Gray_GetState)
set_property(SOURCE Core/Src/comp_chassis.c APPEND PROPERTY COMPILE_DEFINITIONS Chassis_decode=Board_Chassis_decode)
set_property(SOURCE Core/Src/xj.c APPEND PROPERTY COMPILE_DEFINITIONS GrayState_Detect=App_GrayState_Detect)

target_compile_definitions(CarrotCup PRIVATE XIN_CHE)
add_subdirectory(cmake/stm32cubemx)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
target_link_libraries(CarrotCup stm32cubemx)

add_custom_command(TARGET CarrotCup POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE_NAME:CarrotCup>" CarrotCup.hex
    VERBATIM)

find_program(OPENOCD openocd HINTS "D:/stm32+/tools/xpack/xpack-openocd-0.12.0-7/bin")
find_program(XC_PYTHON NAMES python python3)
if(OPENOCD AND XC_PYTHON)
    add_custom_target(flash-stlink
        COMMAND "${XC_PYTHON}" -X utf8 "${CMAKE_CURRENT_SOURCE_DIR}/tools/du.py" --shao --elf "$<TARGET_FILE:CarrotCup>"
        DEPENDS CarrotCup USES_TERMINAL VERBATIM)
endif()
