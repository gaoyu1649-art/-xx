cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME CarrotCup)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME}
        Core/Src/Remote_Control.c
        Core/Src/comp_servo.c
        Core/Src/bsp_servo.c
        Core/Src/bsp_grayscale.c
        Core/Inc/bsp_grayscale.h
        Core/Src/comp_grayscale.c
        Core/Inc/comp_grayscale.h
        Core/Inc/comp_PID.h
        Core/Src/comp_PID.c
        Core/Src/bsp_motor.c
        Core/Inc/bsp_motor.h
        Core/Src/bsp_encoder.c
        Core/Inc/bsp_encoder.h
        Core/Src/comp_chassis.c
        Core/Inc/comp_chassis.h
        Core/Src/bsp_imu.c
        Core/Inc/bsp_imu.h
        Core/Src/comp_imu.c
        Core/Inc/comp_imu.h
        Core/Src/comp_state.c
        Core/Inc/comp_state.h
        Core/Src/comp_mission.c
        Core/Inc/comp_mission.h
        Core/Src/usart_user.c
        Core/Src/led_show.c
        Core/Inc/led_show.h
)

add_subdirectory(cmake/stm32cubemx)

option(CARROTCUP_LED_SHOW "Start the PB15 LED task" ON)
if(NOT CARROTCUP_LED_SHOW)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CARROTCUP_LED_OFF)
endif()

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE_NAME:${PROJECT_NAME}>"
        "${PROJECT_NAME}.hex"
    VERBATIM)

find_program(OPENOCD openocd HINTS "D:/stm32+/tools/xpack/xpack-openocd-0.12.0-7/bin")
if(OPENOCD)
    add_custom_target(flash-stlink
        COMMAND "${OPENOCD}" -f interface/stlink.cfg -c "transport select swd"
            -f target/stm32f1x.cfg -c "program {$<TARGET_FILE_NAME:${PROJECT_NAME}>} verify reset exit"
        DEPENDS ${PROJECT_NAME}
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:${PROJECT_NAME}>"
        USES_TERMINAL VERBATIM)
endif()
