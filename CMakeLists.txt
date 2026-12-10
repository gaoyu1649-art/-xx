cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME CarrotCup)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Core/Src/rc_rx.c
        Core/Src/yk.c
        Core/Src/dp.c
        Core/Src/pid.c
        Core/Src/pz.c
        Core/Src/jl.c
        Core/Src/dj.c
        Core/Src/zx.c
        Core/Src/rw.c
        Core/Src/servo_sweep.c
        Core/Src/car_radio.c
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
        Core/Src/usart_user.c)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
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
