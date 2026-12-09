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
set(CMAKE_PROJECT_NAME H750_STW_Learning)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Keep the STM32H750's 128 KiB Flash budget when adding the ADC HAL in Debug.
# Optimise the ADC driver only, so existing application code remains easy to step through.
set_property(SOURCE
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c"
    TARGET_DIRECTORY STM32_Drivers APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-Os>"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
option(MOTOR_MANAGER_SIMTEST
       "Build the MotorManager simulated-bus test instead of the serial app"
       OFF)

if(MOTOR_MANAGER_SIMTEST)
    # 模拟构建用假的板级CAN替换真实实现：假实现一帧都不发，
    # 这样才能构造"发送队列永远满"而电机完全不动。
    set(BOARD_CAN_SOURCE 00ProjectRoot/SimTest/bsp_can_sim.c)
else()
    set(BOARD_CAN_SOURCE 00ProjectRoot/0_BoardBSP/FDCAN/bsp_can.c)
endif()

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 用户代码分层：板级CAN/串口 -> STW设备驱动 -> 电机管理 -> 应用入口。
    ${BOARD_CAN_SOURCE}
    00ProjectRoot/0_BoardBSP/UART/bsp_uart.c
    # 板载按键：急停的触发源。三个应用入口里只有串口应用会去取按键状态，
    # 但文件本身与CAN实现无关，放在公共列表里省得以后多一处开关。
    00ProjectRoot/0_BoardBSP/Key/bsp_key.c
    00ProjectRoot/1_Devices/STW_Motor/stw_motor.c
    # IMU设备层只依赖板级CAN帧类型，不依赖任何电机代码，所以放在公共列表里：
    # 三个应用入口（含SimTest）都能直接调用它做解析用例。
    00ProjectRoot/1_Devices/DM_IMU/dm_imu.c
    00ProjectRoot/1_Devices/M2006/m2006.c
    00ProjectRoot/4_Application/MotorManager/motor_config.c
    00ProjectRoot/4_Application/MotorManager/motor_manager.c
    # IMU位置跟随：只依赖管理层和数学库，不认识串口也不认识板级CAN，
    # 所以放在公共列表里，模拟构建能直接对同一份实现跑用例。
    #
    # **模拟姿态流的注入点在调用方**（串口应用接真实IMU快照，SimTest接自己
    # 造的假流），本文件里没有任何测试开关——正常固件跑的是和测试里
    # 一模一样的这份代码，没有"测试专用分支"能掩盖行为差异。
    00ProjectRoot/4_Application/ImuFollow/imu_follow.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    00ProjectRoot/0_BoardBSP/FDCAN
    00ProjectRoot/0_BoardBSP/UART
    00ProjectRoot/0_BoardBSP/Key
    00ProjectRoot/1_Devices/STW_Motor
    00ProjectRoot/1_Devices/DM_IMU
    00ProjectRoot/1_Devices/M2006
    00ProjectRoot/4_Application/MotorManager
    00ProjectRoot/4_Application/ImuFollow
)

# 应用入口二选一，默认保持原来的串口测试应用。
#
# 打开MOTOR_MANAGER_SELFTEST后，应用入口换成管理层的直接调用自检：
# 不解析任何串口命令，直接调用MotorManager_* 并比对返回码。
# 串口命令路径在HandleCommand/HandleGroup里已有一层前置拦截，
# 那些拦截会先于管理层返回，用串口测不出管理层的守卫是否真的生效。
#
# 用法：
#   cmake -DMOTOR_MANAGER_SELFTEST=ON ...   （或在已有构建目录里改CMakeCache）
# 打开后编译产物仍是同一个elf，烧录后串口直接输出逐条PASS/FAIL。
option(MOTOR_MANAGER_SELFTEST
       "Build the MotorManager direct-call selftest instead of the serial app"
       OFF)

option(BENCH_LCD_ENABLED "Show the read-only dashboard on the WeAct ST7735" ON)

# 两个测试构建都替换应用入口，同时打开会互相覆盖，直接拒绝。
# 模拟测试还必须换掉板级CAN，更不能和真实固件混编。
if(MOTOR_MANAGER_SELFTEST AND MOTOR_MANAGER_SIMTEST)
    message(FATAL_ERROR
        "MOTOR_MANAGER_SELFTEST and MOTOR_MANAGER_SIMTEST are mutually exclusive")
endif()

if(MOTOR_MANAGER_SIMTEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/SimTest/motor_manager_simtest.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/SimTest
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        MOTOR_MANAGER_SIMTEST=1
    )
elseif(MOTOR_MANAGER_SELFTEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/4_Application/MotorManagerSelfTest/motor_manager_selftest.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/4_Application/MotorManagerSelfTest
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        MOTOR_MANAGER_SELFTEST=1
    )
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/4_Application/MotorTest/motor_test.c
        00ProjectRoot/4_Application/ImuDemo/imu_demo.c
        00ProjectRoot/4_Application/M2006/m2006_app.c
        00ProjectRoot/4_Application/Force6D/force6d.c
        00ProjectRoot/4_Application/RingForce/ring_force.c
        00ProjectRoot/4_Application/SpringDisplacement/spring_displacement.c
        00ProjectRoot/1_Devices/HKVL75/hkvl75.c
        00ProjectRoot/1_Devices/RingForce/ring_force_protocol.c
        00ProjectRoot/3_Algorithm/MotionObserver/motion_observer.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        00ProjectRoot/4_Application/MotorTest
        00ProjectRoot/4_Application/ImuDemo
        00ProjectRoot/4_Application/M2006
        00ProjectRoot/4_Application/Force6D
        00ProjectRoot/4_Application/RingForce
        00ProjectRoot/4_Application/SpringDisplacement
        00ProjectRoot/1_Devices/HKVL75
        00ProjectRoot/1_Devices/RingForce
        00ProjectRoot/3_Algorithm/MotionObserver
    )

    # Fit diagnostic commands and sensors in the H750's 128 KiB flash.
    set_property(SOURCE
        00ProjectRoot/4_Application/MotorTest/motor_test.c
        00ProjectRoot/4_Application/RingForce/ring_force.c
        00ProjectRoot/1_Devices/RingForce/ring_force_protocol.c
        APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-Os>"
    )

    if(BENCH_LCD_ENABLED)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            00ProjectRoot/0_BoardBSP/LCD/bsp_lcd.c
            00ProjectRoot/4_Application/LcdDashboard/lcd_dashboard.c
            Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
        )
        target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
            00ProjectRoot/0_BoardBSP/LCD
            00ProjectRoot/4_Application/LcdDashboard
        )
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            BENCH_LCD_ENABLED=1
            HAL_SPI_MODULE_ENABLED
        )
        # LCD and the serial front end share the H750's 128 KiB budget.
        # Keep the underlying control modules at their normal Debug setting.
        set_property(SOURCE
            00ProjectRoot/0_BoardBSP/LCD/bsp_lcd.c
            00ProjectRoot/4_Application/LcdDashboard/lcd_dashboard.c
            Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
            APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-Os>"
        )
    endif()
endif()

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
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
