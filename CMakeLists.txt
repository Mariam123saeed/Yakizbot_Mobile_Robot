cmake_minimum_required(VERSION 3.13)
 
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(yakizbot_firmware C CXX ASM)

 
pico_sdk_init()

 
set(MICRO_ROS_DIR ${CMAKE_CURRENT_LIST_DIR}/micro_ros_raspberrypi_pico_sdk)

 
add_executable(yakizbot_firmware
   
    App/main.cpp
    App/RobotSystem.cpp
    # HAL (Hardware Abstraction Layer)
    HAL/Encoder/encoder_hal.cpp
    HAL/IMU/MPU9250_HAL.cpp
    HAL/motor/motor_hal.cpp
    
    # Service Layer
    Service/Encoder/encoder_service.cpp
    Service/IMU/MPU9250_Service.cpp
    Service/motor/motor_service.cpp
    Service/PID/PID.cpp
    ${MICRO_ROS_DIR}/pico_uart_transport.c
)

 
target_link_libraries(yakizbot_firmware
    pico_stdlib                 
    hardware_gpio               
    hardware_timer              
    hardware_pwm                
    hardware_i2c                
    ${MICRO_ROS_DIR}/libmicroros/libmicroros.a    
)

 
target_include_directories(yakizbot_firmware PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/App
    ${CMAKE_CURRENT_LIST_DIR}/HAL
    ${CMAKE_CURRENT_LIST_DIR}/Service
    ${MICRO_ROS_DIR}/libmicroros/include    
    ${MICRO_ROS_DIR}   
)

 
target_compile_definitions(yakizbot_firmware PRIVATE
    RMW_UXRCE_TRANSPORT_CUSTOM
)

 
pico_enable_stdio_uart(yakizbot_firmware 0)
pico_enable_stdio_usb(yakizbot_firmware 1)

 
pico_add_extra_outputs(yakizbot_firmware)