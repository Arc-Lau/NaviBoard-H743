cmake_minimum_required(VERSION 3.20)
project(NavigationTests LANGUAGES C)
enable_testing()
add_executable(navigation_test navigation_test.c
    ../Core/Src/bsp.c ../User_Application/Src/navigation.c
    ../User_Application/Src/navigation_can.c
    ../User_Algorithm/Src/data_treating.c ../User_Algorithm/Src/user_coord.c
    ../User_Algorithm/Src/user_distance_control.c
    ../User_Drives/User_Sensor/Src/user_stp23.c
    ../User_Drives/User_Peripheral/Src/user_uart.c
    ../User_Architect/Src/user_codec.c ../User_Architect/Src/user_systick.c
    ../Drivers/CMSIS/DSP/Source/BasicMathFunctions/arm_dot_prod_f32.c
    ../Drivers/CMSIS/DSP/Source/ControllerFunctions/arm_sin_cos_f32.c
    ../Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c
    ../Drivers/CMSIS/DSP/Source/CommonTables/arm_common_tables.c
    ../User_Architect/User_Buffer/Src/user_queue.c
    ../User_Architect/User_Buffer/Src/user_ring_buffe.c)
target_include_directories(navigation_test PRIVATE . ../Core/Inc ../Drivers/CMSIS/DSP/Include ../Drivers/CMSIS/Include)
target_compile_options(navigation_test PRIVATE -UNDEBUG -Wall)
target_link_libraries(navigation_test PRIVATE m)
if(MINGW)
    target_link_options(navigation_test PRIVATE -static)
endif()
# esp_receiver.cpp is an NV2 fixture. Test NV3 at the H743 UART boundary.
add_test(NAME navigation COMMAND navigation_test)
add_test(NAME can_odometry COMMAND navigation_test can-odometry)
add_test(NAME nv3_yaw COMMAND navigation_test nv3-yaw)
add_test(NAME nv4_imu COMMAND navigation_test nv4-imu)
add_test(NAME no_can_start COMMAND navigation_test fail-start)
