cmake_minimum_required(VERSION 3.16)
project(yz_chassis LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(yz_chassis STATIC
    yz_geometry.c yz_can.c yz_chassis.c
    motion/yz_radio.c motion/yz_motion.c motion/yz_power.c
    ../RC_Control_Computation/ET08.c
    ../Wheel_kinematics/MecanumWheel.c
    ../Extern/Classic/Chassis_SpeedControl.c
    ../PID/PID.c)
target_include_directories(yz_chassis PUBLIC . motion ../Wheel_kinematics
    ../Extern/Classic ../PID ../Motor_Drivers ../RC_Control_Computation)
target_link_libraries(yz_chassis PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(yz_chassis PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()

# Linux-only fixture. The firmware uses the actual HAL and its own main.
add_library(yz_port STATIC board/yz_port.c board/yz_profile.c motion/yz_frames.c
    ../Motor_Drivers/3508_Driver.c ../Motor_Drivers/DM_ControlMode.c
    ../Motor_Drivers/DM_J4310_2EC_Driver.c ../Motor_Drivers/DM_J4340_2EC_Driver.c)
target_include_directories(yz_port PUBLIC tests/host)
target_link_libraries(yz_port PUBLIC yz_chassis)

add_executable(yz_preview tools/preview.c)
target_link_libraries(yz_preview PRIVATE yz_chassis)

add_executable(yz_calibrate tools/calibrate.c)
target_link_libraries(yz_calibrate PRIVATE yz_chassis)
add_library(yz_plant STATIC sim/yz_plant.c)
target_include_directories(yz_plant PUBLIC sim)
target_link_libraries(yz_plant PUBLIC yz_port)
add_executable(yz_sim sim/main.c sim/slalom.c)
target_link_libraries(yz_sim PRIVATE yz_plant)

option(YZ_CYCLES "Build the optional MuJoCo host bridge" OFF)
if(YZ_CYCLES)
    set_target_properties(yz_chassis yz_port yz_plant PROPERTIES POSITION_INDEPENDENT_CODE ON)
    add_library(yz_cycles SHARED sim/cycles.c)
    target_link_libraries(yz_cycles PRIVATE yz_plant)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(yz_dm_test tests/test_dm_id.c tools/dm_id/dm_probe.c)
    target_include_directories(yz_dm_test PRIVATE tools/dm_id)
    target_compile_definitions(yz_dm_test PRIVATE DM_ALLOW_ID=1)
    add_test(NAME dm_registers COMMAND yz_dm_test)
    add_executable(yz_joint_test tests/test_joint.c)
    target_include_directories(yz_joint_test PRIVATE tools/dm_id)
    target_compile_definitions(yz_joint_test PRIVATE DM_JOINT=1 DM_SCAN_BUS=1)
    add_test(NAME can1_counters COMMAND yz_joint_test)
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME dm_batch COMMAND ${Python3_EXECUTABLE} -B
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_dm_cli.py)
        add_test(NAME can1_replay COMMAND ${Python3_EXECUTABLE} -B
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_joint_cli.py)
    endif()
    add_executable(yz_test tests/test_chassis.c tests/port_checks.c)
    target_link_libraries(yz_test PRIVATE yz_port)
    add_test(NAME yz_chassis COMMAND yz_test)
    add_executable(yz_motion_test tests/test_motion.c)
    target_link_libraries(yz_motion_test PRIVATE yz_plant)
    add_test(NAME motion_faults COMMAND yz_motion_test)
    add_executable(yz_field_test tests/test_field.c)
    target_link_libraries(yz_field_test PRIVATE yz_plant)
    add_test(NAME field_replay COMMAND yz_field_test)
    add_executable(yz_disturbance_test tests/test_step_disturbances.c)
    target_link_libraries(yz_disturbance_test PRIVATE yz_plant)
    add_test(NAME step_disturbances COMMAND yz_disturbance_test)
    add_executable(yz_mit_test tests/test_mit.c)
    target_link_libraries(yz_mit_test PRIVATE yz_plant)
    add_test(NAME mit_control COMMAND yz_mit_test)
    add_executable(yz_io_test tests/test_io.c board/drive/yz_io.c)
    target_include_directories(yz_io_test PRIVATE tests/io)
    target_link_libraries(yz_io_test PRIVATE yz_chassis)
    add_test(NAME board_io COMMAND yz_io_test)

    add_test(NAME preview_left COMMAND yz_preview 0 1 0 2 3)
    set_tests_properties(preview_left PROPERTIES PASS_REGULAR_EXPRESSION "left=-4.000 rad/s, right=-6.000 rad/s")
    add_test(NAME reject_nan COMMAND yz_preview nan 0 0)
    add_test(NAME calibrate_left COMMAND yz_calibrate -43 -0.58049158 -1.65 -0.572)
    add_test(NAME calibrate_right COMMAND yz_calibrate -43 0.50049158 1.57 0.492)
    set_tests_properties(calibrate_left PROPERTIES PASS_REGULAR_EXPRESSION "sign=.[1] zero_rad=0.1700")
    set_tests_properties(calibrate_right PROPERTIES PASS_REGULAR_EXPRESSION "sign=-1 zero_rad=-0.2500")
    add_test(NAME reject_interference COMMAND yz_calibrate -39 -0.51 -1.65 -0.5)
    set_tests_properties(reject_nan reject_interference PROPERTIES WILL_FAIL TRUE)
    add_test(NAME wheels_only COMMAND yz_sim wheels)
    add_test(NAME drive COMMAND yz_sim drive)
    add_test(NAME slalom COMMAND yz_sim slalom)
    if(YZ_CYCLES)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(NAME three_cycles COMMAND ${Python3_EXECUTABLE} -B
            ${CMAKE_CURRENT_SOURCE_DIR}/tools/cycles.py $<TARGET_FILE:yz_cycles>)
    endif()
    foreach(h 100 150 200)
        add_test(NAME step_${h} COMMAND yz_sim step ${h})
    endforeach()
endif()
