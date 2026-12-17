# Always run the application-level comparison, including on machines without QEMU.
add_executable(yz_rtos_control_test control.c ../../app/yz_control.c ../../app/yz_report.c
    ../../board/drive/yz_settings.c)
target_compile_definitions(yz_rtos_control_test PRIVATE YZ_STANDALONE_WHEELS=1)
target_link_libraries(yz_rtos_control_test PRIVATE yz_plant)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(yz_rtos_control_test PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME rtos_control COMMAND yz_rtos_control_test)

# Cross-build a second test using the real Cortex-M4F kernel and simulated peripherals.
find_program(YZ_QEMU_SYSTEM_ARM NAMES qemu-system-arm)
find_program(YZ_ARM_GCC NAMES arm-none-eabi-gcc)
find_program(YZ_BASH NAMES bash)
find_program(YZ_TIMEOUT NAMES timeout)
if(YZ_QEMU_SYSTEM_ARM AND YZ_ARM_GCC AND YZ_BASH AND YZ_TIMEOUT)
    add_test(NAME rtos_cortex_m4 COMMAND ${CMAKE_COMMAND} -E env
        QEMU_SYSTEM_ARM=${YZ_QEMU_SYSTEM_ARM} ARM_CC=${YZ_ARM_GCC}
        ${YZ_BASH} ${CMAKE_CURRENT_SOURCE_DIR}/run_qemu.sh)
    set_tests_properties(rtos_cortex_m4 PROPERTIES TIMEOUT 60)
else()
    message(STATUS "rtos_cortex_m4 skipped (requires qemu-system-arm, arm-none-eabi-gcc, bash, timeout)")
endif()
