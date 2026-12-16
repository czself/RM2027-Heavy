cmake_minimum_required(VERSION 3.16)
project(RM2027_Heavy LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

include(CTest)
add_subdirectory(YZ_Chassis)

# Offline comparisons, excluded from the C board firmware.
foreach(example sweep input_comparison accuracy)
    add_executable(yz_${example} review/${example}.c)
    target_link_libraries(yz_${example} PRIVATE yz_plant)
endforeach()
if(BUILD_TESTING)
    add_test(NAME cascade_accuracy COMMAND yz_accuracy)
endif()
