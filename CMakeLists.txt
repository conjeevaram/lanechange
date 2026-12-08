cmake_minimum_required(VERSION 3.16)
project(lanechange CXX)

# Release unless told otherwise. for sanitizers:
# cmake -B build-debug -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined"
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

enable_testing()

add_executable(test_stopping tests/test_stopping.cpp)
add_test(NAME stopping COMMAND test_stopping)

add_executable(test_idm tests/test_idm.cpp)
add_test(NAME idm COMMAND test_idm)

add_executable(test_lateral tests/test_lateral.cpp)
add_test(NAME lateral COMMAND test_lateral)

add_executable(test_lanes tests/test_lanes.cpp)
add_test(NAME lanes COMMAND test_lanes)

add_executable(lanechange src/main.cpp)

add_executable(test_lane_scenario tests/test_lane_scenario.cpp)
add_test(NAME lane_scenario COMMAND test_lane_scenario)

add_executable(test_rules tests/test_rules.cpp)
add_test(NAME rules COMMAND test_rules)
