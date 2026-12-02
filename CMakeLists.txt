cmake_minimum_required(VERSION 3.16)
project(lanechange CXX)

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
