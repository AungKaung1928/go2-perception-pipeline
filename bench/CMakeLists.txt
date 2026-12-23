# Standalone (no ROS): cmake -S bench -B bench/build && cmake --build bench/build && ctest --test-dir bench/build
cmake_minimum_required(VERSION 3.16)
project(ground_bench CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(PCL 1.12 REQUIRED COMPONENTS common filters sample_consensus segmentation)

add_library(ground_split STATIC ground_split.cpp)
target_include_directories(ground_split PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${PCL_INCLUDE_DIRS})
target_link_libraries(ground_split PUBLIC ${PCL_LIBRARIES})
target_compile_options(ground_split PUBLIC -Wall -Wextra)

add_executable(ground_bench ground_bench.cpp)
target_link_libraries(ground_bench ground_split)

add_executable(ransac_iterations ransac_iterations.cpp)
target_link_libraries(ransac_iterations ground_split)

enable_testing()
add_executable(test_ground_split test_ground_split.cpp)
target_link_libraries(test_ground_split ground_split)
add_test(NAME ground_split COMMAND test_ground_split)
