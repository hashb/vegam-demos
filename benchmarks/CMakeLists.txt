cmake_minimum_required(VERSION 3.18)
project(vegam_benchmarks LANGUAGES CXX)

set(VEGAM_SOURCE_DIR "" CACHE PATH "Local vegam checkout to build instead of an installed package")
if(VEGAM_SOURCE_DIR)
  add_subdirectory("${VEGAM_SOURCE_DIR}" vegam EXCLUDE_FROM_ALL)
else()
  find_package(vegam CONFIG REQUIRED)
endif()

add_executable(vegam_benchmark benchmark.cpp)
target_link_libraries(vegam_benchmark PRIVATE vegam::vegam)

add_executable(vegam_benchmark_waypoints benchmark_waypoints.cpp)
target_link_libraries(vegam_benchmark_waypoints PRIVATE vegam::vegam)

option(VEGAM_BENCHMARK_RUCKIG "Enable the optional Ruckig Cloud waypoint benchmark" OFF)
if(VEGAM_BENCHMARK_RUCKIG)
  find_package(ruckig CONFIG REQUIRED)
  target_link_libraries(vegam_benchmark_waypoints PRIVATE ruckig::ruckig)
  target_compile_definitions(vegam_benchmark_waypoints PRIVATE VEGAM_BENCHMARK_RUCKIG)
endif()
