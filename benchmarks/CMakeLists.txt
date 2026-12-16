cmake_minimum_required(VERSION 3.18)
project(vegam_benchmarks LANGUAGES CXX)

set(VEGAM_SOURCE_DIR "" CACHE PATH "Local vegam checkout to build instead of an installed package")
if(VEGAM_SOURCE_DIR)
  add_subdirectory("${VEGAM_SOURCE_DIR}" vegam EXCLUDE_FROM_ALL)
else()
  find_package(vegam CONFIG REQUIRED)
endif()

add_executable(solver_scaling solver_scaling.cpp)
target_link_libraries(solver_scaling PRIVATE vegam::vegam)

add_executable(waypoint_quality waypoint_quality.cpp)
target_link_libraries(waypoint_quality PRIVATE vegam::vegam)

option(VEGAM_BENCHMARK_RUCKIG "Enable the optional Ruckig Cloud waypoint benchmark" OFF)
if(VEGAM_BENCHMARK_RUCKIG)
  find_package(ruckig CONFIG REQUIRED)
  target_link_libraries(waypoint_quality PRIVATE ruckig::ruckig)
  target_compile_definitions(waypoint_quality PRIVATE VEGAM_BENCHMARK_RUCKIG)
endif()
