# C++ versions of the browser demos. From the repository root:
#
#   cmake -S examples/cpp -B build/examples -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/examples --parallel
#   ./build/examples/palletizing
#
# vegam is fetched at the revision the demos' WebAssembly module is built from
# (VEGAM_REVISION in ext/CMakeLists.txt). The repository is private: to build
# from a local checkout instead, add
# -DFETCHCONTENT_SOURCE_DIR_VEGAM=/path/to/vegam (at that revision).
cmake_minimum_required(VERSION 3.16)
project(vegam_demo_examples LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(EXT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../ext)
file(READ ${EXT_DIR}/CMakeLists.txt EXT_CMAKE)
string(REGEX MATCH "set\\(VEGAM_REVISION ([0-9a-f]+)" _ "${EXT_CMAKE}")
set(VEGAM_REVISION ${CMAKE_MATCH_1} CACHE STRING "vegam revision (default: the one ext/ is pinned to)")
set(VEGAM_REPOSITORY https://github.com/hashb/vegam-topp3-dev.git CACHE STRING "vegam Git repository")

set(VEGAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(VEGAM_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(VEGAM_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
set(VEGAM_INSTALL OFF CACHE BOOL "" FORCE)

include(FetchContent)
FetchContent_Declare(vegam GIT_REPOSITORY ${VEGAM_REPOSITORY} GIT_TAG ${VEGAM_REVISION})
FetchContent_MakeAvailable(vegam)

find_package(nlohmann_json 3.10 QUIET)
if(NOT nlohmann_json_FOUND)
  FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d)
  FetchContent_MakeAvailable(json)
endif()

set(EXAMPLES
  adhesive_dispensing
  arc_welding
  bin_picking
  hole_drilling
  inspection
  lab_pipette
  lab_tube_rack
  machine_tending
  motion_control_filming
  palletizing
  robot_drawing
  robot_milling
  spray_painting
  two_robot_sync)

foreach(example ${EXAMPLES})
  add_executable(${example} ${example}.cpp)
  target_link_libraries(${example} PRIVATE vegam::vegam nlohmann_json::nlohmann_json)
  target_include_directories(${example} PRIVATE ${EXT_DIR})
  target_compile_definitions(${example} PRIVATE VEGAM_EXAMPLES_DATA="${CMAKE_CURRENT_SOURCE_DIR}/../data")
  if(NOT MSVC)
    target_compile_options(${example} PRIVATE -Wall -Wextra)
  endif()
endforeach()
