cmake_minimum_required(VERSION 3.18)
project(vegam_compare LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(VEGAM_SOURCE_DIR "" CACHE PATH "vegam checkout")
set(RUCKIG_SOURCE_DIR "" CACHE PATH "Ruckig checkout")
set(TOPPRA_SOURCE_DIR "" CACHE PATH "TOPPRA checkout (repository root)")
foreach(dir VEGAM_SOURCE_DIR RUCKIG_SOURCE_DIR TOPPRA_SOURCE_DIR)
  if(NOT EXISTS "${${dir}}/CMakeLists.txt" AND NOT EXISTS "${${dir}}/cpp/CMakeLists.txt")
    message(FATAL_ERROR "Set ${dir}")
  endif()
endforeach()

set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
add_subdirectory("${VEGAM_SOURCE_DIR}" vegam EXCLUDE_FROM_ALL)

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
set(BUILD_CLOUD_CLIENT OFF CACHE BOOL "" FORCE)
add_subdirectory("${RUCKIG_SOURCE_DIR}" ruckig EXCLUDE_FROM_ALL)

set(PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
set(TOPPRA_WARN_ON OFF CACHE BOOL "" FORCE)
add_subdirectory("${TOPPRA_SOURCE_DIR}/cpp" toppra EXCLUDE_FROM_ALL)

add_executable(compare compare.cpp)
target_link_libraries(compare PRIVATE vegam::vegam ruckig::ruckig toppra)
