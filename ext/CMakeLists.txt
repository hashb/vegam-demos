# The vegam WebAssembly module of the demos: vegam's own bindings plus the
# extensions in this directory, built against an unchanged vegam at a pinned
# revision. Configure with emcmake:
#
#   emcmake cmake -S ext -B build/ext -DEigen3_DIR=<eigen>/share/eigen3/cmake
#   cmake --build build/ext
#
# writes build/ext/wasm/vegam.{js,wasm}. vegam is fetched from GitHub at
# VEGAM_REVISION; FETCHCONTENT_SOURCE_DIR_VEGAM=<dir> uses a source tree at
# that revision instead (scripts/build-wasm.sh exports one from a local
# checkout). See README.md.
cmake_minimum_required(VERSION 3.18)
project(vegam_demos_ext LANGUAGES CXX)

if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "Configure with the Emscripten toolchain (emcmake cmake ...)")
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(VEGAM_REVISION 1566eeb8100ff0c52d55a0611c964c84b8361499 CACHE STRING
    "vegam commit the extension is built against")
set(VEGAM_REPOSITORY https://github.com/hashb/vegam-topp3-dev.git CACHE STRING
    "vegam Git repository")

# vegam as a library only: its own WebAssembly target is replaced by the one below.
set(VEGAM_BUILD_WASM OFF CACHE BOOL "" FORCE)
set(VEGAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(VEGAM_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(VEGAM_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
set(VEGAM_INSTALL OFF CACHE BOOL "" FORCE)

include(FetchContent)
FetchContent_Declare(vegam
  GIT_REPOSITORY ${VEGAM_REPOSITORY}
  GIT_TAG ${VEGAM_REVISION})
FetchContent_MakeAvailable(vegam)

file(STRINGS "${vegam_SOURCE_DIR}/VERSION" VEGAM_VERSION LIMIT_COUNT 1)

# As vegam's own WebAssembly build (its CMakeLists.txt, VEGAM_BUILD_WASM):
# native WebAssembly exceptions and 128-bit SIMD, in every object of the module.
option(VEGAM_WASM_SIMD "Compile the WebAssembly module with 128-bit SIMD" ON)
target_compile_options(vegam PUBLIC -fwasm-exceptions)
if(VEGAM_WASM_SIMD)
  target_compile_options(vegam PUBLIC -msimd128)
endif()

add_executable(vegam_wasm module.cpp)
# Only search the vegam root for quoted includes. Its VERSION file otherwise
# shadows the standard <version> header on case-insensitive filesystems.
target_compile_options(vegam_wasm PRIVATE -iquote "${vegam_SOURCE_DIR}")
target_link_libraries(vegam_wasm PRIVATE vegam)
target_compile_definitions(vegam_wasm PRIVATE VEGAM_VERSION="${VEGAM_VERSION}")
target_compile_options(vegam_wasm PRIVATE -Wall -Wextra)
target_link_options(vegam_wasm PRIVATE
  -lembind -fwasm-exceptions
  -sMODULARIZE=1 -sEXPORT_ES6=1 -sEXPORT_NAME=createVegam
  -sENVIRONMENT=web,worker,node
  -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1MB
  --post-js ${CMAKE_CURRENT_SOURCE_DIR}/shim.js
  $<$<NOT:$<CONFIG:Debug>>:-O3>)
set_property(TARGET vegam_wasm APPEND PROPERTY LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/shim.js)
set_target_properties(vegam_wasm PROPERTIES
  OUTPUT_NAME vegam
  SUFFIX ".js"
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/wasm)
