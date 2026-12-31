cmake_minimum_required(VERSION 3.28)

project(Viper
  VERSION 0.1.0
  DESCRIPTION "Viper: an original F-16 study simulator"
  LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
  message(FATAL_ERROR "In-source builds are not allowed. Use a preset: cmake --workflow --preset <name>")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# No C++20 modules: skip the per-file dependency scan CMake otherwise runs
# for C++20, and keep its .modmap response files (written only by a build)
# out of compile_commands.json, so clang-tidy works on a configured tree.
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(VIPER_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (on in CI)" OFF)
option(VIPER_BUILD_TESTS "Build unit and determinism tests" ON)
option(VIPER_WITH_WINDOW "Build the SDL3/Vulkan window, renderer and the viper app" ON)
option(VIPER_SMALL_CLOUDS "Coarse clouds that a software Vulkan driver can make (CI)" OFF)
option(VIPER_WITH_TRACY "Instrument with the Tracy profiler client (on demand)" OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(ViperCompilerFlags)
include(ViperDependencies)

add_subdirectory(engine)
add_subdirectory(game)
add_subdirectory(apps)

if(VIPER_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
