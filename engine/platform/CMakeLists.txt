# Platform services without a window (clock, paths, session log, pacing,
# profiler). The window, Vulkan device and swapchain live in window/ and are
# built only with VIPER_WITH_WINDOW.
find_package(Threads REQUIRED)
add_library(viper_platform STATIC src/platform.cpp src/sim_thread.cpp)
add_library(viper::platform ALIAS viper_platform)
target_include_directories(viper_platform PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_platform PUBLIC viper::core Threads::Threads)
target_compile_definitions(viper_platform PRIVATE
  VIPER_PLATFORM_TAG="${VIPER_PLATFORM_TAG}"
  VIPER_VERSION="${PROJECT_VERSION}"
  VIPER_BUILD_TYPE="$<IF:$<CONFIG:>,${CMAKE_BUILD_TYPE},$<CONFIG>>")
viper_target(viper_platform)

if(VIPER_WITH_WINDOW)
  add_library(viper_platform_window STATIC window/src/window.cpp)
  add_library(viper::platform_window ALIAS viper_platform_window)
  target_include_directories(viper_platform_window PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/window/include")
  target_link_libraries(viper_platform_window PUBLIC viper::platform viper_volk SDL3::SDL3)
  viper_target(viper_platform_window)
endif()
