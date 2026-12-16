# VR through OpenXR (DR-10): runtime, session, eye swapchains and the frame
# loop. The loader is opened at run time; only the API headers are needed to
# build (cmake/ViperDependencies.cmake).
add_library(viper_xr STATIC src/xr.cpp)
add_library(viper::xr ALIAS viper_xr)
target_include_directories(viper_xr PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_xr PUBLIC viper::platform_window PRIVATE viper_openxr_headers SDL3::SDL3)
viper_target(viper_xr)
