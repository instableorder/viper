# M2: one pass that clears the swapchain image and draws the Dear ImGui debug
# UI. The render graph of views (DR-10) replaces the pass in M5.
add_library(viper_render STATIC src/renderer.cpp src/debug_ui.cpp)
add_library(viper::render ALIAS viper_render)
target_include_directories(viper_render PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_render PUBLIC viper::platform_window viper::sim viper_imgui)
viper_target(viper_render)
