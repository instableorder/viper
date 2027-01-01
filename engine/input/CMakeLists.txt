# Input (M6): bindings, axis shaping, the control mapper and the command
# emitter (no SDL, testable headless), plus the SDL3 device layer, which is
# built with the window (VIPER_WITH_WINDOW) because SDL3 comes with it.
add_library(viper_input STATIC src/bindings.cpp src/mapper.cpp)
add_library(viper::input ALIAS viper_input)
target_include_directories(viper_input PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_input PUBLIC viper::sim PRIVATE viper::core)
viper_target(viper_input)

if(VIPER_WITH_WINDOW)
  add_library(viper_input_sdl STATIC sdl/src/sdl_input.cpp)
  add_library(viper::input_sdl ALIAS viper_input_sdl)
  target_include_directories(viper_input_sdl PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/sdl/include")
  target_link_libraries(viper_input_sdl PUBLIC viper::input viper::core SDL3::SDL3)
  viper_target(viper_input_sdl)
endif()
