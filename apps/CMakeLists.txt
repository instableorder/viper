add_executable(viper_headless headless/main.cpp)
target_link_libraries(viper_headless PRIVATE viper::testbed viper::platform)
viper_target(viper_headless)

if(VIPER_WITH_WINDOW)
  add_executable(viper viper/main.cpp)
  target_link_libraries(viper PRIVATE viper::testbed viper::platform viper::render)
  viper_target(viper)

  add_executable(viper_input_probe input_probe/main.cpp)
  target_link_libraries(viper_input_probe PRIVATE viper::input_sdl)
  viper_target(viper_input_probe)
endif()
