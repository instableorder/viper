add_executable(viper_headless headless/main.cpp)
target_link_libraries(viper_headless PRIVATE viper::testbed viper::platform)
viper_target(viper_headless)

if(VIPER_WITH_WINDOW)
  add_executable(viper viper/main.cpp)
  target_link_libraries(viper PRIVATE viper::testbed viper::platform viper::render)
  viper_target(viper)
endif()
