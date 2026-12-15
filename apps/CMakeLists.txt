add_executable(viper_headless headless/main.cpp)
target_link_libraries(viper_headless PRIVATE viper::testbed viper::platform)
viper_target(viper_headless)
