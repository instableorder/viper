# What every combat module shares: entity components, the environment, ids.
add_library(viper_world STATIC src/aspect.cpp src/components.cpp src/decoys.cpp
  src/environment.cpp src/runway.cpp src/weather.cpp)
add_library(viper::world ALIAS viper_world)
target_include_directories(viper_world PUBLIC include)
target_link_libraries(viper_world PUBLIC viper::sim viper::fm viper::core)
viper_target(viper_world)
