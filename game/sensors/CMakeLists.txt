# Pure functions that say how strong a source is to a sensor. No state, no systems.
add_library(viper_sensors STATIC src/geometry.cpp src/infrared.cpp src/radar.cpp src/laser.cpp src/imaging.cpp)
add_library(viper::sensors ALIAS viper_sensors)
target_include_directories(viper_sensors PUBLIC include)
target_link_libraries(viper_sensors PUBLIC viper::world viper::sim viper::fm viper::core)
viper_target(viper_sensors)
