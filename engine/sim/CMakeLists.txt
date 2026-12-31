set(VIPER_SIM_SOURCES
  src/command.cpp
  src/console.cpp
  src/ecs.cpp
  src/replay.cpp
  src/snapshot.cpp
  src/sun.cpp
  src/track.cpp
  src/tunables.cpp
  src/vehicle.cpp
  src/world.cpp)

add_library(viper_sim STATIC ${VIPER_SIM_SOURCES})
add_library(viper::sim ALIAS viper_sim)
target_include_directories(viper_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_sim PUBLIC viper::core)
viper_target(viper_sim)
