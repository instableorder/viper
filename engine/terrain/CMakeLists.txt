# Terrain and environment service (M4, DR-12): baked theatre tiles, height,
# normal, surface and ray queries for the sim.
add_library(viper_terrain STATIC
  src/backdrop.cpp
  src/bc7.cpp
  src/pack.cpp
  src/service.cpp
  src/surface.cpp
  src/theatre.cpp
  src/tile.cpp)
add_library(viper::terrain ALIAS viper_terrain)
target_include_directories(viper_terrain PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_terrain PUBLIC viper::sim viper::core PRIVATE viper_zlib)
viper_target(viper_terrain)
