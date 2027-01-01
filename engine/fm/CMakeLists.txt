# Flight model (M3): TP-1538 aerodynamics, FLCS, engine, gear, rigid body.
add_library(viper_fm STATIC
  src/atmosphere.cpp
  src/f16.cpp
  src/f16_aero.cpp
  src/f16_data.cpp
  src/f16_engine.cpp
  src/f16_gear.cpp
  src/f16_mass.cpp
  src/f16_stores.cpp
  src/f16_place.cpp
  src/f16_state.cpp
  src/f16_flcs.cpp
  src/level_speed.cpp
  src/table.cpp)
add_library(viper::fm ALIAS viper_fm)
target_include_directories(viper_fm PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_fm PUBLIC viper::sim viper::core)
viper_target(viper_fm)
