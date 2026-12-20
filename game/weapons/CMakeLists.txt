# Weapon definitions (W04): the loader that reads data/weapons/<codename>/
# into plain parameter blocks, the definition and the library — and the
# munition dynamics of W05: the point-mass step both the live sim and the
# fly-out predictor call, the munition entity with its weapons.dynamics
# system, and the guidance laws of W09 with their weapons.guidance system.
# See include/viper/weapons/{definition,library,body,munition,guidance}.hpp.
add_library(viper_weapons STATIC src/params.cpp src/library.cpp src/body.cpp src/munition_system.cpp
  src/guidance.cpp)
add_library(viper::weapons ALIAS viper_weapons)
target_include_directories(viper_weapons PUBLIC include)
target_link_libraries(viper_weapons PUBLIC viper::sensors viper::world viper::sim viper::fm viper::core)
viper_target(viper_weapons)
