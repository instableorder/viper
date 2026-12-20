# Weapon definitions (W04): the loader that reads data/weapons/<codename>/
# into plain parameter blocks, the definition and the library. See
# include/viper/weapons/definition.hpp and library.hpp.
# Munition dynamics (W05 P1): the point-mass step both the live sim and the
# fly-out predictor call. See include/viper/weapons/body.hpp.
# Munition entity and the weapons.dynamics system (W05 P2): munition.hpp.
add_library(viper_weapons STATIC src/params.cpp src/library.cpp src/body.cpp src/munition_system.cpp)
add_library(viper::weapons ALIAS viper_weapons)
target_include_directories(viper_weapons PUBLIC include)
target_link_libraries(viper_weapons PUBLIC viper::sensors viper::world viper::sim viper::fm viper::core)
viper_target(viper_weapons)
