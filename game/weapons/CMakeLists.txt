# Weapon definitions (W04): the loader that reads data/weapons/<codename>/
# into plain parameter blocks. See include/viper/weapons/params.hpp.
add_library(viper_weapons STATIC src/params.cpp)
add_library(viper::weapons ALIAS viper_weapons)
target_include_directories(viper_weapons PUBLIC include)
target_link_libraries(viper_weapons PUBLIC viper::sensors viper::fm viper::core)
viper_target(viper_weapons)
