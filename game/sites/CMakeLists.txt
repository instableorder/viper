# Ground launch sites (W15 P1): site definitions, spawn and the
# sites.track / sites.decisions systems. See include/viper/sites/sites.hpp.
add_library(viper_sites STATIC src/sites.cpp)
add_library(viper::sites ALIAS viper_sites)
target_include_directories(viper_sites PUBLIC include)
target_link_libraries(viper_sites PUBLIC viper::world viper::sim viper::weapons viper::sensors viper::core)
viper_target(viper_sites)
