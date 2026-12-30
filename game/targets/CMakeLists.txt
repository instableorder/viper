# The target drone (W03): a scripted point-mass target to shoot at. See
# include/viper/targets/drone.hpp. Static ground objects (W16): ground.hpp.
add_library(viper_targets STATIC src/drone.cpp src/ground.cpp)
add_library(viper::targets ALIAS viper_targets)
target_include_directories(viper_targets PUBLIC include)
target_link_libraries(viper_targets PUBLIC viper::world viper::sim viper::fm viper::core)
viper_target(viper_targets)