# The target drone (W03): a scripted point-mass target to shoot at. See
# include/viper/targets/drone.hpp.
add_library(viper_targets STATIC src/drone.cpp)
add_library(viper::targets ALIAS viper_targets)
target_include_directories(viper_targets PUBLIC include)
target_link_libraries(viper_targets PUBLIC viper::world viper::threats viper::weapons viper::sim viper::fm viper::core)
viper_target(viper_targets)