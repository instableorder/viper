# Avionics: the fire-control radar on the vehicle and track interfaces of
# engine/sim, and the navigation computer. No graphics code; the MFD pages and HUD
# draw from what it writes.
add_library(viper_avionics STATIC src/navigation.cpp src/radar.cpp)
add_library(viper::avionics ALIAS viper_avionics)
target_include_directories(viper_avionics PUBLIC include)
target_link_libraries(viper_avionics PUBLIC viper::sim viper::world viper::mission)
viper_target(viper_avionics)
