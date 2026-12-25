# The threat feed (W17): what each aircraft's receiver notices, derived from
# saved state and published as plain data.
add_library(viper_threats STATIC src/threat_feed.cpp)
add_library(viper::threats ALIAS viper_threats)
target_include_directories(viper_threats PUBLIC include)
target_link_libraries(viper_threats PUBLIC viper::weapons viper::sensors viper::world viper::sim viper::fm viper::core)
viper_target(viper_threats)
