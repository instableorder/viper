# The F-16's synthesised cockpit sound (plan B, DR-31); see cockpit_sound.hpp.
add_library(viper_sound STATIC src/cockpit_sound.cpp)
add_library(viper::sound ALIAS viper_sound)
target_include_directories(viper_sound PUBLIC include)
target_link_libraries(viper_sound PUBLIC viper::audio PRIVATE viper::flight viper::core)
viper_target(viper_sound)
