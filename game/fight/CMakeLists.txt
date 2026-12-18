# The fight scenario (crude-fight slice): the player's F-16 with its radar
# on and an AI bandit ahead; see fight.hpp.
add_library(viper_fight STATIC src/fight.cpp)
add_library(viper::fight ALIAS viper_fight)
target_include_directories(viper_fight PUBLIC include)
target_link_libraries(viper_fight PUBLIC viper::flight viper::avionics)
viper_target(viper_fight)
