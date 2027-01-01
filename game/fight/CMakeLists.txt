# The world one flies in, with every module of the game (flight_world.hpp): the
# session, the F-16's radar and AI bandits (fight.hpp), and AI pilots (viper/ai).
add_library(viper_fight STATIC src/acmi_log.cpp src/fight.cpp src/flight_world.cpp)
add_library(viper::fight ALIAS viper_fight)
target_include_directories(viper_fight PUBLIC include)
target_link_libraries(viper_fight PUBLIC viper::session viper::flight viper::avionics viper::ai)
viper_target(viper_fight)
