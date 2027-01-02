# AI pilots: what they decide and how they fly it (pilot.hpp), on the F-16s of game/flight.
add_library(viper_ai STATIC src/flying.cpp src/formation.cpp src/ground.cpp src/leg.cpp src/pilot.cpp src/radio.cpp src/runway.cpp src/senses.cpp src/steer.cpp src/traffic.cpp)
add_library(viper::ai ALIAS viper_ai)
target_include_directories(viper_ai PUBLIC include)
target_link_libraries(viper_ai PUBLIC viper::flight viper::avionics viper::mission viper::world viper::sim viper::core)
viper_target(viper_ai)
