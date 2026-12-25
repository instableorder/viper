# The flight world (M6): one F-16 flown by pilot commands; see flight.hpp.
add_library(viper_flight STATIC src/flight.cpp src/f16_vehicle.cpp src/bandit.cpp src/acmi.cpp)
add_library(viper::flight ALIAS viper_flight)
target_include_directories(viper_flight PUBLIC include)
target_link_libraries(viper_flight PUBLIC viper::world viper::weapons viper::sim viper::fm viper::input
  PRIVATE viper::sites)
viper_target(viper_flight)
