# Weapon definitions (W04): the loader that reads data/weapons/<codename>/
# into plain parameter blocks, the definition and the library — and the
# munition dynamics of W05: the point-mass step both the live sim and the
# fly-out predictor call, the munition entity with its weapons.dynamics
# system, the guidance laws of W09 with their weapons.guidance system,
# the basic infrared seeker of W10 with its weapons.seekers system, the
# fuze of W11 with its weapons.fuze system, and the fly-out predictor of
# W07 (fly_out / impact_point on the same step_body).
# See include/viper/weapons/{definition,library,body,munition,guidance,support,seeker,fuze,flyout}.hpp.
add_library(viper_weapons STATIC src/params.cpp src/library.cpp src/body.cpp src/munition_system.cpp
  src/guidance.cpp src/support.cpp src/seeker.cpp src/fuze.cpp src/flyout.cpp src/release_cue.cpp)
add_library(viper::weapons ALIAS viper_weapons)
target_include_directories(viper_weapons PUBLIC include)
target_link_libraries(viper_weapons PUBLIC viper::sensors viper::world viper::sim viper::fm viper::core)
viper_target(viper_weapons)
