# The composition root: builds a world from the game modules.
add_library(viper_session STATIC src/session.cpp)
add_library(viper::session ALIAS viper_session)
target_include_directories(viper_session PUBLIC include)
target_link_libraries(viper_session PUBLIC viper::world viper::flight viper::threats)
viper_target(viper_session)
