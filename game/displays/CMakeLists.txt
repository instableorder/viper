# Cockpit display pages (crude-fight slice, S9): what the MFDs and the DED
# show, as lines in millimetres on the screen, built from presentation data.
# No graphics code: the renderer draws the lines into the display images.
add_library(viper_displays STATIC src/displays.cpp)
add_library(viper::displays ALIAS viper_displays)
target_include_directories(viper_displays PUBLIC include)
target_link_libraries(viper_displays PUBLIC viper::hud viper::mission)
viper_target(viper_displays)
