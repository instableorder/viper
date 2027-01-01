# F-16 HUD symbology (M5): what the HUD shows, as lines in HUD angles, built
# from presentation data. No graphics code: the renderer draws the lines.
add_library(viper_hud STATIC src/hud.cpp src/stroke_font.cpp)
add_library(viper::hud ALIAS viper_hud)
target_include_directories(viper_hud PUBLIC include)
target_link_libraries(viper_hud PUBLIC viper::sim viper::mission)
viper_target(viper_hud)
