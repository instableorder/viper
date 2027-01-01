# Routes and plans: steerpoints, their file format, and the courses, distances, speeds and
# times between them, and the way from a jet to one. Knows neither flight model nor UI.
add_library(viper_mission STATIC src/plan.cpp src/route.cpp src/steering.cpp src/timetable.cpp)
add_library(viper::mission ALIAS viper_mission)
target_include_directories(viper_mission PUBLIC include)
target_link_libraries(viper_mission PUBLIC viper::sim PRIVATE viper::core)
viper_target(viper_mission)
