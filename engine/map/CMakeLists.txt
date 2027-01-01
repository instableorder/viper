# The map of a theatre: projection and shaded relief. Without a window or a GPU:
# engine/ui draws it.
find_package(Threads REQUIRED)
add_library(viper_map STATIC
  src/projection.cpp
  src/relief.cpp)
add_library(viper::map ALIAS viper_map)
target_include_directories(viper_map PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_map PUBLIC viper::terrain PRIVATE viper::core Threads::Threads)
viper_target(viper_map)
