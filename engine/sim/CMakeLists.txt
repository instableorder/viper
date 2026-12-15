add_library(viper_sim INTERFACE)
add_library(viper::sim ALIAS viper_sim)
target_include_directories(viper_sim INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_sim INTERFACE viper::core)
