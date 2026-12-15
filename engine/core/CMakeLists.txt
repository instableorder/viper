add_library(viper_core INTERFACE)
add_library(viper::core ALIAS viper_core)
target_include_directories(viper_core INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(viper_core INTERFACE cxx_std_20)
