add_library(viper_core STATIC
  src/binary_io.cpp
  src/log.cpp
  src/words.cpp)
add_library(viper::core ALIAS viper_core)
target_include_directories(viper_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(viper_core PUBLIC cxx_std_20)
viper_target(viper_core)
if(VIPER_WITH_TRACY)
  target_link_libraries(viper_core PUBLIC Tracy::TracyClient)
  target_compile_definitions(viper_core PUBLIC VIPER_WITH_TRACY)
endif()
