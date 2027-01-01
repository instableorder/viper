# The map of a theatre: projection, shaded relief and photographs. It needs no window and
# no GPU itself; engine/ui draws it.
find_package(Threads REQUIRED)
add_library(viper_map STATIC
  src/photos.cpp
  src/projection.cpp
  src/relief.cpp
  src/route_labels.cpp)
add_library(viper::map ALIAS viper_map)
target_include_directories(viper_map PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_map PUBLIC viper::terrain PRIVATE viper::core viper_stb Threads::Threads)
viper_target(viper_map)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  set_source_files_properties(src/photos.cpp PROPERTIES COMPILE_OPTIONS "-Wno-maybe-uninitialized")  # stb
endif()
