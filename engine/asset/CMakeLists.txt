# Model assets (row 16, DR-60): glTF 2.0 models (cgltf) in Viper's body axes,
# with the node roles of the modelling guide, KTX2 texture containers, and text in PNG files.
# CPU side only: no Vulkan, so tools and tests can load models headless.
add_library(viper_asset STATIC
  src/ktx2.cpp
  src/model.cpp
  src/png_text.cpp)
add_library(viper::asset ALIAS viper_asset)
target_include_directories(viper_asset PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(viper_asset PUBLIC viper::core PRIVATE viper_cgltf)
viper_target(viper_asset)
