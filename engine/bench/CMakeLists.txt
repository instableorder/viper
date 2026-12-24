# Benchmark harness logic without a GPU: percentile statistics, the camera
# list, the settle/warm-up/sample steps counted in frames, the XR late-frame
# counter and the machine-readable result row. The app (apps/viper) feeds it
# the renderer's raw per-pass timestamps.
add_library(viper_bench STATIC src/bench.cpp)
add_library(viper::bench ALIAS viper_bench)
target_include_directories(viper_bench PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(viper_bench PUBLIC cxx_std_20)
viper_target(viper_bench)
