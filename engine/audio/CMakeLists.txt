# Audio (plan B): DSP blocks, the mix, a lock-free mailbox from the sim and
# WAV files. No device here, so it builds and is tested without a window; the
# SDL3 output device comes with the app's sound.
add_library(viper_audio STATIC src/dsp.cpp src/mixer.cpp src/wav.cpp)
add_library(viper::audio ALIAS viper_audio)
target_include_directories(viper_audio PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
viper_target(viper_audio)

