# Audio (plan B): DSP blocks, the mix, a lock-free mailbox from the sim and
# WAV files. No device here, so it builds and is tested without a window; the
# SDL3 output device (sdl/) is built only with VIPER_WITH_WINDOW.
add_library(viper_audio STATIC src/dsp.cpp src/mixer.cpp src/wav.cpp)
add_library(viper::audio ALIAS viper_audio)
target_include_directories(viper_audio PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
viper_target(viper_audio)

if(VIPER_WITH_WINDOW)
  add_library(viper_audio_sdl STATIC sdl/src/device.cpp)
  add_library(viper::audio_sdl ALIAS viper_audio_sdl)
  target_include_directories(viper_audio_sdl PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/sdl/include")
  target_link_libraries(viper_audio_sdl PUBLIC viper::audio PRIVATE viper::core SDL3::SDL3)
  viper_target(viper_audio_sdl)
endif()
