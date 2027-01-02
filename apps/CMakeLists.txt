add_executable(viper_headless headless/main.cpp)
target_link_libraries(viper_headless PRIVATE viper::testbed viper::session viper::flight viper::fight viper::platform
  viper::terrain viper::audio viper::sound viper::weapons)
target_compile_definitions(viper_headless PRIVATE VIPER_SOURCE_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_headless)

if(VIPER_WITH_WINDOW)
  add_executable(viper viper/main.cpp viper/binding_screen.cpp viper/opentrack.cpp viper/sound_panel.cpp
    viper/performance_panel.cpp viper/seat_panel.cpp viper/radio_lines.cpp viper/ground_fires.cpp viper/flights.cpp viper/departures.cpp viper/menu.cpp
    viper/menu_tour.cpp viper/planner.cpp viper/plan_check.cpp
    viper/view.cpp viper/chase_camera.cpp viper/weather_sky.cpp viper/model_viewer.cpp viper/bench_run.cpp viper/stress_load.cpp viper/frame_record.cpp)
  target_link_libraries(viper PRIVATE viper::testbed viper::session viper::flight viper::fight viper::input_sdl viper::platform
    viper::render viper::bench viper::asset viper::hud viper::displays viper::terrain viper::xr viper::ui viper::audio_sdl viper::sound viper::weapons)
  if(WIN32)
    target_link_libraries(viper PRIVATE ws2_32)
  endif()
  target_compile_definitions(viper PRIVATE VIPER_SOURCE_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
  viper_target(viper)

  add_executable(viper_input_probe input_probe/main.cpp)
  target_link_libraries(viper_input_probe PRIVATE viper::input_sdl)
  viper_target(viper_input_probe)
endif()
