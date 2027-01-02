# --- Unit tests --------------------------------------------------------------
add_executable(viper_unit_tests
  unit/test_main.cpp
  unit/test_acmi.cpp
  unit/test_acceptance.cpp
  unit/test_ai.cpp
  unit/test_ai_senses.cpp
  unit/test_asset.cpp
  unit/test_audio.cpp
  unit/test_bench.cpp
  unit/test_combat_world.cpp
  unit/test_stores.cpp
  unit/test_session.cpp
  unit/test_scenario_seeds.cpp
  unit/test_sweep.cpp
  unit/test_trace.cpp
  unit/test_core.cpp
  unit/test_decoys.cpp
  unit/test_displays.cpp
  unit/test_ecs.cpp
  unit/test_fm.cpp
  unit/test_fp_rules.cpp
  unit/test_hud.cpp
  unit/test_input.cpp
  unit/test_math.cpp
  unit/test_munition.cpp
  unit/test_flyout.cpp
  unit/test_guidance.cpp
  unit/test_guidance_scenarios.cpp
  unit/test_reason.cpp
  unit/test_route.cpp
  unit/test_route_check.cpp
  unit/test_seekers.cpp
  unit/test_steering.cpp
  unit/test_support.cpp
  unit/test_fuze.cpp
  unit/test_platform.cpp
  unit/test_plan.cpp
  unit/test_presentation.cpp
  unit/test_radar.cpp
  unit/test_sensors.cpp
  unit/test_targets.cpp
  unit/test_bandit.cpp
  unit/test_fight.cpp
  unit/test_flight_world.cpp
  unit/test_terrain.cpp
  unit/test_terrain_backdrop.cpp
  unit/test_bc7.cpp
  unit/test_tick.cpp
  unit/test_vehicle.cpp
  unit/test_weapons.cpp
  unit/test_weather.cpp
  unit/test_bombs.cpp
  unit/test_world.cpp
  "${PROJECT_SOURCE_DIR}/apps/viper/flights.cpp" unit/test_chase_camera.cpp unit/test_crash.cpp
  "${PROJECT_SOURCE_DIR}/apps/viper/chase_camera.cpp")
target_include_directories(viper_unit_tests PRIVATE "${PROJECT_SOURCE_DIR}/apps/viper")
target_link_libraries(viper_unit_tests PRIVATE viper::core viper::sim viper::fm viper::terrain viper::mission viper::asset viper::input
  viper::session viper::sensors viper::weapons viper::targets viper::flight viper::avionics viper::fight viper::hud viper::displays viper::testbed viper::platform viper::audio viper::sound viper::bench)
target_compile_definitions(viper_unit_tests PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data"
  VIPER_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
viper_target(viper_unit_tests)
if(TARGET viper::render)
  # The render-graph and terrain render tests need the renderer, which a
  # build with VIPER_WITH_WINDOW=OFF (no SDL or Vulkan) does not have.
  target_sources(viper_unit_tests PRIVATE unit/test_render_graph.cpp unit/test_terrain_lod.cpp
    unit/test_terrain_materials.cpp unit/test_stress.cpp unit/test_stress_shadow.cpp
    unit/test_clouds.cpp unit/test_clouds_boxes.cpp unit/test_clouds_weather.cpp unit/test_weather_sky.cpp
    unit/test_fires.cpp
    "${PROJECT_SOURCE_DIR}/apps/viper/weather_sky.cpp"
    unit/test_eye_mask.cpp)
  # test_clouds and test_fires run the shaders' own functions.
  target_include_directories(viper_unit_tests PRIVATE "${PROJECT_SOURCE_DIR}/engine/render/shaders")
  target_link_libraries(viper_unit_tests PRIVATE viper::render)
endif()
if(TARGET viper::ui)
  target_sources(viper_unit_tests PRIVATE unit/test_map.cpp unit/test_menu.cpp unit/test_departures.cpp unit/test_planner.cpp
    "${PROJECT_SOURCE_DIR}/apps/viper/menu.cpp" "${PROJECT_SOURCE_DIR}/apps/viper/departures.cpp"
    "${PROJECT_SOURCE_DIR}/apps/viper/planner.cpp" "${PROJECT_SOURCE_DIR}/apps/viper/plan_check.cpp")
  target_link_libraries(viper_unit_tests PRIVATE viper::ui viper::map viper_stb)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    set_source_files_properties(unit/test_map.cpp PROPERTIES COMPILE_OPTIONS "-Wno-maybe-uninitialized")  # stb
  endif()
endif()
add_test(NAME unit COMMAND viper_unit_tests)

# Looks at the weather model without the game: statistics of years, fields for a map (tools/weather/map.py).
add_executable(viper_weather weather/main.cpp)
target_link_libraries(viper_weather PRIVATE viper::world viper::sim)
viper_target(viper_weather)

# Ecs::register_component must abort on a duplicate id in every build type (not
# an assert). The helper registers two components on one id; the test passes
# only if it dies with the diagnostic.
add_executable(viper_ecs_dup_id_abort unit/ecs_dup_id_abort.cpp)
target_link_libraries(viper_ecs_dup_id_abort PRIVATE viper::sim)
viper_target(viper_ecs_dup_id_abort)
add_test(NAME ecs_dup_id_abort COMMAND viper_ecs_dup_id_abort)
set_tests_properties(ecs_dup_id_abort PROPERTIES PASS_REGULAR_EXPRESSION "used twice"
  FAIL_REGULAR_EXPRESSION "NOT ABORTED")

# --- Determinism replay ------------------------------------------------------
add_executable(viper_det_replay determinism/det_replay.cpp)
target_link_libraries(viper_det_replay PRIVATE viper::testbed)
viper_target(viper_det_replay)

# Drift variants: the same program with the testbed compiled with a deliberate
# change that must alter the hashes. If either one still matches, the
# determinism check is blind.
add_executable(viper_det_replay_drift_order determinism/det_replay.cpp ${VIPER_TESTBED_SOURCES})
target_include_directories(viper_det_replay_drift_order PRIVATE ${VIPER_TESTBED_INCLUDE})
target_link_libraries(viper_det_replay_drift_order PRIVATE viper::sim)
target_compile_definitions(viper_det_replay_drift_order PRIVATE VIPER_DET_PERTURB_ORDER)
viper_target(viper_det_replay_drift_order)

add_executable(viper_det_replay_drift_fma determinism/det_replay.cpp ${VIPER_TESTBED_SOURCES})
target_include_directories(viper_det_replay_drift_fma PRIVATE ${VIPER_TESTBED_INCLUDE})
target_link_libraries(viper_det_replay_drift_fma PRIVATE viper::sim viper_flags_drift_fma)
target_compile_features(viper_det_replay_drift_fma PRIVATE cxx_std_20)

find_package(Python3 3.10 COMPONENTS Interpreter)
if(Python3_FOUND)
  set(_viper_det_args
    --replay $<TARGET_FILE:viper_det_replay>
    --drift $<TARGET_FILE:viper_det_replay_drift_order>
    --drift $<TARGET_FILE:viper_det_replay_drift_fma>
    --input ${CMAKE_CURRENT_SOURCE_DIR}/determinism/inputs/sixty_seconds.cmd
    --golden-dir ${CMAKE_CURRENT_SOURCE_DIR}/determinism/golden
    --platform ${VIPER_PLATFORM_TAG}
    --keep ${CMAKE_BINARY_DIR}/determinism/${VIPER_PLATFORM_TAG}.txt)
  if(VIPER_COMPILER STREQUAL "gcc")
    # GCC is a secondary build: no goldens (DR-02), only self-consistency.
    list(APPEND _viper_det_args --no-golden)
  endif()
  add_test(NAME determinism
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/determinism_check.py ${_viper_det_args})
  set_tests_properties(determinism PROPERTIES TIMEOUT 300)

  add_test(NAME data_licenses
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/check_data_licenses.py ${PROJECT_SOURCE_DIR}/data)
  add_test(NAME sim_rules
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/lint/check_sim_rules.py ${PROJECT_SOURCE_DIR})
else()
  message(WARNING "Python 3.10+ not found: determinism and licence checks will not run in ctest.")
endif()

# --- Flight-model regression (M3) ---------------------------------------------
add_executable(viper_fm_regression fm/fm_regression.cpp)
target_link_libraries(viper_fm_regression PRIVATE viper::fm)
target_compile_definitions(viper_fm_regression PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_fm_regression)
if(Python3_FOUND)
  # One golden for all golden platforms: the Linux clang, Linux GCC and
  # Windows clang-cl traces were bit-identical when it was recorded. GCC
  # still only checks itself, as for the determinism hashes (DR-02).
  set(_viper_fm_args
    --run $<TARGET_FILE:viper_fm_regression>
    --golden ${CMAKE_CURRENT_SOURCE_DIR}/fm/golden/trace.csv
    --keep ${CMAKE_BINARY_DIR}/fm/trace-${VIPER_PLATFORM_TAG}.csv)
  if(VIPER_COMPILER STREQUAL "gcc")
    list(APPEND _viper_fm_args --no-golden)
  endif()
  add_test(NAME fm_regression
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/fm_regression_check.py ${_viper_fm_args})
  set_tests_properties(fm_regression PROPERTIES TIMEOUT 600)
  add_test(NAME fm_provenance
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/check_fm_provenance.py ${PROJECT_SOURCE_DIR}/data/fm)
  add_test(NAME weapons_provenance
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/check_fm_provenance.py ${PROJECT_SOURCE_DIR}/data/weapons)
  add_test(NAME world_provenance
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/check_fm_provenance.py ${PROJECT_SOURCE_DIR}/data/world)
endif()

# --- Munition-dynamics regression (W05 P3b, extended W14 P3) -----------------
# One trajectory per family: test_round at three altitudes, plus gravel_medium,
# beam_light and drift, traced every 0.1 s and compared with
# tests/weapons/golden/trajectory.csv, as the fm regression above does.
add_executable(viper_weapons_regression weapons/weapons_regression.cpp)
target_link_libraries(viper_weapons_regression PRIVATE viper::weapons)
target_compile_definitions(viper_weapons_regression PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_weapons_regression)
if(Python3_FOUND)
  # Recorded on Linux clang. GCC only checks itself, as for the fm trace and
  # the determinism hashes (DR-02).
  set(_viper_weapons_args
    --run $<TARGET_FILE:viper_weapons_regression>
    --golden ${CMAKE_CURRENT_SOURCE_DIR}/weapons/golden/trajectory.csv
    --keep ${CMAKE_BINARY_DIR}/weapons/trajectory-${VIPER_PLATFORM_TAG}.csv)
  if(VIPER_COMPILER STREQUAL "gcc")
    list(APPEND _viper_weapons_args --no-golden)
  endif()
  add_test(NAME weapons_regression
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/weapons_regression_check.py ${_viper_weapons_args})
  set_tests_properties(weapons_regression PROPERTIES TIMEOUT 120)
endif()

# --- Proximity-fuze regression (W11 P2) ---------------------------------------
# A grid of passes (pass distance x closing speed x aspect) of one proximity
# round by one target, compared with tests/weapons/golden/proximity.csv.
add_executable(viper_proximity_regression weapons/proximity_regression.cpp)
target_link_libraries(viper_proximity_regression PRIVATE viper::weapons)
target_compile_definitions(viper_proximity_regression PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_proximity_regression)
if(Python3_FOUND)
  # Recorded on Linux clang; GCC only checks the envelope and repeatability.
  set(_viper_proximity_args
    --run $<TARGET_FILE:viper_proximity_regression>
    --golden ${CMAKE_CURRENT_SOURCE_DIR}/weapons/golden/proximity.csv
    --keep ${CMAKE_BINARY_DIR}/weapons/proximity-${VIPER_PLATFORM_TAG}.csv)
  if(VIPER_COMPILER STREQUAL "gcc")
    list(APPEND _viper_proximity_args --no-golden)
  endif()
  add_test(NAME proximity_regression
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/proximity_regression_check.py ${_viper_proximity_args})
  set_tests_properties(proximity_regression PROPERTIES TIMEOUT 120)
endif()

# --- Scenario runner (W08 P1) ---------------------------------------------------
# Run one engagement from a text file and get a verdict with reasons.
# tests/weapons/scenarios/README.md is the format; one CTest test per scenario
# file (globbed here, so a new .scn is a new test with no CMake edit), plus the
# outcome-summary golden and the wrong-expect verdict checks.
add_executable(viper_wpn_scenario weapons/scenario_runner.cpp)
target_link_libraries(viper_wpn_scenario PRIVATE viper::session viper::targets viper::terrain
  viper::flight viper::avionics viper::weapons viper::world viper::sim)
target_compile_definitions(viper_wpn_scenario PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_wpn_scenario)
file(GLOB _viper_scn_files CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/weapons/scenarios/*.scn)
foreach(_viper_scn IN LISTS _viper_scn_files)
  get_filename_component(_viper_scn_name ${_viper_scn} NAME_WE)
  add_test(NAME scenario_${_viper_scn_name} COMMAND viper_wpn_scenario ${_viper_scn})
  set_tests_properties(scenario_${_viper_scn_name} PROPERTIES TIMEOUT 900)
endforeach()
if(Python3_FOUND)
  # The deliberately wrong expects (verdict/ is not globbed: every scenario in
  # scenarios/ must pass). The runner must fail, naming the scenario line.
  foreach(_viper_bad wrong_expect wrong_margin)
    add_test(NAME scenario_${_viper_bad}
      COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/scenario_verdict_check.py
        --run $<TARGET_FILE:viper_wpn_scenario>
        --scenario ${CMAKE_CURRENT_SOURCE_DIR}/weapons/scenarios/verdict/${_viper_bad}.scn)
    set_tests_properties(scenario_${_viper_bad} PROPERTIES TIMEOUT 300)
  endforeach()
  # The plan's ACMI acceptance (W08 P3c): the two-drone, one-shot scenario's
  # ACMI file is written, non-empty and carries three objects (the two drones
  # and the round), the round launches mid-engagement and is removed by the
  # end (the events, implicit in ACMI as the object lifecycle), and two runs
  # are byte-identical (DR-02). "Loads in Tacview with three objects" is the
  # manual half, checked by hand once; --keep saves the file for that.
  add_test(NAME scenario_test_round_head_on_acmi
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/scenario_acmi_check.py
      --run $<TARGET_FILE:viper_wpn_scenario>
      --scenario ${CMAKE_CURRENT_SOURCE_DIR}/weapons/scenarios/test_round_head_on.scn
      --keep ${CMAKE_BINARY_DIR}/scenario-acmi-test_round_head_on.acmi)
  set_tests_properties(scenario_test_round_head_on_acmi PROPERTIES TIMEOUT 300)
  # The outcome summary of all scenarios: one golden file, compared exactly on
  # the golden platform (recorded on Linux clang); GCC only checks itself
  # (DR-02), as for the fm and weapons traces.
  set(_viper_scenario_args
    --run $<TARGET_FILE:viper_wpn_scenario>
    --dir ${CMAKE_CURRENT_SOURCE_DIR}/weapons/scenarios
    --golden ${CMAKE_CURRENT_SOURCE_DIR}/weapons/scenarios/golden/summary.csv
    --keep ${CMAKE_BINARY_DIR}/weapons/scenario-summary-${VIPER_PLATFORM_TAG}.csv)
  if(VIPER_COMPILER STREQUAL "gcc")
    list(APPEND _viper_scenario_args --no-golden)
  endif()
  add_test(NAME scenario_summary
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/ci/scenario_summary_check.py ${_viper_scenario_args})
  set_tests_properties(scenario_summary PROPERTIES TIMEOUT 3600)
endif()

# --- Reach-envelope sweep tool (W08 P2) ---------------------------------------
# viper_wpn_sweep runs launch_zone over a grid of shooter altitude, shooter
# speed, target aspect and target speed and prints the reach boundaries, the
# time of flight and the end speed. The engine is weapons/sweep_engine.hpp; the
# acceptance (the sweep of test_round matches direct fly_out calls) is the
# unit test unit/test_sweep.cpp. tools/weapons/plot_sweep.py charts the CSV and
# is a convenience, not part of CI.
add_executable(viper_wpn_sweep weapons/sweep_tool.cpp)
target_link_libraries(viper_wpn_sweep PRIVATE viper::weapons)
target_compile_definitions(viper_wpn_sweep PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_wpn_sweep)

# --- Flight-model validation against public anchors ----------------------------
# One row per public number in fm/validation/anchors.csv. Known gaps are
# reported and fail only when they grow (tests/fm/README.md).
add_executable(viper_fm_validation fm/fm_validation.cpp)
target_link_libraries(viper_fm_validation PRIVATE viper::fm)
target_compile_definitions(viper_fm_validation PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_fm_validation)
add_test(NAME fm_validation
  COMMAND viper_fm_validation ${CMAKE_CURRENT_SOURCE_DIR}/fm/validation/anchors.csv
          --report ${CMAKE_BINARY_DIR}/fm/validation.md)
set_tests_properties(fm_validation PROPERTIES TIMEOUT 600)

# The aerodynamic model next to public wind tunnel curves. Report only,
# except that the Mach drag tables must equal the fit of the tunnel polars.
add_executable(viper_fm_tunnel_report fm/fm_tunnel_report.cpp)
target_link_libraries(viper_fm_tunnel_report PRIVATE viper::fm)
target_compile_definitions(viper_fm_tunnel_report PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_fm_tunnel_report)
add_test(NAME fm_tunnel_report
  COMMAND viper_fm_tunnel_report ${CMAKE_CURRENT_SOURCE_DIR}/fm/validation/tunnel.csv
          --report ${CMAKE_BINARY_DIR}/fm/tunnel.md)

# --- Terrain (M4) ---------------------------------------------------------------
# viper_terrain inspects a baked theatre, times the queries and runs the
# survey check. CI runs the survey on the committed Nellis test theatre; the
# full Nevada theatre is checked the same way after a bake (tools/terrain/README.md).
add_executable(viper_terrain_tool terrain/terrain_tool.cpp)
target_link_libraries(viper_terrain_tool PRIVATE viper::terrain)
set_target_properties(viper_terrain_tool PROPERTIES OUTPUT_NAME viper_terrain)
viper_target(viper_terrain_tool)
add_test(NAME terrain_survey_nellis
  COMMAND viper_terrain_tool ${PROJECT_SOURCE_DIR}/data/terrain/nellis-test survey
          ${PROJECT_SOURCE_DIR}/tools/terrain/theatres/nellis-test-survey.csv)
add_test(NAME terrain_bench COMMAND viper_terrain_tool ${PROJECT_SOURCE_DIR}/data/terrain/nellis-test bench)

# --- Renderer -------------------------------------------------------------------
# viper_image_diff compares the CI screenshots (lavapipe) with the reference
# images in tests/render/golden. Update those when a change is meant to alter
# the picture (tests/render/README.md).
if(TARGET viper_stb)
  add_executable(viper_image_diff render/image_diff.cpp)
  target_link_libraries(viper_image_diff PRIVATE viper_stb)
  viper_target(viper_image_diff)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # stb's PNG decoder trips GCC's flow analysis (tc16 in stbi__parse_png_file).
    target_compile_options(viper_image_diff PRIVATE -Wno-maybe-uninitialized)
  endif()
endif()

# --- Product UI -------------------------------------------------------------------
# Every screen and every part of the kit as pictures, drawn in software (CI
# uploads them with its screenshots). Fails on any complaint of RmlUi's and on
# anything the game's renderer cannot draw.
if(TARGET viper::ui)
  add_executable(viper_ui_shot ui/ui_shot.cpp ui/soft_render.cpp "${PROJECT_SOURCE_DIR}/apps/viper/menu.cpp"
    "${PROJECT_SOURCE_DIR}/apps/viper/departures.cpp"
    "${PROJECT_SOURCE_DIR}/apps/viper/planner.cpp" "${PROJECT_SOURCE_DIR}/apps/viper/plan_check.cpp")
  target_include_directories(viper_ui_shot PRIVATE "${PROJECT_SOURCE_DIR}/apps/viper")
  target_link_libraries(viper_ui_shot PRIVATE viper::ui viper::fight viper::core viper_stb)
  viper_target(viper_ui_shot)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(viper_ui_shot PRIVATE -Wno-maybe-uninitialized)  # stb, as above
  endif()
  add_test(NAME ui_screens
    COMMAND viper_ui_shot ${PROJECT_SOURCE_DIR}/data ${PROJECT_SOURCE_DIR}/data/terrain/nellis-test
            ${CMAKE_BINARY_DIR}/screenshots
            ${CMAKE_CURRENT_SOURCE_DIR}/ui/parts.rml)
endif()

# --- First-playable flight (M7) -------------------------------------------------
# A robot pilot takes off from Nellis 03L and lands on it through the same
# commands the HOTAS sends, over the committed Nellis test theatre.
add_executable(viper_robot_pilot flight/robot_pilot.cpp)
target_link_libraries(viper_robot_pilot PRIVATE viper::session viper::flight viper::terrain viper::sim)
target_compile_definitions(viper_robot_pilot PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_robot_pilot)
add_test(NAME robot_pilot_nellis
  COMMAND viper_robot_pilot ${PROJECT_SOURCE_DIR}/data/terrain/nellis-test)
add_test(NAME headless_flight_terrain_acmi
  COMMAND viper_headless --world flight --theatre ${PROJECT_SOURCE_DIR}/data/terrain/nellis-test
          --seconds 5 --acmi ${CMAKE_BINARY_DIR}/flight-test.acmi)

# AI pilots fly the F-16 without a window: numbers, checks and a Tacview file.
add_executable(viper_ai_bench ai/ai_bench.cpp ai/dives.cpp ai/formations.cpp ai/load_table.cpp ai/routes.cpp ai/runways.cpp ai/senses.cpp)
target_link_libraries(viper_ai_bench PRIVATE viper::terrain viper::fight viper::ai viper::flight viper::sim)
target_compile_definitions(viper_ai_bench PRIVATE VIPER_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
viper_target(viper_ai_bench)
# The parts of kParts in ai_bench.cpp: one that is missing here is not tested.
foreach(part load dives manoeuvres calm routes formations runways senses cost)
  add_test(NAME ai_bench_${part} COMMAND viper_ai_bench --only ${part})
endforeach()
# It measures time, which others would take from it.
set_tests_properties(ai_bench_cost PROPERTIES RUN_SERIAL TRUE)

# The cockpit sound rendered offline (plan B): the scripted demo, and a short
# flight world run with its sound written to a WAV file.
add_test(NAME headless_sound_demo
  COMMAND viper_headless --sound-demo ${CMAKE_BINARY_DIR}/sound-demo.wav)
add_test(NAME headless_flight_sound
  COMMAND viper_headless --world flight --no-terrain --seconds 5
          --sound-out ${CMAKE_BINARY_DIR}/flight-sound.wav)

# Two releases through the real headless binary: record a flight (tests/headless/
# release.script sends the commands), then replay the recording in a new process.
# The replay checks every recorded hash; ctest matches the output
# (PASS_REGULAR_EXPRESSION), not the exit code. MERLIN launches test_round
# through --store-weapon: setup the recording does not carry.
set(RELEASE_WORLD --world flight --no-terrain --store-weapon merlin=test_round)
add_test(NAME headless_release_record
  COMMAND viper_headless ${RELEASE_WORLD} --altitude 3000 --tas 200
          --loadout merlin,-,-,-,-,-,-,-,merlin --seconds 6
          --console-script ${PROJECT_SOURCE_DIR}/tests/headless/release.script
          --record ${CMAKE_BINARY_DIR}/release.vrec --acmi ${CMAKE_BINARY_DIR}/release.acmi)
set_tests_properties(headless_release_record PROPERTIES
  FIXTURES_SETUP release_recording
  PASS_REGULAR_EXPRESSION "event Launch at tick 401[^\n]*\n(.|\n)*event Launch at tick 1201(.|\n)*recorded [0-9]+ commands")
add_test(NAME headless_release_replay
  COMMAND viper_headless ${RELEASE_WORLD} --replay ${CMAKE_BINARY_DIR}/release.vrec
          --acmi ${CMAKE_BINARY_DIR}/release-replay.acmi)
set_tests_properties(headless_release_replay PROPERTIES
  FIXTURES_REQUIRED release_recording
  FIXTURES_SETUP release_replay
  PASS_REGULAR_EXPRESSION "event Launch at tick 1201(.|\n)*OK: ticks 0 to 2400, [0-9]+ hashes checked")
# The shots look the same in Tacview, whether the flight was flown or replayed.
add_test(NAME headless_release_acmi
  COMMAND ${CMAKE_COMMAND} -E compare_files ${CMAKE_BINARY_DIR}/release.acmi ${CMAKE_BINARY_DIR}/release-replay.acmi)
set_tests_properties(headless_release_acmi PROPERTIES
  FIXTURES_REQUIRED "release_recording;release_replay")
# Without the store -> weapon setup the same recording diverges, loudly.
add_test(NAME headless_release_replay_without_setup
  COMMAND viper_headless --world flight --no-terrain --replay ${CMAKE_BINARY_DIR}/release.vrec)
set_tests_properties(headless_release_replay_without_setup PROPERTIES
  FIXTURES_REQUIRED release_recording
  PASS_REGULAR_EXPRESSION "FAILED: diverged")

# A fight, recorded and then replayed in a new process, and one that goes on from
# a snapshot: both files bring the bandit and the radar, no option asks for them.
add_test(NAME headless_fight_record
  COMMAND viper_headless --world flight --no-terrain --altitude 6096 --tas 206
          --fight --bandit 10,20000,weave --seconds 6 --record ${CMAKE_BINARY_DIR}/fight.vrec
          --save-at 1200 --save ${CMAKE_BINARY_DIR}/fight.snap)
set_tests_properties(headless_fight_record PROPERTIES FIXTURES_SETUP fight_recording)
add_test(NAME headless_fight_replay
  COMMAND viper_headless --world flight --no-terrain --replay ${CMAKE_BINARY_DIR}/fight.vrec)
set_tests_properties(headless_fight_replay PROPERTIES
  FIXTURES_REQUIRED fight_recording
  PASS_REGULAR_EXPRESSION "OK: ticks 0 to 2400, [0-9]+ hashes checked")
add_test(NAME headless_fight_load
  COMMAND viper_headless --world flight --no-terrain --load ${CMAKE_BINARY_DIR}/fight.snap --seconds 1)
set_tests_properties(headless_fight_load PROPERTIES
  FIXTURES_REQUIRED fight_recording
  PASS_REGULAR_EXPRESSION "flight world: [^\n]*tick 1200(.|\n)*done: tick 1600")

# The same with wingmen: only the files bring them.
add_test(NAME headless_wingman_record
  COMMAND viper_headless --world flight --no-terrain --altitude 6096 --tas 206 --wingman 2 --fight
          --route ${PROJECT_SOURCE_DIR}/data/routes/ranges.route
          --seconds 6 --record ${CMAKE_BINARY_DIR}/wingman.vrec --acmi ${CMAKE_BINARY_DIR}/wingman.acmi)
set_tests_properties(headless_wingman_record PROPERTIES FIXTURES_SETUP wingman_recording)
add_test(NAME headless_wingman_replay
  COMMAND viper_headless --world flight --no-terrain --replay ${CMAKE_BINARY_DIR}/wingman.vrec)
set_tests_properties(headless_wingman_replay PROPERTIES
  FIXTURES_REQUIRED wingman_recording
  PASS_REGULAR_EXPRESSION "OK: ticks 0 to 2400, [0-9]+ hashes checked")

# The example route can be flown; with an earlier time over the target it cannot.
add_test(NAME headless_check_route
  COMMAND viper_headless --check-route ${PROJECT_SOURCE_DIR}/data/routes/ranges.route
          --loadout -,kestrel,-,-,-,-,-,kestrel,-)
add_test(NAME headless_check_route_too_fast
  COMMAND viper_headless --check-route ${PROJECT_SOURCE_DIR}/tests/headless/too_fast.route
          --loadout -,kestrel,-,-,-,-,-,kestrel,-)
set_tests_properties(headless_check_route_too_fast PROPERTIES
  PASS_REGULAR_EXPRESSION "WARNING: 2 to 9: [0-9]+ knots is too fast")

# A flight with a route, and none with a route that has an error.
add_test(NAME headless_route
  COMMAND viper_headless --world flight --no-terrain --seconds 1
          --route ${PROJECT_SOURCE_DIR}/data/routes/ranges.route)
add_test(NAME headless_route_missing
  COMMAND viper_headless --world flight --no-terrain --seconds 1 --route none.route)
set_tests_properties(headless_route_missing PROPERTIES
  PASS_REGULAR_EXPRESSION "cannot open none.route")

# weapons.reload through the headless console: both apps call
# session::weapons_reload (unit-tested in test_session.cpp); this exercises the
# console path end to end. The windowed viper is not run here: it needs a
# display.
add_test(NAME headless_weapons_reload
  COMMAND viper_headless --ticks 2 --data ${PROJECT_SOURCE_DIR}/data
          --console-script ${PROJECT_SOURCE_DIR}/tests/headless/weapons_reload.script)
set_tests_properties(headless_weapons_reload PROPERTIES
  PASS_REGULAR_EXPRESSION "weapons\\.reload: [0-9]+ weapons, fingerprint [0-9a-f]+")
# A data directory without weapons/: the reload reports the failure, naming the path.
add_test(NAME headless_weapons_reload_missing_dir
  COMMAND viper_headless --ticks 2 --data ${CMAKE_BINARY_DIR}
          --console-script ${PROJECT_SOURCE_DIR}/tests/headless/weapons_reload.script)
set_tests_properties(headless_weapons_reload_missing_dir PROPERTIES
  PASS_REGULAR_EXPRESSION "weapons\\.reload failed: [^\n]*weapons")
