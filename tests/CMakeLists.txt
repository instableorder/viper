# --- Unit tests --------------------------------------------------------------
add_executable(viper_unit_tests
  unit/test_main.cpp
  unit/test_acceptance.cpp
  unit/test_core.cpp
  unit/test_ecs.cpp
  unit/test_fp_rules.cpp
  unit/test_math.cpp
  unit/test_platform.cpp
  unit/test_tick.cpp
  unit/test_world.cpp)
target_link_libraries(viper_unit_tests PRIVATE viper::core viper::sim viper::testbed viper::platform)
viper_target(viper_unit_tests)
add_test(NAME unit COMMAND viper_unit_tests)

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
