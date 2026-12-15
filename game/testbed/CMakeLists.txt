# The M2 testbed world (1,000 dummy aircraft). Its sources are also compiled
# directly into the determinism drift variants (tests/CMakeLists.txt), which is
# why they are listed in a variable.
set(VIPER_TESTBED_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/testbed.cpp" PARENT_SCOPE)
set(VIPER_TESTBED_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/include" PARENT_SCOPE)

add_library(viper_testbed STATIC src/testbed.cpp)
add_library(viper::testbed ALIAS viper_testbed)
target_include_directories(viper_testbed PUBLIC include)
target_link_libraries(viper_testbed PUBLIC viper::sim)
viper_target(viper_testbed)
