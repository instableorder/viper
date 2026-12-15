# Third-party dependencies: the windowed build (VIPER_WITH_WINDOW) and the
# optional Tracy profiler client (VIPER_WITH_TRACY).
#
# Each one is pinned by release tag and SHA-256 and fetched with FetchContent
# at configure time. SDL3 is taken from the system first when a compatible one
# is installed (FIND_PACKAGE_ARGS), so local builds on a distribution that
# ships SDL3 do not compile it. Nothing is installed system-wide.
#
# Phase 1 planned vcpkg manifests; FetchContent with pinned hashes gives the
# same reproducibility without a second tool in CI and on developer machines.
# Revisit when the dependency list grows (M3 adds more).
include(FetchContent)

set(FETCHCONTENT_QUIET ON)

function(viper_fetch name url sha256)
  FetchContent_Declare(${name}
    URL "${url}"
    URL_HASH SHA256=${sha256}
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    SYSTEM
    EXCLUDE_FROM_ALL
    ${ARGN})
endfunction()

if(VIPER_WITH_TRACY)
  set(TRACY_ENABLE ON CACHE BOOL "" FORCE)
  set(TRACY_ON_DEMAND ON CACHE BOOL "" FORCE)
  viper_fetch(tracy
    https://github.com/wolfpld/tracy/archive/refs/tags/v0.15.0.tar.gz
    3d57da54aa67d7875da1e8fecd0bd5957675cef73c27dd52bffb6ab8d290a5e6)
  FetchContent_MakeAvailable(tracy)
endif()

if(NOT VIPER_WITH_WINDOW)
  return()
endif()

# --- SDL3 -------------------------------------------------------------------
set(SDL_SHARED OFF CACHE BOOL "" FORCE)
set(SDL_STATIC ON CACHE BOOL "" FORCE)
set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
set(SDL_TESTS OFF CACHE BOOL "" FORCE)
set(SDL_INSTALL OFF CACHE BOOL "" FORCE)
viper_fetch(SDL3
  https://github.com/libsdl-org/SDL/archive/refs/tags/release-3.4.22.tar.gz
  57f2e10625fcc9190e3393d1c28dc9162e86c72414c50fff679d3e3c3519c349
  FIND_PACKAGE_ARGS 3.4 CONFIG)

# --- Vulkan headers and volk (loader at run time) ---------------------------
viper_fetch(VulkanHeaders
  https://github.com/KhronosGroup/Vulkan-Headers/archive/refs/tags/vulkan-sdk-1.4.363.0.tar.gz
  4a078be12bef21cfebc09d878b77a63cff9d68f899254a0b00d0e37ef73e7f7e
  SOURCE_SUBDIR do-not-configure)
viper_fetch(volk
  https://github.com/zeux/volk/archive/refs/tags/vulkan-sdk-1.4.363.0.tar.gz
  1547d8d74395d4048fb3f4a6313da56db626e89b55db238d0d7e8944c8a645f3
  SOURCE_SUBDIR do-not-configure)

# --- Dear ImGui ---------------------------------------------------------------
viper_fetch(imgui
  https://github.com/ocornut/imgui/archive/refs/tags/v1.93.1.tar.gz
  ab054563b427b32d3096a1bd975813d355aaabecfeb537f13cfda9d1dedfe2af
  SOURCE_SUBDIR do-not-configure)

FetchContent_MakeAvailable(SDL3 VulkanHeaders volk imgui)

enable_language(C)

add_library(viper_volk STATIC "${volk_SOURCE_DIR}/volk.c")
target_include_directories(viper_volk SYSTEM PUBLIC
  "${volk_SOURCE_DIR}"
  "${vulkanheaders_SOURCE_DIR}/include")
target_compile_definitions(viper_volk PUBLIC VK_NO_PROTOTYPES)
target_link_libraries(viper_volk PRIVATE ${CMAKE_DL_LIBS})

add_library(viper_imgui STATIC
  "${imgui_SOURCE_DIR}/imgui.cpp"
  "${imgui_SOURCE_DIR}/imgui_draw.cpp"
  "${imgui_SOURCE_DIR}/imgui_tables.cpp"
  "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
  "${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp"
  "${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp")
target_include_directories(viper_imgui SYSTEM PUBLIC
  "${imgui_SOURCE_DIR}"
  "${imgui_SOURCE_DIR}/backends")
target_compile_definitions(viper_imgui PUBLIC IMGUI_IMPL_VULKAN_USE_VOLK IMGUI_DISABLE_OBSOLETE_FUNCTIONS)
target_link_libraries(viper_imgui PUBLIC viper_volk SDL3::SDL3)
