# Third-party dependencies: zlib (terrain tiles, always), the windowed build
# (VIPER_WITH_WINDOW) and the optional Tracy profiler client (VIPER_WITH_TRACY).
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

# viper_quiet_dependency(<source dir>): no compiler warnings from the
# dependency's own targets (all subdirectories). They are not ours to fix and
# can be loud: RmlUi asks clang-cl for /Wall, which is -Weverything, and
# prints tens of thousands of lines per build. -w (/w for clang-cl) wins over
# any -W option, whatever the order.
function(viper_quiet_dependency dir)
  if(CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
    set(_quiet /w)
  else()
    set(_quiet -w)
  endif()
  set(_dirs "${dir}")
  while(_dirs)
    list(POP_FRONT _dirs _d)
    get_property(_targets DIRECTORY "${_d}" PROPERTY BUILDSYSTEM_TARGETS)
    foreach(_t IN LISTS _targets)
      get_target_property(_type ${_t} TYPE)
      # A documentation-comment hint some dependencies pass as
      # /clang:-fcomment-block-commands=...; ccache rejects the /clang:
      # spelling, which would keep every file that gets it out of the cache.
      get_target_property(_iopts ${_t} INTERFACE_COMPILE_OPTIONS)
      if(_iopts)
        list(FILTER _iopts EXCLUDE REGEX "comment-block-commands")
        set_target_properties(${_t} PROPERTIES INTERFACE_COMPILE_OPTIONS "${_iopts}")
      endif()
      if(NOT _type STREQUAL "INTERFACE_LIBRARY" AND NOT _type STREQUAL "UTILITY")
        target_compile_options(${_t} PRIVATE ${_quiet})
        get_target_property(_opts ${_t} COMPILE_OPTIONS)
        if(_opts)
          list(FILTER _opts EXCLUDE REGEX "comment-block-commands")
          set_target_properties(${_t} PROPERTIES COMPILE_OPTIONS "${_opts}")
        endif()
      endif()
    endforeach()
    get_property(_sub DIRECTORY "${_d}" PROPERTY SUBDIRECTORIES)
    list(APPEND _dirs ${_sub})
  endwhile()
endfunction()

if(VIPER_WITH_TRACY)
  set(TRACY_ENABLE ON CACHE BOOL "" FORCE)
  set(TRACY_ON_DEMAND ON CACHE BOOL "" FORCE)
  viper_fetch(tracy
    https://github.com/wolfpld/tracy/archive/refs/tags/v0.15.0.tar.gz
    3d57da54aa67d7875da1e8fecd0bd5957675cef73c27dd52bffb6ab8d290a5e6)
  FetchContent_MakeAvailable(tracy)
endif()

# --- zlib (inflate only), for terrain tiles (M4) ------------------------------
# Built from the release sources as a small static library, like volk below,
# so it needs no install step and no system package on Windows.
viper_fetch(zlib
  https://github.com/madler/zlib/releases/download/v1.3.1/zlib-1.3.1.tar.gz
  9a93b2b7dfdac77ceba5a558a580e74667dd6fede4585b91eefb60f03b72df23
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(zlib)
enable_language(C)
add_library(viper_zlib STATIC
  "${zlib_SOURCE_DIR}/adler32.c"
  "${zlib_SOURCE_DIR}/crc32.c"
  "${zlib_SOURCE_DIR}/inffast.c"
  "${zlib_SOURCE_DIR}/inflate.c"
  "${zlib_SOURCE_DIR}/inftrees.c"
  "${zlib_SOURCE_DIR}/uncompr.c"
  "${zlib_SOURCE_DIR}/zutil.c")
target_include_directories(viper_zlib SYSTEM PUBLIC "${zlib_SOURCE_DIR}")
if(MSVC OR CMAKE_C_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
  target_compile_definitions(viper_zlib PRIVATE _CRT_SECURE_NO_DEPRECATE _CRT_NONSTDC_NO_DEPRECATE)
else()
  target_compile_definitions(viper_zlib PRIVATE HAVE_UNISTD_H)
endif()
set_target_properties(viper_zlib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- cgltf (glTF 2.0 models, MIT), for the model loader (row 16) --------------
# One header, pinned by commit (release v1.15) and SHA-256, compiled once as
# C in its own small library so the engine's C++ warning flags stay off it.
set(VIPER_CGLTF_COMMIT 360db1a95480fe102ae9c69b27c5d101167ff5ba)
set(VIPER_CGLTF_HASH e378a21c084bf1f288bb799de827bb26906efb024255f1ecf1705ea13f11c6ec)
set(VIPER_CGLTF_DIR "${CMAKE_BINARY_DIR}/_deps/cgltf")
if(FETCHCONTENT_SOURCE_DIR_CGLTF)
  configure_file("${FETCHCONTENT_SOURCE_DIR_CGLTF}/cgltf.h" "${VIPER_CGLTF_DIR}/cgltf.h" COPYONLY)
else()
  file(DOWNLOAD
    "https://raw.githubusercontent.com/jkuhlmann/cgltf/${VIPER_CGLTF_COMMIT}/cgltf.h"
    "${VIPER_CGLTF_DIR}/cgltf.h"
    EXPECTED_HASH SHA256=${VIPER_CGLTF_HASH}
    STATUS _cgltf_status)
  list(GET _cgltf_status 0 _cgltf_code)
  if(NOT _cgltf_code EQUAL 0)
    message(FATAL_ERROR "cannot download cgltf.h: ${_cgltf_status}")
  endif()
endif()
file(SHA256 "${VIPER_CGLTF_DIR}/cgltf.h" _cgltf_actual)
if(NOT _cgltf_actual STREQUAL VIPER_CGLTF_HASH)
  message(FATAL_ERROR "cgltf.h: SHA-256 ${_cgltf_actual}, expected ${VIPER_CGLTF_HASH}")
endif()
file(WRITE "${VIPER_CGLTF_DIR}/cgltf.c" "#define CGLTF_IMPLEMENTATION\n#include \"cgltf.h\"\n")
add_library(viper_cgltf STATIC "${VIPER_CGLTF_DIR}/cgltf.c")
target_include_directories(viper_cgltf SYSTEM PUBLIC "${VIPER_CGLTF_DIR}")
if(MSVC OR CMAKE_C_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
  target_compile_definitions(viper_cgltf PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()
set_target_properties(viper_cgltf PROPERTIES POSITION_INDEPENDENT_CODE ON)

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
if(TARGET SDL3-static OR TARGET SDL3-shared)
  viper_quiet_dependency("${sdl3_SOURCE_DIR}")
endif()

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

# --- FreeType and RmlUi (product UI: menus, settings; Plan F) -----------------
# RmlUi (MIT) lays out HTML/CSS-like documents; Viper draws them with its own
# render interface (engine/render/src/rml_pass.*), not RmlUi's sample Vulkan
# backend, which owns the instance, device and swapchain. Its only required
# dependency is FreeType (FreeType Licence, BSD-style with a credit line):
# the system's when installed (Linux), else built from source, pinned by
# commit, with its optional codecs (zlib, PNG, HarfBuzz, ...) off.
# Both are fetched with git (pinned by commit, like glslang below): their
# release archives are not byte-stable mirrors we can hash.
find_package(Freetype QUIET)
if(NOT TARGET Freetype::Freetype)
  message(STATUS "Viper: no system FreeType, building it from source")
  set(FT_DISABLE_ZLIB ON CACHE BOOL "" FORCE)
  set(FT_DISABLE_BZIP2 ON CACHE BOOL "" FORCE)
  set(FT_DISABLE_PNG ON CACHE BOOL "" FORCE)
  set(FT_DISABLE_HARFBUZZ ON CACHE BOOL "" FORCE)
  set(FT_DISABLE_BROTLI ON CACHE BOOL "" FORCE)
  set(SKIP_INSTALL_ALL ON CACHE BOOL "" FORCE)
  FetchContent_Declare(freetype
    GIT_REPOSITORY https://github.com/freetype/freetype.git
    GIT_TAG 526ec5c47b9ebccc4754c85ac0c0cdf7c85a5e9b  # VER-2-14-1
    SYSTEM
    EXCLUDE_FROM_ALL)
  FetchContent_MakeAvailable(freetype)
  viper_quiet_dependency("${freetype_SOURCE_DIR}")
  add_library(Freetype::Freetype ALIAS freetype)
endif()

set(BUILD_SHARED_LIBS OFF)
set(RMLUI_FONT_ENGINE "freetype" CACHE STRING "" FORCE)
set(RMLUI_SAMPLES OFF CACHE BOOL "" FORCE)
set(RMLUI_LUA_BINDINGS OFF CACHE BOOL "" FORCE)
set(RMLUI_SVG_PLUGIN OFF CACHE BOOL "" FORCE)
set(RMLUI_LOTTIE_PLUGIN OFF CACHE BOOL "" FORCE)
set(RMLUI_PRECOMPILED_HEADERS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(rmlui
  GIT_REPOSITORY https://github.com/mikke89/RmlUi.git
  GIT_TAG ba95ffe8bfb6370efb2cdcca927eaad4710c5413  # 6.3
  SYSTEM
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(rmlui)
viper_quiet_dependency("${rmlui_SOURCE_DIR}")

# --- stb_image (JPEG terrain imagery) and stb_image_write (screenshots) -------
# Two single-file headers (public domain / MIT), pinned by commit and SHA-256.
set(VIPER_STB_COMMIT 21866938dc8288aec83f31bb02e655a0d3847cd7)
set(VIPER_STB_DIR "${CMAKE_BINARY_DIR}/_deps/stb")
foreach(_stb IN ITEMS
    "stb_image.h=dfc2aadda6295f67f677587773f25e5bf8c8ad427ed0db7c518525c91e72e020"
    "stb_image_write.h=5d89edc8bffd848f3e138b2a1dbec67aadbed591894bde16ade7c83dc233af9b")
  string(REPLACE "=" ";" _stb "${_stb}")
  list(GET _stb 0 _stb_file)
  list(GET _stb 1 _stb_hash)
  if(FETCHCONTENT_SOURCE_DIR_STB)
    configure_file("${FETCHCONTENT_SOURCE_DIR_STB}/${_stb_file}" "${VIPER_STB_DIR}/${_stb_file}" COPYONLY)
  else()
    file(DOWNLOAD
      "https://raw.githubusercontent.com/nothings/stb/${VIPER_STB_COMMIT}/${_stb_file}"
      "${VIPER_STB_DIR}/${_stb_file}"
      EXPECTED_HASH SHA256=${_stb_hash}
      STATUS _stb_status)
    list(GET _stb_status 0 _stb_code)
    if(NOT _stb_code EQUAL 0)
      message(FATAL_ERROR "cannot download ${_stb_file}: ${_stb_status}")
    endif()
  endif()
  file(SHA256 "${VIPER_STB_DIR}/${_stb_file}" _stb_actual)
  if(NOT _stb_actual STREQUAL _stb_hash)
    message(FATAL_ERROR "${_stb_file}: SHA-256 ${_stb_actual}, expected ${_stb_hash}")
  endif()
endforeach()
add_library(viper_stb INTERFACE)
target_include_directories(viper_stb SYSTEM INTERFACE "${VIPER_STB_DIR}")

# --- Vulkan Memory Allocator (GPU memory, MIT) ----------------------------------
# One header, pinned by commit (release v3.5.0) and SHA-256.
set(VIPER_VMA_COMMIT 0f1a757da579831283413295cc7f3b47eb521c77)
set(VIPER_VMA_HASH 41a5897caee36a46d636873a1f6a2518371d4d419cd299d40457e63bde64ecea)
set(VIPER_VMA_DIR "${CMAKE_BINARY_DIR}/_deps/vma")
if(FETCHCONTENT_SOURCE_DIR_VMA)
  configure_file("${FETCHCONTENT_SOURCE_DIR_VMA}/include/vk_mem_alloc.h"
                 "${VIPER_VMA_DIR}/vk_mem_alloc.h" COPYONLY)
elseif(NOT EXISTS "${VIPER_VMA_DIR}/vk_mem_alloc.h")
  file(DOWNLOAD
    "https://raw.githubusercontent.com/GPUOpen-LibrariesAndSDKs/VulkanMemoryAllocator/${VIPER_VMA_COMMIT}/include/vk_mem_alloc.h"
    "${VIPER_VMA_DIR}/vk_mem_alloc.h"
    EXPECTED_HASH SHA256=${VIPER_VMA_HASH}
    STATUS _vma_status)
  list(GET _vma_status 0 _vma_code)
  if(NOT _vma_code EQUAL 0)
    message(FATAL_ERROR "cannot download vk_mem_alloc.h: ${_vma_status}")
  endif()
endif()
file(SHA256 "${VIPER_VMA_DIR}/vk_mem_alloc.h" _vma_actual)
if(NOT _vma_actual STREQUAL VIPER_VMA_HASH)
  message(FATAL_ERROR "vk_mem_alloc.h: SHA-256 ${_vma_actual}, expected ${VIPER_VMA_HASH}")
endif()
add_library(viper_vma INTERFACE)
target_include_directories(viper_vma SYSTEM INTERFACE "${VIPER_VMA_DIR}")
# Vulkan functions come from volk at run time.
target_compile_definitions(viper_vma INTERFACE VMA_STATIC_VULKAN_FUNCTIONS=0
                                               VMA_DYNAMIC_VULKAN_FUNCTIONS=1)
target_link_libraries(viper_vma INTERFACE viper_volk)

# --- OpenXR headers (VR, DR-10) -----------------------------------------------
# Only the three API headers (Apache-2.0) from the OpenXR SDK, pinned by
# commit and SHA-256. The OpenXR loader is opened at run time
# (engine/xr), like Vulkan's through volk: building needs no OpenXR SDK and
# the app runs without one; --vr needs the loader (Arch: openxr, Ubuntu:
# libopenxr-loader1, Windows: openxr_loader.dll next to viper.exe) and a
# runtime (SteamVR, Monado).
set(VIPER_OPENXR_COMMIT 24a1f2b92d212501a2b1b8d30ffd53abf55fcfa8)  # release-1.1.65
set(VIPER_OPENXR_DIR "${CMAKE_BINARY_DIR}/_deps/openxr/include")
foreach(_oxr IN ITEMS
    "openxr.h=183fce845edd297790082fd23b49f78f023be6438eb529ae59e2af5fbc6d8ee4"
    "openxr_platform.h=f17e6d752e0065ede9f2a4c8932155acff96462306a2468a67a6ad77484641d8"
    "openxr_platform_defines.h=a458ba5777415f2de518fdcdcc87fcf8651ba0468c9f69a101378672aad80946")
  string(REPLACE "=" ";" _oxr "${_oxr}")
  list(GET _oxr 0 _oxr_file)
  list(GET _oxr 1 _oxr_hash)
  set(_oxr_out "${VIPER_OPENXR_DIR}/openxr/${_oxr_file}")
  if(FETCHCONTENT_SOURCE_DIR_OPENXR)
    configure_file("${FETCHCONTENT_SOURCE_DIR_OPENXR}/${_oxr_file}" "${_oxr_out}" COPYONLY)
  elseif(NOT EXISTS "${_oxr_out}")
    file(DOWNLOAD
      "https://raw.githubusercontent.com/KhronosGroup/OpenXR-SDK/${VIPER_OPENXR_COMMIT}/include/openxr/${_oxr_file}"
      "${_oxr_out}"
      EXPECTED_HASH SHA256=${_oxr_hash}
      STATUS _oxr_status)
    list(GET _oxr_status 0 _oxr_code)
    if(NOT _oxr_code EQUAL 0)
      message(FATAL_ERROR "cannot download ${_oxr_file}: ${_oxr_status}")
    endif()
  endif()
  file(SHA256 "${_oxr_out}" _oxr_actual)
  if(NOT _oxr_actual STREQUAL _oxr_hash)
    message(FATAL_ERROR "${_oxr_file}: SHA-256 ${_oxr_actual}, expected ${_oxr_hash}")
  endif()
endforeach()
add_library(viper_openxr_headers INTERFACE)
target_include_directories(viper_openxr_headers SYSTEM INTERFACE "${VIPER_OPENXR_DIR}")
target_compile_definitions(viper_openxr_headers INTERFACE XR_NO_PROTOTYPES)

# --- Shader compiler (GLSL to SPIR-V at build time) ---------------------------
# A glslang already installed (Arch: glslang, Ubuntu: glslang-tools, or the
# Vulkan SDK) is used when found; otherwise glslang's command-line compiler is
# built from source, pinned by commit. Only the compiler is built (no SPIR-V
# optimiser, no HLSL), and nothing of it is linked into Viper.
find_program(VIPER_GLSLANG NAMES glslangValidator glslang
  HINTS "$ENV{VULKAN_SDK}/bin" "$ENV{VULKAN_SDK}/Bin")
if(VIPER_GLSLANG)
  message(STATUS "Viper: shader compiler ${VIPER_GLSLANG}")
  set(VIPER_GLSLANG_COMMAND "${VIPER_GLSLANG}" CACHE INTERNAL "")
  set(VIPER_GLSLANG_DEPENDS "" CACHE INTERNAL "")
else()
  message(STATUS "Viper: no glslang found, building it from source")
  set(ENABLE_OPT OFF CACHE BOOL "" FORCE)
  set(ENABLE_HLSL OFF CACHE BOOL "" FORCE)
  set(ENABLE_SPVREMAPPER OFF CACHE BOOL "" FORCE)
  set(ENABLE_GLSLANG_BINARIES ON CACHE BOOL "" FORCE)
  set(ENABLE_CTEST OFF CACHE BOOL "" FORCE)
  set(GLSLANG_TESTS OFF CACHE BOOL "" FORCE)
  set(GLSLANG_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
  set(BUILD_EXTERNAL OFF CACHE BOOL "" FORCE)
  set(ALLOW_EXTERNAL_SPIRV_TOOLS OFF CACHE BOOL "" FORCE)
  # vulkan-sdk-1.4.363.0, the same SDK release as the headers above.
  FetchContent_Declare(glslang
    GIT_REPOSITORY https://github.com/KhronosGroup/glslang.git
    GIT_TAG e1b562a8bed273a02f30b59b66a5d499793cede5
    SYSTEM
    EXCLUDE_FROM_ALL)
  FetchContent_MakeAvailable(glslang)
  viper_quiet_dependency("${glslang_SOURCE_DIR}")
  set(VIPER_GLSLANG_COMMAND "$<TARGET_FILE:glslang-standalone>" CACHE INTERNAL "")
  set(VIPER_GLSLANG_DEPENDS glslang-standalone CACHE INTERNAL "")
endif()

# viper_generated builds every generated source (the SPIR-V headers) without
# compiling anything else: the CI clang-tidy job needs them, not the build.
add_custom_target(viper_generated)

# viper_add_shaders(<target> <dir> <files...>): compile each GLSL file in
# <dir> (stage from its extension) to SPIR-V and link the words into
# <target>; viper::render::shader("<file>") returns them. Every *.glsl and
# *.h file in <dir> is a dependency (shared includes). "<file>+<NAME>" is a
# second build of <file> with NAME defined, returned under that whole name.
function(viper_add_shaders target dir)
  file(GLOB _includes CONFIGURE_DEPENDS "${dir}/*.glsl" "${dir}/*.h")
  set(_out_dir "${CMAKE_CURRENT_BINARY_DIR}/shaders")
  set(_headers)
  set(_table "")
  set(_incl "")
  foreach(_src IN LISTS ARGN)
    string(MAKE_C_IDENTIFIER "${_src}" _ident)
    set(_h "${_out_dir}/${_src}.h")
    string(REPLACE "+" ";" _parts "${_src}")
    list(POP_FRONT _parts _file)
    list(TRANSFORM _parts PREPEND "-D")
    add_custom_command(OUTPUT "${_h}"
      COMMAND ${CMAKE_COMMAND} -E make_directory "${_out_dir}"
      COMMAND ${VIPER_GLSLANG_COMMAND} -V --target-env vulkan1.3 --quiet
              "-I${dir}" ${_parts} --vn "kSpv_${_ident}" -o "${_h}" "${dir}/${_file}"
      DEPENDS "${dir}/${_file}" ${_includes} ${VIPER_GLSLANG_DEPENDS}
      COMMENT "glslang ${_src}"
      VERBATIM)
    list(APPEND _headers "${_h}")
    string(APPEND _incl "#include \"${_src}.h\"\n")
    string(APPEND _table "    {\"${_src}\", {kSpv_${_ident}, std::size(kSpv_${_ident})}},\n")
  endforeach()
  set(_cpp "${_out_dir}/shader_table.cpp")
  file(CONFIGURE OUTPUT "${_cpp}" CONTENT "// Generated by viper_add_shaders: do not edit.
#include <cstdint>
#include <iterator>
#include <span>
#include <string_view>
#include <utility>
@_incl@
namespace viper::render {
std::span<const std::uint32_t> shader(std::string_view name) {
    static constexpr std::pair<std::string_view, std::span<const std::uint32_t>> kTable[] = {
@_table@    };
    for (const auto& [n, words] : kTable) {
        if (n == name) {
            return words;
        }
    }
    return {};
}
}  // namespace viper::render
" @ONLY)
  target_sources(${target} PRIVATE "${_cpp}" ${_headers})
  target_include_directories(${target} PRIVATE "${_out_dir}")
  # <target> depends on <target>_shaders, so the two never run the same
  # glslang rule in parallel (Visual Studio generator).
  add_custom_target(${target}_shaders DEPENDS ${_headers})
  add_dependencies(${target} ${target}_shaders)
  add_dependencies(viper_generated ${target}_shaders)
endfunction()
