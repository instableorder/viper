# Compiler and floating-point rules (design record DR-02).
#
# The sim must be bit-for-bit deterministic for the same build on the same
# platform. The determinism spike showed that -ffp-contract=fast breaks the
# reference hash within one sim second, so this module:
#
#   * requires the Clang family (clang on Linux, clang-cl on Windows); GCC is
#     accepted only as a secondary build (VIPER_ALLOW_GCC) to catch portability
#     bugs, never for goldens or releases,
#   * forbids fast-math and any FP contraction (no fused multiply-add unless
#     written explicitly),
#   * fixes the instruction-set baseline per platform (x86-64-v3: AVX2, FMA,
#     BMI2), so a build never picks up the host CPU's extensions,
#   * rejects user-supplied flags that would undo any of the above.
#
# Every target in the repository gets these flags through viper_flags.

option(VIPER_ALLOW_GCC "Allow GCC as a secondary, non-golden build" OFF)

# --- Compiler family -------------------------------------------------------
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  if(CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
    set(VIPER_COMPILER "clang-cl")
  else()
    set(VIPER_COMPILER "clang")
  endif()
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND VIPER_ALLOW_GCC)
  set(VIPER_COMPILER "gcc")
else()
  message(FATAL_ERROR
    "Viper builds with Clang (Linux) or clang-cl (Windows), per DR-02. "
    "Found ${CMAKE_CXX_COMPILER_ID}. Use a preset from CMakePresets.json "
    "(GCC is allowed only with -DVIPER_ALLOW_GCC=ON as a secondary build).")
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 17)
  message(FATAL_ERROR "Viper needs Clang 17 or newer (found ${CMAKE_CXX_COMPILER_VERSION}).")
endif()

# --- ccache with clang-cl -----------------------------------------------------
# For clang-cl under Ninja, CMake tracks header dependencies with gcc-style
# depfiles (-clang:-MD -clang:-MT -clang:-MF), which ccache rejects as an
# unsupported compiler option: every call bypassed the cache. With a ccache
# launcher, track them with cl-style /showIncludes instead, which ccache
# handles and CMake supports for this compiler.
if(VIPER_COMPILER STREQUAL "clang-cl" AND CMAKE_GENERATOR MATCHES "Ninja"
   AND CMAKE_CXX_COMPILER_LAUNCHER MATCHES "ccache")
  foreach(_lang C CXX)
    set(CMAKE_DEPFILE_FLAGS_${_lang} "/showIncludes")
    set(CMAKE_${_lang}_DEPFILE_FORMAT msvc)
  endforeach()
  # No precompiled headers (SDL3 uses one): ccache restores an object that was
  # compiled against an older .pch, and clang then refuses it because the
  # recreated .pch has a new timestamp ("modified since the precompiled
  # header was built"). Caching whole objects is worth more than the PCH.
  set(CMAKE_DISABLE_PRECOMPILE_HEADERS ON)
endif()

# --- Architecture ----------------------------------------------------------
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _viper_arch)
if(_viper_arch MATCHES "^(x86_64|amd64|x64)$")
  set(VIPER_ARCH "x86_64")
else()
  message(FATAL_ERROR "Only x86-64 is supported for now (found ${CMAKE_SYSTEM_PROCESSOR}).")
endif()

# Platform tag used to pick the determinism golden file.
set(VIPER_PLATFORM_TAG "${CMAKE_SYSTEM_NAME}-${VIPER_COMPILER}-${VIPER_ARCH}"
  CACHE INTERNAL "Platform tag for determinism goldens")

# --- Reject flags that break determinism ------------------------------------
set(_viper_forbidden_fp_flags
  "-ffast-math" "-Ofast" "-funsafe-math-optimizations" "-fassociative-math"
  "-freciprocal-math" "-ffp-contract=fast" "-ffp-contract=on" "-ffp-model=fast"
  "-ffinite-math-only" "-fno-signed-zeros" "/fp:fast" "-march=native" "-mtune=native")
set(_viper_user_flags "${CMAKE_CXX_FLAGS}")
foreach(_cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  string(APPEND _viper_user_flags " ${CMAKE_CXX_FLAGS_${_cfg}}")
endforeach()
foreach(_flag IN LISTS _viper_forbidden_fp_flags)
  string(FIND "${_viper_user_flags}" "${_flag}" _pos)
  if(NOT _pos EQUAL -1)
    message(FATAL_ERROR
      "Flag '${_flag}' found in CMAKE_CXX_FLAGS*. It breaks sim determinism (DR-02) and is not allowed.")
  endif()
endforeach()

# --- The flag set ----------------------------------------------------------
# viper_flags is what every target uses. viper_flags_drift_fma exists only so
# the determinism self-test can prove that FP contraction is caught; nothing
# else may link it.
function(_viper_make_flags name contract)
  add_library(${name} INTERFACE)
  if(VIPER_COMPILER STREQUAL "clang-cl")
    # clang-cl takes a gcc-style option as /clang:<option>, which ccache
    # rejects (every call then bypasses the cache); the plain spelling is an
    # error for -ffp-contract and -fno-fast-math. With a ccache launcher the
    # contraction option goes to the compiler proper with -Xclang instead, and
    # -fno-fast-math is left out: /fp:precise already means no fast-math.
    # Either way the determinism test and the drift test (tests/determinism)
    # prove that contraction is off here and on in the drift build.
    if(CMAKE_CXX_COMPILER_LAUNCHER MATCHES "ccache")
      set(_contract "SHELL:-Xclang -ffp-contract=${contract}")
      set(_fast_math "")
      set(_arch "-march=x86-64-v3")
    else()
      set(_contract "/clang:-ffp-contract=${contract}")
      set(_fast_math "/clang:-fno-fast-math")
      set(_arch "/clang:-march=x86-64-v3")
    endif()
    target_compile_options(${name} INTERFACE
      /fp:precise                        # IEEE semantics, no reassociation
      ${_contract}                       # /fp:precise alone lets clang-cl contract to FMA
      # Overriding the contraction part of /fp:precise is the point; the
      # Visual Studio generator always adds /fp:precise, so silence that note.
      -Wno-overriding-option             # plain form: the driver reads diagnostics before expanding /clang:
      ${_fast_math}
      /arch:AVX2                         # x86-64-v3 baseline
      ${_arch}
      /W4
      /permissive-
      /utf-8
      /EHsc)
    target_compile_definitions(${name} INTERFACE
      NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
    if(VIPER_WARNINGS_AS_ERRORS)
      target_compile_options(${name} INTERFACE /WX)
    endif()
  else()
    target_compile_options(${name} INTERFACE
      -ffp-contract=${contract}
      -fno-fast-math
      -fno-finite-math-only
      -fsigned-zeros
      -fno-associative-math
      -fno-reciprocal-math
      -fmath-errno
      -march=x86-64-v3
      -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
      -Wdouble-promotion -Wold-style-cast -Wnon-virtual-dtor)
    if(VIPER_COMPILER STREQUAL "gcc")
      # Pin C++ excess-precision rules (no x87 temporaries).
      target_compile_options(${name} INTERFACE -fexcess-precision=standard)
    endif()
    if(VIPER_WARNINGS_AS_ERRORS)
      target_compile_options(${name} INTERFACE -Werror)
    endif()
  endif()
endfunction()

_viper_make_flags(viper_flags off)
add_library(viper::flags ALIAS viper_flags)
_viper_make_flags(viper_flags_drift_fma fast)

message(STATUS "Viper: compiler=${VIPER_COMPILER} platform=${VIPER_PLATFORM_TAG} "
               "werror=${VIPER_WARNINGS_AS_ERRORS}")

# Apply the flags and the C++20 requirement to a target.
function(viper_target target)
  target_link_libraries(${target} PRIVATE viper::flags)
  target_compile_features(${target} PRIVATE cxx_std_20)
endfunction()
