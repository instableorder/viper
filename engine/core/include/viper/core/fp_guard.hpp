// Compile-time guard for the floating-point rules of DR-02.
//
// Include this from every translation unit that touches sim state (the sim
// headers already do). It stops a build that enabled fast-math through a
// route the CMake checks could not see, such as a pragma or a toolchain file.
#pragma once

#if defined(__FAST_MATH__)
#error "Viper sim code must not be built with fast-math (DR-02)."
#endif

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
#error "Viper sim code must not be built with finite-math-only (DR-02)."
#endif

#if defined(_M_FP_FAST)
#error "Viper sim code must not be built with /fp:fast (DR-02)."
#endif

#if !defined(__x86_64__) && !defined(_M_X64)
#error "Viper currently supports x86-64 only."
#endif

#if !defined(__AVX2__)
#error "Viper's x86-64 baseline is x86-64-v3 (AVX2); check the compiler flags."
#endif

#include <limits>

static_assert(std::numeric_limits<double>::is_iec559, "IEEE 754 double required");
static_assert(std::numeric_limits<float>::is_iec559, "IEEE 754 float required");
