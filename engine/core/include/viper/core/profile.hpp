// Profiler zones. With -DVIPER_WITH_TRACY=ON these become Tracy zones
// (https://github.com/wolfpld/tracy, BSD-3-Clause); otherwise they compile to
// nothing. Zones only observe: they never change sim state.
//
//   void physics() { VIPER_PROFILE_ZONE("physics"); ... }
//   VIPER_PROFILE_FRAME();  // once per rendered frame
#pragma once

#if defined(VIPER_WITH_TRACY)
#include <tracy/Tracy.hpp>
#define VIPER_PROFILE_ZONE(name) ZoneScopedN(name)
#define VIPER_PROFILE_FRAME() FrameMark
#define VIPER_PROFILE_FRAME_NAMED(name) FrameMarkNamed(name)
#else
#define VIPER_PROFILE_ZONE(name) static_cast<void>(0)
#define VIPER_PROFILE_FRAME() static_cast<void>(0)
#define VIPER_PROFILE_FRAME_NAMED(name) static_cast<void>(0)
#endif
