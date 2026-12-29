#version 460
#extension GL_GOOGLE_include_directive : require
// Near clouds from VIPER_CLOUDS_SHARED_M on up to where the far view begins, once for both eyes of a headset.
#define NEAR 1
#define SHARED_VIEW 1
#include "clouds_march.glsl"
