#version 460
#extension GL_GOOGLE_include_directive : require
// The far view (clouds_far.glsl) behind the near cumulus.
#define FAR_BEHIND 1
#include "clouds_march.glsl"
