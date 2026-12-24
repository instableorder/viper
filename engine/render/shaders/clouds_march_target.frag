#version 460
#extension GL_GOOGLE_include_directive : require
// Target quality (--clouds-quality target): wisps and billows at the cloud's edges.
#define CLOUDS_TARGET 1
#include "clouds_march.glsl"
