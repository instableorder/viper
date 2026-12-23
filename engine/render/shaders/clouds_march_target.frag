#version 460
#extension GL_GOOGLE_include_directive : require
// Target quality (--clouds-quality target): detail erosion, a multiple-scattering
// approximation, more light samples.
#define CLOUDS_TARGET 1
#include "clouds_march.glsl"
