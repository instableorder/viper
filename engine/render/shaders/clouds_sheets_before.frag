#version 460
#extension GL_GOOGLE_include_directive : require
// The layered clouds each ray meets before the cumulus.
#define SHEETS_BEFORE 1
#include "clouds_march.glsl"
