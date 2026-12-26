#version 460
#extension GL_GOOGLE_include_directive : require
// The layered clouds each ray meets behind the cumulus.
#define SHEETS_BEHIND 1
#include "clouds_march.glsl"
