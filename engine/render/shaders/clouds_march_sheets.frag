#version 460
#extension GL_GOOGLE_include_directive : require
// The cumulus and the layered clouds (clouds_sheets.h). A shader of its own: the code of the sheets
// would slow the cumulus down by a third even where there are none.
#define CLOUD_SHEETS 1
#include "clouds_march.glsl"
