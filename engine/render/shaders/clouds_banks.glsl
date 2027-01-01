// Flat low banks: air that eddies have stirred (clouds_boxes_stirred.comp), where it holds more water than it can. The eddies fray the rims
// and leave the middle calm.
#ifndef VIPER_CLOUDS_BANKS_GLSL
#define VIPER_CLOUDS_BANKS_GLSL
#include "shared.h"

// How much more water than it can hold air at rest has (g/kg) `up` metres over the base of banks `deep` metres deep: as clouds::still_air, but
// drier under the base, which is all but level. Dry air lies on them like a lid. What breaks through that ends in round heads before
// BANKS_OVER_M.
const float BANKS_OVER_M = 450.0;
// None reaches farther down under its base.
const float BANKS_UNDER_M = 200.0;
float banks_at_rest(float up, float deep) {
    float over = max(up - deep - 40.0, 0.0);
    return 1.0e-2 * min(up, 0.0) - 0.5e-3 * clamp(up, 0.0, deep) - 6.0 * smoothstep(deep - 125.0, deep + 125.0, up) - 4.5e-5 * over * over;
}

#endif
