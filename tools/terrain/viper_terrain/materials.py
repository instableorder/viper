"""Surface material classes stored per cell (DR-12). Keep in sync with
engine/terrain/include/viper/terrain/material.hpp."""

UNKNOWN = 0
WATER = 1
RUNWAY = 2       # concrete or asphalt runway surface
PAVED = 3        # taxiways, aprons, roads (reserved until airfield layouts land)
BUILT = 4        # built-up area
BARE = 5         # bare ground, sand, rock, playa
SHRUB = 6
GRASS = 7
CROP = 8
TREES = 9
WETLAND = 10
SNOW = 11

NAMES = {
    UNKNOWN: "unknown", WATER: "water", RUNWAY: "runway", PAVED: "paved", BUILT: "built",
    BARE: "bare", SHRUB: "shrub", GRASS: "grass", CROP: "crop", TREES: "trees",
    WETLAND: "wetland", SNOW: "snow",
}

# ESA WorldCover v200 class codes to Viper classes.
WORLDCOVER = {
    10: TREES, 20: SHRUB, 30: GRASS, 40: CROP, 50: BUILT, 60: BARE,
    70: SNOW, 80: WATER, 90: WETLAND, 95: WETLAND, 100: GRASS,
}
