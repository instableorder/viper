# engine/terrain

The environment service of DR-12: reads a baked theatre (see
`tools/terrain/README.md`) and answers the sim's ground queries.

* `Theatre` opens `theatre.vtx` and `geoid.vgd`, and loads `.vht` height
  tiles on first use into a bounded cache. Results never depend on the cache.
  Format 1 theatres keep loose tile files, format 2 one pack per level
  (`PackFile`, `pack.hpp`); `image_bytes()` gives the renderer imagery tiles
  from either.
* `bc7.hpp` turns BC7 imagery into pixels on the CPU, for the map.
* `EnvironmentService` implements `sim::Ground` (used by the flight model's
  gear contact) and adds `ground()` (height, normal, material), `height()`,
  `geoid_undulation()` and `elevation_msl()`, `raycast()`,
  `line_of_sight()` and `prefetch()`.

* `Surface` (`surface.hpp`) is the ground itself, S = B + D: `BaseSurface` B
  is a Catmull-Rom surface through the posts of the finest sim level baked at
  a point, and D is bounded fractal detail (at most 6 m) where the sim-level
  posts are steep and the material is rough (`DetailParams` holds the rules).
  The environment service and the renderer's height textures both use it, so
  what is drawn is what the sim touches.

Everything is double precision with `core::dm` trig, so the same theatre
gives bit-identical answers on the same build.

Measured on the committed test theatre (`viper_terrain ... bench`, cloud
container): `height()` about 0.4 µs, `height_above()` from ECEF with the
normal about 2.4 µs (five surface evaluations and the exact ECEF to geodetic
conversion), 20 km rays about 45 µs over the full theatre (rays skip using
dilated tile and block maxima raised by the detail and interpolation bound,
then march at half a post spacing near the ground).
