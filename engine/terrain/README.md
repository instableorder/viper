# engine/terrain

The environment service of DR-12: reads a baked theatre (see
`tools/terrain/README.md`) and answers the sim's ground queries.

* `Theatre` opens `theatre.vtx` and `geoid.vgd`, and loads `.vht` height
  tiles on first use into a bounded cache. Results never depend on the cache.
* `EnvironmentService` implements `sim::Ground` (used by the flight model's
  gear contact) and adds `ground()` (height, normal, material), `height()`,
  `geoid_undulation()` and `elevation_msl()`, `raycast()`,
  `line_of_sight()` and `prefetch()`.

Heights come from the finest sim level baked at a point; each cell is two
triangles split along its north-west to south-east diagonal. Everything is
double precision with `core::dm` trig, so the same theatre gives bit-identical
answers on the same build.

Measured on the committed test theatre in CI (`viper_terrain ... bench`):
`height()` about 20 ns, `height_above()` from ECEF with the normal about
0.6 µs (most of it the exact ECEF to geodetic conversion), 20 km rays well
under 20 µs over the full theatre (rays skip using dilated tile and block
maxima, then march at half a post spacing near the ground).
