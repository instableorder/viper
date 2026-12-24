# tools/stress: the Las Vegas stress scene

The data side of `viper --stress` (the city and vegetation stress test: a dense city of
extruded building footprints, ribbons for roads and waterways, and a forest of a million
trees, drawn through the renderer's GPU cull and indirect draws). The renderer's feature
(`engine/render`, `features::kStress`) knows nothing of OpenStreetMap; this tool makes the
one binary file it loads.

**Stdlib only.** Python 3.11 or newer (`tomllib`). No osmium, no protobuf, no numpy: the OSM
XML is streamed with `xml.etree.ElementTree.iterparse`, so memory stays bounded on a
multi-GB extract (about twelve bytes a node inside the box, plus the features).

## Making the scene

1. **Download a dated OSM extract by hand**, once. BBBike's "custom area"
   (`extract.bbbike.org`) gives OSM XML for a drawn box: choose the box in
   `scenes/vegas.toml` and the format *OSM XML gzip* (or xz). Put it under
   `~/.cache/viper/osm/`. There is deliberately no live query: OpenStreetMap changes daily and
   the benchmark must not drift under the map. The tool needs nodes sorted by id and before the
   ways, as every extract writes them.
2. **Record the extract**: `python3 tools/stress/extract_osm.py tools/stress/scenes/vegas.toml
   --osm FILE --theatre ~/.cache/viper/out/nevada --print-sha256`, then write the file name, the
   date and the SHA-256 into `scenes/vegas.toml` (`[osm]`) and commit that. The extractor refuses
   an extract whose checksum is not the recorded one, and a definition that records none: a
   different extract is a different benchmark.
3. **Extract**: the same command without `--print-sha256`. It writes
   `~/.cache/viper/stress/vegas.vscene` and prints the counts, the extract's checksum and the
   scene's FNV-1a 64 hash. It takes minutes, and a few GB of address space (capped by
   `--memory-limit-gb`, default 8, Linux). The same inputs give the same file byte for byte.
4. **Look at it**: `viper --theatre ~/.cache/viper/out/nevada --stress vegas --air 36.07,-115.179,2900,5,180`
   (the cameras of `tests/bench/vegas.cameras`; `tools/local/check.sh bench-stress` runs them all).

## What goes in the scene

| Part | From | Notes |
| --- | --- | --- |
| Buildings | closed ways with `building=*` | footprint ring, height from `height` (m, ft), else `building:levels` x 3.2 m, else `default_building_height_m`; footprints under 12 m2 or partly outside the box are dropped. Relations (multipolygon buildings) are not read |
| Roads | `highway=*` ways (motorway to service; not footways, paths, tracks) | width from the class, or `lanes` x 3.4 m; tunnels dropped |
| Waterways | `waterway=river, canal, stream, drain, ditch` | width from the kind |
| Trees | scattered here, not at load | see below |

**The tree scatter** (`scatter.py`) is seeded and deterministic: PCG32 (the algorithm of
`viper::core::Pcg32`, tested against its reference numbers on both sides), cells visited in row
order, a cell's random numbers drawn whether or not the tree is then excluded, so changing the
exclusions moves only the trees they touch. Density per hectare follows the theatre's surface
class at each cell (`classes.py` reads the baked theatre's class layer without numpy; the table
is `DENSITY_PER_HA`, checked against `engine/terrain/include/viper/terrain/material.hpp` by the
tests): forest 250, wetland 40, shrub 25, built-up 12 (yards and street trees), grass and crop 6,
bare ground 0.5; water, paved, runway and snow none. If the box would hold more than `max_trees`
(10^6 for the first recorded numbers) every cell thins by the same factor. Exclusions come from
OSM geometry, since no road mask is baked: corridors along roads and waterways (half the width
plus 2 m), building footprints plus a 3 m pad, water bodies, runways, taxiways and aprons.

Trees carry no height: the file stores east and north (metres from the anchor, float), and the
loader samples the theatre's surface function at each. Objects float or sink a little where the
terrain is drawn at a coarser level than the sampled one (accepted).

## The file

`scenefile.py` writes and reads it, and `engine/render/include/viper/render/stress_scene.hpp`
(C++, with its own reader and writer) documents the layout: a header with the anchor and the
projection constants, then buildings, ribbons, trees, and a trailing FNV-1a 64 of everything
before it. `tests/stress/golden.vscene` is a small hand-made scene written by the Python side
and read by the C++ side's unit test, and written back byte for byte; regenerate it only if the
format version changes (`VIPER_WRITE_GOLDEN=1 python3 -I tools/stress/test_stress_tools.py`).

## Licence: the scene stays local

OpenStreetMap data is © OpenStreetMap contributors, under the ODbL (DR-14). The share-alike
rule is why the derived scene file is never committed or uploaded (`data/LICENSES.md`: its own
directory, its own notice, never mixed): the code and the extract's checksum are committed, the
scene is regenerated locally, like the terrain bake. The tool refuses to write inside the
repository, and imports nothing that could reach the network (the tests check both).
**Wherever a picture of OSM-derived buildings is published (a pull request description
included: the repository is public, DR-21) the line "© OpenStreetMap contributors" goes with
it.** The renderer shows no attribution of its own.

`viper --stress generated` draws a tiny scene made in code (`make_test_scene`), no data needed:
what the CI smoke run uses.

## Tests

`python3 -I tools/stress/test_stress_tools.py` (CI runs it; no extract, no theatre bake): the
scene file and its golden, the parser on hand-made XML, the scatter's determinism, density and
exclusions, the class reader on a synthetic theatre and the committed test theatre, and the
extractor end to end, which must write the same bytes every time.
