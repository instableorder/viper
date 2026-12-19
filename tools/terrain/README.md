# tools/terrain: theatre bake (M4, DR-12)

Turns public elevation, land-cover and imagery data into a Viper theatre
database: tiles on a geographic quadtree that the sim's environment service
(`engine/terrain`) queries and the renderer (M5) streams.

```sh
python -m pip install -r tools/terrain/requirements.txt     # Python 3.11+
python tools/terrain/bake.py tools/terrain/theatres/nevada.toml --out ~/.cache/viper/out/nevada
build/linux-clang/tests/viper_terrain ~/.cache/viper/out/nevada survey tools/terrain/theatres/nevada-survey.csv
build/linux-clang/tests/viper_terrain ~/.cache/viper/out/nevada bench
python tools/terrain/check_theatre.py ~/.cache/viper/out/nevada
```

Raw downloads are cached in `~/.cache/viper/terrain` (`--cache` or
`VIPER_TERRAIN_CACHE` to move it) and never committed. The baked theatre goes
where `--out` says; the examples use `~/.cache/viper/out/<name>`, next to the
download cache but not inside it. Bake to a new name to keep the old theatre
for comparison. Only the first run
needs the network; `--offline` refuses to download. With the same cache a
re-bake is byte-identical, whatever `--jobs` is. `--skip-imagery` bakes
heights only (a few minutes).

## Sources

| Layer | Source | Licence |
| --- | --- | --- |
| Elevation, whole theatre | USGS 3DEP 1/3 arc-second DEM (about 10 m), `prd-tnm.s3.amazonaws.com` | Public domain |
| Elevation, Nellis | USGS 3DEP 1 m DEM, projects NV_ClarkCounty_B22 then NV_Las_Vegas_Region_2016_A16 | Public domain |
| Geoid | NOAA GEOID18 (grid `us_noaa_g2018u0.tif` from PROJ-data 1.25.0) | Public domain |
| Surface material | ESA WorldCover 10 m 2021 v200, `esa-worldcover.s3.eu-central-1.amazonaws.com` | CC BY 4.0 (attribution below) |
| Runways | FAA 5010 threshold positions and elevations (config file) | Public domain |
| Imagery | USDA NAIP, cloud-optimised copies on Microsoft Planetary Computer | Public domain |
| Backdrop beyond the box | Copernicus DEM GLO-90 (3 arc-seconds), `copernicus-dem-90m.s3.amazonaws.com` | Copernicus DEM licence, attribution below |
| Imagery fill | Copernicus Sentinel-2 L2A true colour (`TCI`), `sentinel-cogs.s3.us-west-2.amazonaws.com` | Free and open, attribution below |

WorldCover attribution: © ESA WorldCover project 2021 / Contains modified
Copernicus Sentinel data (2021) processed by ESA WorldCover consortium.
Sentinel-2 attribution: Contains modified Copernicus Sentinel data 2024.
GLO-90 attribution: © DLR e.V. 2010-2014 and © Airbus Defence and Space
GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all
rights reserved.

Every input file is recorded in the output's `manifest.json` with its URL,
size, SHA-256, Last-Modified and ETag; every height tile names the sources it
was built from (rows of the `source` table in `theatre.vtx`). NAIP items and
Sentinel-2 scenes are recorded by id, date and the SHA-256 of the copy the
bake used.

## What the bake does

1. **Heights.** Posts are sampled bilinearly from the DEM (NAVD88), then
   converted to WGS-84 ellipsoid heights with GEOID18 (h = H + N). NAD83(2011)
   is treated as WGS-84 (about 1 m apart in Nevada, consistent across all
   sources). The theatre's geoid grid is written alongside (`geoid.vgd`), so
   the sim converts back to mean sea level with the same numbers.
2. **Levels.** The sim level covers the theatre and is what the sim uses:
   level 13 for Nevada (posts about 9.6 m by 7.8 m, close to the 10 m of the
   3DEP 1/3" source; level 12 before bake format 2). Detail areas (Nellis:
   level 15, about 2.4 m by 1.9 m, from the 1 m DEM) are blended into the
   sim-level surface over their outer 32 posts, so there is no step where the
   sim switches level. Coarser levels are for the renderer's level of detail
   only.
3. **Runways.** The Nellis runways are flattened from their published
   threshold elevations (straight along, level across), with a shoulder and a
   120 m blend, and their cells get the `runway` material.
4. **Materials.** WorldCover classes map to Viper's surface classes
   (`viper_terrain/materials.py`, `engine/terrain/.../material.hpp`).
5. **Maxima.** Each tile stores 16 x 16-cell block maxima dilated by one
   block (finer levels included) and a dilated tile maximum, so rays can skip
   safely.
6. **Imagery.** NAIP at about 2.4 m for the theatre (level 15; 4.8 m, level 14, before 2026-12-17), 1.2 m over
   the Las Vegas valley (level 16) and 0.6 m over Nellis (level 17), as
   256 x 256 JPEG tiles, plus a pyramid down to level 8. Only the needed
   overview of each NAIP file is downloaded. No colour balancing between
   NAIP quads yet.
7. **Sentinel-2 fill.** NAIP is not flown over the Nevada Test and Training
   Range, and the quads around it were delivered washed out to near grey.
   There the theatre region uses Sentinel-2 true colour at 10 m: per MGRS tile
   the clearest complete scene of summer 2024, mapped to NAIP colours with a
   per-band gain and offset fitted on overlap samples (config
   `imagery.sentinel2`). A NAIP quad whose mean chroma is below
   `min_chroma` gives way to Sentinel-2 where a fill scene covers it.
   Neighbouring scenes are often weeks apart (in Nevada 11SNA is 11 June
   and 11SPA is 28 July, about 14 levels brighter). So with `feather_km` set,
   overlapping scenes are blended instead of the first one winning. Each
   scene's weight rises from 0 at its raster edge to 1 at `feather_km`
   inside, which spreads the change over the ~10 km MGRS overlap rather
   than leaving a straight seam. Scene edges inside a swath (nodata wedges)
   are still hard.
8. **Backdrop.** With a `[backdrop]` table in the config, one coarse grid of
   heights around the box (`backdrop.vbd`, default 600 km out at 30
   arc-seconds, about 0.9 km): GLO-90 box-filtered to the post spacing,
   EGM2008 to ellipsoid with GEOID18 where it covers, cells without a file
   are sea. The renderer draws it beyond the theatre so mountains stand on
   the horizon; the sim's ground outside the box stays the ellipsoid.
   `python tools/terrain/backdrop.py CONFIG THEATRE` adds it to a baked
   theatre without a rebake (about 1 GB of GLO-90 for Nevada, cached; the
   file is about 4 MB).

## Format

Tile addressing and the `.vht` byte layout are documented in
`viper_terrain/tiling.py` and `viper_terrain/tilefile.py`; `geoid.vgd` in
`viper_terrain/geoid.py`. In short: level z tiles span 180/2^z degrees, 257 x
257 posts with shared edges, heights in 1/16 m above the ellipsoid stored as
predictor residuals in a zlib stream with an FNV-1a check, one material byte
per cell. The bake's own checks interpolate each cell as two triangles split
north-west to south-east; the sim and the renderer use the smoother surface
function of `engine/terrain` (Catmull-Rom through the same posts plus bounded
detail), which meets the posts exactly and differs from the triangles by
centimetres on gentle ground.

**Theatre formats.** Format 1 (`viper-theatre 1`) keeps every tile as a loose
file, `height/<z>/<x>/<y>.vht` and `image/<z>/<x>/<y>.jpg`. Format 2 (the
bake's default since terrain plan PR 5, `--format 1` for the old layout)
keeps one pack per level, `height/<z>.vpk` and `image/<z>.vpk`: a small index
and then the same tile bytes, so a theatre is a few dozen files instead of
hundreds of thousands. `viper_terrain/pack.py` documents the layout;
`python tools/terrain/pack.py <theatre>` converts a format-1 theatre in place
(tiles unchanged) and rewrites SHA256SUMS. The engine reads both formats. The
committed test theatre stays in format 1; a unit test packs a copy and checks
that every tile reads the same.

**BC7 imagery.** In format 2 the bake stores imagery as BC7 by default
(`image_codec bc7` in `theatre.vtx`, `.vbc` tiles, `viper_terrain/bc7.py`):
the GPU's own compressed format with all mips, zlib on disk, encoded with
etcpak (bc7enc). The renderer uploads it without decoding and uses a quarter
of the GPU memory of RGBA8. On disk a tile is about 80 KB instead of a 23 KB
JPEG. `--imagery jpeg` keeps JPEG; `pack.py --bc7` converts an existing
theatre's JPEG imagery. The tiles are encoded from the bake's JPEGs, so they
carry both codecs' losses; encoding from the source rasters is a later step.

## Test theatre

`data/terrain/nellis-test/` (under 1 MB) is baked from
`theatres/nellis-test.toml` and committed for CI. After changing the bake,
re-bake it and refresh the C++ reference points:

```sh
python tools/terrain/bake.py tools/terrain/theatres/nellis-test.toml --out data/terrain/nellis-test
python tools/terrain/expected_points.py data/terrain/nellis-test tests/terrain/nellis_expected.csv
```

## Packaging

The full theatre is too large for git. It ships as a release download (an
archive plus its SHA-256); `SHA256SUMS` inside the theatre covers every file.
