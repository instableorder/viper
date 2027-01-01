# Data licences

Viper's **code** is MIT-licensed (see `/LICENSE`). **Data and assets** under
`data/` are not covered by that licence: each keeps the licence of its source,
listed below. CI (`tools/ci/check_data_licenses.py`) fails if any file under
`data/` has no row here.

Rules:

* One row per file, or one row per directory (path ending in `/`) for a large
  generated set that comes from a single source.
* `Source` is a URL to the dataset or document the values came from.
* Only public-domain, permissively licensed or original data. No code, data
  or text from Falcon BMS, DCS or other closed simulators (see
  `CONTRIBUTING.md`).
* Share-alike data (for example OpenStreetMap, ODbL) stays in its own
  directory with its own notice and is never mixed into other files.

Expected sources for Phase 1 (rows are added when the files land):

| Planned data | Source | Licence |
| --- | --- | --- |
| Flight model tables (M3) | NASA TP-1538, https://ntrs.nasa.gov/citations/19800005879 | US Government work, public use permitted |
| Terrain elevation (M4) | USGS 3DEP, https://www.usgs.gov/3d-elevation-program | Public domain |
| Terrain imagery (M4) | USDA NAIP, https://naip-usdaonline.hub.arcgis.com/ (read from Microsoft Planetary Computer's copy) | Public domain |
| Terrain imagery fill where NAIP has none (M4) | Copernicus Sentinel-2 L2A true colour, AWS Open Data copy https://registry.opendata.aws/sentinel-2-l2a-cogs/ | Free and open (Copernicus Sentinel data legal notice), attribution: "Contains modified Copernicus Sentinel data 2024" |
| Geoid for NAVD88 to ellipsoid heights (M4) | NOAA NGS GEOID18, https://geodesy.noaa.gov/GEOID/GEOID18/ (PROJ-data grid us_noaa_g2018u0) | Public domain |
| Land cover for surface materials (M4) | ESA WorldCover 10 m 2021 v200, https://esa-worldcover.org/ | CC BY 4.0, attribution: "© ESA WorldCover project 2021 / Contains modified Copernicus Sentinel data (2021) processed by ESA WorldCover consortium" |
| Runway thresholds (M4) | FAA airport data (5010/NASR), https://www.faa.gov/airports/airport_safety/airportdata_5010 | Public domain |
| Terrain backdrop beyond the theatre box (terrain plan PR 5) | Copernicus DEM GLO-90, AWS Open Data copy https://registry.opendata.aws/copernicus-dem/ | Copernicus DEM licence (free use with attribution), attribution: "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved" |
| Global elevation fallback | Copernicus DEM GLO-30, https://dataspace.copernicus.eu/ | Copernicus licence, attribution required |
| Roads and features | OpenStreetMap, https://www.openstreetmap.org/copyright | ODbL 1.0 (kept separate) |

## Files

| Path (relative to `data/`) | Source | Licence | Notes |
| --- | --- | --- | --- |
| `fm/tp1538/` | https://ntrs.nasa.gov/citations/19800005879 | US Government work, public use permitted | NASA TP-1538 Tables I, III, VI, transcribed from the scan by `tools/fm_tables`, plus break points digitized from figures 62-66 (FLCS, engine); per-value page and status in each CSV |
| `fm/dykhoff1989/` | https://trace.tennessee.edu/bitstreams/ec878657-7e88-4756-9bb9-1f430c687e37/download | Facts (gains, schedules, limits) from an openly published thesis, cited; the transcription is MIT (this project) | Dykhoff, "Evaluation and analysis of the F-16B flight control system", University of Tennessee Space Institute MS thesis, 1989: F-16A/B flight control gains, schedules F1-F12, stick gradients, flap schedules and limits; per-value printed page and status in each CSV, reading notes in `README.md` |
| `fm/kassan1987/` | https://apps.dtic.mil/sti/citations/ADA189675 | Facts (gains, limits, transfer functions) from a US Air Force thesis approved for public release, distribution unlimited, cited; the transcription is MIT (this project) | Kassan, "F-16 Simulator for Man-in-the-Loop Testing of Aircraft Control Systems (SIMTACS)", AFIT/GE/ENG/87D-30, 1987, DTIC ADA189675: the General Dynamics F-16 digital flight control system block diagrams reproduced as figures 3.1 to 3.5; per-value PDF page and status in each CSV, reading rules in `README.md` |
| `fm/stores/` | https://www.af.mil/About-Us/Fact-Sheets/ ; https://ntrs.nasa.gov/citations/19950012629 ; https://ntrs.nasa.gov/citations/19870000632 ; https://ntrs.nasa.gov/citations/19860015214 | US government works (public domain); the transcription is MIT (this project) | External stores: the fuel tank's weight and dimensions from the USAF F-16 fact sheet, NASA CR-172354 and NASA TM-87634, store station butt lines from NASA TM 4646 and NASA CR-172354; assumptions marked `estimated` with their basis in each CSV. The two missile store files are invented for Viper and covered by their own rows below |
| `fm/stores/kestrel.csv` | https://github.com/instableorder/viper | MIT (this project) | KESTREL store, fictional: every value a tuning value invented for Viper (status `tuning`, basis "invented for Viper"); original work |
| `fm/stores/merlin.csv` | https://github.com/instableorder/viper | MIT (this project) | MERLIN store, fictional: every value a tuning value invented for Viper (status `tuning`, basis "invented for Viper"); original work |
| `fm/cr3053/` | https://ntrs.nasa.gov/citations/19790003895 | NASA contractor report, publicly released; facts (plotted data points) read from the figures, the transcription is MIT (this project) | NASA CR-3053 volume 2 (CR-158922), Smith, Ralston and Mann, 1979: F-16 wind tunnel lift, pitching moment and drag curves at Mach 0.20, 0.90 and 1.20, read from the figures by `tools/fm_tables/figures.py`; figure and page in each CSV, reading notes in `README.md` |
| `fm/tp3355/` | https://ntrs.nasa.gov/citations/19930022544 | US Government work, public use permitted | NASA TP-3355, Fox and Forrest, 1993: F-16C wind tunnel lift, pitching moment and drag at Mach 1.60 and the summary to Mach 2.16, read from figures 30 and 31 by `tools/fm_tables/figures.py`; figure and page in each CSV, reading notes in `README.md` |
| `fm/estimated/` | https://github.com/instableorder/viper | MIT (this project) | Viper's own estimates (Mach tables for lift and aerodynamic centre derived from the digitized tunnel curves by `tools/fm_tables/mach_tables.py`, Mach drag tables fitted to the tunnel polars by `viper_fm_tunnel_report --write-drag`, F110 engine tables from the cycle model in `tools/fm_engine`, Block 50 mass, gear, store drag by `tools/fm_stores/store_drag.py`); each value has a basis naming its method and public anchors |
| `weapons/` | https://github.com/instableorder/viper | MIT (this project) | Weapon definitions: fictional munitions, every value a tuning value invented for Viper (status `tuning`); skeleton, format and codename table in `weapons/README.md` |
| `climate/` | https://github.com/instableorder/viper | MIT (this project) | What weather is usual in each theatre, by season; provisional numbers from general knowledge (status `estimated`), not taken from any table |
| `world/` | https://github.com/instableorder/viper | MIT (this project) | Shared combat values: how the jet looks to sensors (heat by engine power, skin heat by Mach, cross-section, size) and the target drone (`drone*.csv`: point-mass constants, thrust to weight by Mach and height); every value a tuning value invented for Viper (status `tuning`) |
| `ai/` | https://github.com/instableorder/viper | MIT (this project) | Viper's own round estimates for the AI aircraft of the crude-fight slice (generic fighter class, no real type); each value has a basis |
| `terrain/nellis-test/` | https://www.usgs.gov/3d-elevation-program | Public domain (USGS 3DEP 1/3 arc-second and 1 m DEMs, NOAA GEOID18, FAA runway data) with surface materials from ESA WorldCover 2021 under CC BY 4.0 (© ESA WorldCover project 2021 / Contains modified Copernicus Sentinel data (2021) processed by ESA WorldCover consortium) | Small theatre around the Nellis runways for CI, baked by `tools/terrain` from `tools/terrain/theatres/nellis-test.toml`; `manifest.json` lists every input file with URL and SHA-256 |
| `fonts/b612/` | https://github.com/polarsys/b612 (commit 48ac6ba) | SIL Open Font License 1.1 (`fonts/b612/OFL.txt`); B612 is also offered under EPL-2.0 and EDL-1.0, Viper uses it under the OFL | B612 Regular and Bold, the font Airbus and ENAC designed for cockpit displays; used by the product UI. "B612" is a Reserved Font Name: a modified version must be renamed |
| `fonts/routed-gothic/` | https://github.com/dse/routed-gothic (commit 365e340) | SIL Open Font License 1.1 (`fonts/routed-gothic/OFL.txt`) | Routed Gothic and Routed Gothic Wide by Darren Embry, after the engraved lettering of avionics panels and drawings; the names and keys of the product UI. "Routed Gothic" is a Reserved Font Name: a modified version must be renamed |
| `fonts/montserrat/` | https://github.com/google/fonts/tree/d50d12f/ofl/montserrat (from https://github.com/JulietaUla/Montserrat) | SIL Open Font License 1.1 (`fonts/montserrat/OFL.txt`) | Montserrat, one file with every weight; the names and titles of the product UI |
| `fonts/barlow/` | https://github.com/google/fonts/tree/d50d12f/ofl/barlowsemicondensed (from https://github.com/jpt/barlow) | SIL Open Font License 1.1 (`fonts/barlow/OFL.txt`) | Barlow Semi Condensed Medium and SemiBold; the longer texts of the product UI |
| `ui/desk.png` | https://www.usgs.gov/3d-elevation-program | Public domain (USGS 3DEP) for the heights, the drawing is MIT (this project) | Contour lines of southern Nevada, drawn by `tools/ui/make_images.py` from the baked theatre |
| `ui/slab.png` | https://www.usgs.gov/3d-elevation-program | Public domain (USGS 3DEP) for the heights, the drawing is MIT (this project) | As `ui/desk.png` |
| `ui/` | https://github.com/instableorder/viper | MIT (this project) | Product UI documents (RmlUi RML and RCSS), Viper's own |
