# Terrain detail materials

Tiling ground textures drawn into the terrain close up (terrain plan PR 7,
DR-54): gravel, soil, grass, forest floor, snow, asphalt, concrete and
rock. Each surface class of the bake maps to one material (`library.toml`);
steep ground turns to rock. The imagery keeps the colour: a material only
adds its own variation around its mean, plus relief in the lighting, and
fades out between about 300 m and 1.5 km.

Each material also has a gloss (0 matte .. 1 mirror): the sun glints off
asphalt, snow and dry lake beds at any distance, not only where the
textures show. A material file built before gloss existed reads as matte;
rebuild it (`build.py`, no new download) to get the glint.

Sources are CC0 (public domain) from ambientCG. The ids in `library.toml`
are a first choice.

    pip install -r tools/terrain/requirements.txt   # numpy, Pillow, etcpak
    python tools/materials/fetch.py                  # ~/.cache/viper/materials/src
    python tools/materials/build.py                  # ~/.cache/viper/materials/terrain.vmt

`viper` loads `<cache dir>/materials/terrain.vmt` when it exists
(`--terrain-materials FILE` for another, `none` to switch it off).

`build.py --synthetic` makes procedural stand-ins without any download, for
tests and the cloud. The file layout is in `build.py`'s header.
