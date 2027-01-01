# engine/map

The map of a theatre. It needs neither a window nor a GPU, but is built only with them,
for nothing else uses it. `<map>` in `engine/ui` draws it.

* `projection.hpp`: Mercator, north up. It is conformal: small shapes are true, and
  the scale is the same in every direction. It is made on the sphere, which bends
  shapes by at most 0.4 %. Never measure on the map; routes have maths of their own.
  `View` is the part of the map that is on the screen.
* `relief.hpp`: the ground in tiles of 512 x 512 pixels, lit from the north-west, in
  one of two looks. `Night` is relief alone, lighter the higher it is. `Photos` lays
  the relief over the theatre's aerial photographs, paints water blue and makes
  forests greener, both from the land cover. Zoom levels are powers of two. `Relief` paints tiles on
  a thread of its own, with a `Theatre` of its own, since that class is not
  thread-safe. A new request replaces the last, so what was scrolled past is not
  painted.

Measured on the Nevada theatre, one core, nothing in memory yet: 10 to 14 ms a tile at
night, 19 to 29 ms with photographs; a full screen of 24 tiles 0.3 and 0.7 s.
