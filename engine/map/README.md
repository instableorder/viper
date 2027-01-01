# engine/map

The map of a theatre, without a window or a GPU. `<map>` in `engine/ui` draws it.

* `projection.hpp`: Mercator, north up. It is conformal: small shapes are true, and
  the scale is the same in every direction. It is made on the sphere, which bends
  shapes by at most 0.4 %. Never measure on the map; routes have maths of their own.
  `View` is the part of the map that is on the screen.
* `relief.hpp`: the ground in tiles of 512 x 512 pixels, in the colours of the
  night, lit from the north-west, lighter the higher it is. Zoom levels are powers of two. `Relief` paints tiles on
  a thread of its own, with a `Theatre` of its own, since that class is not
  thread-safe. A new request replaces the last, so what was scrolled past is not
  painted.

Measured on the Nevada theatre, one core: about 1 ms for 256 x 256 pixels whose
heights are in memory, 3.5 ms when they have to be read first.
