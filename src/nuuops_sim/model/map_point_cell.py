"""Size of the square cell that stands in for one map point, in the engine and the expected scan.

robomo.map stores points on a 20 mm grid (Resolution: 20). The design uses a 100 mm engine grid
instead, measured on robomo.map with two lasers:
* 10 mm cells leave gaps between points, beams leak through walls, and a step takes 580 ms.
* 20 mm cells still do not merge at diagonal corners, and a step takes 360 ms.
* 100 mm cells merge into solid walls, and a step takes 55 ms, inside the 100 ms tick.
Walls read up to 40 mm thicker than on the real map. That is inside the 150 mm
localization match tolerance.
"""

MAP_POINT_CELL_MM = 100.0
