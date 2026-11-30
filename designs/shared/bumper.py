"""Generic sacrificial crush bumper (front sx=+1 / back sx=-1) bolted to a
flat face at |x| = x_face with M3 screws into heat-set inserts."""
from __future__ import annotations

from build123d import Axis, Plane

from common.cad import box, cbore_hole, cyl, fillet_safe, rbox


def crush_bumper(x_face, sx, yh, z0, z1, depth=16.0, screws=(), skin=2.4):
    x0, x1 = x_face, x_face + depth
    outer = rbox(x0, x1, -yh, yh, z0, z1, 7.0, axis="x")
    outer = fillet_safe(outer, outer.edges().group_by(Axis.X)[-1], min(6.0, depth / 2.6))
    cav = rbox(x0 - 1, x1 - skin, -yh + skin, yh - skin, z0 + skin, z1 - skin, 4.0, axis="x")
    n = max(2, int((2 * yh) // 14))
    for i in range(1, n):
        yr = -yh + i * 2 * yh / n
        cav -= box(x0 - 2, x1, yr - 0.8, yr + 0.8, z0, z1)
    zm = (z0 + z1) / 2
    cav -= box(x0 - 2, x1, -yh, yh, zm - 0.8, zm + 0.8)
    for (yy, zz) in screws:
        cav -= cyl(4.6, depth, ((x0 + x1) / 2, yy, zz), "x")
    b = outer - cav
    for (yy, zz) in screws:
        b -= cbore_hole((x1, yy, zz), "-x", depth + 4, depth - 3.5)
    if sx < 0:
        b = b.mirror(Plane.YZ)
    return b
