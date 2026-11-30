"""608ZZ bearing, M8 hip bolt/nut, aluminium leg tube.

Bearing local frame: axis = z, inboard face at z = 0.
Bolt local frame: axis = z, underside of head at z = 0, shank toward +z.
"""
from __future__ import annotations

from common.cad import cyl, hexagon_prism
from parts.dimensions import BEARING_608, M8, TUBE_AL16

D = lambda d: float(d.value)  # noqa: E731


def bearing_608():
    d, Do, B = D(BEARING_608["d"]), D(BEARING_608["D"]), D(BEARING_608["B"])
    b = cyl(Do / 2, B, (0, 0, B / 2)) - cyl(d / 2, B + 1, (0, 0, B / 2))
    # shield groove for looks
    b -= cyl(Do / 2 - 2.0, 0.4, (0, 0, B - 0.1)) - cyl(d / 2 + 2.2, 0.6, (0, 0, B - 0.1))
    return b


def m8_bolt(length=45.0):
    head = hexagon_prism(float(M8["head_af"]) - 0.4, 5.3, (0, 0, -2.65))
    return head + cyl(4.0, length, (0, 0, length / 2))


def m8_nyloc():
    return hexagon_prism(float(M8["head_af"]) - 0.4, float(M8["nyloc_h"]), (0, 0, float(M8["nyloc_h"]) / 2)) \
        - cyl(4.0, 20, (0, 0, 4))


def tube_al(length):
    od, w = D(TUBE_AL16["od"]), D(TUBE_AL16["wall"])
    return cyl(od / 2, length, (0, 0, length / 2)) - cyl(od / 2 - w, length + 1, (0, 0, length / 2))
