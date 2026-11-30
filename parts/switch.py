"""C-168 subminiature roller-lever micro switch (owned; all dims UNVERIFIED).

Local frame: body bottom face (terminal side) at z = 0, body length along x
from 0 to body_l, thickness along y centred, lever on the +z face. The
roller top sits at ``free_height`` (unpressed). Mounting holes run along y.
"""
from __future__ import annotations

import math

from build123d import Pos, Rot

from common.cad import box, cyl
from parts.dimensions import C168

D = lambda d: float(d.value)  # noqa: E731


def hole_positions():
    l, p, hz = D(C168["body_l"]), D(C168["hole_pitch"]), D(C168["hole_from_bottom"])
    return [(l / 2 - p / 2, hz), (l / 2 + p / 2, hz)]


def roller_center(pressed=0.0):
    l = D(C168["body_l"])
    r = D(C168["roller_d"]) / 2
    return (l - 2.5, D(C168["free_height"]) - r - pressed)


def c168(pressed=0.0):
    """``pressed``: roller travel from free position (mm), e.g. the closed-shoe state."""
    l, h, t = D(C168["body_l"]), D(C168["body_h"]), D(C168["body_t"])
    body = box(0, l, -t / 2, t / 2, 0, h)
    for x, z in hole_positions():
        body -= cyl(D(C168["hole_d"]) / 2, t + 1, (x, 0, z), "y")
    # lever: thin strip from the pivot to the roller axle
    rx, rz = roller_center(pressed)
    px, pz = 2.0, h
    ln = math.hypot(rx - px, rz - pz)
    ang = math.degrees(math.atan2(rz - pz, rx - px))
    lever = Pos(px, 0, pz) * Rot(0, -ang, 0) * Pos(ln / 2, 0, 0.25) * box(-ln / 2, ln / 2, -1.6, 1.6, -0.25, 0.25)
    body += lever
    body += cyl(D(C168["roller_d"]) / 2, D(C168["roller_w"]), (rx, 0, rz), "y")
    for x in (2.0, l / 2, l - 2.0):  # three terminals
        body += box(x - 0.4, x + 0.4, -1.5, 1.5, -4.0, 0)
    return body
