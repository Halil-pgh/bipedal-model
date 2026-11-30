"""DS3235 standard-size servo + 25T aluminium disc horn (envelope models).

Servo local frame: origin on the output axis in the plane of the case bottom,
+z along the output shaft, case length along x with the shaft
``shaft_offset_from_end`` from the +x end, width along y.
Horn local frame: origin on the axis at the horn's servo-side face, +z away
from the servo.
"""
from __future__ import annotations

from build123d import Pos

from common.cad import box, cyl
from parts.dimensions import HORN, SERVO

D = lambda d: float(d.value)  # noqa: E731


def servo():
    L, W, H = D(SERVO["case_length"]), D(SERVO["case_width"]), D(SERVO["case_height"])
    off = D(SERVO["shaft_offset_from_end"])
    x1 = off
    x0 = off - L
    xc = (x0 + x1) / 2
    body = box(x0, x1, -W / 2, W / 2, 0, H - 1.0)
    body += cyl(D(SERVO["boss_d"]) / 2, 1.0, (0, 0, H - 0.5))
    body += cyl(D(SERVO["spline_od"]) / 2, D(SERVO["spline_protrusion"]),
                (0, 0, H + D(SERVO["spline_protrusion"]) / 2))
    span = D(SERVO["flange_span"])
    ft, fz = D(SERVO["flange_thickness"]), D(SERVO["flange_top_z"])
    ears = box(xc - span / 2, xc + span / 2, -W / 2, W / 2, fz - ft, fz)
    hs = D(SERVO["hole_span"]) / 2
    hp = D(SERVO["hole_pair_pitch"]) / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            ears -= cyl(D(SERVO["ear_hole_d"]) / 2, ft + 2, (xc + sx * hs, sy * hp, fz - ft / 2))
    body += ears
    # cable grommet at the shaft end, near the bottom (UNVERIFIED position)
    body += box(x1, x1 + 3, -3, 3, 4, 10)
    return body


def horn():
    hub_h = D(HORN["hub_h"])
    t = D(HORN["disc_t"])
    h = cyl(6.0, hub_h - t, (0, 0, (hub_h - t) / 2))
    h += cyl(D(HORN["disc_od"]) / 2, t, (0, 0, hub_h - t / 2))
    r = D(HORN["bolt_circle_d"]) / 2
    for i in range(int(HORN["n_bolts"].value)):
        import math
        a = math.radians(45 + 90 * i)
        h -= cyl(1.25, t + 1, (r * math.cos(a), r * math.sin(a), hub_h - t / 2))
    h -= cyl(1.6, hub_h + 1, (0, 0, hub_h / 2))
    h -= cyl(D(SERVO["spline_od"]) / 2 + 0.05, D(SERVO["spline_protrusion"]) + 0.6,
             (0, 0, (D(SERVO["spline_protrusion"]) + 0.6) / 2 - 0.01))   # splined bore
    return h
