"""Battery, regulators, e-stop and LED envelopes (candidates; UNVERIFIED).

Each model is centred on its own bounding box unless noted.
E-stop local frame: panel plane at z = 0, mushroom head on +z, body on -z.
LED local frame: base (flange) at z = 0, dome on +z.
"""
from __future__ import annotations

from common.cad import box, cyl, rbox
from parts.dimensions import BATTERY_2S, BUCK_5V, ESTOP, LED, UBEC

D = lambda d: float(d.value)  # noqa: E731


def battery():
    l, w, t = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    b = rbox(-l / 2, l / 2, -w / 2, w / 2, -t / 2, t / 2, 3.0, axis="x")
    b += box(-l / 2 - 8, -l / 2, -6, 6, -t / 2 + 2, t / 2 - 2)  # leads exit
    return b


def ubec():
    l, w, t = D(UBEC["l"]), D(UBEC["w"]), D(UBEC["t"])
    return rbox(-l / 2, l / 2, -w / 2, w / 2, -t / 2, t / 2, 2.0)


def buck():
    l, w, t = D(BUCK_5V["l"]), D(BUCK_5V["w"]), D(BUCK_5V["t"])
    b = box(-l / 2, l / 2, -w / 2, w / 2, -t / 2, -t / 2 + 1.6)
    b += cyl(6.0, t - 1.6, (-l / 4, 0, 0.8))
    b += box(l / 6, l / 2 - 2, -w / 2 + 2, w / 2 - 2, -t / 2 + 1.6, t / 2 - 4)
    return b


def estop():
    hd, hh = D(ESTOP["head_d"]), D(ESTOP["head_h"])
    e = cyl(hd / 2, hh * 0.6, (0, 0, 6 + hh * 0.3))
    e += cyl(14.0, 6.0, (0, 0, 3.0))
    e += cyl(D(ESTOP["panel_hole_d"]) / 2 - 0.2, 8.0, (0, 0, -4.0))
    bw, bd_ = D(ESTOP["body_w"]), D(ESTOP["body_depth"])
    e += box(-bw / 2, bw / 2, -bw / 2, bw / 2, -bd_, -8.0)
    return e


def led():
    d = D(LED["d"])
    e = cyl(d / 2 + 0.6, 1.0, (0, 0, 0.5))
    e += cyl(d / 2, 9.0, (0, 0, 5.5))
    e += cyl(0.3, 20.0, (1.27, 0, -10))
    e += cyl(0.3, 20.0, (-1.27, 0, -10))
    return e
