"""ESP32-WROOM-32D dev board and MPU6050 (GY-521) breakout envelopes.

ESP32 local frame: PCB bottom face at z = 0, PCB centred, length along x with
the USB connector at -x and the module antenna at +x.
MPU6050 local frame: PCB bottom at z = 0, centred, 21 mm side along x;
silkscreen +X along +x, +Y along +y (orientation to be confirmed, checklist).
"""
from __future__ import annotations

from common.cad import box, cyl
from parts.dimensions import ESP32_BOARD, MPU6050

D = lambda d: float(d.value)  # noqa: E731


def esp32(pins=True):
    """``pins=False`` when plugged into female headers (pins hidden inside them)."""
    l, w, t = D(ESP32_BOARD["pcb_l"]), D(ESP32_BOARD["pcb_w"]), D(ESP32_BOARD["pcb_t"])
    b = box(-l / 2, l / 2, -w / 2, w / 2, 0, t)
    # WROOM module (18 x 25.5 incl. antenna) at +x end
    b += box(l / 2 - 25.5, l / 2, -9, 9, t, t + 3.2)
    # USB receptacle at -x end, overhanging 1 mm
    uw, uh = D(ESP32_BOARD["usb_w"]), D(ESP32_BOARD["usb_h"])
    b += box(-l / 2 - 1.0, -l / 2 + 5.0, -uw / 2, uw / 2, t, t + uh)
    # two header rows below
    pd = D(ESP32_BOARD["pin_depth"])
    for sy in ((-1, 1) if pins else ()):
        b += box(-l / 2 + 2, l / 2 - 2, sy * (w / 2 - 1.27) - 1.27, sy * (w / 2 - 1.27) + 1.27, -pd, 0)
    return b


def mpu6050():
    l, w, t = D(MPU6050["pcb_l"]), D(MPU6050["pcb_w"]), D(MPU6050["pcb_t"])
    b = box(-l / 2, l / 2, -w / 2, w / 2, 0, t)
    b += box(-2, 2, -2, 2, t, t + 0.9)
    b += box(-l / 2 + 1.5, l / 2 - 1.5, -w / 2 + 0.2, -w / 2 + 2.7, t, t + 2.5)  # header
    hp, hi = D(MPU6050["hole_pitch"]), D(MPU6050["hole_inset"])
    for sx in (-1, 1):
        b -= cyl(D(MPU6050["hole_d"]) / 2, t + 2, (sx * hp / 2, w / 2 - hi, t / 2))
    return b


def mpu_hole_positions():
    hp, hi, w = D(MPU6050["hole_pitch"]), D(MPU6050["hole_inset"]), D(MPU6050["pcb_w"])
    return [(-hp / 2, w / 2 - hi), (hp / 2, w / 2 - hi)]
