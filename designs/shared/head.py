"""Electronics head module used by all variants: body (ESP32 bay), lid
(e-stop guard, carry/tether handle, LED seat) and LED diffuser dome.

ESP32: plugged into female headers on a perfboard that stands off the rear
wall (the perfboard also carries the battery voltage divider and the signal
connectors), so the board's own UNVERIFIED mounting holes are not needed.
USB faces an opening in the -y side wall for flashing; the module antenna is
at the +y end behind a plastic wall, away from the battery and any metal.
E-stop: panel-mount through the lid (top) or the rear wall (variant B, whose
lid carries the battery), inside a guard ring that leaves the mushroom 6 mm
proud for a palm strike.
"""
from __future__ import annotations

from dataclasses import dataclass

import build123d as bd
from build123d import Axis, Plane

from common.cad import (box, cbore_hole, chamfer_safe, cyl, engrave,
                        fillet_safe, insert_hole, rbox)
from designs.shared.hip import SLIDE
from parts.dimensions import ESP32_BOARD, ESTOP, LED

D = lambda d: float(d.value)  # noqa: E731
WALL = 2.4


@dataclass(frozen=True)
class HeadDims:
    x0: float
    x1: float
    yh: float
    z0: float
    z1: float          # top of body = underside of lid
    lid_t: float = 4.0
    estop_top: bool = True
    perf_dz: float = 0.0     # raise the control board (keeps antenna away from a low battery)

    @property
    def lid_z1(self):
        return self.z1 + self.lid_t

    @property
    def corners(self):
        return [(self.x0 + 7, self.yh - 7), (self.x0 + 7, -self.yh + 7),
                (self.x1 - 7, self.yh - 7), (self.x1 - 7, -self.yh + 7)]


# control board: ESP32 plugged into female headers on a 40 x 60 perfboard
# (perfboard + headers are TO BUY; the perfboard also carries the battery
# voltage divider). Perfboard stands off the rear wall on 4 printed bosses.
PERF_Y, PERF_Z, PERF_T = 60.0, 40.0, 1.6     # UNVERIFIED standard prototype board
PERF_HOLE_INSET = 2.5
HEADER_H = 8.5                                 # female header body height


def perf_geom(h: HeadDims):
    x0 = h.x0 + WALL + 6.0                     # back face of perfboard
    yc = -h.yh + WALL + 1.0 + PERF_Y / 2
    zc = h.z0 + 3.0 + 2.5 + PERF_Z / 2 + h.perf_dz
    return x0, yc, zc


def esp32_location(h: HeadDims):
    """ESP32 plugged into the headers, components facing +x, USB at -y."""
    px, yc, zc = perf_geom(h)
    xb = px + PERF_T + HEADER_H
    ye = -h.yh + WALL + 1.5 + D(ESP32_BOARD["pcb_l"]) / 2
    return bd.Location(Plane(origin=(xb, ye, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))


def perfboard(h: HeadDims):
    px, yc, zc = perf_geom(h)
    p = box(px, px + PERF_T, yc - PERF_Y / 2, yc + PERF_Y / 2, zc - PERF_Z / 2, zc + PERF_Z / 2)
    for sy in (-1, 1):
        for sz in (-1, 1):
            p -= cyl(1.2, 5, (px + 0.8, yc + sy * (PERF_Y / 2 - PERF_HOLE_INSET),
                              zc + sz * (PERF_Z / 2 - PERF_HOLE_INSET)), "x")
    # two female header strips under the ESP32 pin rows
    ye = -h.yh + WALL + 1.5 + D(ESP32_BOARD["pcb_l"]) / 2
    w = D(ESP32_BOARD["pcb_w"])
    for sz in (-1, 1):
        zr = zc + sz * (w / 2 - 1.27)
        p += box(px + PERF_T, px + PERF_T + HEADER_H, ye - D(ESP32_BOARD["pcb_l"]) / 2 + 2,
                 ye + D(ESP32_BOARD["pcb_l"]) / 2 - 2, zr - 1.27, zr + 1.27)
    return p


def estop_xy(h: HeadDims):
    return ((h.x0 + h.x1) / 2 + 12.0, 0.0)


def head_body(h: HeadDims, mount_holes, label="", wire_hole=(0.0, 0.0)):
    b = rbox(h.x0, h.x1, -h.yh, h.yh, h.z0, h.z1, 10.0)
    b = fillet_safe(b, b.edges().group_by(Axis.Z)[0], 3.0)
    b -= rbox(h.x0 + WALL, h.x1 - WALL, -h.yh + WALL, h.yh - WALL, h.z0 + 3.0, h.z1 + 1, 8.0)
    for x, y in h.corners:   # short hanging bosses, 45-deg chamfered underside
        boss = cyl(4.6, 8.0, (x, y, h.z1 - 4.0))
        boss += bd.Pos(x, y, h.z1 - 8.0) * bd.Rot(180, 0, 0) * bd.Cone(4.6, 0.5, 4.1, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        b += boss & rbox(h.x0, h.x1, -h.yh, h.yh, h.z0, h.z1, 10.0)
        b -= insert_hole((x, y, h.z1), "-z", 7.0)
    # perfboard standoffs on the rear wall
    px, yc, zc = perf_geom(h)
    for sy in (-1, 1):
        for sz in (-1, 1):
            p = (h.x0 + WALL - 0.5, yc + sy * (PERF_Y / 2 - PERF_HOLE_INSET), zc + sz * (PERF_Z / 2 - PERF_HOLE_INSET))
            b += cyl(3.2, px - p[0], ((p[0] + px) / 2, p[1], p[2]), "x")
            b -= cyl(1.25, 12, (px, p[1], p[2]), "x")       # M2.5 / M3 self-tap pilot
    # USB access opening in the -y wall, at the ESP32 USB receptacle
    loc = esp32_location(h)
    xb = loc.position.X
    b -= rbox(xb - 2.0, xb + 9.0, -h.yh - 1, -h.yh + WALL + 1, zc - 6.0, zc + 6.0, 2.0, axis="y")
    for x, y in mount_holes:
        b -= cbore_hole((x, y, h.z0 + 3.0), "-z", 6.0, 0.01)
    b -= cyl(6.0, 10, (wire_hole[0], wire_hole[1], h.z0 + 1.5))
    for zz in (h.z0 + 14, h.z0 + 24, h.z0 + 34):
        b -= rbox(h.x1 - WALL - 1, h.x1 + 1, -20, 20, zz - 2, zz + 2, 1.9, axis="x")
    if label:
        b = engrave(b, label, (h.x1, 0, h.z0 + 8.0), (1, 0, 0), (0, 1, 0), size=6.5)
    return b


def head_lid(h: HeadDims, battery_rails=False):
    z0, z1 = h.z1, h.lid_z1
    lid = rbox(h.x0, h.x1, -h.yh, h.yh, z0, z1, 10.0)
    lid = fillet_safe(lid, lid.edges().group_by(Axis.Z)[-1], 1.6)
    for x, y in h.corners:
        lid -= cbore_hole((x, y, z1), "-z", 8, 2.0)
    ex, ey = estop_xy(h)
    if h.estop_top:
        lid -= cyl(D(ESTOP["panel_hole_d"]) / 2 + SLIDE, 10, (ex, ey, z0 + 2))
        ring = cyl(D(ESTOP["head_d"]) / 2 + 5.0, 12.0, (ex, ey, z1 + 6.0)) - \
            cyl(D(ESTOP["head_d"]) / 2 + 2.0, 14.0, (ex, ey, z1 + 6.0))
        ring -= box(ex - 30, ex + 30, -4, 4, z1 + 4, z1 + 13)  # finger / drain gaps
        lid += ring
    # carry / safety-tether handle at the rear
    hx = h.x0 + 9.0
    hy = 24.0
    top = z1 + 32.0
    handle = rbox(hx - 6, hx + 6, -hy - 6, hy + 6, z1 - 0.5, top, 6.0, axis="x")
    handle -= rbox(hx - 7, hx + 7, -hy + 6, hy - 6, z1 + 6, top - 7, 4.0, axis="x")
    lid += handle
    # sync LED on top of the handle (highest point: seen by the side AND front
    # camera); LED pushed up from below the bar, wires along a post
    lid += cyl(8.0, 3.0, (hx, 0, top + 1.5))
    lid -= cyl(D(LED["d"]) / 2 + SLIDE, 30, (hx, 0, top))
    lid -= cyl(D(LED["d"]) / 2 + 0.9, 1.2, (hx, 0, top - 7.0 + 0.6))
    lid -= cyl(2.2, 40, (hx, hy, z1 + 15))   # wire channel down the +y post
    if battery_rails:
        lid -= box(hx + 8, h.x1 - 18, -h.yh - 1, h.yh + 1, z1 - 1.0, z1 + 1)  # strap channel
    return lid


def handle_top(h: HeadDims):
    return h.x0 + 9.0, h.lid_z1 + 32.0


def led_location(h: HeadDims):
    """Base of the diffuser dome (top of the LED boss on the handle)."""
    hx, top = handle_top(h)
    return (hx, 0.0, top + 3.0)


def led_base_z(h: HeadDims):
    """z of the LED flange (in the counterbore under the handle bar)."""
    return handle_top(h)[1] - 7.0


def led_dome(h: HeadDims):
    lx, ly, lz = led_location(h)
    d = cyl(7.6, 2.0, (lx, ly, lz + 1.0))
    sph = bd.Pos(lx, ly, lz + 2.0) * bd.Sphere(7.6)
    sph -= bd.Pos(lx, ly, lz + 2.0) * bd.Sphere(6.6)
    sph &= box(lx - 10, lx + 10, ly - 10, ly + 10, lz + 2.0, lz + 12)
    d += sph
    d -= cyl(D(LED["d"]) / 2 + 0.2, 6.0, (lx, ly, lz + 1.0))
    return d
