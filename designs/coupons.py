"""Fit-test coupons for every UNVERIFIED mating feature (task brief 3.3).

Each coupon is small and quick to print; the engraved number tells us which
variant fitted. All sizes derive from parts/dimensions.py + FIT_CLEARANCE.
"""
from __future__ import annotations

import math

import build123d as bd
from build123d import Axis, Plane

from common.cad import (FIT, box, cbore_hole, clear_hole, cyl, engrave,
                        hexagon_prism, insert_hole, rbox)
from designs.shared import foot as F
from designs.shared import head as H
from designs.shared import hip
from designs.shared import layout as Lo
from parts.dimensions import (BEARING_608, C168, ESTOP, HORN, INSERT_M3, LED,
                              M8, MPU6050, SERVO, TUBE_AL16)

D = lambda d: float(d.value)  # noqa: E731


def _label(p, text, x, y, z, size=4.0):
    return engrave(p, text, (x, y, z), (0, 0, 1), (1, 0, 0), size=size, depth=0.5)


def bearing_seat():
    """608 seat at k = 0 / 0.25 / 0.5 x FIT per side + M8 head hex pocket."""
    p = rbox(0, 92, 0, 32, 0, 9, 4)
    for i, k in enumerate((0.0, 0.25, 0.5)):
        d = D(BEARING_608["D"]) + 2 * k * FIT
        p -= cyl(d / 2, 20, (16 + 26 * i, 14, 4.5))
    for i, k in enumerate((0.0, 0.25, 0.5)):
        p = _label(p, f"{D(BEARING_608['D']) + 2 * k * FIT:.2f}", 16 + 26 * i, 28.5, 9)
    return p


def m8_hex():
    p = rbox(0, 26, 0, 26, 0, 8, 4)
    p -= hexagon_prism(float(M8["head_af"]), 12, (13, 13, 8), "z")
    p -= cyl(4.2, 20, (13, 13, 4))
    return p


def insert_holes():
    p = rbox(0, 64, 0, 16, 0, 10, 3)
    for i, d in enumerate((3.8, 3.9, 4.0, 4.1, 4.2, 4.3)):
        p -= cyl(d / 2, 9.0, (6 + 10.4 * i, 7, 10 - 4.5 + 0.01))
        p = engrave(p, f"{d:.1f}", (6 + 10.4 * i, 1.0, 5), (0, -1, 0), (1, 0, 0), size=2.6, depth=0.4)
    return p


def servo_pocket():
    """Ear face + body pocket slice of the hip block (servo drops in)."""
    cw, cl = Lo.CASE_W, Lo.CASE_LEN
    span = D(SERVO["flange_span"])
    c = hip.SLIDE + 0.1
    p = rbox(-span / 2 - 6, span / 2 + 6, -cw / 2 - 8, cw / 2 + 8, 0, 10, 4)
    zc = Lo.CASE_ZC - Lo.L
    # body pocket through, centred on the case
    p -= box(-cl / 2 - c, cl / 2 + c, -cw / 2 - c, cw / 2 + c, -1, 11)
    for xh in (D(SERVO["hole_span"]) / 2, -D(SERVO["hole_span"]) / 2):
        for yh in Lo.EAR_HOLE_X:
            p -= insert_hole((xh, yh, 10), "-z", 7.0)
    p = _label(p, "DS3235", 0, cw / 2 + 4.5, 10, 3.5)
    return p


def horn_adapter():
    a = hip.horn_adapter()
    return a.rotate(Axis.X, -90)


def tube_socket():
    p = None
    for i, k in enumerate((-0.5, 0.0, 0.5, 1.0)):
        d = D(TUBE_AL16["od"]) + 2 * hip.SLIDE + 2 * k * FIT
        r = cyl(d / 2 + 3.0, 14, (i * 28, 0, 7)) - cyl(d / 2, 16, (i * 28, 0, 7))
        r -= clear_hole((i * 28 - 15, 0, 7), "+x", 30)
        p = r if p is None else p + r
    for i, k in enumerate((-0.5, 0.0, 0.5, 1.0)):
        d = D(TUBE_AL16["od"]) + 2 * hip.SLIDE + 2 * k * FIT
        p += box(i * 28 - 7, i * 28 + 7, -16, -10.5, 0, 2.0)
        p = engrave(p, f"{d:.2f}", (i * 28, -13.2, 2.0), (0, 0, 1), (1, 0, 0), size=3.0, depth=0.4)
    return p


def rect_socket_pair(sk: hip.Socket, stub_wall=None, label=""):
    """Short socket ring + short stub of the mating printed leg section."""
    ring = rbox(-sk.ox / 2, sk.ox / 2, -sk.oy / 2, sk.oy / 2, 0, 16, 4) - \
        hip.socket_bore(sk, (0, 0), 0, 16)
    ring -= clear_hole((-sk.ox / 2 - 1, 0, 8), "+x", sk.ox + 2)
    stub = rbox(-sk.bx / 2, sk.bx / 2, -sk.by / 2, sk.by / 2, 0, 24, sk.corner_r)
    if stub_wall:
        stub -= rbox(-sk.bx / 2 + stub_wall, sk.bx / 2 - stub_wall, -sk.by / 2 + stub_wall,
                     sk.by / 2 - stub_wall, -1, 25, max(sk.corner_r - stub_wall, 0.5))
    stub -= clear_hole((-sk.bx / 2 - 1, 0, 8), "+x", sk.bx + 2)
    return ring + stub.moved(bd.Location((sk.ox + 10, 0, 0)))


def switch_mount(rk: F.Rocker, sk: hip.Socket):
    """Switch housing + set-screw stop region of the foot frame, plus a
    strike plate at the closed-shoe height, to tune pretravel/overtravel."""
    fr = F.frame(rk, sk)
    x0, xr, ysw = F._switch_xy(rk)
    zt = rk.z_top
    cut = box(x0 - 12, F.STOP_X + 10, ysw - 12, ysw + 12, zt, zt + 30)
    c = fr & cut
    plate = box(x0 - 12, F.STOP_X + 10, ysw - 12, ysw + 12, zt - 3.0, zt)   # = shoe top (closed)
    return (c + plate).moved(bd.Location((0, 0, -(zt - 3.0))))


def perfboard_standoffs():
    h = H.HeadDims(-40, 34, 40, 0, 30)
    p = rbox(0, H.PERF_Y + 10, 0, H.PERF_Z + 10, 0, 3, 4)
    for sy in (-1, 1):
        for sz in (-1, 1):
            x = 5 + H.PERF_Y / 2 + sy * (H.PERF_Y / 2 - H.PERF_HOLE_INSET)
            y = 5 + H.PERF_Z / 2 + sz * (H.PERF_Z / 2 - H.PERF_HOLE_INSET)
            p += cyl(3.2, 6, (x, y, 6))
            p -= cyl(1.25, 12, (x, y, 6))
    return p


def imu_pocket():
    pl, pw = D(MPU6050["pcb_l"]) + 2 * hip.SLIDE, D(MPU6050["pcb_w"]) + 2 * hip.SLIDE
    p = rbox(-pl / 2 - 6, pl / 2 + 6, -pw / 2 - 6, pw / 2 + 6, 0, 8, 3)
    p -= box(-pl / 2, pl / 2, -pw / 2, pw / 2, 8 - 2.2, 9)
    p -= box(-pl / 2 + 2, pl / 2 - 2, -pw / 2 + 1, pw / 2 - 1, 8 - 6, 8)
    from parts.boards import mpu_hole_positions
    for hx, hy in mpu_hole_positions():
        p -= cyl(1.25, 10, (hx, hy, 4))
    return p


def panel_holes():
    p = rbox(0, 70, 0, 36, 0, 4, 4)
    p -= cyl(D(ESTOP["panel_hole_d"]) / 2 + hip.SLIDE, 10, (20, 18, 2))
    p -= cyl(D(LED["d"]) / 2 + hip.SLIDE, 10, (52, 18, 2))
    return p


def hinge_pair():
    """Mini foot hinge: frame cheeks + shoe tab with the M3 pin."""
    base = rbox(-20, 20, -10, 10, 0, 6, 3)
    base -= box(-6, 6, -11, 11, -1, 7)
    base -= clear_hole((-21, 0, 3.5), "+x", 42)
    tab = rbox(-5, 5, -10, 10, 0, 9, 3, axis="x")
    tab -= cyl(1.8, 12, (0, 0, 4.5), "x")
    return base + tab.moved(bd.Location((0, 30, 0)))


def all_coupons(rockers: dict, sockets: dict):
    c = {
        "bearing_608_seats": bearing_seat(),
        "m8_head_hex": m8_hex(),
        "insert_m3_holes": insert_holes(),
        "servo_pocket_ears": servo_pocket(),
        "horn_adapter": horn_adapter(),
        "tube16_socket_A": tube_socket(),
        "truss_socket_B": rect_socket_pair(sockets["B"]),
        "shell_socket_C": rect_socket_pair(sockets["C"], stub_wall=2.2),
        "switch_mount": switch_mount(rockers["A"], sockets["A"]),
        "perfboard_standoffs": perfboard_standoffs(),
        "imu_pocket": imu_pocket(),
        "estop_led_panel": panel_holes(),
        "foot_hinge": hinge_pair(),
    }
    return c


COUPON_NOTES = {
    "bearing_608_seats": "Press a 608ZZ into each bore; report the label of the bore that holds it snugly by hand (bearing must still slide axially).",
    "m8_head_hex": "M8 hex bolt head must drop in and not rotate.",
    "insert_m3_holes": "Install M3 heat-set inserts; report the smallest hole that gives a flush, straight insert with good pull-out.",
    "servo_pocket_ears": "Servo body must slide through the pocket; ear holes must line up with the 4 inserts. Report any offset.",
    "horn_adapter": "Bolt to the metal horn with 4 countersunk M3; report fit of the Ø25 recess and the bolt pattern.",
    "tube16_socket_A": "Slide the Al tube into each ring; report the label with a snug sliding fit (no wobble).",
    "truss_socket_B": "Printed truss stub into the socket ring: snug sliding fit; cross-bolt hole aligned.",
    "shell_socket_C": "Printed shell stub into the socket ring: snug sliding fit; cross-bolt hole aligned.",
    "switch_mount": "Mount the C-168 with 2x M2 in the slotted holes; the base plate is the shoe top in the CLOSED state. Adjust until the switch clicks with the roller on the plate and has ~0.5 mm overtravel left; report the slot position used, free height, pretravel.",
    "perfboard_standoffs": "Perfboard holes must land on the 4 standoffs (pilot Ø2.5 for M2.5/M3 self-tapping).",
    "imu_pocket": "MPU6050 PCB must drop into the pocket edge-located; holes must align (or report hole positions).",
    "estop_led_panel": "E-stop body and LED must fit their holes; report anti-rotation tab size if any.",
    "foot_hinge": "M3 x 25 screw through cheeks and tab: tab must rotate freely without play.",
}
