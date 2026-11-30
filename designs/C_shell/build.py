"""Variant C - Shell Rocker. build(rocker) -> Assembly."""
from __future__ import annotations

import build123d as bd
from build123d import Axis, Plane

from common.cad import (FIT, box, cbore_hole, chamfer_safe, clear_hole, cyl,
                        fillet_safe, insert_hole, rbox)
from common.params import (PROFILE_FRAME_PETG, PROFILE_IMPACT_PETG,
                           PROFILE_STRUCT_PETG)
from designs.assembly import COLORS, Assembly, Item
from designs.C_shell import params as P
from designs.shared import foot as F
from designs.shared import head as H
from designs.shared import hip
from designs.shared import layout as Lo
from designs.shared.bumper import crush_bumper
from designs.shared.modules import SIDES, add_feet, add_head, add_hip_module
from parts.dimensions import BATTERY_2S, BUCK_5V, UBEC
from parts.power import battery, buck, ubec

D = lambda d: float(d.value)  # noqa: E731
L = Lo.L
PARAMS = P
SOCKET = hip.Socket("rect", P.SHELL_X, P.SHELL_Y, P.SHELL_R, wall=3.8)
REG_Z = (545.0, 600.0)   # UBEC, buck on the capsule front wall (clear of the e-stop body)


def default_rocker():
    yi = Lo.LEG_Y - P.FOOT_W / 2
    return F.Rocker(P.R0, yi, yi + P.FOOT_W, P.R_S, P.FOOT_LEN)


def head_mount_holes():
    return [(sx * 30.0, sy * 20.0) for sx in (-1, 1) for sy in (-1, 1)]


# ---------------------------------------------------------------------------
def battery_bay():
    z0, z1, bx = Lo.HB_Z1, P.BAY["z1"], P.BAY["x"]
    bl, bw, bt = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    b = rbox(-bx, bx, -Lo.UPPER_Y, Lo.UPPER_Y, z0, z1, 8.0)
    b = chamfer_safe(b, b.edges().group_by(Axis.Z)[-1], 1.0)
    iy = bw / 2 + 0.8
    b -= box(-bx - 5, bl / 2 + 1.5, -iy, iy, z0 + 2.5, z0 + 2.5 + bt + 1.0)   # open rear
    # rear gate grooves + gate insert
    gx = -bx + 4.0
    b -= box(gx - 1.6 - FIT, gx + 1.6 + FIT, -iy - 2.0, iy + 2.0, z0 + 2.5, z1 + 1)
    # floor openings
    b -= rbox(Lo.IMU_X0 - 2, Lo.IMU_X1 + 2, -11, 11, z0 - 1, z0 + 3, 2.0)
    b -= cyl(Lo.CABLE_HOLE[2], 6, (Lo.CABLE_HOLE[0], Lo.CABLE_HOLE[1], z0 + 1))
    b -= box(-4.5, 4.5, -18.5, 18.5, z0 - 1, z0 + 3)
    for xx, yy in Lo.HB_TOP_INSERTS:
        b -= cbore_hole((xx, yy, z1), "-z", z1 - z0 + 1, z1 - z0 - 2.5)
    for xx, yy in head_mount_holes():
        b -= insert_hole((xx, yy, z1), "-z", 6.5)
    # cable notch up into the head (rear, beside the gate) + side lightening slots
    b -= cyl(5.5, 10, (-20.0, 0.0, z1 - 2))
    for sy in (-1, 1):
        for xx in (-30.0, 0.0, 30.0):
            b -= rbox(xx - 10, xx + 10, sy * Lo.UPPER_Y - 3, sy * Lo.UPPER_Y + 3, z0 + 6, z1 - 7, 4.0, axis="y")
    return b


def bay_gate():
    z0, z1, bx = Lo.HB_Z1, P.BAY["z1"], P.BAY["x"]
    iy = D(BATTERY_2S["w"]) / 2 + 0.8
    gx = -bx + 4.0
    g = box(gx - 1.6, gx + 1.6, -iy - 1.8, iy + 1.8, z0 + 2.6, z1 + 6.0)
    g -= rbox(gx - 3, gx + 3, -9, 9, z0 + 2.6 - 1, z0 + 20.0, 3.0, axis="x")   # battery lead notch
    return g


def tall_head_extras(body, h):
    """Zip-tie lugs for the regulators (front wall), bumper inserts and the
    battery-lead notch in the rear wall."""
    body -= rbox(h.x0 - 1, h.x0 + 3.5, -8, 8, h.z0 - 1, h.z0 + 9, 3.0, axis="x")
    for zz in REG_Z:
        for yy in (-20.0, 20.0):
            lug = box(h.x1 - 2.4 - 5, h.x1 - 2.4, yy - 4, yy + 4, zz - 3, zz + 3)
            lug -= box(h.x1 - 2.4 - 4, h.x1 - 2.4 - 1.5, yy - 5, yy + 5, zz - 1.6, zz + 1.6)
            body += lug
    for sy in (-1, 1):
        for zz in (560.0, 575.0, 590.0, 605.0):
            body -= rbox(-22, 22, sy * h.yh - 3, sy * h.yh + 3, zz - 2.2, zz + 2.2, 2.1, axis="y")
    for sx in (1, -1):
        xw = h.x1 if sx > 0 else h.x0
        for yy in (-30.0, 30.0):
            body += cyl(4.6, 7.0, (xw - sx * 3.5, yy, 625.0), "x")
            body -= insert_hole((xw, yy, 625.0), "-x" if sx > 0 else "+x", 7.0)
    return body


# ---------------------------------------------------------------------------
def shell_segment(z0, z1, holes):
    sx, sy, r, w = P.SHELL_X, P.SHELL_Y, P.SHELL_R, P.SHELL_WALL
    s = rbox(-sx / 2, sx / 2, -sy / 2, sy / 2, z0, z1, r)
    s -= rbox(-sx / 2 + w, sx / 2 - w, -sy / 2 + w, sy / 2 - w, z0 - 1, z1 + 1, r - w)
    n_d = 2
    for i in range(1, n_d + 1):   # diaphragms with wire hole, away from the ends
        zd = z0 + 40 + i * (z1 - z0 - 80) / (n_d + 1)
        d = rbox(-sx / 2 + 0.5, sx / 2 - 0.5, -sy / 2 + 0.5, sy / 2 - 0.5, zd - 1.0, zd + 1.0, r - 0.5)
        d -= cyl(3.5, 4, (0, 0, zd))
        s += d
    for z in holes:
        s -= clear_hole((-sx / 2 - 1, 0, z), "+x", sx + 2)
    return s


def joiner():
    sx, sy, r, w = P.SHELL_X, P.SHELL_Y, P.SHELL_R, P.SHELL_WALL
    ix, iy, ir = sx - 2 * w - 2 * FIT, sy - 2 * w - 2 * FIT, r - w - FIT
    j = rbox(-ix / 2, ix / 2, -iy / 2, iy / 2, -P.JOINER_LEN / 2, P.JOINER_LEN / 2, ir)
    j -= rbox(-ix / 2 + 2.0, ix / 2 - 2.0, -iy / 2 + 2.0, iy / 2 - 2.0, -P.JOINER_LEN, P.JOINER_LEN, max(ir - 2, 0.5))
    j = chamfer_safe(j, j.edges().group_by(Axis.Z)[0] + j.edges().group_by(Axis.Z)[-1], 0.6)
    for z in joiner_hole_offsets():
        j -= clear_hole((-ix / 2 - 1, 0, z), "+x", ix + 2)
    return j


def joiner_hole_offsets():
    return (-22.0, -10.0, 10.0, 22.0)


# ---------------------------------------------------------------------------
def build(rk: F.Rocker | None = None) -> Assembly:
    rk = rk or default_rocker()
    a = Assembly(P.KEY, P.NAME, meta=dict(rocker=rk, socket=SOCKET, params=P))
    add_hip_module(a, SOCKET, "C")
    a.add(Item("battery_bay", battery_bay(), "torso", "printed", PROFILE_FRAME_PETG, color=COLORS["struct"],
               print_rot=(0, 0, 0), explode=(0, 0, 25), note="battery slides out the rear after lifting the gate"))
    a.add(Item("bay_gate", bay_gate(), "torso", "printed", PROFILE_STRUCT_PETG, color=COLORS["impact"],
               print_rot=(0, 90, 0), explode=(-60, 0, 0), note="drop-in gate, notch for battery leads"))
    hd = H.HeadDims(**P.HEAD)
    add_head(a, hd, head_mount_holes(), P.LABEL, wire_hole=(-20.0, 0.0))
    hi = a.get("head")
    hi.shape = tall_head_extras(hi.shape, hd)
    hi.note = "tall electronics capsule: control board raised 62 mm above the battery, regulators on front wall"
    bl, bw, bt = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    bat = battery().moved(bd.Location((1.5, 0, Lo.HB_Z1 + 2.5 + bt / 2 + 0.3)))
    a.add(Item("battery", bat, "torso", "bought", mass_g=D(BATTERY_2S["mass_g"]), color=COLORS["battery"],
               explode=(-150, 0, 0), source="UNVERIFIED"))
    ub = ubec().rotate(Axis.Y, 90).moved(bd.Location((hd.x1 - 2.4 - 6.0 - D(UBEC["t"]) / 2, 0, REG_Z[0])))
    a.add(Item("ubec", ub, "torso", "bought", mass_g=D(UBEC["mass_g"]), color=COLORS["power"],
               explode=(60, 0, 0), source="UNVERIFIED"))
    bk = buck().rotate(Axis.Y, 90).moved(bd.Location((hd.x1 - 2.4 - 6.0 - D(BUCK_5V["t"]) / 2, 0, REG_Z[1])))
    a.add(Item("buck5v", bk, "torso", "bought", mass_g=D(BUCK_5V["mass_g"]), color=COLORS["power"],
               explode=(60, 0, 0), source="UNVERIFIED"))
    for sx, t in ((1, "F"), (-1, "B")):
        xf = hd.x1 if sx > 0 else -hd.x0
        a.add(Item(f"head_bumper_{t}", crush_bumper(xf, sx, 40.0, 600.0, 650.0, 14.0,
                                                    [(30.0, 625.0), (-30.0, 625.0)]),
                   "torso", "printed", PROFILE_IMPACT_PETG, color=COLORS["impact"],
                   print_rot=(0, -90 * sx, 0), explode=(sx * 50, 0, 0), stl_name="head_bumper",
                   note="sacrificial crush zone"))
    top = hip.SOCKET_Z0 + SOCKET.depth
    bot = F.socket_top_z(rk, SOCKET) - SOCKET.depth
    mid = (top + bot) / 2
    zb1 = F.socket_top_z(rk, SOCKET)
    j_holes = [mid + o for o in joiner_hole_offsets()]
    up = shell_segment(mid, top, [h for h in j_holes if h > mid] + [L - 40.0, L - 56.0])
    lo = shell_segment(bot, mid, [h for h in j_holes if h < mid] + [zb1 - 10.0, zb1 - 26.0])
    jn = joiner().moved(bd.Location((0, 0, mid)))
    for t, s in SIDES:
        g = f"leg_{t}"
        off = bd.Location((0, s * Lo.LEG_Y, 0))
        a.add(Item(f"shell_upper_{t}", up.moved(off), g, "printed", PROFILE_IMPACT_PETG, color=COLORS["struct"],
                   print_rot=(90, 0, 0), explode=(0, 0, -10), stl_name="shell_upper",
                   note="closed section, wires inside; print flat (30 mm bridge)"))
        a.add(Item(f"shell_lower_{t}", lo.moved(off), g, "printed", PROFILE_IMPACT_PETG, color=COLORS["struct"],
                   print_rot=(90, 0, 0), explode=(0, 0, -30), stl_name="shell_lower"))
        a.add(Item(f"joiner_{t}", jn.moved(off), g, "printed", PROFILE_STRUCT_PETG, color=COLORS["impact"],
                   print_rot=(0, 0, 0), explode=(0, s * 30, -20), stl_name="joiner", check=True))
    add_feet(a, rk, SOCKET, "C")
    return a
