"""Variant B - Tower Glider. build(rocker) -> Assembly."""
from __future__ import annotations

import math

import build123d as bd
from build123d import Axis, Plane

from common.cad import (FIT, box, cbore_hole, chamfer_safe, clear_hole, cyl,
                        engrave, fillet_safe, insert_hole, rbox)
from common.params import (PROFILE_FRAME_PETG, PROFILE_IMPACT_PETG,
                           PROFILE_STIFF_PLA, PROFILE_STRUCT_PETG)
from designs.assembly import COLORS, Assembly, Item
from designs.B_glider import params as P
from designs.shared import foot as F
from designs.shared import head as H
from designs.shared import hip
from designs.shared import layout as Lo
from designs.shared.bumper import crush_bumper
from designs.shared.modules import SIDES, _side, add_feet, add_head, add_hip_module
from parts.dimensions import BATTERY_2S, BUCK_5V, ESTOP, UBEC
from parts.power import battery, buck, estop, ubec

D = lambda d: float(d.value)  # noqa: E731
L = Lo.L
PARAMS = P
SOCKET = hip.Socket("rect", P.TRUSS_X, P.TRUSS_Y, 2.0, wall=3.8)


def default_rocker():
    yi = Lo.LEG_Y - P.FOOT_W / 2
    return F.Rocker(P.R0, yi, yi + P.FOOT_W, P.R_S, P.FOOT_LEN)


# ---------------------------------------------------------------------------
def tower():
    x, y, z1 = P.TOWER["x"], P.TOWER["y"], P.TOWER["z1"]
    z0 = Lo.HB_Z1
    zf0, zf1 = Lo.TOP_ARM_Z1 + 2.0, Lo.TOP_ARM_Z1 + 2.0 + (y - Lo.UPPER_Y)
    base = rbox(-30, 30, -Lo.UPPER_Y, Lo.UPPER_Y, z0, zf0, 6.0)
    flare = bd.loft([Plane.XY.offset(zf0) * bd.RectangleRounded(60, 2 * Lo.UPPER_Y, 6),
                     Plane.XY.offset(zf1) * bd.RectangleRounded(2 * x, 2 * y, 10)])
    body = rbox(-x, x, -y, y, zf1, z1, 10.0)
    t = base + flare + body
    # hollow
    t -= rbox(-30 + 2.4, 30 - 2.4, -Lo.UPPER_Y + 2.4, Lo.UPPER_Y - 2.4, z0 + 4, zf0 + 0.1, 4.0)
    t -= bd.loft([Plane.XY.offset(zf0) * bd.RectangleRounded(60 - 4.8, 2 * Lo.UPPER_Y - 4.8, 4),
                  Plane.XY.offset(zf1) * bd.RectangleRounded(2 * x - 4.8, 2 * y - 4.8, 8)])
    t -= rbox(-x + 2.4, x - 2.4, -y + 2.4, y - 2.4, zf1 - 0.1, z1 + 1, 8.0)
    # floor openings: IMU, cable channel, servo cables
    t -= rbox(Lo.IMU_X0 - 2, Lo.IMU_X1 + 2, -11, 11, z0 - 1, z0 + 5, 2.0)
    t -= cyl(Lo.CABLE_HOLE[2], 10, (Lo.CABLE_HOLE[0], Lo.CABLE_HOLE[1], z0 + 2))
    t -= box(-4.5, 4.5, -18.5, 18.5, z0 - 1, z0 + 5)
    for xx, yy in Lo.HB_TOP_INSERTS:
        t -= cbore_hole((xx, yy, z0 + 4), "-z", 6, 0.01)
    # side windows (lightening + access), arched tops for printing
    for wx in (-18.0, 18.0):
        for sy in (-1, 1):
            t -= rbox(wx - 12, wx + 12, sy * y - 3, sy * y + 3, zf1 + 12, z1 - 22, 11.9, axis="y")
    # front: regulator zip-tie bridges; rear: e-stop panel hole
    t -= cyl(D(ESTOP["panel_hole_d"]) / 2 + 0.2, 10, (-x, 0, P.ESTOP_Z), "x")
    t += (cyl(D(ESTOP["head_d"]) / 2 + 5.0, 12, (-x - 6, 0, P.ESTOP_Z), "x")
          - cyl(D(ESTOP["head_d"]) / 2 + 2.0, 14, (-x - 6, 0, P.ESTOP_Z), "x")
          - box(-x - 14, -x + 1, -4, 4, P.ESTOP_Z - 30, P.ESTOP_Z + 30))
    # top rim: inserts for head; bumper inserts front/back
    for xx, yy in head_mount_holes():
        t += cyl(4.6, 10, (xx, yy, z1 - 5))
        t -= insert_hole((xx, yy, z1), "-z", 7.0)
    for sx in (1, -1):
        for yy in (-30.0, 30.0):
            t += cyl(4.6, 7.0, (sx * (x - 3.5), yy, P.BUMPER_INSERT_Z), "x")
            t -= insert_hole((sx * x, yy, P.BUMPER_INSERT_Z), "-x" if sx > 0 else "+x", 7.0)
    # zip-tie bridges on the front inner wall (UBEC / buck)
    for zz in P.REG_Z:
        for yy in (-20.0, 20.0):
            lug = box(x - 2.4 - 5, x - 2.4, yy - 4, yy + 4, zz - 3, zz + 3)
            lug -= box(x - 2.4 - 4, x - 2.4 - 1.5, yy - 5, yy + 5, zz - 1.6, zz + 1.6)
            t += lug
    return t


def head_mount_holes():
    return [(sx * 30.0, sy * 44.0) for sx in (-1, 1) for sy in (-1, 1)]


def battery_tray(h):
    """Rails + strap loops on top of the lid; battery lies across (along y)."""
    z = h.lid_z1
    bw, bl = D(BATTERY_2S["w"]), D(BATTERY_2S["l"])
    tr = rbox(-bw / 2 - 5, bw / 2 + 5, -bl / 2 - 4, bl / 2 + 4, z, z + 3.0, 4.0)
    tr -= rbox(-bw / 2 - FIT, bw / 2 + FIT, -bl / 2 - FIT, bl / 2 + FIT, z + 1.5, z + 4, 2.0)
    for sx in (-1, 1):   # side fences
        tr += box(sx * (bw / 2 + FIT) + (0 if sx > 0 else -3.0), sx * (bw / 2 + FIT) + (3.0 if sx > 0 else 0),
                  -bl / 2 + 10, bl / 2 - 10, z, z + 9.0)
    for sy in (-1, 1):   # strap slots at the ends
        tr -= box(-12, 12, sy * (bl / 2 + 0.5) - 1.5, sy * (bl / 2 + 0.5) + 1.5, z - 1, z + 4)
    return tr


# ---------------------------------------------------------------------------
def truss_segment(z0, z1, holes_bottom, holes_top):
    """Planar Warren truss (x-z plane), 16 mm deep in y, solid end blocks."""
    tx, ty = P.TRUSS_X, P.TRUSS_Y
    seg = rbox(-tx / 2, tx / 2, -ty / 2, ty / 2, z0, z1, 2.0)
    zw0, zw1 = z0 + P.END_BLOCK, z1 - P.END_BLOCK
    n = max(1, round((zw1 - zw0) / P.PANEL))
    p = (zw1 - zw0) / n
    xi = tx / 2 - P.CHORD
    wins = None
    for i in range(n):
        za, zb = zw0 + i * p, zw0 + (i + 1) * p
        if i % 2 == 0:
            tris = [((-xi, za), (xi, za), (xi, zb)), ((-xi, za), (xi, zb), (-xi, zb))]
        else:
            tris = [((-xi, za), (xi, za), (-xi, zb)), ((xi, za), (xi, zb), (-xi, zb))]
        for t in tris:
            f = Plane.XZ * bd.Polygon(*t, align=None)
            f = bd.offset(f, -P.DIAG / 2, kind=bd.Kind.INTERSECTION)
            f = bd.offset(bd.offset(f, -1.2, kind=bd.Kind.ARC), 1.2, kind=bd.Kind.ARC)
            w = bd.extrude(f, amount=ty, both=True)
            wins = w if wins is None else wins + w
    if wins is not None:
        seg -= wins
    for z in list(holes_bottom) + list(holes_top):
        seg -= clear_hole((-tx / 2 - 1, 0, z), "+x", tx + 2)
    return seg


def splice():
    tx, ty = P.TRUSS_X, P.TRUSS_Y
    w = 3.6
    s = rbox(-tx / 2 - w, tx / 2 + w, -ty / 2 - w, ty / 2 + w, -P.SPLICE_LEN / 2, P.SPLICE_LEN / 2, 4.0)
    s = chamfer_safe(s, s.edges().group_by(Axis.Z)[0] + s.edges().group_by(Axis.Z)[-1], 1.0)
    s -= rbox(-tx / 2 - FIT, tx / 2 + FIT, -ty / 2 - FIT, ty / 2 + FIT, -P.SPLICE_LEN, P.SPLICE_LEN, 2.0 + FIT)
    for z in splice_hole_offsets():
        s -= clear_hole((-tx / 2 - w - 1, 0, z), "+x", tx + 2 * w + 2)
    return s


def splice_hole_offsets():
    return (-26.0, -12.0, 12.0, 26.0)


# ---------------------------------------------------------------------------
def build(rk: F.Rocker | None = None) -> Assembly:
    rk = rk or default_rocker()
    a = Assembly(P.KEY, P.NAME, meta=dict(rocker=rk, socket=SOCKET, params=P))
    add_hip_module(a, SOCKET, "B")
    a.add(Item("tower", tower(), "torso", "printed", PROFILE_STIFF_PLA, color=COLORS["pla"],
               print_rot=(0, 0, 0), explode=(0, 0, 40),
               note="regulators on front wall (zip ties), e-stop on rear wall in guard ring"))
    hd = H.HeadDims(**P.HEAD, estop_top=False)
    add_head(a, hd, head_mount_holes(), P.LABEL, wire_hole=(0.0, 0.0), lid_battery=True)
    a.add(Item("battery_tray", battery_tray(hd), "torso", "printed", PROFILE_STRUCT_PETG,
               color=COLORS["struct"], print_rot=(0, 0, 0), explode=(0, 0, 170),
               note="glued/screwed to lid; Velcro strap through end slots"))
    bat = battery().rotate(Axis.Z, 90).moved(bd.Location((0, 0, hd.lid_z1 + 1.5 + D(BATTERY_2S["t"]) / 2)))
    a.add(Item("battery", bat, "torso", "bought", mass_g=D(BATTERY_2S["mass_g"]), color=COLORS["battery"],
               explode=(0, 0, 200), source="UNVERIFIED"))
    x = P.TOWER["x"]
    ub = ubec().rotate(Axis.Y, 90).moved(bd.Location((x - 2.4 - 6.0 - D(UBEC["t"]) / 2 + 0.0, 0, P.REG_Z[0])))
    a.add(Item("ubec", ub, "torso", "bought", mass_g=D(UBEC["mass_g"]), color=COLORS["power"],
               explode=(60, 0, 0), source="UNVERIFIED"))
    bk = buck().rotate(Axis.Y, 90).moved(bd.Location((x - 2.4 - 6.0 - D(BUCK_5V["t"]) / 2, 0, P.REG_Z[1])))
    a.add(Item("buck5v", bk, "torso", "bought", mass_g=D(BUCK_5V["mass_g"]), color=COLORS["power"],
               explode=(60, 0, 0), source="UNVERIFIED"))
    es = estop().rotate(Axis.Y, -90).moved(bd.Location((-x, 0, P.ESTOP_Z)))
    a.add(Item("estop", es, "torso", "bought", mass_g=D(ESTOP["mass_g"]), color=COLORS["red"],
               explode=(-60, 0, 0), source="UNVERIFIED"))
    for sx, t in ((1, "F"), (-1, "B")):
        a.add(Item(f"tower_bumper_{t}", crush_bumper(x, sx, 44.0, *P.BUMPER_Z, 16.0,
                                                     [(30.0, P.BUMPER_INSERT_Z), (-30.0, P.BUMPER_INSERT_Z)]),
                   "torso", "printed", PROFILE_IMPACT_PETG, color=COLORS["impact"],
                   print_rot=(0, -90 * sx, 0), explode=(sx * 50, 0, 0), stl_name="tower_bumper",
                   note="sacrificial crush zone"))
    # legs: two truss segments + splice
    top = hip.SOCKET_Z0 + SOCKET.depth
    bot = F.socket_top_z(rk, SOCKET) - SOCKET.depth
    mid = (top + bot) / 2
    hub_holes = (L - 40.0, L - 56.0)
    zb1 = F.socket_top_z(rk, SOCKET)
    foot_holes = (zb1 - 10.0, zb1 - 26.0)
    sp_holes = [mid + o for o in splice_hole_offsets()]
    up = truss_segment(mid, top, [h for h in sp_holes if h > mid], hub_holes)
    lo = truss_segment(bot, mid, foot_holes, [h for h in sp_holes if h < mid])
    sp = splice().moved(bd.Location((0, 0, mid)))
    for t, s in SIDES:
        g = f"leg_{t}"
        off = bd.Location((0, s * Lo.LEG_Y, 0))
        a.add(Item(f"truss_upper_{t}", up.moved(off), g, "printed", PROFILE_STIFF_PLA, color=COLORS["pla"],
                   print_rot=(90, 0, 0), explode=(0, 0, -10), stl_name="truss_upper",
                   note="print flat; PLA for stiffness"))
        a.add(Item(f"truss_lower_{t}", lo.moved(off), g, "printed", PROFILE_STIFF_PLA, color=COLORS["pla"],
                   print_rot=(90, 0, 0), explode=(0, 0, -30), stl_name="truss_lower"))
        a.add(Item(f"splice_{t}", sp.moved(off), g, "printed", PROFILE_STRUCT_PETG, color=COLORS["struct"],
                   print_rot=(0, 0, 0), explode=(0, s * 25, -20), stl_name="splice",
                   note="4x M3 cross bolts + nyloc"))
    add_feet(a, rk, SOCKET, "B")
    a.meta["sole_note"] = "PTFE adhesive tape (0.2 mm) on the whole sole (TO BUY)"
    return a
