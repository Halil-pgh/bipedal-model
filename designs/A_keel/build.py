"""Variant A - Keel Rocker. build(rocker) -> Assembly (robot frame, neutral pose)."""
from __future__ import annotations

import build123d as bd
from build123d import Axis

from common.cad import (box, cbore_hole, chamfer_safe, clear_hole, cyl, engrave,
                        fillet_safe, insert_hole, rbox)
from common.params import PROFILE_FRAME_PETG, PROFILE_STIFF_PLA, DENSITY_G_CM3
from designs.assembly import COLORS, Assembly, Item
from designs.A_keel import params as P
from designs.shared import foot as F
from designs.shared import head as H
from designs.shared import hip
from designs.shared import layout as Lo
from designs.shared.modules import SIDES, add_feet, add_head, add_hip_module
from parts.dimensions import BATTERY_2S, BUCK_5V, UBEC
from parts.mechanical import tube_al
from parts.power import battery, buck, ubec

D = lambda d: float(d.value)  # noqa: E731
L = Lo.L
PARAMS = P
SOCKET = hip.Socket("tube", P.TUBE_OD, P.TUBE_OD, 0.0, wall=P.SOCKET_WALL)


def default_rocker():
    return F.Rocker(P.R0, P.Y_IN0, P.Y_IN0 + P.FOOT_W, P.R_S, P.FOOT_LEN, **P.ROCKER_EXTRA)


# ---------------------------------------------------------------------------
def keel():
    zt, zb = Lo.HB_Z0, P.KEEL_Z_BOT
    hw, kx = P.KEEL_HALF_W, P.KEEL_X
    fl = rbox(-30, 30, -Lo.UPPER_Y, Lo.UPPER_Y, zt - 6, zt, 6.0)
    body = rbox(-kx, kx, -hw, hw, zb, zt - 5.5, 7.0)
    body = fillet_safe(body, body.edges().group_by(Axis.Z)[0], 5.0)
    k = fl + body
    # gussets flange -> body (front/back)
    for sy in (-1, 1):
        g = bd.extrude(bd.Plane.YZ * bd.Polygon((sy * hw - sy * 0.5, zt - 6), (sy * Lo.UPPER_Y, zt - 6),
                                                 (sy * hw - sy * 0.5, zt - 30), align=None), amount=2.0, both=True)
        for gx in (-20.0, 20.0):
            k += bd.Pos(gx, 0, 0) * g
    iw = D(BATTERY_2S["t"]) / 2 + 0.8
    # open-backed cavity (battery + regulators slide in from the rear)
    k -= box(-kx - 5, kx - 3.0, -iw, iw, zb + 3.0, zt - 9.0)
    # shelves
    zbat1 = zb + 3.0 + D(BATTERY_2S["w"]) + 1.0
    zub1 = zbat1 + 3.0 + D(UBEC["w"]) + 1.0
    zbk1 = zub1 + 3.0 + D(BUCK_5V["w"]) + 1.0
    for z0 in (zbat1, zub1, zbk1):
        k += box(-kx + 6, kx - 2.5, -iw - 0.5, iw + 0.5, z0, z0 + 3.0)
        for sx in (-1, 1):   # zip-tie slots
            k -= box(sx * 24 - 1.4, sx * 24 + 1.4, -iw + 1.5, iw - 1.5, z0 - 1, z0 + 4)
    # side windows (strap slots at battery level, vents, lightening)
    for wx in (-34.0, 0.0, 34.0):
        k -= rbox(wx - 12.5, wx + 12.5, -hw - 1, hw + 1, zb + 9, zb + 31, 5.0, axis="y")
        k -= rbox(wx - 12.5, wx + 12.5, -hw - 1, hw + 1, zbat1 + 7, zub1 - 4, 5.0, axis="y")
        k -= rbox(wx - 12.5, wx + 12.5, -hw - 1, hw + 1, zub1 + 6, zbk1 - 4, 5.0, axis="y")
    k -= rbox(-44, 44, -hw - 1, hw + 1, zbk1 + 8, zt - 20, 7.0, axis="y")
    # screws to hip block and cable channel
    for x, y in Lo.HB_TOP_INSERTS:
        k -= clear_hole((x, y, zt - 7), "+z", 8)
    cx, cy, cr = Lo.CABLE_HOLE
    k -= cyl(cr, 12, (cx, cy, zt - 3))
    return k


def mast():
    z0, z1 = Lo.HB_Z1, P.HEAD["z0"]
    xc = P.MAST_XC
    m = rbox(-30, 30, -Lo.UPPER_Y, Lo.UPPER_Y, z0, z0 + 5.0, 6.0)
    m = chamfer_safe(m, m.edges().group_by(Axis.Z)[-1], 1.0)
    body = rbox(xc - 13, xc + 13, -10, 10, z0, z1 - 16, 5.0)
    top = rbox(xc - 24, xc + 24, -19, 19, z1 - 14, z1, 6.0)
    top = chamfer_safe(top, top.edges().group_by(Axis.Z)[0], 9.5)
    m += body + top
    for gx, gy, ax in ((xc + 13, 0, "x"), (xc - 13, 0, "x"), (xc, 10, "y"), (xc, -10, "y")):
        sgn = 1 if (gx > xc or gy > 0) else -1
        if ax == "x":
            pts = [(gx - sgn * 0.5, z0 + 4), (gx + sgn * 14, z0 + 4), (gx - sgn * 0.5, z0 + 40)]
            g = bd.extrude(bd.Plane.XZ * bd.Polygon(*pts, align=None), amount=1.6, both=True)
        else:
            pts = [(gy - sgn * 0.5, z0 + 4), (gy + sgn * 14, z0 + 4), (gy - sgn * 0.5, z0 + 40)]
            g = bd.Pos(xc, 0, 0) * bd.extrude(bd.Plane.YZ * bd.Polygon(*pts, align=None), amount=1.6, both=True)
        m += g
    # hollow cable duct
    m -= rbox(xc - 10.6, xc + 10.6, -7.6, 7.6, z0 - 1, z1 + 1, 3.0)
    # base openings: IMU window, cable channel, servo cable slots
    m -= rbox(Lo.IMU_X0 - 2, Lo.IMU_X1 + 2, -11, 11, z0 - 1, z0 + 7, 2.0)
    cx, cy, cr = Lo.CABLE_HOLE
    m -= cyl(cr, 14, (cx, cy, z0 + 5))
    m -= box(-4.5, 4.5, -18.5, 18.5, z0 - 1, z0 + 6)
    m -= rbox(-4.5, 4.5, -11, 11, z0 + 5, z0 + 22, 3.0, axis="y")   # side entries into the duct
    for x, y in Lo.HB_TOP_INSERTS:
        m -= cbore_hole((x, y, z0 + 5), "-z", 8, 2.0)
    for sx in (-1, 1):
        for sy in (-1, 1):
            m -= insert_hole((xc + sx * 18, sy * 14, z1), "-z", 7.0)
    # lightening slots in the side walls of the mast
    for zz in range(int(z0 + 50), int(z1 - 40), 40):
        m -= rbox(xc - 6, xc + 6, -11, 11, zz, zz + 22, 5.9, axis="y")
    return m


# ---------------------------------------------------------------------------
def build(rk: F.Rocker | None = None) -> Assembly:
    rk = rk or default_rocker()
    a = Assembly(P.KEY, P.NAME, meta=dict(rocker=rk, socket=SOCKET, params=P))
    add_hip_module(a, SOCKET, "A")
    a.add(Item("keel", keel(), "torso", "printed", PROFILE_FRAME_PETG, color=COLORS["struct"],
               print_rot=(180, 0, 0), explode=(0, 0, -60),
               note="battery + UBEC + 5V buck; open back, Velcro strap through the side windows"))
    a.add(Item("mast", mast(), "torso", "printed", PROFILE_STIFF_PLA, color=COLORS["pla"],
               print_rot=(0, 0, 0), explode=(0, 0, 35), note="hollow cable duct"))
    hd = H.HeadDims(**P.HEAD)
    add_head(a, hd, [(P.MAST_XC + sx * 18, sy * 14) for sx in (-1, 1) for sy in (-1, 1)], P.LABEL,
             wire_hole=(P.MAST_XC, 0.0))
    # power + battery in the keel
    zb = P.KEEL_Z_BOT
    bw, bt = D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    bat = battery().rotate(Axis.X, 90).moved(bd.Location((0, 0, zb + 3.0 + bw / 2)))
    a.add(Item("battery", bat, "torso", "bought", mass_g=D(BATTERY_2S["mass_g"]), color=COLORS["battery"],
               explode=(-140, 0, 0), source="UNVERIFIED"))
    zbat1 = zb + 3.0 + bw + 1.0
    ub = ubec().rotate(Axis.X, 90).moved(bd.Location((0, 0, zbat1 + 3.0 + D(UBEC["w"]) / 2 + 0.3)))
    a.add(Item("ubec", ub, "torso", "bought", mass_g=D(UBEC["mass_g"]), color=COLORS["power"],
               explode=(-120, 0, 0), source="UNVERIFIED"))
    zub1 = zbat1 + 3.0 + D(UBEC["w"]) + 1.0
    bk = buck().rotate(Axis.X, 90).moved(bd.Location((0, 0, zub1 + 3.0 + D(BUCK_5V["w"]) / 2 + 0.3)))
    a.add(Item("buck5v", bk, "torso", "bought", mass_g=D(BUCK_5V["mass_g"]), color=COLORS["power"],
               explode=(-100, 0, 0), source="UNVERIFIED"))
    # legs: aluminium tube between hub socket and foot socket
    t_top = hip.SOCKET_Z0 + SOCKET.depth
    t_bot = F.socket_top_z(rk, SOCKET) - SOCKET.depth
    for t, s in SIDES:
        tb = tube_al(t_top - t_bot).moved(bd.Location((0, s * Lo.LEG_Y, t_bot)))
        mass = tb.volume * DENSITY_G_CM3["AL6063"] * 1e-3
        a.add(Item(f"tube_{t}", tb, f"leg_{t}", "bought", mass_g=mass, color=COLORS["alu"],
                   explode=(0, 0, -20), source="UNVERIFIED",
                   note=f"16x1 Al tube, cut to {t_top - t_bot:.0f} mm, drill 4x M3 cross holes"))
    add_feet(a, rk, SOCKET, "A")
    return a
