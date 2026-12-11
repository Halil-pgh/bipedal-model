"""Rocker foot: frame (leg socket, switch housing, stops) + hinged rocker shoe.

Contact sensing (task brief 4.5): the shoe hangs from the frame on a hinge
along its OUTER edge (axis along x). Any ground load on the sole makes a moment
about that hinge and rotates the shoe up until it hits an adjustable M3
set-screw hard stop near the INNER edge. The C-168 roller rests on the shoe
next to that stop, so the switch closes for every contact point at least
(y_hinge - y_contact) away from the hinge. The rocker contact patch runs from
the inner edge (double support) to about the foot centre (full roll), so the
lever arm is always >= ~25 mm. The switch never carries the robot's weight;
the set screw and hinge do. A compression spring around the M3 travel-limit
screw opens the shoe when the foot is unloaded.

Rocker surface: frontal profile = arc of the single circle (radius R, centre
on the robot mid-plane), sagittal = surface of revolution about a lateral
axis at height r_s. Neutral pose: inner sole edge at z = 0 under x = 0.

Built for the LEFT foot (y > 0) in the robot frame; mirror for the right.
"""
from __future__ import annotations

import math

import build123d as bd
from build123d import Axis, Plane, Pos

from common.cad import (FIT, box, cbore_hole, chamfer_safe, clear_hole, cyl,
                        engrave, fillet_safe, insert_hole, rbox)
from designs.shared import layout as Lo
from designs.shared.hip import SLIDE, Socket, socket_bore
from designs.shared.rocker import Rocker  # noqa: F401  (re-exported)
from parts.dimensions import C168

D = lambda d: float(d.value)  # noqa: E731


def _below(rk: Rocker, offset=0.0):
    """Solid occupying everything below the rocker surface (+offset)."""
    y0, y1 = rk.y_in - 4, rk.y_out + 4
    ym = (y0 + y1) / 2
    with bd.BuildPart() as p:
        with bd.BuildSketch(Plane.YZ):
            with bd.BuildLine():
                a = bd.ThreePointArc((y0, rk.z_f(y0) + offset), (ym, rk.z_f(ym) + offset),
                                     (y1, rk.z_f(y1) + offset))
                bd.Polyline(a @ 1, (y1, -45.0), (y0, -45.0), a @ 0)
            bd.make_face()
        tmax = math.degrees(math.asin(min(0.95, (rk.length / 2 + 12) / (rk.r_s - 20))))
        bd.revolve(axis=Axis((0, 0, rk.r_s), (0, 1, 0)), revolution_arc=2 * tmax)
    s = p.part.rotate(Axis((0, 0, rk.r_s), (0, 1, 0)), -tmax)
    return s


def _switch_xy(rk):
    """Switch body start x, roller x, and y of the switch line."""
    x0 = -46.0          # behind the widest leg socket (C: 41.6 mm) and its gusset
    from parts.switch import roller_center
    rx, _ = roller_center()
    return x0, x0 + rx, rk.y_sw


TREAD_SKIN = 0.5      # mm, silicone skin over the tread lattice (part of the tread thickness)
STOP_X = 26.0
RIB_H = 7.0
TRAVEL_X = 4.0


def tread_t(rk: Rocker) -> float:
    """Tread thickness (mm) under the shoe; 0 = the shoe itself is the sole."""
    return float(getattr(rk, "tread", 0.0))


def _band(rk: Rocker):
    """Prism over the tread band: from the inner sole edge outwards by rk.tread_w (0 = the
    whole width). The contact patch stays in this band: it runs from the inner edge (double
    support) to about the foot centre (full roll), plus half a patch width."""
    w = float(getattr(rk, "tread_w", 0.0)) or (rk.y_out - rk.y_in + 10)
    L2 = rk.length / 2
    return box(-L2 - 5, L2 + 5, rk.y_in - 5, rk.y_in + w, -50.0, rk.z_top + 20)


def _sole_below(rk: Rocker, offset=0.0):
    """Like _below, but raised by the tread thickness over the tread band."""
    t = tread_t(rk)
    if t <= 0:
        return _below(rk, offset)
    return _below(rk, offset) + (_band(rk) & _below(rk, t + offset))


def tread(rk: Rocker):
    """Tread insert: the layer between the rocker surface and the shoe's raised bottom over
    the tread band, so the outside of the foot keeps the rocker shape
    (docs/REAL_WORLD_PLAN.md, phase 2). Printed in TPU as a soft lattice; a thin
    high-friction skin is glued over it."""
    t = tread_t(rk)
    L2 = rk.length / 2
    plan = rbox(-L2, L2, rk.y_in, rk.y_out, -1.0, rk.z_top, 14.0)
    return (plan & _band(rk) & _below(rk, t)) - _below(rk)


def shoe(rk: Rocker, ptfe=False):
    zt = rk.z_top
    L2 = rk.length / 2
    t = tread_t(rk)
    plan = rbox(-L2, L2, rk.y_in, rk.y_out, -1.0, zt, 14.0)
    s = plan - _sole_below(rk)
    # rib grid: cells pocketed down to the skin
    cells = rbox(-L2 + 2.4, L2 - 2.4, rk.y_in + 2.4, rk.y_out - 2.4, -2, zt + 1, 11.5)
    ym = (rk.y_in + rk.y_out) / 2
    cells -= box(-L2, L2, ym - 1.2, ym + 1.2, -3, zt + 2)
    for xr in (-56, -28, 0, 28, 56):
        cells -= box(xr - 1.2, xr + 1.2, rk.y_in, rk.y_out, -3, zt + 2)
    x_sw0, x_roll, y_sw = _switch_xy(rk)
    pads = [(x_roll, y_sw, 6.5), (STOP_X, y_sw, 6.5), (TRAVEL_X, rk.y_in + 8.0, 6.5)]
    for x, y, r in pads:
        cells -= cyl(r, zt + 6, (x, y, zt / 2))
    for kx in (-50.0, 50.0):
        cells -= box(kx - 8, kx + 8, rk.y_out - 15, rk.y_out, -3, zt + 2)
    s -= cells - _sole_below(rk, rk.skin)
    # shallow tray: ribs/walls only RIB_H above the skin except at pads and hinges
    keep = None
    for x, y, r in pads:
        c = cyl(r + 1.0, zt + 8, (x, y, zt / 2))
        keep = c if keep is None else keep + c
    for kx in (-50.0, 50.0):
        keep += box(kx - 9, kx + 9, rk.y_out - 16, rk.y_out + 1, -3, zt + 3)
    s -= (box(-L2 - 1, L2 + 1, rk.y_in - 1, rk.y_out + 1, -2, zt + 1) - _sole_below(rk, rk.skin + RIB_H)) - keep
    # hinge knuckle tabs at the outer edge
    for kx in (-50.0, 50.0):
        tab = rbox(kx - 5, kx + 5, rk.y_out - 11, rk.y_out - 1, zt - 1, rk.z_hinge + 4.0, 3.0, axis="x")
        s += tab
        s -= cyl(1.7 + 0.1, 12, (kx, rk.y_hinge, rk.z_hinge), "x")
    # travel-limit screw insert (from top)
    s -= insert_hole((TRAVEL_X, rk.y_in + 8.0, zt), "-z", 7.0)
    return s


def frame(rk: Rocker, sk: Socket, label: str = ""):
    zt = rk.z_top
    zp0, zp1 = zt + 1.0, zt + 7.0
    L2 = rk.length / 2
    f = rbox(-L2 + 4, L2 - 4, rk.y_in + 1.0, rk.y_out, zp0, zp1, 12.0)
    f = chamfer_safe(f, f.edges().group_by(Axis.Z)[-1], 1.0)
    for kx in (-50.0, 50.0):   # local hinge cheeks (8 mm) around the pin
        f += rbox(kx - 16, kx + 16, rk.y_out - 13, rk.y_out, zp0, zt + 9.0, 3.0)
    # lightening pockets from the top (rk.frame_floor mm floor left; 0 = open pockets)
    floor = float(getattr(rk, "frame_floor", 2.0))
    lp = rbox(-L2 + 9, L2 - 9, rk.y_in + 5, rk.y_out - 14, zp0 + floor if floor > 0 else zp0 - 1, zp1 + 1, 6.0)
    keep = [box(-20, 20, Lo.LEG_Y - 18, Lo.LEG_Y + 18, zp0, zp1 + 2)]
    x_sw0, x_roll, y_sw = _switch_xy(rk)
    keep.append(box(x_sw0 - 6, x_sw0 + D(C168["body_l"]) + 6, y_sw - 9, y_sw + 9, zp0, zp1 + 2))
    keep.append(cyl(7.5, 20, (STOP_X, y_sw, zp1)))
    keep.append(cyl(7.5, 20, (TRAVEL_X, rk.y_in + 8.0, zp1)))
    for kx in (-50.0, 50.0):
        keep.append(box(kx - 18, kx + 18, rk.y_out - 20, rk.y_out, zp0, zp1 + 2))
    for xr in (-42, 42):
        keep.append(box(xr - 1.4, xr + 1.4, rk.y_in, rk.y_out, zp0, zp1 + 2))
    for k in keep:
        lp -= k
    f -= lp
    # hinge: notches for shoe tabs + M3 pin holes along x
    for kx in (-50.0, 50.0):
        f -= box(kx - 6, kx + 6, rk.y_out - 12, rk.y_out + 1, zp0 - 1, zt + 10.0)
        f -= clear_hole((kx - 17, rk.y_hinge, rk.z_hinge), "+x", 34)
    # switch housing (walls on the plate top) + window for lever/roller
    bl, bt = D(C168["body_l"]), D(C168["body_t"])
    hw = bt / 2 + SLIDE
    wall = 2.4
    zh1 = zp1 + 8.0
    house = box(x_sw0 - wall - 0.4, x_sw0 + bl + 0.4 + wall, y_sw - hw - wall, y_sw + hw + wall, zp1 - 0.5, zh1)
    house = fillet_safe(house, house.edges().filter_by(Axis.Z), 1.5)
    f += house
    f -= box(x_sw0 - 0.4, x_sw0 + bl + 0.4, y_sw - hw, y_sw + hw, zp0 - 1, zh1 + 1)
    # switch screws (M2) - slotted +-1.5 mm in z for pretravel adjustment
    from parts.switch import hole_positions
    z_ref = switch_z_ref(rk)
    for hx, hz in hole_positions():
        zc = z_ref - hz
        for dz in (-1.5, 0.0, 1.5):
            f -= cyl(1.15, 2 * (hw + wall) + 2, (x_sw0 + hx, y_sw, zc + dz), "y")
    # adjustable hard stop: M3 insert + set screw through the plate
    f -= insert_hole((STOP_X, y_sw, zp1), "-z", 6.5)
    f -= cyl(1.7, 20, (STOP_X, y_sw, zp0))
    # travel limit screw + spring pocket on the underside
    f -= cyl(1.75, 20, (TRAVEL_X, rk.y_in + 8.0, zp0 + 5))
    f -= cyl(3.4, 6.0, (TRAVEL_X, rk.y_in + 8.0, zp0))
    # leg socket boss + gussets
    boss_h = sk.depth + 8.0
    zb1 = zp1 + boss_h
    if sk.kind == "tube":
        bossf = cyl(sk.ox / 2, boss_h + 1, (0, Lo.LEG_Y, zp1 + boss_h / 2 - 0.5))
    else:
        bossf = rbox(-sk.ox / 2, sk.ox / 2, Lo.LEG_Y - sk.oy / 2, Lo.LEG_Y + sk.oy / 2, zp1 - 0.5, zb1, 4.0)
    bossf = chamfer_safe(bossf, bossf.edges().group_by(Axis.Z)[-1], 1.0)
    f += bossf
    for sx in (1, -1):
        g = bd.extrude(Plane.XZ.offset(-Lo.LEG_Y) * bd.Polygon(
            (sx * (sk.ox / 2 - 1), zp1 - 0.5), (sx * (sk.ox / 2 + 22), zp1 - 0.5),
            (sx * (sk.ox / 2 - 1), zp1 + boss_h * 0.6), align=None), amount=2.0, both=True)
        f += g
    f -= socket_bore(sk, (0, Lo.LEG_Y), zb1, zb1 - sk.depth)
    # wire window at the bore bottom (switch wire enters the leg from below)
    f -= box(-3, 3, Lo.LEG_Y - sk.oy / 2 - 1, Lo.LEG_Y, zb1 - sk.depth - 3, zb1 - sk.depth + 4)
    f -= box(-3, 3, rk.y_in + 4, Lo.LEG_Y, zp1 - 1.5, zp1 + 0.5)   # wire groove on top
    # cross bolts along x
    for dz in (10.0, 26.0):
        f -= clear_hole((-sk.ox / 2 - 2, Lo.LEG_Y, zb1 - dz), "+x", sk.ox + 4)
    if label:
        f = engrave(f, label, (40.0, (rk.y_in + rk.y_out) / 2 - 6, zp1), (0, 0, 1), (1, 0, 0), size=6)
    return f


def socket_top_z(rk: Rocker, sk: Socket):
    return rk.z_top + 7.0 + sk.depth + 8.0


def switch_z_ref(rk: Rocker):
    """z of the switch body's terminal face (facing up) for the closed shoe:
    roller pressed by pretravel + half overtravel (UNVERIFIED values)."""
    delta = D(C168["pretravel"]) + 0.5 * D(C168["overtravel"])
    return rk.z_top + D(C168["free_height"]) - delta


def switch_location(rk: Rocker):
    x_sw0, _, y_sw = _switch_xy(rk)
    return bd.Location(Plane(origin=(x_sw0, y_sw, switch_z_ref(rk)), x_dir=(1, 0, 0), z_dir=(0, 0, -1)))


def hinge_axis(rk: Rocker):
    return Axis((0, rk.y_hinge, rk.z_hinge), (1, 0, 0))
