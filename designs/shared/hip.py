"""Shared hip module: hip block (both servos), yokes with 608 idler bearing and
integrated hard stops, horn adapters, leg hubs, spacers, hip bumpers.

All parts are built for the LEFT side (y > 0) in the robot frame and mirrored
for the right side. Load path of a leg: leg -> hub -> (a) adapter -> metal
horn -> servo spline and (b) hub boss -> 608 inner race -> yoke plate ->
yoke arms -> hip block. The servo shaft is never the only support.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import build123d as bd
from build123d import Axis, Plane, Pos

from common.cad import (FIT, box, cbore_hole, chamfer_safe, clear_hole, cyl,
                        engrave, fillet_safe, arrow_cut, hexagon_prism,
                        insert_hole, rbox)
from designs.shared import layout as Lo
from parts.dimensions import BEARING_608, HORN, M3, M8, MPU6050

D = lambda d: float(d.value)  # noqa: E731
L = Lo.L

# fit classes derived from the ONE global clearance (common.params.FIT_CLEARANCE)
SLIP = 0.25 * FIT      # bearing seat (per side): bearing floats axially, snug radially
SLIDE = 1.0 * FIT      # sliding / locating fits (per side)


@dataclass(frozen=True)
class Socket:
    """Leg interface below the hub (and on the foot frame)."""
    kind: str        # 'tube' | 'rect'
    bx: float        # bore size along x (diameter for tube)
    by: float        # bore size along y
    corner_r: float  # bore corner radius (rect)
    wall: float = 3.8
    depth: float = 38.0

    @property
    def ox(self):
        return self.bx + 2 * self.wall

    @property
    def oy(self):
        return min(self.by + 2 * self.wall, Lo.HUB_T)

    @property
    def stop_hw(self):
        return self.ox / 2


def socket_bore(sk: Socket, center_xy, z_open, z_closed):
    """Bore solid (to subtract) from an open end at z_open to z_closed."""
    x, y = center_xy
    z0, z1 = sorted((z_open, z_closed))
    if z_open < z_closed:
        z0 -= 1
    else:
        z1 += 1
    if sk.kind == "tube":
        return cyl((sk.bx + 2 * SLIDE) / 2, z1 - z0, (x, y, (z0 + z1) / 2))
    return rbox(x - sk.bx / 2 - SLIDE, x + sk.bx / 2 + SLIDE, y - sk.by / 2 - SLIDE,
                y + sk.by / 2 + SLIDE, z0, z1, sk.corner_r + SLIDE)


# ---------------------------------------------------------------------------
# hip block
# ---------------------------------------------------------------------------
def hip_block():
    b = rbox(-Lo.HB_X, Lo.HB_X, -Lo.HB_Y, Lo.HB_Y, Lo.HB_Z0, Lo.HB_Z1, 6.0)
    b = chamfer_safe(b, b.edges().filter_by(Axis.Z, reverse=True).group_by(Axis.Z)[0]
                     + b.edges().filter_by(Axis.Z, reverse=True).group_by(Axis.Z)[-1], 1.2)
    c = SLIDE + 0.1
    cw = Lo.CASE_W / 2
    for s in (1, -1):
        # servo body pocket (case bottom seats on the web)
        b -= box(-cw - c, cw + c, *sorted((s * Lo.SERVO_BOT_Y, s * (Lo.EAR_FACE_Y + 0.01))),
                 Lo.CASE_Z0 - c, Lo.CASE_Z1 + c)
        # ear + upper case opening
        b -= box(-cw - 0.5, cw + 0.5, *sorted((s * Lo.EAR_FACE_Y, s * (Lo.HB_Y + 1))),
                 Lo.EAR_Z0 - 0.5, Lo.EAR_Z1 + 0.5)
        # ear inserts (4 per servo)
        for x in Lo.EAR_HOLE_X:
            for z in Lo.EAR_HOLE_Z:
                b -= insert_hole((x, s * Lo.EAR_FACE_Y, z), "-y" if s > 0 else "+y", 7.0)
        # servo cable slot up to the top face
        b -= box(-4, 4, *sorted((s * 4, s * 18)), Lo.CASE_Z1 - 1, Lo.HB_Z1 + 1)
        # yoke screws: top face and front/back faces
        for sx in (1, -1):
            b -= insert_hole((sx * Lo.YOKE_TOP_INSERT_X, s * Lo.YOKE_SIDE_Y, Lo.HB_Z1), "-z", 7.0)
            b -= insert_hole((sx * Lo.HB_X, s * Lo.YOKE_SIDE_Y, L), "-x" if sx > 0 else "+x", 7.0)
            b -= insert_hole((sx * Lo.HB_X, s * Lo.BUMPER_INSERT_Y, Lo.BUMPER_INSERT_Z),
                             "-x" if sx > 0 else "+x", 7.0)
    # lightening pockets from the bottom (front/back of servos)
    for sx in (1, -1):
        b -= rbox(*sorted((sx * 11.6, sx * 24.6)), -18.5, 18.5, Lo.HB_Z0 - 1, L + 10, 3.0)
    # vertical cable channel (keel / legs -> upper torso)
    cx, cy, cr = Lo.CABLE_HOLE
    b -= cyl(cr, Lo.HB_Z1 - Lo.HB_Z0 + 2, (cx, cy, (Lo.HB_Z0 + Lo.HB_Z1) / 2))
    # upper/lower structure inserts
    for x, y in Lo.HB_TOP_INSERTS:
        b -= insert_hole((x, y, Lo.HB_Z1), "-z", 7.0)
        b -= insert_hole((x, y, Lo.HB_Z0), "+z", 7.0)
    # IMU pocket (PCB edges locate the board -> axes aligned with robot frame)
    pl, pw = D(MPU6050["pcb_l"]) + 2 * SLIDE, D(MPU6050["pcb_w"]) + 2 * SLIDE
    xc = (Lo.IMU_X0 + Lo.IMU_X1) / 2
    b -= box(xc - pl / 2, xc + pl / 2, -pw / 2, pw / 2, Lo.HB_Z1 - 2.2, Lo.HB_Z1 + 1)
    b -= box(xc - pl / 2 + 2, xc + pl / 2 - 2, -pw / 2 + 1, pw / 2 - 1, Lo.HB_Z1 - 6.0, Lo.HB_Z1)
    from parts.boards import mpu_hole_positions
    for hx, hy in mpu_hole_positions():
        b -= cyl(1.25, 10, (xc + hx, hy, Lo.HB_Z1 - 6))  # M3 self-tap / UNVERIFIED
    # engraved axis marks (task brief 4.6)
    top = Lo.HB_Z1
    b -= arrow_cut((xc, -13.0, top), (0, 0, 1), (1, 0, 0), length=14)
    b -= arrow_cut((Lo.IMU_X0 - 4.5 + 0.5, 0, top), (0, 0, 1), (0, 1, 0), length=12)
    b = engrave(b, "X", (xc + 10, -13.0, top), (0, 0, 1), (1, 0, 0), size=4.5)
    b = engrave(b, "Y", (Lo.IMU_X0 - 4.0, 9.5, top), (0, 0, 1), (1, 0, 0), size=4.5)
    b = engrave(b, "IMU Z UP", (xc, 13.5, top), (0, 0, 1), (1, 0, 0), size=3.2)
    b = engrave(b, "HIP-1", (-Lo.HB_X, 0, L - 25), (-1, 0, 0), (0, -1, 0), size=6)
    return b


# ---------------------------------------------------------------------------
# yoke (left); integrated top / front / rear arms and hard-stop noses
# ---------------------------------------------------------------------------
def _stop_nose(hw, q_deg, sx):
    """Region that the leg socket face (half-width hw) touches exactly at hip
    angle +-q_deg. sx = +1 front stop (foot forward), -1 rear."""
    q = math.radians(q_deg)
    n = (math.cos(q), math.sin(q))
    # half-plane n.(x, z-L) >= hw, built as a big box rotated about the hip axis
    big = box(hw, hw + 80, Lo.HUB_IN_Y - 3.0, Lo.YOKE_IN_Y + 0.5, -60, 60)
    big = big.moved(bd.Location((0, 0, L)))
    big = big.rotate(Axis((0, 0, L), (0, 1, 0)), -math.degrees(q))
    region = box(10, Lo.ARM_X1, Lo.HUB_IN_Y - 3.0, Lo.YOKE_IN_Y + 0.5, L - 32, L - 2)
    nose = region & big
    nose -= cyl(Lo.HUB_R + 1.2, 80, (0, 60, L), "y")
    if sx < 0:
        nose = nose.mirror(Plane.YZ)
    return nose


def yoke(stop_hw):
    yi, yo = Lo.YOKE_IN_Y, Lo.YOKE_OUT_Y
    plate = rbox(-Lo.ARM_X1, Lo.ARM_X1, yi, yo, L - 26, Lo.TOP_ARM_Z1, 12.0, axis="y")
    top = rbox(-Lo.TOP_ARM_X, Lo.TOP_ARM_X, Lo.UPPER_Y + 2, yi + 2, Lo.TOP_ARM_Z0, Lo.TOP_ARM_Z1, 4.0, axis="z")
    y = plate + top
    for sx in (1, -1):
        arm = rbox(*sorted((sx * Lo.ARM_X0, sx * Lo.ARM_X1)), Lo.UPPER_Y + 2, yi + 2,
                   L - Lo.ARM_ZH, L + Lo.ARM_ZH, 3.0, axis="y")
        y += arm
        y += _stop_nose(stop_hw, Lo.HIP_STOP_DEG, sx)
    # keep the swept space of the hub/adapter free
    y -= cyl(Lo.HUB_R + 1.2, Lo.HUB_OUT_Y - Lo.HORN_IN_Y + 1.0,
             (0, (Lo.HORN_IN_Y + Lo.HUB_OUT_Y) / 2 + 0.5, L), "y")
    # bearing seat (slip fit, through) and hub-screw access holes
    bd_ = D(BEARING_608["D"]) + 2 * SLIP
    y -= cyl(bd_ / 2, yo - yi + 2, (0, (yi + yo) / 2, L), "y")
    for i in range(4):
        a = math.radians(45 + 90 * i)
        y -= cyl(3.6, 30, (16 * math.cos(a), (yi + yo) / 2, L + 16 * math.sin(a)), "y")
    # lightening windows
    for sx in (1, -1):
        y -= rbox(*sorted((sx * 21.0, sx * 35.0)), yi - 1, yo + 1, L - 23, L - 11, 4.0, axis="y")
        y -= rbox(*sorted((sx * 20.0, sx * 35.0)), yi - 1, yo + 1, L + 12, L + 25, 4.0, axis="y")
        y -= rbox(*sorted((sx * 3.0, sx * 11.0)), yi - 1, yo + 1, L - 24, L - 17, 2.5, axis="y")
    # screws into the hip block: two vertical (top arm), one each front/back
    for sx in (1, -1):
        y -= cbore_hole((sx * Lo.YOKE_TOP_INSERT_X, Lo.YOKE_SIDE_Y, Lo.TOP_ARM_Z1), "-z", 12, 4.0)
        y -= cbore_hole((sx * Lo.ARM_X1, Lo.YOKE_SIDE_Y, L), "-x" if sx > 0 else "+x", 12, 4.0)
    y = fillet_safe(y, y.edges().filter_by(Axis.Y).group_by(Axis.Y)[-1], 1.5)
    return y


def spacer():
    """Inner-race spacer between bearing and the M8 nyloc (left)."""
    nose_l = Lo.YOKE_OUT_Y - Lo.BRG_OUT_Y + 0.5
    s = cyl(5.75, nose_l, (0, Lo.BRG_OUT_Y + nose_l / 2, L), "y")
    s += cyl(10.0, 3.0, (0, Lo.BRG_OUT_Y + nose_l + 1.5, L), "y")
    s -= cyl(4.2, 20, (0, Lo.BRG_OUT_Y + 5, L), "y")
    return s


def spacer_end_y():
    return Lo.BRG_OUT_Y + (Lo.YOKE_OUT_Y - Lo.BRG_OUT_Y + 0.5) + 3.0


# ---------------------------------------------------------------------------
# horn adapter (left) - carries the UNVERIFIED horn bolt pattern
# ---------------------------------------------------------------------------
def horn_adapter():
    y0, y1 = Lo.HORN_FACE_Y - 1.0, Lo.HUB_IN_Y
    a = cyl(Lo.ADAPTER_R, y1 - y0, (0, (y0 + y1) / 2, L), "y")
    a -= cyl(D(HORN["disc_od"]) / 2 + SLIDE, 2.0, (0, y0, L), "y")       # locating recess
    a -= cyl(3.6, 20, (0, y1, L), "y")                                   # centre screw head
    r = D(HORN["bolt_circle_d"]) / 2
    for i in range(int(HORN["n_bolts"].value)):
        ang = math.radians(45 + 90 * i)
        x, z = r * math.cos(ang), L + r * math.sin(ang)
        a -= cyl(1.7, 20, (x, y1, z), "y")
        cone = bd.Cone(1.7, 3.3, 1.7)  # 90 deg countersink, flush
        a -= Pos(x, y1 - 0.85 + 0.01, z) * bd.Rot(-90, 0, 0) * cone
    for i in range(4):
        ang = math.radians(90 * i)
        a -= insert_hole((16 * math.cos(ang), y1, L + 16 * math.sin(ang)), "-y", 6.3)
    a = chamfer_safe(a, a.edges().filter_by(bd.GeomType.CIRCLE).group_by(Axis.Y)[-1], 0.6)
    return a


# ---------------------------------------------------------------------------
# leg hub (left)
# ---------------------------------------------------------------------------
SOCKET_Z0 = L - 66.0   # socket open end (bottom)
SOCKET_TOP = L - 19.0


def hub(sk: Socket, cross_bolt_z=(L - 40.0, L - 56.0)):
    y0, y1 = Lo.HUB_IN_Y, Lo.HUB_OUT_Y
    yc = Lo.LEG_Y
    h = cyl(Lo.HUB_R, y1 - y0, (0, yc, L), "y")
    h = fillet_safe(h, h.edges(), 1.5)
    h += cyl(Lo.BOSS_D / 2, Lo.BOSS_H, (0, y1 + Lo.BOSS_H / 2, L), "y")
    oy = sk.oy
    sock = rbox(-sk.ox / 2, sk.ox / 2, yc - oy / 2, yc + oy / 2, SOCKET_Z0, SOCKET_TOP, 4.0)
    sock = fillet_safe(sock, sock.edges().group_by(Axis.Z)[0], 1.5)
    h += sock
    # gussets from disc to socket (front/back)
    h -= socket_bore(sk, (0, yc), SOCKET_Z0, SOCKET_Z0 + sk.depth)
    # M8 bolt: head pocket on inboard face + shank bore
    h -= hexagon_prism(float(M8["head_af"]), 5.6 * 2, (0, y0, L), "y", rot=0)
    h -= cyl(4.2, 60, (0, yc, L), "y")
    # hub -> adapter screws (into adapter inserts), counterbored from outboard face
    for i in range(4):
        ang = math.radians(90 * i)
        h -= cbore_hole((16 * math.cos(ang), y1, L + 16 * math.sin(ang)), "-y", 30, 7.0)
    # cross bolts through socket + leg (M3, along x)
    for z in cross_bolt_z:
        h -= clear_hole((-sk.ox / 2 - 1, yc, z), "+x", sk.ox + 2)
    # switch-wire exit on the inboard face + zip-tie lug (strain relief);
    # kept off the front/back faces so the hard-stop contact is unaffected
    yin = yc - oy / 2
    zw = SOCKET_Z0 + sk.depth - 6
    h -= cyl(2.6, oy, (0, yin + oy / 4, zw), "y")
    zt = zw - 14
    lug = box(-6, 6, yin - 4.5, yin + 0.5, zt - 4, zt + 4)
    lug -= box(-7, 7, yin - 3.3, yin - 0.8, zt - 2.4, zt + 2.4)
    h += lug
    return h


# ---------------------------------------------------------------------------
# bumpers (front sx=+1, back sx=-1) on hip block faces - sacrificial crush zones
# ---------------------------------------------------------------------------
def hip_bumper(sx):
    x0, x1 = Lo.HB_X, Lo.HB_X + 16.0
    outer = rbox(x0, x1, -Lo.UPPER_Y, Lo.UPPER_Y, L - 40, L + 20, 7.0, axis="x")
    outer = fillet_safe(outer, outer.edges().group_by(Axis.X)[-1], 6.0)
    # hollow from the mounting side, leaving 2.4 mm skin and crush ribs
    cav = rbox(x0 - 1, x1 - 2.4, -Lo.UPPER_Y + 2.4, Lo.UPPER_Y - 2.4, L - 37.6, L + 17.6, 4.0, axis="x")
    for yr in (-12.0, 0.0, 12.0):
        cav -= box(x0 - 2, x1, yr - 0.8, yr + 0.8, L - 40, L + 20)
    cav -= box(x0 - 2, x1, -Lo.UPPER_Y, Lo.UPPER_Y, L - 10.8 - 0.8, L - 10.8 + 0.8)
    for yy in (Lo.BUMPER_INSERT_Y, -Lo.BUMPER_INSERT_Y):
        cav -= cyl(4.6, x1 - x0, ((x0 + x1) / 2, yy, Lo.BUMPER_INSERT_Z), "x")
    b = outer - cav
    for yy in (Lo.BUMPER_INSERT_Y, -Lo.BUMPER_INSERT_Y):
        b -= cbore_hole((x1, yy, Lo.BUMPER_INSERT_Z), "-x", 20, 12.5)
    if sx < 0:
        b = b.mirror(Plane.YZ)
    return b
