"""Small build123d helpers shared by all parts (algebra-mode style).

Everything is in the robot frame unless a docstring says otherwise:
x forward, y left, z up, mm.
"""
from __future__ import annotations

import math

import build123d as bd
from build123d import Axis, Box, Cylinder, Location, Plane, Pos, Rot

from common.params import FIT_CLEARANCE, BED_XY_USABLE, BED_Z_USABLE
from parts.dimensions import INSERT_M3, M3, M8

FIT = FIT_CLEARANCE


# --------------------------------------------------------------------------
# primitives
# --------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    """Axis-aligned box from min/max coordinates."""
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def rbox(x0, x1, y0, y1, z0, z1, r, axis="z"):
    """Box with rounded edges parallel to ``axis`` (radius r)."""
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    c = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    if axis == "z":
        a, b, h, pl = dx, dy, dz, Plane.XY
    elif axis == "y":
        a, b, h, pl = dx, dz, dy, Plane.XZ
    else:
        a, b, h, pl = dy, dz, dx, Plane.YZ
    r = min(r, a / 2 - 0.01, b / 2 - 0.01)
    sk = bd.RectangleRounded(a, b, r) if r > 0.05 else bd.Rectangle(a, b)
    solid = bd.extrude(pl * sk, amount=h / 2, both=True)
    return Pos(*c) * solid


def cyl(r, h, center=(0, 0, 0), axis="z"):
    c = Cylinder(r, h)
    if axis == "x":
        c = Rot(0, 90, 0) * c
    elif axis == "y":
        c = Rot(90, 0, 0) * c
    return Pos(*center) * c


def cyl_between(r, p0, p1, axis):
    """Cylinder of radius r along a principal axis from coordinate p0 to p1;
    ``p0``/``p1`` are 3-tuples that differ only along ``axis``."""
    i = "xyz".index(axis)
    h = abs(p1[i] - p0[i])
    c = tuple((a + b) / 2 for a, b in zip(p0, p1))
    return cyl(r, h, c, axis)


def hexagon_prism(af, h, center=(0, 0, 0), axis="z", rot=0.0):
    """Hex pocket of across-flats ``af`` (with fit clearance)."""
    rad = (af + 2 * FIT) / math.sqrt(3)
    sk = bd.RegularPolygon(rad, 6, rotation=rot)
    pl = {"z": Plane.XY, "y": Plane.XZ, "x": Plane.YZ}[axis]
    s = bd.extrude(pl * sk, amount=h / 2, both=True)
    return Pos(*center) * s


# --------------------------------------------------------------------------
# fastener features (return solids to SUBTRACT)
# --------------------------------------------------------------------------
def insert_hole(p, direction, depth=None):
    """M3 heat-set insert hole starting at point p, going along ``direction``
    (one of '+x','-x','+y','-y','+z','-z'), with an entry chamfer."""
    d = float(INSERT_M3["hole_d"])
    depth = depth or float(INSERT_M3["length"]) + 1.0
    return _directed_hole(p, direction, [(d / 2 + 0.4, 0.6), (d / 2, depth)])


def clear_hole(p, direction, length, d=None):
    d = d or float(M3["clear_d"])
    return _directed_hole(p, direction, [(d / 2, length)])


def cbore_hole(p, direction, length, cb_depth, d=None, cb_d=None):
    """Counterbored M3 through-hole: counterbore first (at p), then clearance."""
    d = d or float(M3["clear_d"])
    cb_d = cb_d or float(M3["head_d"]) + 0.8
    return _directed_hole(p, direction, [(cb_d / 2, cb_depth), (d / 2, length)])


def _directed_hole(p, direction, steps):
    """Stack of coaxial cylinders [(radius, length), ...] from p along direction."""
    sign = 1 if direction[0] == "+" else -1
    ax = direction[1]
    i = "xyz".index(ax)
    out = None
    t = 0.0
    for r, ln in steps:
        a = list(p)
        b = list(p)
        a[i] = p[i] + sign * (t - 0.01)
        b[i] = p[i] + sign * (t + ln)
        c = cyl_between(r, tuple(a), tuple(b), ax)
        out = c if out is None else out + c
        t += ln
    return out


def m8_head_pocket(center, axis="y", depth=6.0):
    return hexagon_prism(float(M8["head_af"]), depth, center, axis)


# --------------------------------------------------------------------------
# finishing
# --------------------------------------------------------------------------
def fillet_safe(part, edges, r):
    if not edges:
        return part
    try:
        out = part.fillet(r, list(edges))
        if out.is_valid:
            return out
    except Exception:  # noqa: BLE001 - OCC fillets fail on awkward topology
        pass
    return part


def chamfer_safe(part, edges, d):
    if not edges:
        return part
    try:
        out = part.chamfer(d, None, list(edges))
        if out.is_valid:
            return out
    except Exception:  # noqa: BLE001
        pass
    return part


def engrave(part, text, origin, normal, x_dir, size=5.0, depth=0.6):
    """Engrave ``text`` into the face at ``origin`` whose outward normal is
    ``normal``. Silently skipped if the boolean fails."""
    try:
        pl = Plane(origin=origin, x_dir=x_dir, z_dir=normal)
        sk = pl * bd.Text(text, size, align=(bd.Align.CENTER, bd.Align.CENTER))
        cutter = bd.extrude(sk, amount=-depth)
        out = part - cutter
        if out.is_valid:
            return out
    except Exception:  # noqa: BLE001
        pass
    return part


def arrow_cut(origin, normal, x_dir, length=12.0, width=1.6, head=4.0, depth=0.6):
    """Engraved arrow (pointing along x_dir) - returns a solid to subtract."""
    pl = Plane(origin=origin, x_dir=x_dir, z_dir=normal)
    pts = [(-length / 2, -width / 2), (length / 2 - head, -width / 2), (length / 2 - head, -head / 2),
           (length / 2, 0), (length / 2 - head, head / 2), (length / 2 - head, width / 2),
           (-length / 2, width / 2)]
    sk = pl * bd.Polygon(*pts, align=None)
    return bd.extrude(sk, amount=-depth)


# --------------------------------------------------------------------------
# transforms / checks
# --------------------------------------------------------------------------
def about_axis(shape, origin, axis_vec, angle_deg):
    """Rotate shape about an arbitrary axis through origin."""
    return shape.rotate(Axis(origin, axis_vec), angle_deg)


def print_oriented(shape, rot):
    """Apply print rotation (rx, ry, rz in degrees, applied X then Y then Z)
    and move the part onto the bed (min z = 0, centred in x/y)."""
    s = shape
    rx, ry, rz = rot
    if rx:
        s = s.rotate(Axis.X, rx)
    if ry:
        s = s.rotate(Axis.Y, ry)
    if rz:
        s = s.rotate(Axis.Z, rz)
    bb = s.bounding_box()
    return s.moved(Location((-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z)))


def bed_fit(shape_on_bed):
    bb = shape_on_bed.bounding_box()
    dims = (bb.size.X, bb.size.Y, bb.size.Z)
    xy = sorted(dims[:2])
    ok = xy[1] <= BED_XY_USABLE and xy[0] <= BED_XY_USABLE and dims[2] <= BED_Z_USABLE
    return ok, dims


def mirror_y(shape):
    return shape.mirror(Plane.XZ)
