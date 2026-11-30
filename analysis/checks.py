"""Geometric verification (task brief Sec. 7): solid validity, bed fit of
print-oriented parts, interferences at sampled hip poses, and CAD-based
swing-foot clearance against the ground and the stance foot."""
from __future__ import annotations

import itertools
import math

import build123d as bd
from build123d import Axis

from common.cad import bed_fit, print_oriented
from designs.assembly import HIP_AXIS

VOL_TOL = 1.0   # mm^3: overlap below this counts as contact (tessellation / coincident faces)
POSES = [(0, 0), (34, -34), (-34, 34), (34, 34), (-34, -34), (30, -30), (-30, 30),
         (20, -20), (-20, 20), (10, -10), (-10, 10), (33.5, -33.5), (-33.5, 33.5)]


def validity(asm):
    return [dict(name=i.name, valid=bool(i.shape.is_valid)) for i in asm.items]


def bed(asm):
    seen, rows = set(), []
    for it in asm.printed():
        key = it.stl_name or it.name
        if key in seen:
            continue
        seen.add(key)
        ok, dims = bed_fit(print_oriented(it.shape, it.print_rot))
        rows.append(dict(part=key, ok=ok, dims=[round(d, 1) for d in dims], rot=it.print_rot))
    return rows


def _bb_overlap(a, b, tol=0.05):
    A, B = a.bounding_box(), b.bounding_box()
    return (A.min.X - tol < B.max.X and B.min.X - tol < A.max.X and A.min.Y - tol < B.max.Y and
            B.min.Y - tol < A.max.Y and A.min.Z - tol < B.max.Z and B.min.Z - tol < A.max.Z)


def _overlap(a, b):
    if not _bb_overlap(a, b):
        return 0.0
    try:
        r = a & b
        return float(r.volume) if r is not None else 0.0
    except Exception:  # noqa: BLE001
        return -1.0


def _bbox(s):
    b = s.bounding_box()
    return (b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z)


def _bb_hit(A, B, tol=0.05):
    return (A[0] - tol < B[1] and B[0] - tol < A[1] and A[2] - tol < B[3] and B[2] - tol < A[3]
            and A[4] - tol < B[5] and B[4] - tol < A[5])


def _vol(a, b):
    try:
        r = a & b
        return float(r.volume) if r is not None else 0.0
    except Exception:  # noqa: BLE001
        return -1.0


def interferences(asm, poses=POSES):
    """Same-body pairs once; every cross-body pair (torso/leg_L/leg_R) at each
    pose. Bounding boxes are cached per pose; only bbox-overlapping pairs get
    an exact boolean intersection. (Serial: OCC does not fork safely.)"""
    items = [i for i in asm.items if i.check]
    bb0 = {i.name: _bbox(i.shape) for i in items}
    hits = []
    for a, b in itertools.combinations(items, 2):
        if a.group == b.group and _bb_hit(bb0[a.name], bb0[b.name]):
            v = _vol(a.shape, b.shape)
            if v > VOL_TOL or v < 0:
                hits.append(dict(pose=(0, 0), a=a.name, b=b.name, volume_mm3=round(v, 2)))
    moving = []
    for qL, qR in poses:
        shapes, bbs = {}, {}
        for it in items:
            s = it.shape
            if it.group == "leg_L" and qL:
                s = s.rotate(HIP_AXIS, -qL)
            elif it.group == "leg_R" and qR:
                s = s.rotate(HIP_AXIS, -qR)
            shapes[it.name] = s
            bbs[it.name] = bb0[it.name] if it.group == "torso" or not (qL or qR) else _bbox(s)
        n = exact = 0
        for a, b in itertools.combinations(items, 2):
            if a.group == b.group:
                continue
            n += 1
            if not _bb_hit(bbs[a.name], bbs[b.name]):
                continue
            exact += 1
            v = _vol(shapes[a.name], shapes[b.name])
            if v > VOL_TOL or v < 0:
                hits.append(dict(pose=(qL, qR), a=a.name, b=b.name, volume_mm3=round(v, 2)))
        moving.append(dict(pose=(qL, qR), pairs_checked=n, exact_booleans=exact))
    return hits, moving


def _rolled(asm, phi_deg, q_stance=0.0, q_swing=0.0, stance="leg_L"):
    """All shapes after: legs at hip angles, body rolled onto the stance foot
    by phi, then lowered so the stance shoe touches z = 0."""
    swing = "leg_R" if stance == "leg_L" else "leg_L"
    sgn = 1 if stance == "leg_L" else -1
    out = {}
    for it in asm.items:
        s = it.shape
        if it.group == stance and q_stance:
            s = s.rotate(HIP_AXIS, -q_stance)
        if it.group == swing and q_swing:
            s = s.rotate(HIP_AXIS, -q_swing)
        s = s.rotate(Axis.X, -sgn * phi_deg)
        out[it.name] = (it, s)
    st_shoe = out["shoe_L" if stance == "leg_L" else "shoe_R"][1]
    z0 = st_shoe.bounding_box(optimal=True).min.Z
    return {k: (it, s.moved(bd.Location((0, 0, -z0)))) for k, (it, s) in out.items()}


def swing_clearance(asm, phi_deg, timing_err_deg=4.0):
    rows = []
    for label, qs in (("both legs vertical (mid-swing)", 0.0),
                      (f"stance leg +{timing_err_deg:.0f} deg (timing error)", timing_err_deg),
                      (f"stance leg -{timing_err_deg:.0f} deg (timing error)", -timing_err_deg)):
        sh = _rolled(asm, phi_deg, q_stance=qs)
        sw_shoe = sh["shoe_R"][1]
        sw_frame = sh["foot_frame_R"][1]
        st_parts = [sh["shoe_L"][1], sh["foot_frame_L"][1]]
        ground = min(sw_shoe.bounding_box(optimal=True).min.Z, sw_frame.bounding_box(optimal=True).min.Z)
        dist = min(a.distance_to(b) for a in (sw_shoe, sw_frame) for b in st_parts)
        lowest_torso = min(s.bounding_box(optimal=True).min.Z for it, s in sh.values() if it.group == "torso")
        rows.append(dict(case=label, swing_foot_ground_mm=round(ground, 2),
                         swing_to_stance_foot_mm=round(dist, 2), lowest_torso_point_mm=round(lowest_torso, 1)))
    return rows


def hard_stops(asm, stop_deg=None):
    """Hub-to-yoke gap / overlap around the hard-stop angle (both directions)."""
    from designs.shared import layout as Lo
    stop = stop_deg or Lo.HIP_STOP_DEG
    hub, yk = asm.get("hub_L").shape, asm.get("yoke_L").shape
    rows = []
    for sgn in (1, -1):
        for dq in (-1.0, -0.25, 0.0, 1.0):
            q = sgn * (stop + dq)
            h = hub.rotate(HIP_AXIS, -q)
            gap = h.distance_to(yk)
            ov = _overlap(h, yk)
            rows.append(dict(q_deg=round(q, 2), gap_mm=round(gap, 3), overlap_mm3=round(ov, 2)))
    return rows
