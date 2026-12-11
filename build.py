#!/usr/bin/env python
"""Regenerate everything: CAD, STL/STEP/URDF, renders, coupons, checks, report.

    .venv/bin/python build.py                 # all variants, full outputs
    .venv/bin/python build.py --variants A    # one variant
    .venv/bin/python build.py --quick         # skip interference sweep + renders
    .venv/bin/python build.py --show          # also open in ocp_vscode (optional)

Runs headless; `--show` is the only path that imports ocp_vscode.
"""
from __future__ import annotations

import argparse
import dataclasses
import importlib
import json
import math
import time
from pathlib import Path

import build123d as bd

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out"
VARIANTS = {"A": "designs.A_keel.build", "B": "designs.B_glider.build", "C": "designs.C_shell.build"}


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def tuned(mod, key):
    from analysis.evaluate import tune_rocker
    from designs.shared.foot import Rocker
    P = mod.PARAMS
    path = OUT / key / "tuned_rocker.json"
    rk = mod.default_rocker()
    if path.exists():
        d = json.loads(path.read_text())
        rk = Rocker(d["R"], d["y_in"], d["y_out"], P.R_S, P.FOOT_LEN, **getattr(P, "ROCKER_EXTRA", {}))
    asm = mod.build(rk)
    hist = []
    for _ in range(4):
        rd, new = tune_rocker(asm, P.CLEARANCE_MODE, P.FOOT_W, P.FOOT_LEN, P.R_S)
        new = dataclasses.replace(new, **getattr(P, "ROCKER_EXTRA", {}))
        hist.append(dict(R=new.R, y_in=new.y_in, y_out=new.y_out, note=rd.note))
        if abs(new.R - rk.R) < 0.5 and abs(new.y_in - rk.y_in) < 0.05:
            break
        rk = new
        asm = mod.build(rk)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(R=rk.R, y_in=rk.y_in, y_out=rk.y_out, history=hist), indent=2))
    return asm, hist


def export_stls(asm, d: Path):
    from common.cad import print_oriented
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob("*.stl"):
        f.unlink()
    rows, seen = [], {}
    for it in asm.printed():
        key = it.stl_name or it.name
        if key in seen:
            seen[key]["qty"] += 1
            continue
        s = print_oriented(it.shape, it.print_rot)
        bd.export_stl(s, str(d / f"{key}.stl"), tolerance=0.02, angular_tolerance=0.1)
        seen[key] = dict(stl=f"{key}.stl", qty=1, material=it.profile.material,
                         profile=f"{it.profile.perimeters} walls, {int(it.profile.infill * 100)}% infill",
                         print_rot=it.print_rot, note=it.note)
    return seen


def export_step(asm, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    kids = []
    for it in asm.items:
        s = it.shape.copy() if hasattr(it.shape, "copy") else it.shape
        s.label = it.name
        s.color = bd.Color(*it.color[:3])
        kids.append(s)
    comp = bd.Compound(label=f"biped_{asm.key}", children=kids)
    bd.export_step(comp, str(path))


def renders(asm, res, d: Path):
    from analysis.checks import _rolled
    from analysis.render import render
    d.mkdir(parents=True, exist_ok=True)
    items = [(it.shape, it.color) for it in asm.items]
    t = f"{asm.key} - {asm.name}"
    render(items, d / "iso.png", "iso", size=(1300, 1700), title=t)
    render(items, d / "iso_back.png", "iso_back", size=(1300, 1700), title=t + " (rear)")
    render(items, d / "front.png", "front", size=(1100, 1700), title=t + " - front")
    render(items, d / "side.png", "side", size=(1100, 1700), title=t + " - side")
    ex = []
    for it in asm.items:
        v = list(it.explode)
        if it.group.startswith("leg"):
            s = 1 if it.group == "leg_L" else -1
            v[1] += s * 70
            v[2] -= 40
        ex.append((it.shape.moved(bd.Location(tuple(v))), it.color))
    render(ex, d / "exploded.png", (40, 18), size=(1500, 1800), title=t + " - exploded")
    # posed: mid-stride + rolled (clearance pose)
    posed = [(s, it.color) for it, s in asm.posed(18, -18)]
    render(posed, d / "stride.png", (60, 12), size=(1300, 1700), title=t + " - stride +-18 deg")
    rolled = _rolled(asm, res["rocker"]["phi_max_deg"])
    render([(s, it.color) for it, s in rolled.values()], d / "rolled_front.png", "front",
           size=(1100, 1700), title=t + f" - rolled {res['rocker']['phi_max_deg']:.1f} deg onto left foot")


def bom_hardware(asm):
    """Hardware counts derived from the assembly."""
    import build123d as b
    from parts.dimensions import INSERT_M3
    import numpy as np
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    r_ins = float(INSERT_M3["hole_d"].value) / 2
    n_ins = 0
    for it in asm.printed():
        axes = {}   # axis line -> positions along it; one insert hole = one cluster
        for f in it.shape.faces():
            if f.geom_type != b.GeomType.CYLINDER or f.radius is None or abs(f.radius - r_ins) > 1e-3:
                continue
            sa = BRepAdaptor_Surface(f.wrapped)
            if sa.LastUParameter() - sa.FirstUParameter() < 3.1:   # skip R2 corner fillets
                continue
            ax = sa.Cylinder().Axis()
            p = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
            d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
            d = d if d[np.argmax(np.abs(d))] > 0 else -d
            q = p - d * (p @ d)
            c = np.array(tuple(f.center()))
            axes.setdefault(tuple(np.round(np.concatenate([q, d]), 1)), []).append(float(c @ d))
        for ts in axes.values():
            ts.sort()
            n_ins += 1 + sum(1 for a, b2 in zip(ts, ts[1:]) if b2 - a > 8.0)
    legs = 2
    sock = 2  # hub + foot sockets per leg
    hw = {
        "M3 heat-set insert (short, 5.7 mm)": n_ins,
        "M3x8 SHCS (servo ears)": 8,
        "M3x10 countersunk (horn -> adapter)": 8,
        "M3x25 SHCS (hub -> adapter)": 8,
        "M3x12 SHCS (yoke -> hip block)": 8,
        "M3x16 SHCS (bumpers, upper structure, head, lid)": 4 + 4 + 4 + 4 + 4,
        "M3 cross bolts + nyloc (leg sockets)": legs * sock * 2,
        "M3x30 + nyloc (foot hinge pins)": legs * 2,
        "M3x10 set screw (foot hard stop)": legs,
        "M3x20 SHCS (foot travel limit)": legs,
        "M2x12 + M2 nut (switch mount)": legs * 2,
        "Compression spring ~5 mm OD x 10 mm, ~0.3 N/mm (shoe return)": legs,
        "M8x50 ISO 4014 bolt + M8 nyloc (hip idler shaft)": 2,
        "608ZZ bearing": 2,
    }
    if any(i.name.startswith("splice") for i in asm.items):
        hw["M3x45 + nyloc (truss splice)"] = legs * 4
    if any(i.name.startswith("joiner") for i in asm.items):
        hw["M3x40 + nyloc (shell joiner)"] = legs * 4
    return hw


def build_variant(key, args):
    from analysis import checks
    from analysis.evaluate import evaluate
    from analysis.massprops import mass_properties
    from analysis.urdf import write_urdf
    from common.params import PRINT_RATE_G_PER_H
    mod = importlib.import_module(VARIANTS[key])
    P = mod.PARAMS
    d = OUT / key
    log(f"{key}: tuning rocker + building CAD")
    asm, hist = tuned(mod, key)
    log(f"{key}: evaluating")
    res = evaluate(asm, P.CLEARANCE_MODE, P.ALPHA_DEG, P.R_S, P.FOOT_W)
    res["rocker_tuning_history"] = hist
    res["clearance_mode"] = P.CLEARANCE_MODE
    log(f"{key}: exports")
    res["stl"] = export_stls(asm, d / "stl")
    export_step(asm, d / "step" / f"biped_{key}_assembly.step")
    _, groups, _ = mass_properties(asm)
    res["urdf"] = str(write_urdf(asm, groups, res, d / "urdf").relative_to(ROOT))
    printed_g = sum(p["mass_g"] for p in res["parts"] if p["kind"] == "printed")
    res["printed_mass_g"] = printed_g
    res["print_time_h"] = printed_g / PRINT_RATE_G_PER_H
    res["n_printed_parts"] = len(asm.printed())
    res["n_unique_stl"] = len(res["stl"])
    res["n_purchased_items"] = sum(1 for i in asm.items if i.kind != "printed")
    res["hardware"] = bom_hardware(asm)
    res["height_mm"] = max(i.shape.bounding_box().max.Z for i in asm.items)
    res["width_mm"] = 2 * max(abs(v) for i in asm.items for v in (i.shape.bounding_box().max.Y,
                                                                    i.shape.bounding_box().min.Y))
    res["sole_note"] = asm.meta.get("sole_note", "")
    log(f"{key}: checks")
    res["validity"] = checks.validity(asm)
    res["bed"] = checks.bed(asm)
    res["clearance_cad"] = checks.swing_clearance(asm, res["rocker"]["phi_max_deg"])
    res["hard_stops"] = checks.hard_stops(asm)
    bat, esp = asm.get("battery").shape, asm.get("esp32").shape
    res["battery_z_mm"] = bat.center().Z
    res["esp32_battery_mm"] = esp.distance_to(bat)
    if not args.quick:
        hits, moving = checks.interferences(asm)
        res["interferences"] = hits
        res["interference_poses"] = moving
        log(f"{key}: renders")
        renders(asm, res, d / "renders")
    if args.show:
        from ocp_vscode import show
        show(*[i.shape for i in asm.items], names=[i.name for i in asm.items])
    (d / "results.json").write_text(json.dumps(res, indent=1, default=float))
    log(f"{key}: done")
    return asm, res


def build_coupons(assemblies):
    from designs.coupons import COUPON_NOTES, all_coupons
    from common.cad import bed_fit
    d = OUT / "coupons"
    d.mkdir(parents=True, exist_ok=True)
    rockers = {k: a.meta["rocker"] for k, a in assemblies.items()}
    sockets = {k: a.meta["socket"] for k, a in assemblies.items()}
    for k in VARIANTS:   # coupons need all three sockets
        if k not in sockets:
            mod = importlib.import_module(VARIANTS[k])
            sockets[k] = mod.SOCKET
            rockers[k] = mod.default_rocker()
    cps = all_coupons(rockers, sockets)
    rows = {}
    for name, s in cps.items():
        bb = s.bounding_box()
        s = s.moved(bd.Location((-bb.center().X, -bb.center().Y, -bb.min.Z)))
        bd.export_stl(s, str(d / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.1)
        ok, dims = bed_fit(s)
        rows[name] = dict(valid=bool(s.is_valid), dims=[round(x, 1) for x in dims], note=COUPON_NOTES[name],
                          volume_cm3=round(s.volume / 1000, 1))
    (d / "coupons.json").write_text(json.dumps(rows, indent=1))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variants", default="ABC")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--no-report", action="store_true")
    args = ap.parse_args()
    t0 = time.time()
    asms, results = {}, {}
    for k in args.variants:
        asms[k], results[k] = build_variant(k, args)
    log("coupons")
    cps = build_coupons(asms)
    log("fold-foot feasibility (C decision)")
    from analysis.fold_feasibility import run as fold_run
    fold = fold_run()
    (OUT / "fold_feasibility.json").write_text(json.dumps(fold, indent=1))
    if not args.no_report and set(args.variants) == set(VARIANTS):
        from analysis.report import write_report
        write_report({k: json.loads((OUT / k / "results.json").read_text()) for k in VARIANTS}, cps, fold)
        log("DESIGN_REPORT.md written")
    log(f"all done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
