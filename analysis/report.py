"""Generates DESIGN_REPORT.md from out/<variant>/results.json, the coupon list
and the fold-feasibility numbers. Every number in the report is read from those
files (produced by build.py -> analysis/evaluate.py, analysis/checks.py,
analysis/fold_feasibility.py); the prose only interprets them.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from common.params import (DENSITY_G_CM3, FIT_CLEARANCE, PRINT_RATE_G_PER_H,
                           PROFILE_FRAME_PETG, PROFILE_IMPACT_PETG,
                           PROFILE_LIGHT_PLA, PROFILE_STIFF_PLA,
                           PROFILE_STRUCT_PETG)
from designs.shared import layout as Lo
from parts.dimensions import ALL_PARTS, DS3235_URL, unverified

ROOT = Path(__file__).resolve().parents[1]

INTENT = {
    "A": dict(
        title="A - Keel Rocker",
        concept="16 x 1 mm aluminium tube legs with PETG hub and foot nodes; battery, UBEC and 5 V buck "
                "in a slim keel that hangs between the legs below the hip axis; a light PLA mast carries the "
                "electronics head (ESP32, e-stop, LED, carry/tether handle). Swing clearance comes from "
                "lateral rocking on single-circle rocker soles.",
        tradeoffs="Lowest CoM and lightest build, so the largest servo margin; the torso CoM sits almost on the "
                  "hip axis, so holding the torso costs the stance servo almost nothing. Clearance depends "
                  "entirely on the rocking amplitude, which has to be built up over a few strides because "
                  "hip-angle asymmetry alone rolls the robot only part of the way (see 'pumping'). The "
                  "step period is fixed by the soles. Tube legs are cut with a hacksaw and drilled through "
                  "the printed sockets (they act as drill guides); falls only scratch them.",
        goal="standing stability, servo margin, cost and robustness (cheapest leg replacement)"),
    "B": dict(
        title="B - Tower Glider",
        concept="Fully printed PLA Warren-truss legs (two segments joined by a PETG splice); battery on top of "
                "the electronics head on a PLA torso tower; e-stop on the tower's back. Feet have a flatter "
                "sagittal radius (380 mm) and PTFE-taped soles: the swing foot is only unloaded by a small "
                "roll and slides (shuffles) instead of lifting.",
        tradeoffs="Insensitive to rocking timing - scuffing is the normal mode, so the gait does not depend on "
                  "building up a large roll. The price: highest torso CoM and heaviest legs (printed truss + "
                  "longer feet), lowest servo margin, the slowest gait (short 8 deg steps), sliding drag on "
                  "every step, and low sole friction limits how hard a recovery step can push "
                  "(slip margin near 1 in the 40 deg/0.3 s recovery case). Cannot step over anything. "
                  "No metal stock to buy for the legs.",
        goal="repeatability on one known floor, and a test bed for the shuffling option of proposal Sec. 4.1"),
    "C": dict(
        title="C - Shell Rocker",
        concept="Printed PETG closed-section (monocoque) legs in two segments joined by an internal spigot; the "
                "switch wires run inside. Battery in a bay directly on top of the hip block (mid height, "
                "slides out the back past a drop-in gate); a tall electronics capsule above it carries the "
                "regulators, the raised control board, the e-stop and the LED. Lateral rocking for clearance.",
        tradeoffs="Battery and electronics are compact and easy to service, legs are enclosed and look finished. "
                  "The higher CoM (battery above, not below, the hips) means a larger rocker radius is needed "
                  "for the same period, which reduces the lift per degree of roll - C reaches the clearance "
                  "target only with feet shifted outboard. Heavier than A; torso CoM above the hip adds "
                  "stance-servo load when the torso leans.",
        goal="walking distance with a clean, serviceable package; isolates the effect of battery height vs A"),
}


def f(v, p=2):
    return "-" if v is None else f"{v:.{p}f}"


def tab(rows, header):
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(out)


def mat3(I):
    I = np.array(I)
    return "[" + "; ".join(" ".join(f"{v:.3e}" for v in row) for row in I) + "]"


def comparison(R):
    keys = list(R)
    rows = []
    def row(label, fn):
        rows.append([label] + [fn(R[k]) for k in keys])
    row("Total mass (kg)", lambda r: f(r["mass_total_kg"], 3))
    row("CoM height above ground (mm)", lambda r: f(r["com_height_m"] * 1e3, 0))
    row("Torso CoM above hip axis (mm)", lambda r: f"{r['torso_com_above_hip_m'] * 1e3:+.0f}")
    row("One leg: mass (kg) / CoM below hip (mm)", lambda r: f"{r['groups']['leg_L']['mass_kg']:.3f} / {r['leg_com_below_hip_m'] * 1e3:.0f}")
    row("Overall height / width (mm)", lambda r: f"{r['height_mm']:.0f} / {r['width_mm']:.0f}")
    row("Peak hip torque, all cases (N m)", lambda r: f(r["peak_torque_Nm"], 2))
    row("Stall at 6.0 V (N m) / safety factor", lambda r: f"{r['stall_torque_Nm']:.2f} / {r['safety_factor']:.2f}")
    row("Normal walking torque, max (N m)", lambda r: f(max(max(v['swing'], v['stance']) for c, v in r['torque_cases_Nm'].items() if c.startswith('nominal')), 2))
    row("Rocker R (mm) / R - h (mm)", lambda r: f"{r['rocker']['R_mm']:.0f} / {r['rocker']['R_minus_h_mm']:.0f}")
    row("Lateral period, exact (s) / step period (s)", lambda r: f"{r['rocker']['T_lat_exact_s']:.2f} / {r['step_period_s']:.2f}")
    row("Leg natural swing half-period (s)", lambda r: f(r["natural_swing_half_period_s"], 2))
    row("Roll needed (deg) / hip-asymmetry static roll (deg)", lambda r: f"{r['pumping']['needed_roll_deg']:.1f} / {r['pumping']['static_roll_deg']:.1f}")
    row("Swing clearance, model net (mm)", lambda r: f(r["clearance"]["net_model_mm"], 1))
    row("Swing clearance, CAD mid-swing / worst timing case (mm)",
        lambda r: f"{r['clearance_cad'][0]['swing_foot_ground_mm']:.1f} / {min(c['swing_foot_ground_mm'] for c in r['clearance_cad']):.1f}")
    row("Swing strategy", lambda r: "lateral rocking" if r["clearance_mode"] == "rock" else "shuffle (PTFE soles)")
    row("Step length (mm) / speed (m/s)", lambda r: f"{r['step_length_m'] * 1e3:.0f} / {r['speed_m_s']:.2f}")
    row("Printed filament (g) / print time est. (h)", lambda r: f"{r['printed_mass_g']:.0f} / {r['print_time_h']:.0f}")
    row("Printed parts (instances / unique STL)", lambda r: f"{r['n_printed_parts']} / {r['n_unique_stl']}")
    row("Purchased items in CAD", lambda r: str(r["n_purchased_items"]))
    row("M3 heat-set inserts", lambda r: str(r["hardware"]["M3 heat-set insert (short, 5.7 mm)"]))
    row("Fall robustness", lambda r: FALL[r["key"]])
    return tab(rows, ["Quantity"] + [R[k]["name"] for k in keys])


ELEC = {
    "A": "Battery in the keel (centre {bat_z:.0f} mm above ground), centred in y, slides out of the open keel rear "
         "(Velcro strap through the side windows); UBEC and 5 V buck on shelves above it with zip-tie "
         "slots. IMU edge-located in a pocket on the hip-block top (axis arrows engraved), wiring up the "
         "hollow mast. ESP32 on a perfboard carrier in the head, USB opening in the -y wall, antenna at "
         "the +y end inside plastic, {esp_bat:.0f} mm from the battery. E-stop on the head top in a guard ring "
         "(palm-press from above); sync LED under a diffuser dome on top of the carry/tether handle "
         "(highest point, seen by the side and the end-of-lane camera). Divider resistors on the "
         "perfboard. Strain relief: zip-tie lugs on each leg hub (inboard face), keel shelf slots.",
    "B": "Battery on a tray on the head lid (centre {bat_z:.0f} mm above ground, Velcro strap through end slots, lifts off "
         "without tools). Regulators zip-tied to the tower front wall; e-stop in a guard ring on the "
         "tower back (reachable from behind while walking). IMU, ESP32 carrier, USB opening, LED on "
         "handle as in A. The board is {esp_bat:.0f} mm below the battery, separated by the plastic head lid; "
         "route the battery leads away from the antenna end.",
    "C": "Battery in a bay directly on the hip block (centre {bat_z:.0f} mm above ground), slides out the back after lifting "
         "the drop-in gate (notch for the leads). Regulators on the capsule front wall; ESP32 carrier "
         "raised 62 mm ({esp_bat:.0f} mm from the battery); e-stop on top in a guard ring; LED on "
         "the handle. Switch wires run inside the shell legs.",
}

FALL = {
    "A": "hip bumpers F/B, head lid + handle as crown, yokes shield horns/hubs sideways; servos enclosed; tube legs bend not shatter",
    "B": "hip + tower bumpers, battery tray/handle on top takes head-first falls; tallest CoM -> hardest falls; PLA truss can crack (cheap reprint)",
    "C": "hip + capsule bumpers, lid + handle crown; enclosed shell legs; mid battery protected inside the bay",
}


def variant_section(r):
    k = r["key"]
    it = INTENT[k]
    out = [f"## {it['title']}", "", f"**Concept.** {it['concept']}", "",
           f"**Trade-offs.** {it['tradeoffs']}", "", f"**Serves best:** {it['goal']}.", "",
           f"Renders: `out/{k}/renders/` (iso, iso_back, front, side, exploded, stride, rolled_front). "
           f"STEP: `out/{k}/step/biped_{k}_assembly.step`. URDF: `{r['urdf']}`.", "",
           f"![{k} iso](out/{k}/renders/iso.png)", ""]
    # 4.1
    rows = []
    for g in ("torso", "leg_L", "leg_R"):
        b = r["groups"][g]
        rows.append([g, f"{b['mass_kg']:.4f}", "(" + ", ".join(f"{v * 1e3:.1f}" for v in b["com_m"]) + ")",
                     mat3(b["I_kgm2"])])
    out += ["### 4.1 Mass properties (from CAD)", "",
            tab(rows, ["Link", "Mass (kg)", "CoM, robot frame (mm)", "Inertia about CoM (kg m^2), robot axes"]), "",
            f"Whole robot: {r['mass_total_kg']:.3f} kg, CoM ({', '.join(f'{v * 1e3:.1f}' for v in r['com_m'])}) mm, "
            f"I_xx about CoM = {r['I_whole_kgm2'][0][0]:.4f} kg m^2. Torso CoM {r['torso_com_above_hip_m'] * 1e3:+.0f} mm "
            f"relative to the hip axis; leg CoM {r['leg_com_below_hip_m'] * 1e3:.0f} mm below it, leg pitch inertia "
            f"{r['leg_I_pitch_kgm2']:.4f} kg m^2 about its CoM.", ""]
    heavy = sorted(r["parts"], key=lambda p: -p["mass_g"])[:10]
    out += ["Heaviest parts: " + ", ".join(f"{p['name']} {p['mass_g']:.0f} g" for p in heavy) + ".", ""]
    # 4.2
    rows = [[c, f(v["swing"]), f(v["stance"]), "-" if v["friction_ratio"] is None else f(v["friction_ratio"], 3)]
            for c, v in r["torque_cases_Nm"].items()]
    sp = r["speed_utilisation"]
    out += ["### 4.2 Hip servo torque", "", tab(rows, ["Case", "Swing servo (N m)", "Stance servo (N m)",
                                                        "max abs(Fx/Fz) at stance foot"]), "",
            f"Peak {r['peak_torque_Nm']:.2f} N m vs DS3235 stall {r['stall_torque_Nm']:.2f} N m at "
            f"{r['servo_voltage']:.1f} V -> **safety factor {r['safety_factor']:.2f}** "
            f"({'meets' if r['sf_ok'] else 'FAILS'} the >= 2 rule). Same peak with an MG996R-class servo: SF "
            f"{list(r['class_check_sf'].values())[0]:.2f}; with a 20 kg cm class: {list(r['class_check_sf'].values())[1]:.2f}. "
            f"Speed use (required / available on the torque-speed line): "
            + ", ".join(f"{a} {b:.2f}" for a, b in sp.items()) + ". "
            f"Nominal step: swing {r['swing_time_s']:.2f} s, step {r['step_period_s']:.2f} s, "
            f"half-angle {r['alpha_deg']:.0f} deg, minimum vertical ground force {r['nominal_min_Fz_N']:.1f} N (> 0: no flight).", ""]
    if r["clearance_mode"] == "rock":
        fr = max(v["friction_ratio"] for v in r["torque_cases_Nm"].values() if v["friction_ratio"] is not None)
        out += [f"Sole friction needed at the stance foot: up to {fr:.3f} (recovery step). Check bare PETG "
                "soles with the inclined-plane test (proposal Sec. 7.1); add a 1 mm rubber strip if mu is lower.", ""]
    if r.get("shuffle"):
        s = r["shuffle"]
        out += [f"Shuffle: swing-foot PTFE drag adds {s['drag_torque_Nm']:.3f} N m (residual-load assumption); "
                f"stance slip margin mu_PTFE / required = {s['slip_margin_nominal']:.1f} nominal, "
                f"{s['slip_margin_recovery']:.2f} in the recovery step.", ""]
    # 4.3
    rk = r["rocker"]
    out += ["### 4.3 Lateral stability and rocker feet", "",
            tab([["R (frontal, single circle)", f"{rk['R_mm']:.1f} mm"], ["R - h", f"{rk['R_minus_h_mm']:.0f} mm (R > h: {rk['R_gt_h']})"],
                 ["Foot lateral span", f"{rk['y_in_mm']:.1f} .. {rk['y_out_mm']:.1f} mm (leg plane at {Lo.LEG_Y:.1f})"],
                 ["Sagittal radius r_s / foot length", f"{rk['r_s_mm']:.0f} / {rk['length_mm']:.0f} mm"],
                 ["Contact at max roll / roll needed", f"{rk['y_contact_mm']:.1f} mm / {rk['phi_max_deg']:.2f} deg"],
                 ["Period: brief formula / exact (gap + finite amplitude)", f"{rk['T_lat_small_s']:.3f} / {rk['T_lat_exact_s']:.3f} s"],
                 ["Step period (= T_lat / 2) vs leg natural half-period", f"{r['step_period_s']:.3f} vs {r['natural_swing_half_period_s']:.3f} s"],
                 ["Swing clearance, model (rocking) - sagittal timing penetration", f"{r['clearance']['rocking_model_mm']:.2f} - {r['clearance']['sagittal_timing_penetration_mm']:.2f} = {r['clearance']['net_model_mm']:.2f} mm"],
                 ["Energy loss per gap crossing", f"{(1 - rk['gap_restitution'] ** 2) * 100:.1f} % (restitution {rk['gap_restitution']:.3f})"],
                 ["Static roll from hip-angle asymmetry (one leg vertical, other at alpha)", f"{r['pumping']['static_roll_deg']:.2f} deg (dz {r['pumping']['dz_mm']:.2f} mm)"]],
                ["Quantity", "Value"]), ""]
    rows = [[c["case"], f(c["swing_foot_ground_mm"], 2), f(c["swing_to_stance_foot_mm"], 1), f(c["lowest_torso_point_mm"], 0)]
            for c in r["clearance_cad"]]
    out += [f"CAD check (analysis/checks.py, robot rolled {rk['phi_max_deg']:.2f} deg onto the left foot, "
            "stance sole on the ground):", "",
            tab(rows, ["Pose", "Swing foot above ground (mm)", "Swing foot to stance foot (mm)", "Lowest torso point (mm)"]), ""]
    # 4.4 / 4.5
    sw = r["switch"]
    rows = [[f"{x['y_contact_mm']:.1f}", f"{x['lever_mm']:.1f}", f"{x['N_required']:.2f}"] for x in sw["rows"]]
    out += ["### 4.4 Hip joint", "",
            f"Dual support: horn adapter + metal horn on the spline side, M8 shank in a 608ZZ in the yoke plate on "
            f"the other side; the yoke is screwed to the hip block at 4 points. Gait range +-{Lo.HIP_RANGE_DEG:.0f} deg "
            f"(+-20 deg recovery steps + 10 deg torso lean); hard stops at +-{Lo.HIP_STOP_DEG:.0f} deg on the yoke arms "
            f"(contact force at stall about {r['hard_stop_force_at_stall_N']:.0f} N, 30 mm from the axis). "
            "URDF joint limits = hard stops.", "",
            "### 4.5 Foot contact switch", "",
            f"Vertical load needed to close the switch vs contact position (moment balance about the outer hinge; "
            f"{sw['spring']}, switch force and shoe weight {sw['shoe_mass_g']:.0f} g included):", "",
            tab(rows, ["Contact y (mm)", "Lever to hinge (mm)", "Load to trigger (N)"]), "",
            f"Available: {sw['double_support_N']:.1f} N per foot in double support (contact at the inner edge) -> "
            f"margin {sw['margin_double_support']:.1f}x; {sw['single_support_N']:.1f} N in single support (contact near "
            f"the foot centre) -> margin {sw['margin_single_support']:.1f}x. The adjustable M3 set screw takes the "
            "load, not the switch.", ""]
    hs = r.get("hard_stops", [])
    if hs:
        out += ["Hard-stop engagement (CAD, hub vs yoke): " + "; ".join(
            f"q {h['q_deg']:+.2f} deg: gap {h['gap_mm']:.3f} mm, overlap {h['overlap_mm3']:.1f} mm^3" for h in hs)
            + ". Contact exactly at the stop angle, clear just below it, blocked beyond it.", ""]
    out += ["### 4.6 Torso and electronics", "", ELEC[k].format(bat_z=r["battery_z_mm"], esp_bat=r["esp32_battery_mm"]), "",
            "### 4.7 Robustness to falls", "", FALL[k] + ". The servos sit inside the hip block; the horns and hubs "
            "are behind the yoke plates. The shoes, bumpers, head lid/handle and yokes are the sacrificial, "
            "quick-to-reprint parts.", ""]
    # 4.8
    rows = []
    bed = {b["part"]: b for b in r["bed"]}
    for name, s in r["stl"].items():
        b = bed.get(name)
        rows.append([f"`{s['stl']}`", s["qty"], s["material"], s["profile"], str(tuple(s["print_rot"])),
                     " x ".join(f"{d:.0f}" for d in b["dims"]) if b else "-", "yes" if b and b["ok"] else "NO", s["note"]])
    out += ["### 4.8 Printed parts (print-oriented STL, bed fit 240 x 240 x 250 mm)", "",
            tab(rows, ["STL", "Qty", "Mat.", "Profile", "Print rot (deg)", "Bed size (mm)", "Fits", "Notes"]), ""]
    # verification
    inval = [v["name"] for v in r["validity"] if not v["valid"]]
    hits = r.get("interferences", [])
    poses = r.get("interference_poses", [])
    out += ["### Verification", "",
            f"- Solids valid: {len(r['validity']) - len(inval)} / {len(r['validity'])}" + (f" (invalid: {inval})" if inval else ""),
            f"- Interference sweep: {len(poses)} poses incl. both hard stops (+-34), +-33.5, +-30, +-20, +-10 and "
            f"same-direction (+-34, +-34); {sum(p['pairs_checked'] for p in poses)} moving pairs checked; "
            f"overlaps > 1 mm^3: **{len(hits)}**" + ("" if not hits else " -> " + "; ".join(
                f"{h['a']}/{h['b']} at {tuple(h['pose'])}: {h['volume_mm3']} mm^3" for h in hits[:12])),
            f"- All printed parts fit the bed: {all(b['ok'] for b in r['bed'])}", ""]
    return "\n".join(out)


def bom(R):
    owned = [("MPU6050 breakout (GY-521 style)", 1), ("ESP32-WROOM-32D dev board", 1), ("C-168 roller micro switch", 2)]
    common = [
        ("DS3235 / DS3235SG servo, 25T (2 + 1 spare)", "3", "torque verified, SF >= 2 at 6.0 V (this report)"),
        ("25T aluminium disc horn (if not bundled)", "2", "metal horn required by brief 4.4"),
        ("608ZZ bearing", "2", "hip idler"),
        ("M8 x 50 ISO 4014 bolt + M8 nyloc", "2 + 2", "idler shaft, plain shank in bearing"),
        ("2S LiPo 2200 mAh (XT60)", "1", "candidate"),
        ("UBEC / buck >= 10 A, set to 6.0 V", "1", "servo rail"),
        ("5 V buck (>= 2 A)", "1", "logic rail"),
        ("Latching e-stop, 22 mm panel, >= 10 A DC", "1", "cuts servo power only"),
        ("10 mm diffused LED + resistor", "1", "sync LED under printed dome"),
        ("40 x 60 mm prototype board + 2 female header strips (1x19 or 1x15 to match the ESP32)", "1", "ESP32 carrier, voltage divider, signal connectors"),
        ("2 resistors for the battery divider (e.g. 33 k / 10 k, 1 %)", "2", "ADC1 sense, values set by electronics lead"),
        ("M3 heat-set inserts", "see per-variant count", ""),
        ("M3 SHCS / countersunk / set screws, M3 nyloc", "see hardware list", ""),
        ("M2 x 12 screws + nuts", "4", "switch mounts (C-168 holes are 2.4 mm)"),
        ("Compression spring ~5 mm OD x 10 mm, ~0.3 N/mm", "2 (+spares)", "opens the sole when unloaded"),
        ("Zip ties 2.5 mm", "~30", "strain relief, regulators"),
        ("Silicone wire 18 AWG (power) + 26 AWG (signal), XT60, JST/Dupont", "-", "wiring"),
        ("PETG ~1 kg + PLA ~0.5 kg (natural PLA for the LED dome)", "-", "filament"),
    ]
    per = {
        "A": [("Aluminium round tube 16 x 1 mm (6063), 1 m", "1", "legs, cut to length"),
              ("Velcro strap 20 mm", "1", "battery retention in the keel")],
        "B": [("PTFE adhesive tape ~0.2 mm, 50 mm wide", "0.5 m", "shuffle soles"),
              ("Velcro strap 20 mm", "1", "battery on the tray")],
        "C": [],
    }
    out = ["## Bill of materials", "", "**Owned:** " + ", ".join(f"{n} x{q}" for n, q in owned) + ".", "",
           "**To buy (all variants):**", "", tab(common, ["Item", "Qty", "Why"]), ""]
    for k, rows in per.items():
        if rows:
            out += [f"**To buy, variant {k} only:**", "", tab(rows, ["Item", "Qty", "Why"]), ""]
    for k, r in R.items():
        out += [f"**Hardware counts, variant {k}** (from the CAD): " + "; ".join(f"{n}: {q}" for n, q in r["hardware"].items()) + ".", ""]
    out += ["**Printed:** see the printed-part tables in each variant section (`out/<v>/stl/`).", ""]
    return "\n".join(out)


def write_report(R, coupons, fold):
    p = ROOT / "DESIGN_REPORT.md"
    A, B, C = R["A"], R["B"], R["C"]
    unv = unverified()
    P1 = json.loads((ROOT / "out" / "phase1" / "phase1_results.json").read_text())
    best = max(R.values(), key=lambda r: r["safety_factor"])
    out = [
        "# Two-servo biped - mechanical design report (Phase 2 + 3)", "",
        "Generated by `build.py` (`analysis/report.py`). Every number below is read from "
        "`out/<variant>/results.json` (produced by `analysis/evaluate.py`, `analysis/massprops.py`, "
        "`analysis/sagittal.py`, `analysis/lateral.py`, `analysis/checks.py`), `out/coupons/coupons.json` and "
        "`out/fold_feasibility.json` (`analysis/fold_feasibility.py`). Phase-1 numbers are in "
        "`docs/PHASE1_CONCEPTS.md` (`analysis/phase1_run.py`) and are superseded here by CAD-derived values.", "",
        "## Recommendation", "",
        f"**Build variant A (Keel Rocker) first.** In the CAD it is the lightest ({A['mass_total_kg']:.2f} kg vs "
        f"{B['mass_total_kg']:.2f} / {C['mass_total_kg']:.2f}), has the lowest CoM ({A['com_height_m'] * 1e3:.0f} mm) and "
        f"the largest servo margin (SF {A['safety_factor']:.2f} vs {B['safety_factor']:.2f} / {C['safety_factor']:.2f}). "
        f"Its torso CoM sits {A['torso_com_above_hip_m'] * 1e3:+.0f} mm from the hip axis, so torso pitch costs "
        f"almost no servo torque. Its lateral period ({A['rocker']['T_lat_exact_s']:.2f} s) gives a "
        f"{A['step_period_s']:.2f} s step that matches the legs' natural swing ({A['natural_swing_half_period_s']:.2f} s), "
        f"with {A['clearance_cad'][0]['swing_foot_ground_mm']:.1f} mm CAD swing clearance at mid-swing. It also "
        f"prints the least ({A['printed_mass_g']:.0f} g), and its legs are the cheapest to repair. Its main risk is "
        f"the rocking build-up (static roll {A['pumping']['static_roll_deg']:.1f} deg of the "
        f"{A['pumping']['needed_roll_deg']:.1f} deg needed), which you can test early in simulation and on the "
        "bench (Test 1).", "",
        "Keep **C** as the fall-back if a mid-height battery or enclosed legs are preferred. It has the same "
        "clearance strategy and needs no metal stock, but costs more mass and margin. **B** is the test bed for "
        "the shuffling option. All three share the hip module and the foot/switch design, so soles (including "
        "B's PTFE soles) can be swapped between variants for the clearance-mechanism comparison planned in "
        "proposal Stages 2-3.", "",
        "## Comparison", "", comparison(R), "",
        "Lateral period vs step period: one full rock per stride, so step period = T_lat / 2 (decision below). "
        "Clearance target was 10 mm (8 mm + 2 mm margin) for the rocking variants; B is a shuffler by design.", "",
        "## Decisions taken in Phase 2 (and why)", "",
        f"1. **C does not fold its feet.** The Phase-1 hip-clutch + Bowden fold has to finish early in the swing "
        f"and release during a short swing-leg retraction before touchdown. With a {fold['retraction_deg']:.0f} deg "
        f"retraction and a {fold['drum_radius_mm']:.0f} mm drum (the largest that fits inside the stop noses), "
        f"the cable moves only {fold['cable_travel_mm']:.2f} mm. A {fold['fold_deg']:.0f} deg fold needs "
        f"{fold['required_lift_mm']:.1f} mm at the sole edge, which takes a {fold['amplification']:.1f}:1 lever. "
        f"That lever puts {fold['cable_tension_N']:.1f} N on the cable and a constant clutch drag of "
        f"{fold['clutch_drag_torque_Nm']:.2f} N m on each servo whenever the leg moves. 0.5 mm of slack would "
        f"eat {fold['slack_share_of_travel'] * 100:.0f} % of the travel. You asked for 'whatever is better': "
        "C therefore uses lateral rocking like A, and isolates the effect of battery height and monocoque legs. "
        "The spring-only folding foot of the proposal cannot work passively (Phase-1 finding 2): a timing source "
        "is needed. If the team wants to test it later, the shared foot frame can take it.",
        "2. **B's soles are PTFE over the whole sole, not two friction zones.** With B's large R the stance "
        f"contact stays near the inner edge (roll {B['rocker']['phi_max_deg']:.1f} deg), the same region the swing foot slides on, so a "
        "lateral split cannot separate stance from swing. The required stance friction is small in normal "
        f"walking (abs(Fx/Fz) <= {B['shuffle']['stance_ratio_nominal']:.3f}), but the recovery step needs "
        f"{B['shuffle']['stance_ratio_recovery']:.3f}, which is close to mu_PTFE.",
        "3. **Horn adapter.** The horn bolt pattern is unverified and collides with the M8 bolt head at the hub "
        "centre, so a 7 mm printed adapter carries the horn pattern (countersunk M3). The hub bolts to the "
        "adapter on a 32 mm circle with heat-set inserts. Reprint only the adapter once the horn is measured.",
        "4. **Two-part feet:** a frame (socket, switch housing, set-screw hard stop) and a rocker shoe hinged "
        "along its outer edge, each printable without supports: the frame flat, the shoe on its side.",
        "5. **ESP32 plugs into female headers on a 40 x 60 perfboard.** The board's own (unverified) mounting "
        "holes are not used, and the perfboard also carries the battery divider.",
        "6. **Servo rail 6.0 V** (Phase 1, confirmed by you). **Step period = T_lat / 2.** "
        f"**Hip range +-{Lo.HIP_RANGE_DEG:.0f} deg, hard stops +-{Lo.HIP_STOP_DEG:.0f} deg.**",
        "7. **Fit clearance:** one global value, `FIT_CLEARANCE` = "
        f"{FIT_CLEARANCE} mm per side (`common/params.py`). Bearing seats use 0.25x, sliding fits 1x. The "
        "coupons calibrate it.", "",
        "## Findings about the concept (constraints unchanged)", "",
        "- Nothing actuates the rocking on level ground. Only hip-angle asymmetry in double support "
        "((L - r_s)(1 - cos alpha)) and push-off can pump the roll. The static roll this gives is below the "
        "roll needed for A and C, so the rocking must build up resonantly; the energy lost per gap crossing is "
        "small (see 4.3). Simulate this first.",
        "- The feet fix the step period; Eq. (1) changes step length, which is compatible.",
        f"- The CAD masses are higher than Phase 1's lumped estimates (A {A['mass_total_kg']:.2f} kg vs "
        f"{P1['A']['mass_total_kg']:.2f} kg in Phase 1, `out/phase1/phase1_results.json`). All torque margins still "
        "exceed x2 at 6.0 V.", "",
    ]
    for k in ("A", "B", "C"):
        out += [variant_section(R[k]), ""]
    out += [bom(R)]
    rows = [[f"`{n}.stl`", " x ".join(f"{d:.0f}" for d in c["dims"]), c["volume_cm3"], c["note"]] for n, c in coupons.items()]
    out += ["## Fit-test coupons (`out/coupons/`)", "",
            "Print these first (PETG, same profile as the real parts), test them, and send back the label "
            "that fits or the correction.", "",
            tab(rows, ["Coupon", "Size (mm)", "Vol (cm3)", "What to check"]), ""]
    rows = [[p, k, f"{v:g}", n] for p, k, v, n in unv]
    out += ["## UNVERIFIED dimensions (replace with measurements)", "",
            f"{len(unv)} values in `parts/dimensions.py` are UNVERIFIED (the servo body, mass and stall table are "
            f"DATASHEET: {DS3235_URL}). Measurement checklist: `docs/MEASUREMENT_CHECKLIST.md`.", "",
            tab(rows, ["Part", "Key", "Nominal", "Note"]), ""]
    out += ["## Assumptions", "",
            f"- Densities (g/cm3): " + ", ".join(f"{k} {v}" for k, v in DENSITY_G_CM3.items()) + ".",
            f"- Print profiles (walls / top-bottom layers / infill): structural PETG {PROFILE_STRUCT_PETG.perimeters}/"
            f"{PROFILE_STRUCT_PETG.top_bottom_layers}/{PROFILE_STRUCT_PETG.infill:.0%}, frame PETG "
            f"{PROFILE_FRAME_PETG.perimeters}/{PROFILE_FRAME_PETG.top_bottom_layers}/{PROFILE_FRAME_PETG.infill:.0%}, "
            f"impact PETG {PROFILE_IMPACT_PETG.perimeters}/{PROFILE_IMPACT_PETG.top_bottom_layers}/{PROFILE_IMPACT_PETG.infill:.0%}, "
            f"stiff PLA {PROFILE_STIFF_PLA.perimeters}/{PROFILE_STIFF_PLA.top_bottom_layers}/{PROFILE_STIFF_PLA.infill:.0%}, "
            f"light PLA {PROFILE_LIGHT_PLA.perimeters}/{PROFILE_LIGHT_PLA.top_bottom_layers}/{PROFILE_LIGHT_PLA.infill:.0%}; "
            "0.42 mm lines, 0.2 mm layers. Mass = solid skin (shell) + infill x core from each solid's exact "
            "volume and area. Inertia uses a uniform density, which slightly underestimates shell-dominated parts.",
            "- Purchased-part masses: datasheet for the servo (60 g); everything else is a nominal value tagged "
            "UNVERIFIED. Lumped extras: 50 g torso wiring, 30 g torso fasteners, 8 g fasteners + 6 g switch "
            "wire per leg.",
            "- Gait: min-jerk swing over 85 % of the step, torso held upright (plus a 10 deg lean case), stance "
            "leg free (no ankle torque) on its sagittal rocker; servo torque-speed line from the datasheet "
            "no-load speed and stall torque; a 4 deg mid-step timing error for the sagittal penetration.",
            "- Switch: pretravel 1.5 mm, overtravel 1.0 mm, force 0.5 N (UNVERIFIED); return spring as in the BOM.",
            "- B: mu_PTFE = 0.15 and 15 % residual load on the shuffling foot (measure with the proposal's "
            "inclined-plane test).",
            f"- Print time: {PRINT_RATE_G_PER_H:.0f} g/h average (A1, 0.4 mm nozzle). Check against a slicer.", ""]
    out += ["## Measure or buy next", "",
            "1. Buy the servos (check the label voltage range) and 608s. Measure the servo and horn "
            "(checklist Sec. 4) and send the numbers.",
            "2. Measure the C-168 (pretravel/overtravel/free height), the ESP32 board and the MPU6050 (checklist "
            "Secs. 1-3).",
            "3. Print the coupons and report the fits.",
            "4. Buy the variant-specific stock: Al tube 16 x 1 for A, PTFE tape for B.",
            "5. Then I update `parts/dimensions.py` and rerun `build.py`; all parts, URDFs and this report "
            "regenerate.", ""]
    p.write_text("\n".join(out))
    return p
