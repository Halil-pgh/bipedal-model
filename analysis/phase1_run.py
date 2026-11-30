"""Phase-1 first-pass calculations for the three concepts.

Run:  .venv/bin/python -m analysis.phase1_run
Writes: out/phase1/phase1_results.json and out/phase1/phase1_tables.md

Every number quoted in PHASE1_CONCEPTS.md comes from this script.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from analysis.concepts import CONCEPTS
from analysis.lateral import Frontal, design_rocker, pumping_roll
from analysis.sagittal import (SagittalParams, natural_swing_half_period,
                               simulate_step, speed_utilisation, static_hold,
                               suspended_swing, suspended_swing_peak)
from common.params import G, PRINT_RATE_G_PER_H, SERVO_SAFETY_FACTOR_MIN
from parts.dimensions import SERVO, servo_stall_Nm

OUT = Path(__file__).resolve().parents[1] / "out" / "phase1"

SERVO_V = 6.0               # DECISION: servo rail regulated to 6.0 V (see report)
CLEAR_TARGET = 0.010        # 8 mm requirement + 2 mm margin
TIMING_ERR = np.radians(4)  # swing/stance mid-step timing error for sagittal penetration
LEAN_CASE = np.radians(10)  # torso lean case for the nominal step
HOLD_LEAN = np.radians(15)  # static hold: lean at the safe-stop limit
HOLD_SWING = np.radians(20)
FOLD_DEG = 10.0             # concept C sole fold angle
#: nominal stall ratings of OTHER servo classes, for the "is a smaller servo
#: enough?" check only (class labels, not datasheet values of a specific part)
CLASS_CHECK_KGCM = {"MG996R class (~10 kg cm)": 10.0, "20 kg cm class": 20.0}
MU_PTFE = 0.15              # ASSUMPTION, to be measured (proposal 7.1 incline test)
MU_RUBBER = 0.6             # ASSUMPTION
SHUFFLE_RESIDUAL = 0.15     # ASSUMPTION: fraction of weight left on a shuffling foot


def folded_clearance(m, h, I, rd, phi, fold_deg, foot_w):
    """Swing-foot clearance when its sole is folded up about its OUTER edge."""
    fr = Frontal(m, h, I, rd.R, rd.y_in, rd.y_out)
    right, left = fr._feet()
    # hinge at left foot outer edge (most negative y)
    k = np.argmin(left[:, 0]); H = left[k]
    a = np.radians(fold_deg)
    # rotate about the hinge so the inner edge (larger y than the hinge) moves UP
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    folded = (left - H) @ rot.T + H
    s, c = np.sin(phi), np.cos(phi)
    zr = -s * right[:, 0] + c * right[:, 1]
    zl = -s * folded[:, 0] + c * folded[:, 1]
    zC = -zr.min()
    return zC + zl.min(), folded


def run():
    OUT.mkdir(parents=True, exist_ok=True)
    stall = servo_stall_Nm(SERVO_V)
    results = {}
    for key, make in CONCEPTS.items():
        k = make()
        r = k.robot
        tor, lL, lR, wh = r.group("torso"), r.group("leg_L"), r.group("leg_R"), r.whole()
        L = k.L * 1e-3
        sp = SagittalParams(
            L=L, r_s=k.r_s * 1e-3,
            m_l=lL.mass_kg, d_l=L - lL.com_m[2], I_l=lL.I_com_kgm2[1, 1],
            m_t=tor.mass_kg, l_t=tor.com_m[2] - L, I_t=tor.I_com_kgm2[1, 1])
        T_nat = natural_swing_half_period(sp)
        T_step_target = T_nat
        m, h, Ixx = wh.mass_kg, wh.com_m[2], wh.I_com_kgm2[0, 0]

        rd = design_rocker(m, h, Ixx, 2 * T_step_target, k.d_leg * 1e-3, k.foot_w * 1e-3,
                           CLEAR_TARGET, k.clearance_mode)
        T_step = rd.T_exact / 2
        alpha = np.radians(k.alpha_deg)
        T_sw = 0.85 * T_step

        # sagittal penetration from a mid-step timing error (rocker reduces it)
        sag_pen = (L - sp.r_s) * (1 - np.cos(TIMING_ERR))
        clear_rock = rd.clearance
        clear_fold = None
        if key == "C":
            clear_fold, _ = folded_clearance(m, h, Ixx, rd, rd.phi_max, FOLD_DEG, k.foot_w * 1e-3)
        clear_total = (clear_fold if clear_fold is not None else clear_rock) - sag_pen

        # pumping authority: one leg vertical, other at alpha, in double support
        dz = (L - sp.r_s) * (1 - np.cos(alpha))
        pump = pumping_roll(m, h, Ixx, rd, dz)

        # ---------- torque cases ----------
        cases = {}
        st = simulate_step(sp, alpha, T_sw, psi=0.0)
        cases["nominal step"] = (st.peak_swing, st.peak_stance)
        st_lean = simulate_step(sp, alpha, T_sw, psi=LEAN_CASE)
        cases["nominal step, torso lean 10 deg"] = (st_lean.peak_swing, st_lean.peak_stance)
        fast = simulate_step(sp, np.radians(20), 0.30, psi=0.0)
        cases["recovery step 40 deg in 0.30 s"] = (fast.peak_swing, fast.peak_stance)
        susp = suspended_swing_peak(sp, np.radians(40), 0.30)
        cases["suspended swing 40 deg in 0.30 s (Test 1)"] = (susp, 0.0)
        hold = static_hold(sp, HOLD_LEAN, HOLD_SWING)
        cases["static hold: lean 15 deg + swing leg at 20 deg"] = (0.0, hold)
        peak = max(max(v) for v in cases.values())
        sf = stall / peak
        w0 = np.radians(60) / SERVO["speed_s60_6V"].value
        tau_s, qd_s = suspended_swing(sp, np.radians(40), 0.30)
        speed = {
            "suspended swing 40 deg / 0.30 s": speed_utilisation(tau_s, qd_s, stall, w0),
            "recovery step, swing servo": speed_utilisation(fast.tau_swing, fast.dtheta2, stall, w0),
            "recovery step, stance servo": speed_utilisation(fast.tau_stance, fast.dtheta1, stall, w0),
            "nominal step, swing servo": speed_utilisation(st.tau_swing, st.dtheta2, stall, w0),
        }

        shuffle = None
        if key == "B":
            N_sw = SHUFFLE_RESIDUAL * m * G
            drag_tau = MU_PTFE * N_sw * L
            shuffle = dict(drag_torque_Nm=drag_tau, stance_friction_ratio_max=st.max_friction_ratio,
                           mu_rubber=MU_RUBBER, mu_ptfe=MU_PTFE, slip_margin=MU_RUBBER / st.max_friction_ratio)

        foot_len = 2 * k.r_s * np.sin(alpha + np.radians(5)) + 24
        printed = r.printed_mass_g()
        res = dict(
            name=k.name, swing_strategy=k.swing_strategy, leg_structure=k.leg_structure,
            mass_layout=k.mass_layout,
            mass_total_kg=m, com_height_m=h, com_xyz_m=wh.com_m.tolist(),
            I_whole_kgm2=wh.I_com_kgm2.tolist(),
            torso=dict(mass_kg=tor.mass_kg, com_above_hip_m=sp.l_t, I_kgm2=tor.I_com_kgm2.tolist()),
            leg=dict(mass_kg=lL.mass_kg, com_below_hip_m=sp.d_l, I_kgm2=lL.I_com_kgm2.tolist()),
            leg_R_check_mass_kg=lR.mass_kg,
            natural_swing_half_period_s=T_nat,
            rocker=dict(R_m=rd.R, R_minus_h_m=rd.R - h, y_in_m=rd.y_in, y_out_m=rd.y_out,
                        y_contact_m=rd.y_contact, phi_max_deg=np.degrees(rd.phi_max),
                        T_lat_small_s=rd.T_small, T_lat_exact_s=rd.T_exact,
                        gap_restitution=rd.restitution, note=rd.note),
            step_period_s=T_step, swing_time_s=T_sw, alpha_deg=k.alpha_deg,
            step_length_m=2 * L * np.sin(alpha), speed_m_s=2 * L * np.sin(alpha) / T_step,
            clearance=dict(rocking_mm=clear_rock * 1e3,
                           folded_mm=None if clear_fold is None else clear_fold * 1e3,
                           sagittal_timing_penetration_mm=sag_pen * 1e3,
                           net_mm=clear_total * 1e3),
            pumping=dict(dz_mm=dz * 1e3, static_roll_deg=np.degrees(pump),
                         needed_roll_deg=np.degrees(rd.phi_max)),
            torque_cases_Nm={c: dict(swing=v[0], stance=v[1]) for c, v in cases.items()},
            peak_torque_Nm=peak, stall_torque_Nm=stall, servo_voltage=SERVO_V,
            speed_utilisation=speed, servo_noload_speed_rad_s=w0,
            class_check_sf={n: v * 9.80665 / 100 / peak for n, v in CLASS_CHECK_KGCM.items()},
            safety_factor=sf, sf_ok=bool(sf >= SERVO_SAFETY_FACTOR_MIN),
            nominal_min_Fz_N=st.min_Fz, nominal_stance_friction_ratio=st.max_friction_ratio,
            stance_rate_rad_s=st.dtheta1_0,
            shuffle=shuffle,
            foot_length_mm=foot_len, foot_width_mm=k.foot_w,
            printed_mass_g=printed, print_time_h=printed / PRINT_RATE_G_PER_H,
            n_components=len(r.components),
            components=[dict(group=g, name=n, mass_g=mg, x=x, y=y, z=z, source=s)
                        for g, n, mg, x, y, z, s in r.table()],
        )
        results[key] = res

    (OUT / "phase1_results.json").write_text(json.dumps(results, indent=2, default=float))
    (OUT / "phase1_tables.md").write_text(tables_md(results))
    splice_into_doc(tables_md(results))
    print(tables_md(results))
    return results


DOC = Path(__file__).resolve().parents[1] / "docs" / "PHASE1_CONCEPTS.md"
BEGIN, END = "<!-- BEGIN PHASE1_TABLES -->", "<!-- END PHASE1_TABLES -->"


def splice_into_doc(md: str):
    """Keep the tables in docs/PHASE1_CONCEPTS.md identical to the script output."""
    if not DOC.exists():
        return
    s = DOC.read_text()
    if BEGIN in s and END in s:
        a, b = s.index(BEGIN) + len(BEGIN), s.index(END)
        DOC.write_text(s[:a] + "\n" + md + s[b:])


def tables_md(R):
    keys = list(R)
    f = lambda v, p=2: f"{v:.{p}f}"  # noqa: E731
    rows = [
        ("Total mass (kg)", lambda r: f(r["mass_total_kg"], 2)),
        ("CoM height h (mm)", lambda r: f(r["com_height_m"] * 1e3, 0)),
        ("Torso mass (kg) / CoM above hip (mm)", lambda r: f"{r['torso']['mass_kg']:.2f} / {r['torso']['com_above_hip_m']*1e3:+.0f}"),
        ("One leg mass (kg) / CoM below hip (mm)", lambda r: f"{r['leg']['mass_kg']:.3f} / {r['leg']['com_below_hip_m']*1e3:.0f}"),
        ("Frontal inertia I_xx about CoM (kg m^2)", lambda r: f(r["I_whole_kgm2"][0][0], 4)),
        ("Leg natural swing half-period (s)", lambda r: f(r["natural_swing_half_period_s"], 3)),
        ("Rocker radius R (mm) / R - h (mm)", lambda r: f"{r['rocker']['R_m']*1e3:.0f} / {r['rocker']['R_minus_h_m']*1e3:.0f}"),
        ("Foot lateral span y_in..y_out (mm)", lambda r: f"{r['rocker']['y_in_m']*1e3:.0f}..{r['rocker']['y_out_m']*1e3:.0f}"),
        ("Roll amplitude needed (deg)", lambda r: f(r["rocker"]["phi_max_deg"], 1)),
        ("Lateral period small-angle / exact (s)", lambda r: f"{r['rocker']['T_lat_small_s']:.2f} / {r['rocker']['T_lat_exact_s']:.2f}"),
        ("Step period = T_lat/2 (s)", lambda r: f(r["step_period_s"], 2)),
        ("Step length (mm) / speed (m/s)", lambda r: f"{r['step_length_m']*1e3:.0f} / {r['speed_m_s']:.2f}"),
        ("Swing clearance: rocking (mm)", lambda r: f(r["clearance"]["rocking_mm"], 1)),
        ("Swing clearance: with folded sole (mm)", lambda r: "-" if r["clearance"]["folded_mm"] is None else f(r["clearance"]["folded_mm"], 1)),
        ("Sagittal timing penetration, 4 deg (mm)", lambda r: f(r["clearance"]["sagittal_timing_penetration_mm"], 1)),
        ("Net mid-swing clearance (mm)", lambda r: f(r["clearance"]["net_mm"], 1)),
        ("Pumping: static roll from hip asymmetry (deg)", lambda r: f(r["pumping"]["static_roll_deg"], 1)),
        ("Peak hip torque, all cases (N m)", lambda r: f(r["peak_torque_Nm"], 2)),
        ("Stall @ 6.0 V (N m) / safety factor", lambda r: f"{r['stall_torque_Nm']:.2f} / {r['safety_factor']:.2f}"),
        ("SF if MG996R class (~10 kg cm) / 20 kg cm class", lambda r: " / ".join(f"{v:.2f}" for v in r["class_check_sf"].values())),
        ("Servo speed use, worst case (req/avail)", lambda r: f(max(r["speed_utilisation"].values()), 2)),
        ("Gap impact restitution (per crossing)", lambda r: f(r["rocker"]["gap_restitution"], 3)),
        ("Foot length x width (mm)", lambda r: f"{r['foot_length_mm']:.0f} x {r['foot_width_mm']:.0f}"),
        ("Printed mass (g) / print time est. (h)", lambda r: f"{r['printed_mass_g']:.0f} / {r['print_time_h']:.0f}"),
    ]
    out = ["| Quantity | " + " | ".join(f"{k}: {R[k]['name']}" for k in keys) + " |",
           "|---|" + "---|" * len(keys)]
    for label, fn in rows:
        out.append(f"| {label} | " + " | ".join(fn(R[k]) for k in keys) + " |")
    out.append("")
    out.append("Torque cases (N m, swing / stance servo):")
    out.append("")
    cases = list(R[keys[0]]["torque_cases_Nm"])
    out.append("| Case | " + " | ".join(keys) + " |")
    out.append("|---|" + "---|" * len(keys))
    for c in cases:
        out.append(f"| {c} | " + " | ".join(
            f"{R[k]['torque_cases_Nm'][c]['swing']:.2f} / {R[k]['torque_cases_Nm'][c]['stance']:.2f}"
            for k in keys) + " |")
    if R.get("B", {}).get("shuffle"):
        s = R["B"]["shuffle"]
        out.append("")
        out.append(f"B shuffle: swing-foot drag torque {s['drag_torque_Nm']:.3f} N m; "
                   f"max stance |Fx/Fz| {s['stance_friction_ratio_max']:.3f} vs mu_rubber {s['mu_rubber']} "
                   f"(margin x{s['slip_margin']:.1f}).")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    run()
