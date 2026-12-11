"""Numbers and plot data for the variant-A derivation document
(docs/A_keel_derivation/).

The document derives every model of the Keel Rocker step by step. This script
reads the CAD-derived results (out/A/results.json, written by build.py),
re-evaluates every formula the document writes down, checks each one against
the value the build pipeline stored and against independent numerical
methods, and writes

  docs/A_keel_derivation/generated/numbers.tex  \\DefVal{key}{value} macros
  docs/A_keel_derivation/generated/*.csv        pgfplots data
  docs/A_keel_derivation/generated/checks.json  cross-check log

No number in the document is typed by hand: they all come from here.

Run:  .venv/bin/python -m analysis.derivation_A
SI units inside, converted only when written.
"""
from __future__ import annotations

import datetime
import json
import math
import subprocess
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq, minimize_scalar

from analysis import evaluate as EV
from analysis.lateral import Frontal, R_for_period
from analysis.sagittal import (SagittalParams, _derive, _pargs, min_jerk,
                               natural_swing_half_period, simulate_step,
                               speed_utilisation, static_hold, suspended_swing)
from common.params import (DENSITY_G_CM3, G, PROFILE_FRAME_PETG,
                           SERVO_SAFETY_FACTOR_MIN, SWING_CLEARANCE_TARGET)
from designs.A_keel import params as PA
from designs.shared import layout as Lo
from parts.dimensions import C168, SERVO, servo_stall_Nm, unverified

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "out" / "A" / "results.json"
OUT = ROOT / "docs" / "A_keel_derivation" / "generated"

VALS: dict[str, str] = {}
CHECKS: list[dict] = []


def put(key: str, value: float, nd: int = 3):
    """Store a value with ``nd`` decimals (for \\DefVal)."""
    if key in VALS:
        raise KeyError(f"duplicate key {key}")
    VALS[key] = f"{value:.{nd}f}"


def puts(key: str, text: str):
    VALS[key] = text


def putsci(key: str, value: float, nd: int = 1):
    """Scientific notation, typeset by siunitx (e.g. 3.5e-09)."""
    VALS[key] = f"{value:.{nd}e}"


def check(name: str, ours: float, ref: float, rtol: float = 1e-6, atol: float = 0.0,
          key: str | None = None):
    ok = bool(abs(ours - ref) <= atol + rtol * abs(ref))
    if key:
        VALS[f"chk_{key}"] = str(len(CHECKS) + 1)
    CHECKS.append(dict(name=name, ours=float(ours), ref=float(ref),
                       rel_err=float(abs(ours - ref) / abs(ref)) if ref else None, ok=ok))
    if not ok:
        raise AssertionError(f"{name}: {ours!r} vs {ref!r}")


def csv(name: str, header: list[str], cols):
    arr = np.column_stack(cols)
    np.savetxt(OUT / f"{name}.csv", arr, delimiter=",", header=",".join(header),
               comments="", fmt="%.6g")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    r = json.loads(RES.read_text())
    rk = r["rocker"]

    # ------------------------------------------------------------------ inputs
    put("g", G, 2)
    put("L_mm", Lo.L, 0)
    put("LEGY_mm", Lo.LEG_Y, 1)
    put("alpha_deg", PA.ALPHA_DEG, 0)
    put("rs_mm", PA.R_S, 0)
    put("footW_mm", PA.FOOT_W, 0)
    put("footLen_mm", PA.FOOT_LEN, 0)
    put("height_mm", r["height_mm"], 0)
    put("width_mm", r["width_mm"], 0)
    put("battery_z_mm", r["battery_z_mm"], 0)
    put("printed_g", r["printed_mass_g"], 0)
    put("clear_req_mm", SWING_CLEARANCE_TARGET, 0)
    put("clear_target_mm", EV.CLEAR_TARGET * 1e3, 0)
    put("sf_min", SERVO_SAFETY_FACTOR_MIN, 0)
    put("timing_err_deg", EV.TIMING_ERR_DEG, 0)
    put("lean_deg", EV.LEAN_DEG, 0)
    put("hold_lean_deg", EV.HOLD_LEAN_DEG, 0)
    put("hold_swing_deg", EV.HOLD_SWING_DEG, 0)
    put("servo_V", EV.SERVO_V, 1)
    put("hip_range_deg", Lo.HIP_RANGE_DEG, 0)
    put("hip_stop_deg", Lo.HIP_STOP_DEG, 0)
    for k in ("PLA", "PETG", "AL6063", "STEEL"):
        put(f"rho_{k}", DENSITY_G_CM3[k], 2)
    puts("n_unverified", str(len(unverified())))
    puts("n_parts", str(len(r["parts"])))
    puts("n_lumped", str(len(r["lumped"])))

    # ------------------------------------------------------- 1 mass properties
    m = r["mass_total_kg"]
    h = r["com_height_m"]
    Ixx = r["I_whole_kgm2"][0][0]
    gt, gl, gr = r["groups"]["torso"], r["groups"]["leg_L"], r["groups"]["leg_R"]
    m_t, m_l = gt["mass_kg"], gl["mass_kg"]
    z_t, z_l = gt["com_m"][2], gl["com_m"][2]
    y_l = gl["com_m"][1]
    L = Lo.L * 1e-3
    put("m_kg", m, 4); put("m_g", m * 1e3, 0)
    put("mt_kg", m_t, 4); put("ml_kg", m_l, 4); put("mlR_kg", gr["mass_kg"], 4)
    put("zt_mm", z_t * 1e3, 2); put("zl_mm", z_l * 1e3, 2); put("yl_mm", y_l * 1e3, 1)
    put("com_y_mm", abs(r["com_m"][1]) * 1e3, 2)
    put("com_x_mm", abs(r["com_m"][0]) * 1e3, 1)
    put("h_mm", h * 1e3, 2); put("h_m", h, 5)
    put("Ixx", Ixx, 5); put("Ixx_e3", Ixx * 1e3, 2)
    # composite CoM (Eq. com)
    mt_zt = m_t * z_t
    ml_zl2 = m_l * z_l + gr["mass_kg"] * gr["com_m"][2]
    h_chk = (mt_zt + ml_zl2) / (m_t + m_l + gr["mass_kg"])
    check("composite CoM height", h_chk, h, rtol=1e-9, key="com")
    check("composite mass", m_t + m_l + gr["mass_kg"], m, rtol=1e-9)
    put("mt_zt", mt_zt * 1e3, 2); put("ml_zl2", ml_zl2 * 1e3, 2)
    put("sum_mz", (mt_zt + ml_zl2) * 1e3, 2); put("h_chk_mm", h_chk * 1e3, 2)
    # composite I_xx by the parallel-axis theorem
    G_whole = np.array(r["com_m"])
    Ixx_c = 0.0
    terms = {}
    for name, gg in (("t", gt), ("l", gl), ("r", gr)):
        c = np.array(gg["com_m"]) - G_whole
        own = gg["I_kgm2"][0][0]
        shift = gg["mass_kg"] * (c[1] ** 2 + c[2] ** 2)
        terms[name] = (own, shift)
        Ixx_c += own + shift
    check("composite roll inertia (parallel axis)", Ixx_c, Ixx, rtol=1e-9, key="ixx")
    put("Ixx_t_own", terms["t"][0] * 1e3, 3); put("Ixx_t_sh", terms["t"][1] * 1e3, 3)
    put("Ixx_l_own", terms["l"][0] * 1e3, 3); put("Ixx_l_sh", terms["l"][1] * 1e3, 3)
    put("Ixx_c_e3", Ixx_c * 1e3, 2)
    l_t = z_t - L
    d_l = L - z_l
    check("torso CoM above hip", l_t, r["torso_com_above_hip_m"], rtol=1e-9)
    check("leg CoM below hip", d_l, r["leg_com_below_hip_m"], rtol=1e-9)
    put("lt_mm", l_t * 1e3, 2); put("dl_mm", d_l * 1e3, 2)
    I_l = r["leg_I_pitch_kgm2"]; I_t = r["torso_I_pitch_kgm2"]
    put("Il", I_l, 5); put("Il_e3", I_l * 1e3, 2); put("It_e3", I_t * 1e3, 2)
    # printed-mass model example: the keel (frame PETG profile)
    keel = next(p for p in r["parts"] if p["name"] == "keel")
    pf = PROFILE_FRAME_PETG
    rho = DENSITY_G_CM3[pf.material] * 1e-3
    shell = min(keel["volume_mm3"], keel["area_mm2"] * pf.shell_mm)
    core = keel["volume_mm3"] - shell
    keel_m = rho * (shell + pf.infill * core)
    check("keel printed mass", keel_m, keel["mass_g"], rtol=1e-9)
    put("keel_V_cm3", keel["volume_mm3"] * 1e-3, 1); put("keel_A_cm2", keel["area_mm2"] * 1e-2, 1)
    put("pf_walls", pf.perimeters, 0); put("pf_tb", pf.top_bottom_layers, 0)
    put("pf_infill", pf.infill * 100, 0); put("pf_kappa", pf.infill, 2)
    put("pf_wall_mm", pf.wall_mm, 2); put("pf_skin_mm", pf.skin_mm, 2); put("pf_shell_mm", pf.shell_mm, 2); put("pf_shell_cm", pf.shell_mm / 10, 3)
    put("keel_As_cm3", keel["area_mm2"] * pf.shell_mm * 1e-3, 1)
    put("keel_shell_cm3", shell * 1e-3, 1); put("keel_core_cm3", core * 1e-3, 1)
    put("keel_g", keel_m, 1)
    put("keel_solid_g", rho * keel["volume_mm3"], 1)
    heavy = sorted(r["parts"], key=lambda p: -p["mass_g"])[:6]
    with open(OUT / "heaviest.tex", "w") as f:
        f.write("\\gdef\\kpRowsHeaviest{%\n")
        for p in heavy:
            nm = p["name"].replace("_", r"\_")
            src = p["source"].split(":")[0].replace("_", r"\_")
            f.write(f"\\texttt{{{nm}}} & {p['group'].replace('_', r'\_')} & {p['mass_g']:.1f} & "
                    f"{p['com_mm'][2]:.1f} & {src} \\\\\n")
        f.write("}\n")

    # --------------------------------------------- 2 frontal plane: geometry
    R = rk["R_mm"] * 1e-3
    y_in, y_out = rk["y_in_mm"] * 1e-3, rk["y_out_mm"] * 1e-3
    y_c = rk["y_contact_mm"] * 1e-3
    put("R_mm", R * 1e3, 2); put("R_m", R, 4)
    put("yin_mm", y_in * 1e3, 1); put("yout_mm", y_out * 1e3, 1); put("yc_mm", y_c * 1e3, 1)
    put("foot_shift_mm", (y_c - Lo.LEG_Y * 1e-3) * 1e3, 1)
    put("RmH_mm", (R - h) * 1e3, 2); put("RmH_m", R - h, 5)
    b_in, b_out = math.asin(y_in / R), math.asin(y_out / R)
    phi = math.asin(y_c / R)
    check("roll needed", math.degrees(phi), rk["phi_max_deg"], rtol=1e-9)
    put("bin_rad", b_in, 5); put("bin_deg", math.degrees(b_in), 3)
    put("bout_rad", b_out, 5); put("bout_deg", math.degrees(b_out), 3)
    put("phi_rad", phi, 5); put("phi_deg", math.degrees(phi), 3); put("phi_deg1", math.degrees(phi), 2)
    sag = R - math.sqrt(R ** 2 - y_in ** 2)
    put("sag_mm", sag * 1e3, 2); put("sag_rel_pct", sag / (R - h) * 100, 2)
    put("sag_T_pct", 0.5 * sag / (R - h) * 100, 2)
    fr = Frontal(m, h, Ixx, R, y_in, y_out)
    put("RgtH", 1 if R > h else 0, 0)
    put("R_over_h", R / h, 3)

    # ----------------------------------------- 3 small-angle rocking period
    num = m * G * (R - h)
    J0 = Ixx + m * h ** 2
    w2 = num / J0
    w = math.sqrt(w2)
    T_small = 2 * math.pi / w
    check("small-angle period", T_small, rk["T_lat_small_s"], rtol=1e-9)
    put("mh2", m * h ** 2, 5); put("J0", J0, 5); put("num_w", num, 4)
    put("w2", w2, 3); put("w", w, 4); put("T_small", T_small, 4); put("f_small", 1 / T_small, 4)
    put("kstiff", num, 3)

    # -------------------------------------- 4 natural leg swing & R sizing
    sp = SagittalParams(L=L, r_s=PA.R_S * 1e-3, m_l=m_l, d_l=d_l, I_l=I_l, m_t=m_t, l_t=l_t, I_t=I_t)
    I_hip = I_l + m_l * d_l ** 2
    mgd = m_l * G * d_l
    T_nat = math.pi * math.sqrt(I_hip / mgd)
    check("leg natural half period", T_nat, r["natural_swing_half_period_s"], rtol=1e-9)
    check("leg natural half period (repo fn)", natural_swing_half_period(sp), T_nat, rtol=1e-12)
    put("ml_dl2", m_l * d_l ** 2, 5); put("Ihip", I_hip, 5); put("mgd", mgd, 4)
    put("Tnat", T_nat, 4); put("Tlat_target", 2 * T_nat, 4)
    wt = 2 * math.pi / (2 * T_nat)
    R_star = h + wt ** 2 * J0 / (m * G)
    check("period-matched R", R_star, R_for_period(m, h, Ixx, 2 * T_nat), rtol=1e-12)
    check("period-matched R vs tuning history", R_star * 1e3,
          r["rocker_tuning_history"][-1]["R"], rtol=1e-9, key="rhist")
    put("w_target", wt, 4); put("w2_target", wt ** 2, 3)
    put("Rstar_mm", R_star * 1e3, 2); put("Rdiff_mm", (R_star - R) * 1e3, 2)

    # --------------------------------------------- 5 exact period, gap, energy
    T_ex = fr.period(phi)
    check("exact period", T_ex, rk["T_lat_exact_s"], rtol=1e-9)
    put("T_exact", T_ex, 4); put("T_exact3", T_ex, 3)
    put("T_gap_pct", (T_small - T_ex) / T_small * 100, 1)

    # independent time-domain integration of J phi'' + J'/2 phi'^2 + U' = 0
    def dU(p, e=1e-7):
        return (fr.U(p + e) - fr.U(p - e)) / (2 * e)

    def dJ(p, e=1e-7):
        return (fr.J(p + e) - fr.J(p - e)) / (2 * e)

    def rhs(t, y):
        p, pd = y
        return [pd, -(dU(p) + 0.5 * dJ(p) * pd ** 2) / fr.J(p)]

    ev = lambda t, y: y[0]  # noqa: E731
    ev.terminal, ev.direction = True, -1
    sol = solve_ivp(rhs, (0, 2.0), [phi, 0.0], events=ev, rtol=1e-11, atol=1e-13, max_step=1e-3)
    T_td = 4 * sol.t_events[0][0]
    check("exact period: time integration vs quadrature", T_td, T_ex, rtol=1e-4, key="td")
    put("T_td", T_td, 4); putsci("T_td_relerr", abs(T_td - T_ex) / T_ex)
    phidot0 = abs(sol.y_events[0][0][1])
    put("phidot0", phidot0, 4)

    E_rock = fr.U(phi) - fr.U(0.0)
    E_lin = 0.5 * m * G * (R - h) * phi ** 2
    put("E_rock_mJ", E_rock * 1e3, 2); put("E_lin_mJ", E_lin * 1e3, 2)
    check("kinetic energy at the gap vs potential drop", 0.5 * fr.J(1e-9) * phidot0 ** 2, E_rock, rtol=1e-4, key="egap")
    # gap-crossing restitution (Housner)
    hp = h - sag
    Jo = Ixx + m * (y_in ** 2 + hp ** 2)
    e = (Jo - 2 * m * y_in ** 2) / Jo
    check("gap restitution", e, rk["gap_restitution"], rtol=1e-12)
    put("hp_m", hp, 5); put("yin_m", y_in, 4)
    put("hp_mm", hp * 1e3, 2); put("Jo", Jo, 5); put("two_m_b2", 2 * m * y_in ** 2, 5)
    put("e_rest", e, 4); put("e2", e ** 2, 4); put("loss_pct", (1 - e ** 2) * 100, 2)
    put("loss_mJ", (1 - e ** 2) * E_rock * 1e3, 2)
    put("loss_stride_mJ", 2 * (1 - e ** 2) * E_rock * 1e3, 2)
    put("P_loss_mW", 2 * (1 - e ** 2) * E_rock / T_ex * 1e3, 2)
    # gap slope (V-shaped minimum)
    put("gap_slope", m * G * y_in, 3)

    # tip-over: maximum of U beyond the outer edge
    res = minimize_scalar(lambda p: -fr.U(p), bounds=(b_out, 0.8), method="bounded",
                          options={"xatol": 1e-10})
    phi_tip_num = res.x
    phi_tip = math.atan2(y_out, h - R * (1 - math.cos(b_out)))
    check("tip-over roll: closed form vs maximisation", phi_tip, phi_tip_num, rtol=1e-5, key="tip")
    dU_tip = fr.U(phi_tip) - fr.U(0.0)
    put("Rcos_out_mm", R * (1 - math.cos(b_out)) * 1e3, 2)
    put("tipden_mm", (h - R * (1 - math.cos(b_out))) * 1e3, 2)
    put("phi_tip_deg", math.degrees(phi_tip), 2)
    put("tip_ratio", phi_tip / phi, 2)
    put("dU_tip_mJ", dU_tip * 1e3, 1)
    put("tip_energy_ratio", dU_tip / E_rock, 1)

    # period vs amplitude (with / without the gap)
    fr_ng = Frontal(m, h, Ixx, R, 1e-7, y_out)
    amps = np.radians(np.concatenate([np.linspace(0.25, 3.0, 12), np.linspace(3.25, 14.0, 44)]))
    T_gap = [fr.period(a) for a in amps]
    T_ng = [fr_ng.period(a) for a in amps]
    csv("period_vs_amp", ["amp_deg", "T_gap", "T_nogap", "T_small"],
        [np.degrees(amps), T_gap, T_ng, np.full_like(amps, T_small)])
    put("T_nogap_phi", fr_ng.period(phi), 4)

    # potential curve
    ph = np.radians(np.linspace(-22, 22, 441))
    U0 = fr.U(0.0)
    Uc = np.array([fr.U(p) - U0 for p in ph]) * 1e3
    Ul = 0.5 * m * G * (R - h) * ph ** 2 * 1e3
    csv("potential", ["phi_deg", "U_mJ", "U_lin_mJ"], [np.degrees(ph), Uc, Ul])

    # ------------------------------------------------------ 6 swing clearance
    c_closed = R * (1 - math.cos(phi + b_in))
    c_approx = (y_c + y_in) ** 2 / (2 * R)
    check("clearance closed form vs model", c_closed, fr.clearance(phi), rtol=1e-9)
    check("clearance closed form vs results", c_closed * 1e3, r["clearance"]["rocking_model_mm"], rtol=1e-9)
    put("phib_rad", phi + b_in, 5); put("cos_phib", math.cos(phi + b_in), 6)
    put("c_mm", c_closed * 1e3, 2); put("c_approx_mm", c_approx * 1e3, 2)
    put("ycpyin_mm", (y_c + y_in) * 1e3, 1)
    eps = math.radians(EV.TIMING_ERR_DEG)
    pen = (L - sp.r_s) * (1 - math.cos(eps))
    check("timing penetration", pen * 1e3, r["clearance"]["sagittal_timing_penetration_mm"], rtol=1e-9)
    put("LmRs_mm", (L - sp.r_s) * 1e3, 0); put("pen_mm", pen * 1e3, 2)
    put("net_mm", (c_closed - pen) * 1e3, 2)
    put("net_margin_mm", (c_closed - pen) * 1e3 - SWING_CLEARANCE_TARGET, 2)
    # minimum roll that still gives the requirement after penetration
    need = SWING_CLEARANCE_TARGET * 1e-3 + pen
    phi_min = math.acos(1 - need / R) - b_in
    check("min roll for requirement", fr.clearance(phi_min) - pen, SWING_CLEARANCE_TARGET * 1e-3, rtol=1e-6)
    put("phi_min_deg", math.degrees(phi_min), 2)
    put("phi_margin_deg", math.degrees(phi - phi_min), 2)
    # maximum timing error at the design roll
    eps_max = math.acos(1 - (c_closed - SWING_CLEARANCE_TARGET * 1e-3) / (L - sp.r_s))
    put("eps_max_deg", math.degrees(eps_max), 1)
    cad = r["clearance_cad"]
    for i, k in enumerate(("mid", "plus", "minus")):
        put(f"cad_{k}_mm", cad[i]["swing_foot_ground_mm"], 2)
        put(f"cad_{k}_dist", cad[i]["swing_to_stance_foot_mm"], 1)
        put(f"cad_{k}_torso", cad[i]["lowest_torso_point_mm"], 0)
    put("cad_min_mm", min(c["swing_foot_ground_mm"] for c in cad), 2)
    hs = {round(x["q_deg"], 2): x for x in r["hard_stops"]}
    put("hs33_gap", hs[33.0]["gap_mm"], 3); put("hs3375_gap", hs[33.75]["gap_mm"], 3)
    put("hs34_gap", hs[34.0]["gap_mm"], 3); put("hs35_ov", hs[35.0]["overlap_mm3"], 1)
    put("hsm35_ov", hs[-35.0]["overlap_mm3"], 1)
    puts("n_valid", str(sum(1 for v in r["validity"] if v["valid"])))
    puts("n_solids", str(len(r["validity"])))
    puts("n_bed_ok", str(sum(1 for b in r["bed"] if b["ok"])))
    puts("n_bed", str(len(r["bed"])))
    puts("has_sweep", "yes" if "interferences" in r else "no")
    pc = np.radians(np.linspace(0, 8.0, 161))
    cl = np.array([fr.clearance(p) for p in pc]) * 1e3
    csv("clearance", ["phi_deg", "c_mm", "net_mm"], [np.degrees(pc), cl, cl - pen * 1e3])

    # ------------------------------------------------------- 7 pumping roll
    alpha = math.radians(PA.ALPHA_DEG)
    dz = (L - sp.r_s) * (1 - math.cos(alpha))
    check("pumping dz", dz * 1e3, r["pumping"]["dz_mm"], rtol=1e-9)
    fr_dz = Frontal(m, h, Ixx, R, y_in, y_out, dz_right=dz)
    pump = abs(fr_dz.static_roll())
    check("pumping static roll", math.degrees(pump), r["pumping"]["static_roll_deg"], rtol=1e-4)
    put("dz_mm", dz * 1e3, 2); put("pump_deg", math.degrees(pump), 2)
    put("pump_ratio_pct", pump / phi * 100, 0)
    put("E_pump_mJ", (fr.U(pump) - fr.U(0)) * 1e3, 2)

    def pump_at(a_rad):
        d = (L - sp.r_s) * (1 - math.cos(a_rad))
        return abs(Frontal(m, h, Ixx, R, y_in, y_out, dz_right=d).static_roll())
    put("pump20_deg", math.degrees(pump_at(math.radians(20))), 2)
    # The static weight shift as a start-up fallback: it exists only while the lever L - r_s is
    # long enough (the flat v2 sole, docs/REAL_WORLD_PLAN.md, gives up this fallback; the text
    # switches on static_pump_ok).
    p30 = pump_at(math.radians(30))
    put("pump30_deg", math.degrees(p30), 2)
    if p30 >= phi_min:
        a_need = brentq(lambda a_: pump_at(a_) - phi_min, math.radians(5), math.radians(30), xtol=1e-6)
        put("alpha_need_deg", math.degrees(a_need), 1)
        puts("static_pump_ok", "1")
    else:
        puts("alpha_need_deg", "--")
        puts("static_pump_ok", "0")

    # ------------------------------------------------------- 8 gait timing
    T_step = T_ex / 2
    T_sw = 0.85 * T_step
    check("step period", T_step, r["step_period_s"], rtol=1e-9)
    put("T_step", T_step, 4); put("T_sw", T_sw, 4)
    put("mismatch_pct", (T_nat - T_step) / T_nat * 100, 1)
    step_len = 2 * L * math.sin(alpha)
    put("sin_alpha", math.sin(alpha), 5)
    put("step_mm", step_len * 1e3, 1); put("speed", step_len / T_step, 3)
    check("speed", step_len / T_step, r["speed_m_s"], rtol=1e-9)

    # ---------------------------------------------- 9 sagittal dynamics
    stall = servo_stall_Nm(EV.SERVO_V)
    w0 = math.radians(60) / SERVO["speed_s60_6V"].value
    put("stall_kgcm", SERVO["stall_kgcm_6V"].value, 0)
    put("stall", stall, 3); put("w0", w0, 3); put("t60", SERVO["speed_s60_6V"].value, 2)
    put("w0_rpm", w0 * 60 / (2 * math.pi), 1)
    st = simulate_step(sp, alpha, T_sw, psi=0.0, n=600)
    stl = simulate_step(sp, alpha, T_sw, psi=math.radians(EV.LEAN_DEG), n=600)
    fast = simulate_step(sp, math.radians(20), 0.30, psi=0.0, n=600)
    tc = r["torque_cases_Nm"]
    check("nominal swing peak", st.peak_swing, tc["nominal step"]["swing"], rtol=5e-3)
    check("nominal stance peak", st.peak_stance, tc["nominal step"]["stance"], rtol=5e-3)
    check("recovery swing peak", fast.peak_swing, tc["recovery step 40 deg in 0.30 s"]["swing"], rtol=5e-3)
    check("recovery stance peak", fast.peak_stance, tc["recovery step 40 deg in 0.30 s"]["stance"], rtol=5e-3)
    for key, s in (("nom", st), ("lean", stl), ("rec", fast)):
        put(f"{key}_sw", s.peak_swing, 3); put(f"{key}_st", s.peak_stance, 3)
        put(f"{key}_mu", s.max_friction_ratio, 3); put(f"{key}_Fzmin", s.min_Fz, 2)
        put(f"{key}_w0", s.dtheta1_0, 3)
    put("mg_N", m * G, 2)
    put("lean_delta", stl.peak_stance - st.peak_stance, 3)

    def series(s, name, T):
        csv(name, ["t", "s", "th1", "th2", "tau_st", "tau_sw", "Fx", "Fz", "mu"],
            [s.t, s.t / T, np.degrees(s.theta1), np.degrees(s.theta2), s.tau_stance, s.tau_swing,
             s.Fx, s.Fz, np.abs(s.Fx) / s.Fz])
    series(st, "step_nominal", T_sw)
    series(stl, "step_lean", T_sw)
    series(fast, "step_recovery", 0.30)

    # forward-dynamics replay: feed the inverse-dynamics torques back in
    fM, fc, fg, *_ = _derive()
    pa = _pargs(sp)
    s1 = CubicSpline(st.t, st.tau_stance)
    s2 = CubicSpline(st.t, st.tau_swing)

    def fwd(t, y):
        q, dq = y[:3], y[3:]
        Mm = np.asarray(fM(q, dq, pa), float)
        hh = (np.asarray(fc(q, dq, pa), float) + np.asarray(fg(q, dq, pa), float)).ravel()
        t1, t2 = float(s1(t)), float(s2(t))
        Q = np.array([t1, -t1 - t2, t2])
        return np.concatenate([dq, np.linalg.solve(Mm, Q - hh)])

    y0 = [alpha, 0.0, -alpha, st.dtheta1_0, 0.0, 0.0]
    rep = solve_ivp(fwd, (0, T_sw), y0, t_eval=st.t, rtol=1e-10, atol=1e-12)
    th2_ref = min_jerk(st.t, T_sw, -alpha, alpha)[0]
    e_th1 = np.max(np.abs(rep.y[0] - st.theta1))
    e_th2 = np.max(np.abs(rep.y[2] - th2_ref))
    e_psi = np.max(np.abs(rep.y[1]))
    check("forward replay: stance angle error (rad)", e_th1, 0.0, atol=math.radians(0.05), key="rep1")
    check("forward replay: swing angle error (rad)", e_th2, 0.0, atol=math.radians(0.05), key="rep2")
    putsci("rep_th1_deg", math.degrees(e_th1))
    putsci("rep_th2_deg", math.degrees(e_th2))
    putsci("rep_psi_deg", math.degrees(e_psi))
    put("th1_end_deg", math.degrees(st.theta1[-1]), 3)

    # suspended swing (Test 1)
    sweep, Tsw1 = math.radians(40), 0.30
    tau_s, qd_s = suspended_swing(sp, sweep, Tsw1, n=2001)
    tt = np.linspace(0, Tsw1, 2001)
    q, qd, qdd = min_jerk(tt, Tsw1, -sweep / 2, sweep / 2)
    tau_in = I_hip * qdd
    tau_g = mgd * np.sin(q)
    peak_s = float(np.max(np.abs(tau_s)))
    check("suspended swing peak", peak_s, tc["suspended swing 40 deg in 0.30 s (Test 1)"]["swing"], rtol=1e-3)
    csv("suspended", ["t", "q_deg", "qd", "qdd", "tau_in", "tau_g", "tau"],
        [tt, np.degrees(q), qd, qdd, tau_in, tau_g, tau_s])
    put("sweep_rad", sweep, 4); put("Tsw1", Tsw1, 2)
    qddmax = 10 / math.sqrt(3) * sweep / Tsw1 ** 2
    qdmax = 1.875 * sweep / Tsw1
    s_star = 0.5 - math.sqrt(3) / 6
    q_star = -sweep / 2 + sweep * (10 * s_star ** 3 - 15 * s_star ** 4 + 6 * s_star ** 5)
    tau_star = I_hip * qddmax + mgd * math.sin(q_star)
    put("qddmax", qddmax, 2); put("qdmax", qdmax, 3); put("s_star", s_star, 4)
    put("q_star_rad", q_star, 4); put("q_star_deg", math.degrees(q_star), 2)
    put("tauin_star", I_hip * qddmax, 4); put("taug_star", mgd * math.sin(q_star), 4)
    put("tau_star", tau_star, 4); put("peak_s", peak_s, 4)
    put("t_peak", tt[int(np.argmax(np.abs(tau_s)))], 4)
    put("tau_in_only", I_hip * qddmax, 3)
    put("tau_g_max", mgd * math.sin(sweep / 2), 4)
    put("tau_bound", I_hip * qddmax + mgd * math.sin(sweep / 2), 3)
    put("sf_bound", stall / (I_hip * qddmax + mgd * math.sin(sweep / 2)), 2)
    put("s_peak", tt[int(np.argmax(np.abs(tau_s)))] / Tsw1, 3)
    put("peak_vs_hand_pct", (peak_s / tau_star - 1) * 100, 2)

    # static hold
    hold = static_hold(sp, math.radians(EV.HOLD_LEAN_DEG), math.radians(EV.HOLD_SWING_DEG))
    h1 = m_t * G * l_t * math.sin(math.radians(EV.HOLD_LEAN_DEG))
    h2 = mgd * math.sin(math.radians(EV.HOLD_SWING_DEG))
    check("static hold", h1 + h2, hold, rtol=1e-12)
    check("static hold vs results", hold,
          tc[f"static hold: lean {EV.HOLD_LEAN_DEG:.0f} deg + swing leg at {EV.HOLD_SWING_DEG:.0f} deg"]["stance"],
          rtol=1e-9)
    put("mtglt", m_t * G * l_t, 4); put("hold1", h1, 4); put("hold2", h2, 4); put("hold", hold, 3)

    # safety factor and torque-speed use
    peak = max(peak_s, st.peak_swing, st.peak_stance, stl.peak_swing, stl.peak_stance,
               fast.peak_swing, fast.peak_stance, hold)
    check("overall peak", peak, r["peak_torque_Nm"], rtol=1e-3)
    sf = stall / peak
    put("peak", peak, 3); put("sf", sf, 2); put("tau_allow", stall / SERVO_SAFETY_FACTOR_MIN, 3)
    put("k_leg_max", stall / SERVO_SAFETY_FACTOR_MIN / peak_s, 2)
    put("k_leg_pct", (stall / SERVO_SAFETY_FACTOR_MIN / peak_s - 1) * 100, 0)
    for nm, kg in EV.CLASS_CHECK_KGCM.items():
        k = "sf_mg996" if "MG996R" in nm else "sf_20kg"
        put(k, kg * 9.80665 / 100 / peak, 2)
    # recovery step with the leg scaled to the SF limit (coupled model)
    kk = stall / SERVO_SAFETY_FACTOR_MIN / peak_s
    sp_k = SagittalParams(L=L, r_s=sp.r_s, m_l=m_l * kk, d_l=d_l, I_l=I_l * kk, m_t=m_t, l_t=l_t, I_t=I_t)
    fast_k = simulate_step(sp_k, math.radians(20), 0.30, psi=0.0)
    put("rec_k_peak", max(fast_k.peak_swing, fast_k.peak_stance), 3)
    su = {
        "susp": speed_utilisation(tau_s, qd_s, stall, w0),
        "rec_sw": speed_utilisation(fast.tau_swing, fast.dtheta2, stall, w0),
        "rec_st": speed_utilisation(fast.tau_stance, fast.dtheta1, stall, w0),
        "nom_sw": speed_utilisation(st.tau_swing, st.dtheta2, stall, w0),
    }
    check("speed use suspended", su["susp"], r["speed_utilisation"]["suspended swing"], rtol=2e-3)
    for k, v in su.items():
        put(f"su_{k}", v, 2)
    put("su_mid", qdmax / w0, 3)
    put("speed_reserve_pct", (1 - max(su.values())) * 100, 0)
    csv("ts_susp", ["tau", "qd"], [np.abs(tau_s), np.abs(qd_s)])
    csv("ts_rec_sw", ["tau", "qd"], [np.abs(fast.tau_swing), np.abs(fast.dtheta2)])
    csv("ts_rec_st", ["tau", "qd"], [np.abs(fast.tau_stance), np.abs(fast.dtheta1)])
    csv("ts_nom_sw", ["tau", "qd"], [np.abs(st.tau_swing), np.abs(st.dtheta2)])
    put("hardstop_N", stall / 0.030, 1)

    # ------------------------------------------------------- 10 foot switch
    sw = r["switch"]
    shoe = next(p for p in r["parts"] if p["name"] == "shoe_L")
    y_h = (rk["y_out_mm"] - 6.0)
    y_tr = rk["y_in_mm"] + 8.0
    y_sw = rk["y_in_mm"] + 10.0
    F_sw = C168["operating_force_N"].value
    d_cl = C168["pretravel"].value + 0.5 * C168["overtravel"].value
    F_spr = EV.SPRING_PRELOAD_N + EV.SPRING_RATE_N_MM * (d_cl + 0.5)
    m_shoe = shoe["mass_g"] * 1e-3
    M1 = F_spr * (y_h - y_tr)
    M2 = F_sw * (y_h - y_sw)
    M3 = m_shoe * G * (y_h - shoe["com_mm"][1])
    M_open = M1 + M2 + M3
    N_in = M_open / (y_h - rk["y_in_mm"])
    N_c = M_open / (y_h - (rk["y_in_mm"] + rk["y_out_mm"]) / 2)
    check("switch load at inner edge", N_in, sw["rows"][0]["N_required"], rtol=1e-9)
    check("switch load at foot centre", N_c, sw["rows"][-1]["N_required"], rtol=1e-9)
    put("yh_mm", y_h, 1); put("ytr_mm", y_tr, 1); put("ysw_mm", y_sw, 1)
    put("Fsw", F_sw, 2); put("dcl", d_cl, 2); put("Fspr", F_spr, 2)
    put("k_spr", EV.SPRING_RATE_N_MM, 1); put("F_pre", EV.SPRING_PRELOAD_N, 1)
    put("pretravel", C168["pretravel"].value, 1); put("overtravel", C168["overtravel"].value, 1)
    put("mshoe_g", shoe["mass_g"], 1); put("yshoe_mm", shoe["com_mm"][1], 1)
    put("M1", M1, 1); put("M2", M2, 1); put("M3", M3, 1); put("Mopen", M_open, 1)
    put("lev_in", y_h - rk["y_in_mm"], 1); put("lev_c", y_h - (rk["y_in_mm"] + rk["y_out_mm"]) / 2, 1)
    put("N_in", N_in, 2); put("N_c", N_c, 2)
    put("N_ds", m * G / 2, 2); put("N_ss", m * G, 2)
    put("marg_ds", m * G / 2 / N_in, 2); put("marg_ss", m * G / N_c, 2)
    yy = np.linspace(rk["y_in_mm"], (rk["y_in_mm"] + rk["y_out_mm"]) / 2, 60)
    csv("switch", ["y", "N"], [yy, M_open / (y_h - yy)])

    # ------------------------------------------------------- 11 sensitivity
    def T_of(mm=m, hh=h, II=Ixx):
        f = Frontal(mm, hh, II, R, y_in, y_out)
        return 2 * math.pi / f.omega_small(), f.period(phi)

    rows = []
    for label, kw in (("$h + 10$ mm", dict(hh=h + 0.01)), ("$h - 10$ mm", dict(hh=h - 0.01)),
                      (r"$I_{xx} \times 1.2$", dict(II=Ixx * 1.2)), (r"$I_{xx} \times 0.8$", dict(II=Ixx * 0.8)),
                      (r"$m, I_{xx} \times 1.1$", dict(mm=m * 1.1, II=Ixx * 1.1))):
        Ts, Te = T_of(**kw)
        rows.append((label, Ts, Te, (Te / 2 - T_nat) / T_nat * 100))
    with open(OUT / "sensitivity.tex", "w") as f:
        f.write("\\gdef\\kpRowsSensitivity{%\n")
        f.write(f"nominal & {T_small:.3f} & {T_ex:.3f} & {(T_step - T_nat) / T_nat * 100:+.1f} \\\\\n")
        for label, Ts, Te, mm in rows:
            f.write(f"{label} & {Ts:.3f} & {Te:.3f} & {mm:+.1f} \\\\\n")
        f.write("}\n")
    put("sens_mass_T", rows[4][1], 4)

    # ------------------------------------------------------------- provenance
    def git(*a):
        try:
            return subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True,
                                  check=True).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            return ""
    commit = git("rev-parse", "--short", "HEAD") or "unknown"
    dirty = bool(git("status", "--porcelain"))
    puts("commit", commit + (r"\,+\,local changes" if dirty else ""))
    puts("gen_date", datetime.date.today().isoformat())
    puts("n_checks", str(len(CHECKS)))
    worst = max((c["rel_err"] for c in CHECKS if c["rel_err"] is not None), default=0.0)
    putsci("worst_relerr", max(worst, 1e-16))
    with open(OUT / "checks.tex", "w") as f:
        f.write("\\gdef\\kpRowsChecks{%\n")
        for i, c in enumerate(CHECKS, 1):
            if c["rel_err"] is None:
                err = f"abs.\\ \\num{{{abs(c['ours']):.1e}}}"
            elif c["rel_err"] == 0:
                err = "0 (identical)"
            else:
                err = f"\\num{{{c['rel_err']:.1e}}}"
            f.write(f"{i} & {c['name'].replace('_', r'\_')} & \\num{{{c['ours']:.6g}}} & \\num{{{c['ref']:.6g}}} & {err} \\\\\n")
        f.write("}\n")

    # ------------------------------------------------------------- write
    with open(OUT / "numbers.tex", "w") as f:
        f.write("% Generated by analysis/derivation_A.py from out/A/results.json - do not edit.\n")
        for k, v in VALS.items():
            f.write(f"\\DefVal{{{k}}}{{{v}}}\n")
    (OUT / "checks.json").write_text(json.dumps(CHECKS, indent=1))
    print(f"{len(VALS)} values, {len(CHECKS)} cross-checks passed -> {OUT}")


if __name__ == "__main__":
    main()
