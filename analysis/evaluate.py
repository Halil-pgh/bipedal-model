"""Engineering evaluation of one variant from its CAD assembly
(task brief 4.1 - 4.5). Returns a plain dict that the report, URDF writer
and checks consume. All numbers in DESIGN_REPORT.md come from here.
"""
from __future__ import annotations

import math

import numpy as np

from analysis.lateral import Frontal, RockerDesign, design_rocker, pumping_roll
from analysis.massprops import mass_properties
from analysis.sagittal import (SagittalParams, natural_swing_half_period,
                               simulate_step, speed_utilisation, static_hold,
                               suspended_swing)
from common.params import G, SERVO_SAFETY_FACTOR_MIN
from designs.shared import layout as Lo
from parts.dimensions import C168, SERVO, servo_stall_Nm

SERVO_V = 6.0               # servo rail (DECISION, see report)
CLEAR_TARGET = 0.010        # 8 mm requirement + 2 mm margin
TIMING_ERR_DEG = 4.0
LEAN_DEG = 10.0
HOLD_LEAN_DEG = 15.0
HOLD_SWING_DEG = 20.0
CLASS_CHECK_KGCM = {"MG996R class (~10 kg cm)": 10.0, "20 kg cm class": 20.0}
MU_PTFE = 0.15              # ASSUMPTION (B soles) - measure with the incline test
SHUFFLE_RESIDUAL = 0.15     # ASSUMPTION: share of weight left on a shuffling foot
# foot switch (TO BUY spring; UNVERIFIED switch force)
SPRING_PRELOAD_N = 1.5
SPRING_RATE_N_MM = 0.3


def sagittal_params(groups, r_s_mm):
    L = Lo.L * 1e-3
    tor, lL = groups["torso"], groups["leg_L"]
    return SagittalParams(L=L, r_s=r_s_mm * 1e-3, m_l=lL.mass_kg, d_l=L - lL.com_m[2],
                          I_l=lL.I_kgm2[1, 1], m_t=tor.mass_kg, l_t=tor.com_m[2] - L,
                          I_t=tor.I_kgm2[1, 1])


def tune_rocker(asm, mode, foot_w_mm, foot_len_mm, r_s_mm) -> tuple[RockerDesign, float]:
    """Rocker sizing from the current CAD mass properties."""
    from designs.shared.foot import Rocker
    _, groups, whole = mass_properties(asm)
    sp = sagittal_params(groups, r_s_mm)
    T_nat = natural_swing_half_period(sp)
    rd = design_rocker(whole.mass_kg, whole.com_m[2], whole.I_kgm2[0, 0], 2 * T_nat,
                       Lo.LEG_Y * 1e-3, foot_w_mm * 1e-3, CLEAR_TARGET, mode)
    rk = Rocker(rd.R * 1e3, rd.y_in * 1e3, rd.y_out * 1e3, r_s_mm, foot_len_mm)
    return rd, rk


def evaluate(asm, mode, alpha_deg, r_s_mm, foot_w_mm):
    rk = asm.meta["rocker"]
    parts, groups, whole = mass_properties(asm)
    sp = sagittal_params(groups, r_s_mm)
    L = Lo.L * 1e-3
    m, h, Ixx = whole.mass_kg, whole.com_m[2], whole.I_kgm2[0, 0]
    T_nat = natural_swing_half_period(sp)
    # rocker as built (R, y_in, y_out from the CAD rocker)
    fr = Frontal(m, h, Ixx, rk.R * 1e-3, rk.y_in * 1e-3, rk.y_out * 1e-3)
    y_foot_c = (rk.y_in + rk.y_out) / 2 * 1e-3
    if mode == "rock":
        y_c = y_foot_c
    else:
        y_c = rk.y_in * 1e-3 + 0.012
    phi_max = math.asin(y_c / (rk.R * 1e-3))
    T_small = 2 * math.pi / fr.omega_small()
    T_exact = fr.period(phi_max)
    clear_rock = fr.clearance(phi_max)
    T_step = T_exact / 2
    alpha = math.radians(alpha_deg)
    T_sw = 0.85 * T_step
    sag_pen = (L - sp.r_s) * (1 - math.cos(math.radians(TIMING_ERR_DEG)))
    dz = (L - sp.r_s) * (1 - math.cos(alpha))
    pump = abs(Frontal(m, h, Ixx, fr.R, fr.y_in, fr.y_out, dz_right=dz).static_roll())

    stall = servo_stall_Nm(SERVO_V)
    w0 = math.radians(60) / SERVO["speed_s60_6V"].value
    st = simulate_step(sp, alpha, T_sw, psi=0.0)
    st_lean = simulate_step(sp, alpha, T_sw, psi=math.radians(LEAN_DEG))
    fast = simulate_step(sp, math.radians(20), 0.30, psi=0.0)
    tau_s, qd_s = suspended_swing(sp, math.radians(40), 0.30)
    hold = static_hold(sp, math.radians(HOLD_LEAN_DEG), math.radians(HOLD_SWING_DEG))
    cases = {
        "nominal step": (st.peak_swing, st.peak_stance, st.max_friction_ratio),
        f"nominal step, torso lean {LEAN_DEG:.0f} deg": (st_lean.peak_swing, st_lean.peak_stance,
                                                          st_lean.max_friction_ratio),
        "recovery step 40 deg in 0.30 s": (fast.peak_swing, fast.peak_stance, fast.max_friction_ratio),
        "suspended swing 40 deg in 0.30 s (Test 1)": (float(np.max(np.abs(tau_s))), 0.0, None),
        f"static hold: lean {HOLD_LEAN_DEG:.0f} deg + swing leg at {HOLD_SWING_DEG:.0f} deg": (0.0, hold, None),
    }
    peak = max(max(v[0], v[1]) for v in cases.values())
    speed = {
        "suspended swing": speed_utilisation(tau_s, qd_s, stall, w0),
        "recovery step, swing": speed_utilisation(fast.tau_swing, fast.dtheta2, stall, w0),
        "recovery step, stance": speed_utilisation(fast.tau_stance, fast.dtheta1, stall, w0),
        "nominal step, swing": speed_utilisation(st.tau_swing, st.dtheta2, stall, w0),
    }
    shuffle = None
    if mode == "unload":
        N_sw = SHUFFLE_RESIDUAL * m * G
        shuffle = dict(drag_torque_Nm=MU_PTFE * N_sw * L, mu_ptfe=MU_PTFE,
                       stance_ratio_nominal=st.max_friction_ratio,
                       stance_ratio_recovery=fast.max_friction_ratio,
                       slip_margin_nominal=MU_PTFE / st.max_friction_ratio,
                       slip_margin_recovery=MU_PTFE / fast.max_friction_ratio)

    # foot switch: vertical load needed to close it vs contact position
    sw = switch_trigger(asm, rk, m)
    # hard stop load at stall
    r_stop = 0.030
    res = dict(
        key=asm.key, name=asm.name,
        mass_total_kg=m, com_m=whole.com_m.tolist(), com_height_m=h,
        I_whole_kgm2=whole.I_kgm2.tolist(),
        groups={g: dict(mass_kg=b.mass_kg, com_m=b.com_m.tolist(), I_kgm2=b.I_kgm2.tolist())
                for g, b in groups.items()},
        torso_com_above_hip_m=sp.l_t, leg_com_below_hip_m=sp.d_l,
        leg_I_pitch_kgm2=sp.I_l, torso_I_pitch_kgm2=sp.I_t,
        natural_swing_half_period_s=T_nat,
        rocker=dict(R_mm=rk.R, y_in_mm=rk.y_in, y_out_mm=rk.y_out, r_s_mm=rk.r_s, length_mm=rk.length,
                    R_minus_h_mm=rk.R - h * 1e3, R_gt_h=bool(rk.R * 1e-3 > h),
                    y_contact_mm=y_c * 1e3, phi_max_deg=math.degrees(phi_max),
                    T_lat_small_s=T_small, T_lat_exact_s=T_exact,
                    gap_restitution=fr.gap_restitution(), z_top_mm=rk.z_top,
                    tread_mm=rk.tread, tread_w_mm=rk.tread_w, skin_mm=rk.skin,
                    ballast_g=getattr(rk, "ballast_g", 0.0)),
        step_period_s=T_step, swing_time_s=T_sw, alpha_deg=alpha_deg,
        step_length_m=2 * L * math.sin(alpha), speed_m_s=2 * L * math.sin(alpha) / T_step,
        clearance=dict(rocking_model_mm=clear_rock * 1e3, sagittal_timing_penetration_mm=sag_pen * 1e3,
                       net_model_mm=(clear_rock - sag_pen) * 1e3),
        pumping=dict(dz_mm=dz * 1e3, static_roll_deg=math.degrees(pump),
                     needed_roll_deg=math.degrees(phi_max)),
        torque_cases_Nm={c: dict(swing=v[0], stance=v[1], friction_ratio=v[2]) for c, v in cases.items()},
        peak_torque_Nm=peak, stall_torque_Nm=stall, servo_voltage=SERVO_V,
        safety_factor=stall / peak, sf_ok=bool(stall / peak >= SERVO_SAFETY_FACTOR_MIN),
        class_check_sf={n: v * 9.80665 / 100 / peak for n, v in CLASS_CHECK_KGCM.items()},
        speed_utilisation=speed, servo_noload_speed_rad_s=w0,
        nominal_min_Fz_N=st.min_Fz,
        hard_stop_force_at_stall_N=stall / r_stop,
        shuffle=shuffle, switch=sw,
        parts=[dict(name=p.name, group=p.group, kind=p.kind, mass_g=p.mass_g, com_mm=p.com.tolist(),
                    volume_mm3=p.volume, area_mm2=p.area, source=p.source) for p in parts],
        lumped=[dict(name=l.name, group=l.group, mass_g=l.mass_g, pos_mm=list(l.pos)) for l in asm.lumped],
    )
    return res


def switch_trigger(asm, rk, m_total):
    """Vertical ground load (N) needed to close the foot switch, for contact
    points from the inner edge to the foot centre (moment balance about the
    outer-edge hinge). Shoe weight and spring preload hold it open."""
    from designs.shared.foot import TRAVEL_X  # noqa: F401
    shoe = next(p for p in asm.items if p.name == "shoe_L")
    from analysis.massprops import part_mass
    pm = part_mass(shoe)
    y_h = rk.y_hinge
    y_tr = rk.y_in + 8.0
    y_sw = rk.y_sw
    F_sw = C168["operating_force_N"].value
    delta_closed = C168["pretravel"].value + 0.5 * C168["overtravel"].value
    F_spr = SPRING_PRELOAD_N + SPRING_RATE_N_MM * (delta_closed + 0.5)
    m_shoe = pm.mass_g * 1e-3
    M_open = F_spr * (y_h - y_tr) + F_sw * (y_h - y_sw) + m_shoe * G * (y_h - pm.com[1])
    rows = []
    for yc in np.linspace(rk.y_in, (rk.y_in + rk.y_out) / 2, 5):
        N_req = M_open / (y_h - yc)
        rows.append(dict(y_contact_mm=float(yc), lever_mm=float(y_h - yc), N_required=float(N_req)))
    N_ds = m_total * G / 2
    N_ss = m_total * G
    return dict(rows=rows, double_support_N=N_ds, single_support_N=N_ss,
                worst_N_required=max(r["N_required"] for r in rows),
                margin_double_support=N_ds / rows[0]["N_required"],
                margin_single_support=N_ss / rows[-1]["N_required"],
                spring=f"compression spring, preload {SPRING_PRELOAD_N} N, rate {SPRING_RATE_N_MM} N/mm (TO BUY)",
                shoe_mass_g=pm.mass_g)
