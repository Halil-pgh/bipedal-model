"""Evidence for docs/SIM_ISSUES.md. Every number in that document comes from here.

Run:  .venv/bin/python -m sim.diagnose      -> prints a summary, writes out/A/sim/diagnosis.json

The issue IDs (W1..W6, B1..B7, M4) match docs/SIM_ISSUES.md. Each walk is traced at
every physics step up to the fall (or T_RUN); per-step data come from the controller's
own records (sim.controller.Walk.log_steps) plus ground truth from MuJoCo.

Contact cases for W1 (twist friction, SimParams.torsion):
  default  SimParams.torsion (the configuration the GaitParams defaults are tuned for)
  locked   0.03 m: yaw effectively blocked, isolates the walking problems W2-W6
  rubber   upper bound for a 1 mm rubber strip (sim.contact)
  petg     bare PETG sole, Hertz contact (sim.contact)
All walks use the GaitParams defaults unless named otherwise (W1 sweep: every
controller.PRESETS entry). The runs go through a process pool; takes a few minutes.
"""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

from sim.model import ROOT, SimParams
from sim.run import Sim, run_headless

D = 180 / math.pi
T_RUN = 20.0
LOCKED = 0.03


def _yaw(d, b):
    w, x, y, z = d.xquat[b]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * D


def _sole_contacts(m, d, hw, side, f6):
    """(normal force sum, yaw moment about the force-weighted centre) of one sole."""
    P, F, T = [], [], 0.0
    for i in range(d.ncon):
        c = d.contact[i]
        if {c.geom1, c.geom2} == {hw.sole[side], hw.floor}:
            mujoco.mj_contactForce(m, d, i, f6)
            fr = c.frame.reshape(3, 3)
            P.append(c.pos.copy())
            F.append(fr.T @ f6[:3])
            T += f6[3] * fr[0][2]
    if not P:
        return 0.0, 0.0
    P, F = np.array(P), np.array(F)
    N = float(F[:, 2].sum())
    cop = (P * F[:, 2:3]).sum(0) / max(N, 1e-9)
    Mz = float(sum(np.cross(p - cop, f)[2] for p, f in zip(P, F)) + T)
    return N, Mz


def walk_trace(torsion=None, mode="walk", T=T_RUN, push=None, gait_kw=None, kp=None, kd=None,
               roll0=0.0, pitch0=0.0):
    """Run a walk and collect the per-issue metrics up to the fall."""
    sp = SimParams() if torsion is None else SimParams(torsion=torsion)
    s = Sim("A", mode, sp, gait_kw=gait_kw, kp=kp, kd=kd, init_roll_deg=roll0, init_pitch_deg=pitch0)
    m, d, hw = s.m, s.d, s.hw
    f6 = np.zeros(6)
    ss = ss_drop = flips = 0
    last_sw = None
    post_fall_steps = 0
    yaw, demand = [], []
    stepinfo = {}     # step index -> ground-truth extras
    pushed = push is None
    while d.time < T:
        if not pushed and d.time >= push[0]:
            s.push(push[1], push[2])
            pushed = True
        n_before = len(s.ctl.log_steps)
        s.step()
        ctl = s.ctl
        k = len(ctl.log_steps)
        if s.fell_at is not None or ctl.fallen:
            post_fall_steps += k > n_before
            if d.time > (s.fell_at or d.time) + 1.0 or (s.fell_at is None and d.time > T - 1e-9):
                break
            continue
        if ctl.state != "walk":
            continue
        st = ctl.stance
        sl = "R" if st == "L" else "L"
        info = stepinfo.setdefault(k, dict(peak_tau=0.0, min_clear=1e9, yaw_min=1e9, yaw_max=-1e9))
        if "vx0" not in info:
            mujoco.mj_subtreeVel(m, d)
            info["vx0"] = float(d.subtree_linvel[hw.torso][0])
            info["roll0"] = s.sens.roll * D
        info["peak_tau"] = max(info["peak_tau"], float(np.max(np.abs(d.ctrl))))
        y = _yaw(d, hw.torso)
        yaw.append(y)
        info["yaw_min"], info["yaw_max"] = min(info["yaw_min"], y), max(info["yaw_max"], y)
        ph = (d.time - ctl.t0) / max(ctl.T_land, 1e-3)
        if 0.15 < ph < 0.85:
            info["min_clear"] = min(info["min_clear"], hw.sole_height(d, sl) * 1e3)
        if hw.sole_height(d, sl) > 1e-3:           # single support
            ss += 1
            N, Mz = _sole_contacts(m, d, hw, st, f6)
            ss_drop += N < 0.5
            if N > 2.0:
                demand.append(abs(Mz) / N)
            sw = s.sens.sw_L if st == "L" else s.sens.sw_R
            flips += last_sw is not None and sw != last_sw
            last_sw = sw
    ctl = s.ctl
    steps = [dict(r) for r in ctl.log_steps]
    L, r_s = s.rb.L, s.rb.results["rocker"]["r_s_mm"] * 1e-3
    for k, r in enumerate(steps):
        r.update(stepinfo.get(k, {}))
        # effective leg length at touchdown: trailing minus leading (> 0: trailing shorter)
        r["dz_mm"] = (L - r_s) * (math.cos(r["th_sw_land"]) - math.cos(r["th_st_end"])) * 1e3
    for k in range(1, len(steps)):
        steps[k - 1]["roll_td"] = stepinfo.get(k, {}).get("roll0")
    walked = s.fell_at if s.fell_at is not None else d.time
    summ = s.summary()
    return dict(torsion=sp.torsion, fell_at_s=s.fell_at, fallen=bool(ctl.fallen), walked_s=walked,
                steps=steps, stance_dropout_pct=100 * ss_drop / max(ss, 1), stance_switch_flips=flips,
                post_fall_controller_steps=post_fall_steps, yaw=yaw, demand=demand,
                distance_m=summ["distance_x_m"], summary=summ, T_step=s.gp.T_step,
                phi=s.gp.phi_target * D, v_nom=s.gp.v_nom, stall=s.rb.stall)


def _r(v, n=2):
    return None if v is None else round(v, n)


def _per_step(tr):
    st = tr["steps"]
    dem = tr["demand"]
    return dict(
        torsion_m=tr["torsion"], fell_at_s=tr["fell_at_s"], fallen=tr["fallen"],
        walked_s=round(tr["walked_s"], 2), steps=len(st), distance_m=round(tr["distance_m"], 3),
        mean_speed_m_s=round(tr["distance_m"] / max(tr["walked_s"], 1e-3), 3),
        yaw_range_per_step_deg=[round(r["yaw_max"] - r["yaw_min"], 1) for r in st if "yaw_max" in r],
        heading_final_deg=_r(tr["yaw"][-1], 1) if tr["yaw"] else None,
        heading_max_abs_deg=_r(max(abs(y) for y in tr["yaw"]), 1) if tr["yaw"] else None,
        yaw_demand_torsion_m=dict((f"p{q}", round(float(np.percentile(dem, q)), 4)) for q in (50, 90, 99))
        if dem else None,
        stance_contact_dropout_pct=round(tr["stance_dropout_pct"], 2),
        stance_switch_flips=tr["stance_switch_flips"],
        roll_peak_per_step_deg=[round(r["roll_peak"] * D, 2) for r in st],
        step_duration_s=[round(r["duration"], 3) for r in st],
        delta_per_step_deg=[round(r["delta"] * D, 2) for r in st],
        scuffs_ignored=sum(r["scuffs"] for r in st),
        min_swing_clearance_mm=[round(r["min_clear"], 2) for r in st if r.get("min_clear", 1e9) < 1e8],
        touchdown_lead_trail_deg=[(round(r["th_sw_land"] * D, 1), round(r["th_st_end"] * D, 1)) for r in st],
        touchdown_trailing_shorter_mm=[round(r["dz_mm"], 2) for r in st],
        touchdown_roll_deg=[_r(r.get("roll_td")) for r in st],
        vx_at_step_start=[_r(r.get("vx0"), 3) for r in st],
        peak_servo_torque_per_step_Nm=[round(r["peak_tau"], 3) for r in st if "peak_tau" in r],
        post_fall_controller_steps=tr["post_fall_controller_steps"],
        summary=dict((k, tr["summary"].get(k)) for k in
                     ("fell_at_s", "peak_servo_torque_Nm", "servo_sf", "roll_period_s", "steps")),
    )


def _steady(xs, skip=3):
    """mean, min, max of a per-step list after the first `skip` steps."""
    v = [x for x in (xs[skip:] if len(xs) > skip + 2 else xs) if x is not None]
    return dict(mean=round(float(np.mean(v)), 3), min=round(float(np.min(v)), 3),
                max=round(float(np.max(v)), 3)) if v else None


def _job(kw):
    return walk_trace(**kw)


SWEEP_MM = [30.0, 20.0, 15.0, 10.0, 5.0]           # plus rubber, default, 1 mm and PETG
PUSHES_N = [2.0, 3.0, 4.0, 6.0]
PUSH_DIRS = dict(forward=(1, 0), back=(-1, 0), left=(0, 1), right=(0, -1))
DELTA0_DEG = [-2.0, -1.0, 0.0, 1.0, 2.0]
TILT_DEG, TILT_PITCH_DEG, N_RAMP = [4.0, 5.7, 7.0, -5.7], [0.0, 1.0, 3.0], [1, 8]


def main():
    from multiprocessing import Pool

    from sim.contact import estimates
    from sim.controller import PRESETS
    ce = estimates()
    cases = dict(default=SimParams.torsion, locked=LOCKED, rubber=ce["rubber"]["torsion_m"],
                 petg=ce["petg"]["torsion_m"])
    sweep = sorted({*(v * 1e-3 for v in SWEEP_MM), ce["rubber"]["torsion_m"], SimParams.torsion, 0.001,
                    ce["petg"]["torsion_m"]}, reverse=True)
    servo = ((60.0, 0.2), (60.0, 0.5), (60.0, 1.0), (30.0, 0.5), (120.0, 0.5))
    jobs = {}
    for name, tq in cases.items():
        jobs[("walk", name)] = dict(torsion=tq)
    for preset, gk in PRESETS.items():
        for tq in sweep:
            jobs[("sweep", preset, tq)] = dict(torsion=tq, gait_kw=gk)
    for kp, kd in servo:
        jobs[("servo", kp, kd)] = dict(T=10.0, kp=kp, kd=kd)
    for dd in DELTA0_DEG:
        jobs[("delta", dd)] = dict(gait_kw=dict(k_phi=0.0, delta0=dd / D))
    for dname, (ux, uy) in PUSH_DIRS.items():
        for f in PUSHES_N:
            jobs[("push", dname, f)] = dict(T=12.0, push=(5.0, ux * f, uy * f))
    for name in ("default", "locked"):
        jobs[("rest", name)] = dict(torsion=cases[name], mode="walk-from-rest")
    for r0 in TILT_DEG:
        for p0 in TILT_PITCH_DEG:
            for n in N_RAMP:
                jobs[("tilt", r0, p0, n)] = dict(mode="walk-from-tilt", roll0=r0, pitch0=p0,
                                                 gait_kw=dict(n_ramp=n))
    jobs[("knock",)] = dict(T=6.0, push=(2.0, 0.0, 40.0))
    with Pool() as pool:
        res = dict(zip(jobs, pool.map(_job, list(jobs.values()))))

    out = dict(T_run_s=T_RUN, contact=ce)
    for name in cases:
        out[f"walk_{name}"] = _per_step(res[("walk", name)])
    out["steady"] = {}
    tr_stall = res[("walk", "default")]["stall"]
    for name in ("default", "locked"):
        w = out[f"walk_{name}"]
        out["steady"][name] = dict(
            roll_peak_deg=_steady(w["roll_peak_per_step_deg"]),
            step_duration_s=_steady(w["step_duration_s"]),
            vx_at_step_start=_steady(w["vx_at_step_start"]),
            trailing_shorter_mm=_steady(w["touchdown_trailing_shorter_mm"]),
            touchdown_roll_deg=_steady(w["touchdown_roll_deg"]),
            peak_torque_Nm=_steady(w["peak_servo_torque_per_step_Nm"]),
            min_clear_mm=_steady(w["min_swing_clearance_mm"]),
            delta_deg=_steady(w["delta_per_step_deg"]))
        pk = out["steady"][name]["peak_torque_Nm"]
        out["steady"][name]["servo_sf_min"] = round(tr_stall / pk["max"], 2) if pk else None
    tr = res[("walk", "default")]
    out["T_step_s"], out["phi_target_deg"], out["v_nom_m_s"], out["stall_Nm"] = (
        tr["T_step"], tr["phi"], tr["v_nom"], tr["stall"])
    gp = Sim("A", "walk", SimParams()).gp
    out["phi_min_deg"], out["a_walk_deg"], out["alpha_deg"] = gp.phi_min * D, gp.walk_alpha * D, gp.alpha * D

    # W1: how much twist friction each gain set needs (does it walk T_RUN s?)
    out["W1_torsion_sweep"] = {}
    for preset in PRESETS:
        rows = []
        for tq in sweep:
            t = res[("sweep", preset, tq)]
            rows.append(dict(torsion_mm=round(tq * 1e3, 3), walked_s=round(t["walked_s"], 2),
                             fell=t["fell_at_s"] is not None or t["fallen"],
                             mean_speed_m_s=round(t["distance_m"] / max(t["walked_s"], 1e-3), 3),
                             share_of_v_nom_pct=round(100 * t["distance_m"] / max(t["walked_s"], 1e-3)
                                                      / t["v_nom"], 1),
                             heading_max_abs_deg=_r(max(abs(y) for y in t["yaw"]), 1) if t["yaw"] else None,
                             demand_p50_mm=round(float(np.percentile(t["demand"], 50)) * 1e3, 2)
                             if t["demand"] else None))
        out["W1_torsion_sweep"][preset] = rows

    # W5: how strongly the leg asymmetry delta sets the roll amplitude (amplitude loop off)
    out["W5_delta0_sweep"] = []
    for dd in DELTA0_DEG:
        t = res[("delta", dd)]
        out["W5_delta0_sweep"].append(dict(
            delta0_deg=dd, walked_s=round(t["walked_s"], 2),
            roll_peak_deg=_steady([round(r["roll_peak"] * D, 2) for r in t["steps"]])))

    # W7: push recovery, 0.1 s pushes on the torso at t = 5 s
    out["W7_push_sweep"] = []
    for dname in PUSH_DIRS:
        for f in PUSHES_N:
            t = res[("push", dname, f)]
            out["W7_push_sweep"].append(dict(direction=dname, force_N=f, impulse_Ns=round(0.1 * f, 2),
                                             walked_s=round(t["walked_s"], 2),
                                             fell=t["fell_at_s"] is not None or t["fallen"]))

    # M2 / M4: per-step peak servo torque against the assumed servo gains
    out["M4_servo_sensitivity"] = []
    for kp, kd in servo:
        t = res[("servo", kp, kd)]
        pk = [r["peak_tau"] for r in t["steps"][2:] if "peak_tau" in r]
        out["M4_servo_sensitivity"].append(dict(kp=kp, kd=kd, walked_s=round(t["walked_s"], 2),
                                                peak_tau_median_Nm=round(float(np.median(pk)), 3) if pk else None,
                                                peak_tau_max_Nm=round(float(np.max(pk)), 3) if pk else None))

    # B1: walk inside the test rigs
    out["B1_walk_in_rig"] = {}
    for rig in ("frontal", "sagittal"):
        try:
            s = Sim("A", "walk", SimParams(rig=rig))
            r = run_headless(s, 3.0, stop_on_fall=False)
            out["B1_walk_in_rig"][rig] = f"ok, ran {r['sim_time_s']:.1f} s"
        except Exception as e:  # noqa: BLE001 - we want the error text
            out["B1_walk_in_rig"][rig] = f"{type(e).__name__}: {e}"

    # B2: walk from rest
    for name in ("default", "locked"):
        b2 = res[("rest", name)]
        out[f"B2_from_rest_{name}"] = dict(
            fell_at_s=b2["fell_at_s"], fallen=b2["fallen"], walked_s=round(b2["walked_s"], 2),
            steps=len(b2["steps"]), distance_m=round(b2["distance_m"], 3),
            roll_peak_deg=_steady([round(r["roll_peak"] * D, 2) for r in b2["steps"]]),
            roll_peak_first_steps_deg=[round(r["roll_peak"] * D, 2) for r in b2["steps"][:6]])

    # B2: hand start (released tilted), with and without the speed ramp
    out["B2_hand_start"] = []
    for r0 in TILT_DEG:
        for p0 in TILT_PITCH_DEG:
            for n in N_RAMP:
                t = res[("tilt", r0, p0, n)]
                out["B2_hand_start"].append(dict(
                    tilt_deg=r0, pitch_deg=p0, n_ramp=n, walked_s=round(t["walked_s"], 2),
                    fell=t["fell_at_s"] is not None or t["fallen"], steps=len(t["steps"]),
                    distance_m=round(t["distance_m"], 3),
                    roll_peak_first_steps_deg=[round(r["roll_peak"] * D, 2) for r in t["steps"][:6]],
                    roll_peak_last_steps_deg=[round(r["roll_peak"] * D, 2) for r in t["steps"][-3:]]))

    # B3 + B4: a lateral shove that knocks the robot over
    b3 = res[("knock",)]
    out["B3_B4_knocked_over"] = dict(
        fell_at_s=b3["fell_at_s"], fallen=b3["fallen"], post_fall_controller_steps=b3["post_fall_controller_steps"],
        summary=dict((k, b3["summary"].get(k)) for k in ("fell_at_s", "peak_servo_torque_Nm", "servo_sf", "steps")))

    # B7: our push must not touch xfrc_applied (the viewer's mouse perturbation)
    s = Sim("A", "walk", SimParams())
    s.d.xfrc_applied[s.hw.torso, :3] = [0.0, 0.0, 1.234]      # stands in for a mouse drag
    s.push(0.0, 6.0, dur=0.05)
    for _ in range(200):
        s.step()
    out["B7_mouse_force_after_push_N"] = float(s.d.xfrc_applied[s.hw.torso, 2])

    d = ROOT / "out" / "A" / "sim"
    d.mkdir(parents=True, exist_ok=True)
    (d / "diagnosis.json").write_text(json.dumps(out, indent=1, default=lambda o: o.item()))  # numpy scalars

    for name in cases:
        w = out[f"walk_{name}"]
        print(f"W1 {name:<8} torsion {w['torsion_m'] * 1e3:6.3f} mm: walked {w['walked_s']} s "
              f"(fell {w['fell_at_s'] is not None or w['fallen']}), {w['steps']} steps, {w['distance_m']} m, "
              f"heading max {w['heading_max_abs_deg']} deg, yaw demand {w['yaw_demand_torsion_m']}")
    for preset, rows in out["W1_torsion_sweep"].items():
        print(f"W1 sweep, gait '{preset}':")
        for r in rows:
            print(f"     {r['torsion_mm']:7.3f} mm: walked {r['walked_s']:5.2f} s, {r['mean_speed_m_s']:.3f} m/s "
                  f"({r['share_of_v_nom_pct']} % of v_nom), "
                  f"heading max {r['heading_max_abs_deg']} deg, demand p50 {r['demand_p50_mm']} mm")
    print(f"   capacity: PETG {ce['petg']['torsion_m']:.5f} m, rubber <= {ce['rubber']['torsion_m']:.5f} m")
    for name, sl in out["steady"].items():
        print(f"-- steady state, {name} (mean/min/max after step 3)")
        print(f"W2 trailing leg shorter at touchdown (mm): {sl['trailing_shorter_mm']}, "
              f"roll at touchdown (deg): {sl['touchdown_roll_deg']}")
        print(f"W3 min swing clearance (mm): {sl['min_clear_mm']}")
        print(f"W4 CoM speed at step start (m/s): {sl['vx_at_step_start']}  (v_nom {out['v_nom_m_s']:.3f})")
        print(f"W5 roll peak (deg): {sl['roll_peak_deg']}  (Phi {out['phi_target_deg']:.2f}), delta {sl['delta_deg']}")
        print(f"W6 step duration (s): {sl['step_duration_s']}  (T_step {out['T_step_s']:.3f})")
        print(f"M4 peak servo torque per step (N m): {sl['peak_torque_Nm']}  (stall {out['stall_Nm']:.3f}, "
              f"SF min {sl['servo_sf_min']})")
    wd = out["walk_default"]
    print(f"W3 scuffs ignored (default) {wd['scuffs_ignored']}, mean speed {wd['mean_speed_m_s']} m/s")
    print("W5 delta0 sweep (k_phi 0): " + ", ".join(
        f"{r['delta0_deg']:+.0f} deg -> {r['roll_peak_deg']['mean'] if r['roll_peak_deg'] else None} deg "
        f"({r['walked_s']} s)" for r in out["W5_delta0_sweep"]))
    print("W7 push sweep (walked s): " + ", ".join(
        f"{r['direction']} {r['force_N']:.0f} N {r['walked_s']}" for r in out["W7_push_sweep"]))
    print("M4 servo gains -> per-step peak torque: " + ", ".join(
        f"kp {r['kp']:.0f} kd {r['kd']}: median {r['peak_tau_median_Nm']} max {r['peak_tau_max_Nm']}"
        for r in out["M4_servo_sensitivity"]))
    print(f"B5 stance-contact dropouts {wd['stance_contact_dropout_pct']} %, switch flips {wd['stance_switch_flips']}")
    print(f"B1 walk in rig: {out['B1_walk_in_rig']}")
    for name in ("default", "locked"):
        print(f"B2 walk-from-rest ({name}): {out[f'B2_from_rest_{name}']}")
    for n in N_RAMP:
        print(f"B2 hand start, n_ramp {n} (tilt/pitch deg -> walked s): " + ", ".join(
            f"{r['tilt_deg']:+.1f}/{r['pitch_deg']:.0f} -> {r['walked_s']}"
            for r in out["B2_hand_start"] if r["n_ramp"] == n))
    print(f"B3/B4 knocked over: {out['B3_B4_knocked_over']}")
    print(f"B7 mouse force on the torso after our push: {out['B7_mouse_force_after_push_N']} N (set 1.234)")
    return out


if __name__ == "__main__":
    main()
