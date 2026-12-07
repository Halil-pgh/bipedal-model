"""Evidence for docs/SIM_ISSUES.md. Every number in that document comes from here.

Run:  .venv/bin/python -m sim.diagnose      -> prints a summary, writes out/A/sim/diagnosis.json

The issue IDs (W1..W6, B1..B7) match docs/SIM_ISSUES.md. Rerun after a fix: the
corresponding numbers should change (e.g. W1 yaw range shrinks, B1 stops crashing).
"""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

from sim.model import ROOT, SimParams
from sim.run import Sim, run_headless

D = 180 / math.pi
T_MAX = 6.0


def _yaw(d, b):
    q = d.xquat[b]
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)) * D


def _n_contacts(d, geom):
    return sum(1 for i in range(d.ncon) if geom in (d.contact[i].geom1, d.contact[i].geom2))


def walk_trace(torsion: float | None = None):
    """Run the default walk and collect per-step data up to the fall."""
    sp = SimParams() if torsion is None else SimParams(torsion=torsion)
    s = Sim("A", "walk", sp)
    m, d, hw = s.m, s.d, s.hw
    steps, cur = [], None
    ss_steps = ss_drop = 0
    sw_flicker = 0
    last_sw = None
    post_fall_steps = 0
    while d.time < T_MAX:
        st_before = s.ctl.stance
        s.step()
        st = s.ctl.stance
        mujoco.mj_subtreeVel(m, d)
        vx = float(d.subtree_linvel[hw.torso][0])
        if st != st_before or cur is None:
            if s.fell_at is not None:
                post_fall_steps += 1
            else:
                sl = "R" if st == "L" else "L"
                cur = dict(t0=d.time, stance=st, roll0=s.sens.roll * D,
                           q_lead=float(d.qpos[hw.qadr[st]] * D), q_trail=float(d.qpos[hw.qadr[sl]] * D),
                           vx_before=steps[-1]["vx_end"] if steps else None, vx_after=None,
                           roll_peak=0.0, min_clear=1e9, yaw0=_yaw(d, hw.torso), yaw_min=1e9, yaw_max=-1e9)
                steps.append(cur)
        if s.fell_at is not None:
            continue
        cur["peak_tau"] = max(cur.get("peak_tau", 0.0), float(np.max(np.abs(d.ctrl))))
        sl = "R" if st == "L" else "L"
        t = d.time - cur["t0"]
        if "unload_ms" not in cur and _n_contacts(d, hw.sole[sl]) == 0:
            cur["unload_ms"] = t * 1e3  # old stance foot (now swing) has left the floor
        cur["vx_end"] = vx
        if cur["vx_after"] is None and t >= 0.03:
            cur["vx_after"] = vx
        cur["t1"] = d.time
        cur["roll_peak"] = max(cur["roll_peak"], abs(s.sens.roll * D))
        y = _yaw(d, hw.torso)
        cur["yaw_min"], cur["yaw_max"] = min(cur["yaw_min"], y), max(cur["yaw_max"], y)
        if 0.15 < t / max(s.gp.T_sw, 1e-9) < 0.85:
            cur["min_clear"] = min(cur["min_clear"], hw.sole_height(d, sl) * 1e3)
        # single support: swing sole clearly off the floor
        if hw.sole_height(d, sl) > 1e-3:
            ss_steps += 1
            ss_drop += _n_contacts(d, hw.sole[st]) == 0
            sw = s.sens.sw_L if st == "L" else s.sens.sw_R
            if last_sw is not None and sw != last_sw:
                sw_flicker += 1
            last_sw = sw
    for k, c in enumerate(steps):
        c["duration"] = c.get("t1", c["t0"]) - c["t0"]
        if k > 0:
            c["vx_before"] = steps[k - 1]["vx_end"]
    summ = s.summary()
    L, r_s = s.rb.L, s.rb.results["rocker"]["r_s_mm"] * 1e-3
    for c in steps:  # effective-leg-length difference, trailing minus leading (> 0: trailing shorter)
        c["dz_mm"] = (L - r_s) * (math.cos(c["q_lead"] / D) - math.cos(c["q_trail"] / D)) * 1e3
    return dict(fell_at_s=s.fell_at, steps=steps, stance_dropout_pct=100 * ss_drop / max(ss_steps, 1),
                stance_switch_flips=sw_flicker, post_fall_controller_steps=post_fall_steps,
                summary_peak_torque_Nm=summ["peak_servo_torque_Nm"], summary_servo_sf=summ["servo_sf"],
                summary_roll_period_s=summ.get("roll_period_s"), T_sw=s.gp.T_sw, stall=s.rb.stall)


def main():
    out = {}
    base = walk_trace()
    hi = walk_trace(torsion=0.03)
    for name, tr in (("default_torsion", base), ("torsion_0.03", hi)):
        st = tr["steps"]
        out[name] = dict(
            fell_at_s=tr["fell_at_s"], steps_before_fall=len(st),
            yaw_range_per_step_deg=[round(c["yaw_max"] - c["yaw_min"], 1) for c in st],
            stance_contact_dropout_pct=round(tr["stance_dropout_pct"], 1),
            stance_switch_flips=tr["stance_switch_flips"],
            roll_peak_per_step_deg=[round(c["roll_peak"], 2) for c in st],
            step_duration_s=[round(c["duration"], 3) for c in st],
            early_steps=[k for k, c in enumerate(st[:-1]) if c["duration"] < 0.85 * tr["T_sw"]],
            min_swing_clearance_mm=[round(c["min_clear"], 2) if c["min_clear"] < 1e8 else None for c in st],
            touchdown_roll_deg=[round(c["roll0"], 2) for c in st[1:]],
            touchdown_lead_trail_deg=[(round(c["q_lead"], 1), round(c["q_trail"], 1)) for c in st[1:]],
            touchdown_trailing_shorter_mm=[round(c["dz_mm"], 2) for c in st[1:]],
            old_foot_unload_ms=[round(c.get("unload_ms", float("nan")), 1) for c in st[1:]],
            peak_servo_torque_per_step_Nm=[round(c.get("peak_tau", 0.0), 3) for c in st],
            touchdown_KE_ratio=[round((c["vx_after"] / c["vx_before"]) ** 2, 2)
                                for c in st[1:] if c["vx_before"] and c["vx_after"] is not None],
            vx_at_step_start=[round(c["vx_before"], 3) for c in st[1:] if c["vx_before"] is not None],
            post_fall_controller_steps=tr["post_fall_controller_steps"],
            summary_peak_torque_Nm=round(tr["summary_peak_torque_Nm"], 3),
            summary_servo_sf=round(tr["summary_servo_sf"], 3) if tr["summary_servo_sf"] else None,
            summary_roll_period_s=tr["summary_roll_period_s"],
        )
    out["T_sw_s"] = base["T_sw"]
    out["stall_Nm"] = base["stall"]

    # B1: walk inside a test rig
    out["B1_walk_in_rig"] = {}
    for rig in ("frontal", "sagittal"):
        try:
            Sim("A", "walk", SimParams(rig=rig))
            out["B1_walk_in_rig"][rig] = "ok"
        except Exception as e:  # noqa: BLE001 - we want the error text
            out["B1_walk_in_rig"][rig] = f"{type(e).__name__}: {e}"

    # B2: walk-from-rest
    s = Sim("A", "walk-from-rest")
    r = run_headless(s, T_MAX)
    A = np.array([row[:-1] for row in s.log.rows])
    pre = A[:, 0] <= (r["fell_at_s"] or T_MAX)
    out["B2_walk_from_rest"] = dict(fell_at_s=r["fell_at_s"], steps=r["steps"],
                                    min_pitch_before_fall_deg=round(float(A[pre, 2].min()), 1),
                                    status_at_fall=next((row[-1] for row in s.log.rows
                                                         if row[0] >= (r["fell_at_s"] or 0)), None))

    d = ROOT / "out" / "A" / "sim"
    d.mkdir(parents=True, exist_ok=True)
    (d / "diagnosis.json").write_text(json.dumps(out, indent=1))

    b, h = out["default_torsion"], out["torsion_0.03"]
    print(f"W1 yaw/step (deg) default {b['yaw_range_per_step_deg']} | torsion 0.03 {h['yaw_range_per_step_deg']}")
    print(f"   fall at {b['fell_at_s']:.2f} s ({b['steps_before_fall']} steps) vs {h['fell_at_s']:.2f} s ({h['steps_before_fall']} steps)")
    print(f"B5 stance-contact dropouts {b['stance_contact_dropout_pct']} % (switch flips {b['stance_switch_flips']}) "
          f"| torsion 0.03: {h['stance_contact_dropout_pct']} % ({h['stance_switch_flips']})")
    print(f"W2 touchdown (lead, trail) deg {h['touchdown_lead_trail_deg']}, roll at touchdown {h['touchdown_roll_deg']}")
    print(f"   trailing leg shorter by (mm) {h['touchdown_trailing_shorter_mm']}")
    print(f"W6 old stance foot off the floor after touchdown (ms): default {b['old_foot_unload_ms']} | "
          f"torsion 0.03 {h['old_foot_unload_ms']}")
    print(f"M4 peak servo torque per step (N m): default {b['peak_servo_torque_per_step_Nm']} | "
          f"torsion 0.03 {h['peak_servo_torque_per_step_Nm']}")
    print(f"W5 roll peak per step {h['roll_peak_per_step_deg']}")
    print(f"W3 step durations {h['step_duration_s']} (T_sw {out['T_sw_s']:.3f}), early steps {h['early_steps']}, "
          f"min swing clearance mm {h['min_swing_clearance_mm']}")
    print(f"W4 KE ratio at touchdown {h['touchdown_KE_ratio']}, vx at step start {h['vx_at_step_start']}")
    print(f"B1 walk in rig: {out['B1_walk_in_rig']}")
    print(f"B2 walk-from-rest: {out['B2_walk_from_rest']}")
    print(f"B3 controller steps after the fall: {b['post_fall_controller_steps']}")
    print(f"B4 summary peak torque {b['summary_peak_torque_Nm']} N m (stall {out['stall_Nm']:.3f}), "
          f"SF {b['summary_servo_sf']}, roll period {b['summary_roll_period_s']}")
    return out


if __name__ == "__main__":
    main()
