"""Check the simulator against the closed-form models of the derivation
(docs/A_keel_derivation) before trusting it for anything the derivation
cannot answer.

  1. mass            MJCF total mass == CAD mass (results.json)
  2. rocking period  frontal rig, hips held, released from Phi: the first
                     cycle period vs analysis.lateral.Frontal.period at that
                     cycle's mean amplitude
  3. gap loss        velocity ratio per gap crossing from successive peaks,
                     sqrt(U(peak_k+1)/U(peak_k)), vs Frontal.gap_restitution
  4. static shift    frontal rig, one leg ramped to a, the other vertical:
                     settled roll vs the derivation's static pump roll
                     (Frontal with dz = (L - r_s)(1 - cos a))
  5. pitch           sagittal rig, hips held at 0, small lean: exponential
                     divergence rate vs sqrt(m g (h - r_s) / (I_yy + m h^2)),
                     the linearised rolling inverted pendulum. NEW: the
                     derivation has no counterpart, because it never
                     analyses standing still.

Writes out/<v>/sim/validation.json. Run: .venv/bin/python -m sim.validate
"""
from __future__ import annotations

import json
import math

import numpy as np

from analysis.lateral import Frontal
from common.params import G
from sim.model import ROOT, SimParams
from sim.run import Sim, run_headless

D2R = math.pi / 180


def frontal_model(res, L):
    rk = res["rocker"]
    I = np.array(res["I_whole_kgm2"])
    return Frontal(m=res["mass_total_kg"], h=res["com_height_m"], I=I[0, 0], R=rk["R_mm"] * 1e-3,
                   y_in=rk["y_in_mm"] * 1e-3, y_out=rk["y_out_mm"] * 1e-3)


def peaks(t, x):
    """Positive local maxima (parabolic interpolation): (times, values)."""
    i = np.where((x[1:-1] > x[:-2]) & (x[1:-1] >= x[2:]) & (x[1:-1] > 0))[0] + 1
    ts, vs = [], []
    for k in i:
        y0, y1, y2 = x[k - 1], x[k], x[k + 1]
        den = y0 - 2 * y1 + y2
        dx = 0.5 * (y0 - y2) / den if den != 0 else 0.0
        ts.append(t[k] + dx * (t[1] - t[0]))
        vs.append(y1 - 0.25 * (y0 - y2) * dx)
    return np.array(ts), np.array(vs)


def log_array(sim):
    return np.array([r[:-1] for r in sim.log.rows], float)


def main(variant="A", write=True, verbose=True):
    out = {}
    checks = []

    def check(name, sim_v, ref_v, tol, unit="", abs_tol=0.0):
        err = abs(sim_v - ref_v) / abs(ref_v)
        checks.append(dict(name=name, sim=float(sim_v), ref=float(ref_v), rel_err=float(err), tol=tol,
                           ok=bool(err <= tol or abs(sim_v - ref_v) <= abs_tol), unit=unit, abs_tol=abs_tol))

    # 1. mass
    s = Sim(variant, "passive", SimParams(rig="frontal"), ctrl_hz=500)
    res = s.rb.results
    fr = frontal_model(res, s.rb.L)
    check("total mass", float(sum(s.m.body_mass)), res["mass_total_kg"], 1e-4, "kg")

    # 2 + 3. free rocking in the frontal rig
    Phi = res["rocker"]["phi_max_deg"]
    s = Sim(variant, "passive", SimParams(rig="frontal"), ctrl_hz=500, init_roll_deg=Phi)
    run_headless(s, 6.0)
    A = log_array(s)
    tp, vp = peaks(A[:, 0], A[:, 1])
    tp, vp = np.r_[0.0, tp], np.r_[Phi, vp]
    T1 = tp[1] - tp[0]
    amp1 = 0.5 * (vp[0] + vp[1])
    check("rocking period, 1st cycle", T1, fr.period(amp1 * D2R), 0.03, "s")
    out["rocking_peaks_deg"] = vp[:6].tolist()
    out["rocking_peak_times_s"] = tp[:6].tolist()
    U0 = fr.U(0.0)
    r_sim = [math.sqrt((fr.U(b * D2R) - U0) / (fr.U(a * D2R) - U0)) for a, b in zip(vp[:4], vp[1:5])]
    # one positive peak to the next = two gap crossings
    r_cross = float(np.mean(r_sim)) ** 0.5
    check("gap-crossing velocity ratio", r_cross, fr.gap_restitution(), 0.03)
    out["T_exact_at_Phi_s"] = fr.period(Phi * D2R)
    out["step_period_s_results"] = res["step_period_s"]

    # 4. static weight shift
    L, r_s = s.rb.L, res["rocker"]["r_s_mm"] * 1e-3
    # Two hip angles inside the sole's rolling range asin(length/2 / r_s): +-19 deg for the
    # original r_s 250 mm, +-12 deg for the v2 sole (377.7 mm); beyond it the foot stands on
    # its toe edge and the rocker model does not apply.
    for a_deg in (8.0, 12.0):
        s = Sim(variant, "shift-static", SimParams(rig="frontal", rig_damping=0.5), ctrl_hz=200,
                gait_kw={"a_shift": a_deg * D2R})
        run_headless(s, 6.0)
        A = log_array(s)
        last = A[:, 0] > 5.0
        phi_sim = float(np.mean(A[last, 1]))
        out[f"shift_{a_deg:.0f}_osc_deg"] = float(np.ptp(A[last, 1]))
        dz = (L - r_s) * (1 - math.cos(a_deg * D2R))
        fr_dz = Frontal(fr.m, fr.h, fr.I, fr.R, fr.y_in, fr.y_out, dz_right=dz)
        # abs_tol 0.1 deg = ~0.25 mm of height difference between feet ~150 mm apart: the order
        # of the soft contact's sink under each foot. With the v2 sole the effect itself is that
        # small (dz = (L - r_s)(1 - cos a) = 0.3-0.7 mm, a roll of 0.2-0.5 deg), so this check
        # now only confirms its sign and size; with r_s 250 it was a 1-3 deg roll within 5 %.
        check(f"static roll, a = {a_deg:.0f} deg", phi_sim, abs(fr_dz.static_roll()) / D2R, 0.05, "deg",
              abs_tol=0.1)

    # 5. sagittal standing. With the CoM above the sole's centre of curvature (h > r_s) the
    # robot is an inverted pendulum on its sole: released 1 deg behind balance, i.e. outside
    # the +-0.5 deg dead band that the finite contact patch gives (a real PETG-on-floor
    # Hertz patch is of the same ~1 mm size), it diverges. Fit
    # theta(t) = theta* + A cosh(lam t) + B sinh(lam t) while |theta| < 8 deg.
    # With h < r_s (the v2 sole, docs/REAL_WORLD_PLAN.md) it is a rocking chair: the restoring
    # moment m g (r_s - h) theta is then smaller than the contact's rolling resistance at a
    # few degrees, so it stays where it is put. Check: no divergence within 6 s.
    m, h = res["mass_total_kg"], res["com_height_m"]
    if h <= r_s:
        s = Sim(variant, "passive", SimParams(rig="sagittal"), ctrl_hz=500, init_pitch_deg=-1.0)
        run_headless(s, 6.0, stop_on_fall=True)
        A = log_array(s)
        drift = float(np.max(np.abs(A[:, 2] - A[0, 2])))
        checks.append(dict(name="standing pitch: no divergence (r_s > h)", sim=drift, ref=0.5,
                           rel_err=drift / 0.5, tol=1.0, ok=bool(drift <= 0.5), unit="deg drift in 6 s"))
        out["pitch_balance_deg"] = float(A[-1, 2])
        out["pitch_drift_6s_deg"] = drift
        out["checks"] = checks
        return _finish(out, checks, variant, write, verbose)
    from scipy.optimize import curve_fit
    s = Sim(variant, "passive", SimParams(rig="sagittal"), ctrl_hz=500, init_pitch_deg=-1.0)
    run_headless(s, 3.0, stop_on_fall=True)
    A = log_array(s)
    w = np.abs(A[:, 2]) < 8.0
    w &= np.cumprod(w).astype(bool)
    f = lambda t, ts, a, b, lam: ts + a * np.cosh(lam * t) + b * np.sinh(lam * t)  # noqa: E731
    (ts, _, _, lam), _ = curve_fit(f, A[w, 0], A[w, 2], p0=(0.7, -1.7, 0.0, 2.5))
    lam = float(abs(lam))
    out["pitch_balance_deg"] = float(ts)
    I_yy = np.array(res["I_whole_kgm2"])[1, 1]
    lam_ref = math.sqrt(m * G * (h - r_s) / (I_yy + m * h * h))
    check("standing pitch divergence rate", lam, lam_ref, 0.10, "1/s")
    out["pitch_e_fold_time_s"] = 1 / lam
    out["pitch_time_1deg_to_10deg_s"] = math.log(10) / lam

    out["checks"] = checks
    return _finish(out, checks, variant, write, verbose)


def _finish(out, checks, variant, write, verbose):
    if write:
        d = ROOT / "out" / variant / "sim"
        d.mkdir(parents=True, exist_ok=True)
        (d / "validation.json").write_text(json.dumps(out, indent=2))
    if not verbose:
        return out
    w = max(len(c["name"]) for c in checks)
    for c in checks:
        print(f"  {'PASS' if c['ok'] else 'FAIL'}  {c['name']:<{w}}  sim {c['sim']:.4g}  "
              f"model {c['ref']:.4g} {c['unit']}  ({100 * c['rel_err']:.2f} %, tol {100 * c['tol']:.0f} %)")
    for k in ("pitch_balance_deg", "pitch_e_fold_time_s", "pitch_time_1deg_to_10deg_s",
              "pitch_drift_6s_deg", "shift_8_osc_deg", "shift_12_osc_deg"):
        if k in out:
            print(f"  {k}: {out[k]:.3f}")
    return out


if __name__ == "__main__":
    main()
