"""Design studies: one change at a time, hand-started 20 s walks (docs/REAL_WORLD_PLAN.md).

    .venv/bin/python -m sim.study factors      # today's robot: which single tolerance tips it over?
    .venv/bin/python -m sim.study r_s          # sagittal sole radius vs pitch disturbances
    .venv/bin/python -m sim.study pitch-loop   # stance-hip pitch loop gains vs servo play
    .venv/bin/python -m sim.study pump         # sagittal radius vs the hip-tilt roll pump (frontal rig)
    .venv/bin/python -m sim.study slope        # how steep a floor the walk survives

Unlike sim.robustness (many random worlds at once), each run here changes ONE thing from the
ideal world, so the cause of a fall is known. Writes out/A/sim/study_<name>.json.
"""
from __future__ import annotations

import argparse
import json
import time
from multiprocessing import Pool

from sim.model import ROOT

T_RUN = 20.0
ROLL0 = 5.7          # deg, the hand start's release tilt (phi_max of variant A)

# (label, SimParams changes, Sim keyword changes); "servo": "nominal" = sim.hardware.ServoParams()
FACTORS = [
    ("ideal", {}, {}),
    ("torso CoM x +5 mm", dict(torso_com_shift_mm=(5, 0, 0)), {}),
    ("torso CoM x -5 mm", dict(torso_com_shift_mm=(-5, 0, 0)), {}),
    ("torso CoM y +3 mm", dict(torso_com_shift_mm=(0, 3, 0)), {}),
    ("torso CoM z +5 mm", dict(torso_com_shift_mm=(0, 0, 5)), {}),
    ("torso mass +5 %", dict(torso_mass_scale=1.05), {}),
    ("torso mass -5 %", dict(torso_mass_scale=0.95), {}),
    ("left leg mass +5 %", dict(leg_mass_scale=(1.05, 1.0)), {}),
    ("left sole 0.5 mm lower", dict(sole_dz_mm=(0.5, 0.0)), {}),
    ("left sole 0.5 mm higher", dict(sole_dz_mm=(-0.5, 0.0)), {}),
    ("foot switch force x0.7", {}, dict(switch_scale=0.7)),
    ("foot switch force x1.3", {}, dict(switch_scale=1.3)),
    ("slope +1.5 deg (uphill)", dict(slope_deg=1.5), {}),
    ("slope -1.5 deg (downhill)", dict(slope_deg=-1.5), {}),
    ("bumps 1 mm", dict(bump_mm=1.0, bump_seed=7, bump_len_m=0.15), {}),
    ("friction mu 0.4", dict(mu=0.4), {}),
    ("twist grip 1 mm", dict(torsion=0.001), {}),
    ("twist grip 3 mm", dict(torsion=0.003), {}),
    ("soft contact 6 ms", dict(solref=(0.006, 1.0)), {}),
    ("servo: nominal play and lag", {}, dict(servo="nominal")),
]
R_S_CASES = [c for c in FACTORS if c[0] in ("ideal", "torso CoM x +5 mm", "torso CoM x -5 mm",
                                              "slope +1.5 deg (uphill)", "slope -1.5 deg (downhill)",
                                              "servo: nominal play and lag")]
R_S_VALUES = (250.0, 370.0, 450.0, 600.0)
PSI_RS = (250.0, 450.0)
PSI_K = (1.0, 3.0, 8.952)        # 8.952 = the GaitParams default
PSI_D = (0.0, 0.1, 0.2786)       # 0.2786 = the GaitParams default
PUMP_RS = (250.0, 350.0, 400.0, 420.0, 450.0)
PUMP_FOOT_G = -40.0              # the v2 feet (sim.world.DESIGNS)
SLOPE_RS = (250.0, 450.0)
SLOPES = (-1.0, -0.5, -0.25, 0.25, 0.5, 1.0)


def run_one(job) -> dict:
    label, sp_kw, sim_kw, gait_kw = job
    if sim_kw.get("mode") == "shift":
        return run_pump(label, sp_kw)
    import sim.model as SM
    from sim.hardware import ServoParams
    from sim.model import SimParams
    from sim.run import Sim, run_headless
    SM._CACHE.clear()                       # one model per process at a time (memory)
    kw = dict(sim_kw)
    if kw.get("servo") == "nominal":
        kw["servo"] = ServoParams()
        sp_kw = dict(sp_kw, ctrl_scale=3.0)  # the two-mass servo passes gear torques above stall
    s = Sim("A", "walk-from-tilt", SimParams(visual=False, **sp_kw), init_roll_deg=ROLL0,
            gait_kw=gait_kw or None, **kw)
    r = run_headless(s, T_RUN)
    return dict(label=label, fell_at_s=r["fell_at_s"], distance_x_m=r["distance_x_m"],
                steps=len(s.ctl.log_steps))


def run_pump(label, sp_kw) -> dict:
    """Resonant hip-tilt pumping from rest on the frontal rig (the test_sim pump test)."""
    import sim.model as SM
    from sim.model import SimParams
    from sim.run import Sim, run_headless
    SM._CACHE.clear()
    s = Sim("A", "shift", SimParams(visual=False, rig="frontal", **sp_kw))
    r = run_headless(s, 15.0)
    return dict(label=label, fell_at_s=r["fell_at_s"], roll_amp_last3s_deg=r["roll_amp_last3s_deg"],
                phi_max_deg=s.rb.results["rocker"]["phi_max_deg"])


def jobs_for(name: str) -> list:
    if name == "factors":
        return [(lab, sp, kw, {}) for lab, sp, kw in FACTORS]
    if name == "r_s":
        return [(f"r_s {rs:.0f} mm | {lab}", dict(sp, rocker_override=(("r_s_mm", rs),)), kw, {})
                for rs in R_S_VALUES for lab, sp, kw in R_S_CASES]
    if name == "pitch-loop":
        return [(f"r_s {rs:.0f} mm | k_psi {k:g} | d_psi {d:g}", dict(rocker_override=(("r_s_mm", rs),)),
                 dict(servo="nominal"), dict(k_psi=k, d_psi=d))
                for rs in PSI_RS for k in PSI_K for d in PSI_D]
    if name == "pump":
        return [(f"r_s {rs:.0f} mm, feet {PUMP_FOOT_G:+.0f} g", dict(rocker_override=(("r_s_mm", rs),),
                 foot_mass_delta_g=PUMP_FOOT_G), dict(mode="shift"), {}) for rs in PUMP_RS]
    if name == "slope":
        return [(f"r_s {rs:.0f} mm | slope {sl:+.2f} deg", dict(slope_deg=sl, rocker_override=(("r_s_mm", rs),)),
                 {}, {}) for rs in SLOPE_RS for sl in SLOPES]
    raise KeyError(name)


def run(name: str, workers: int | None = None) -> dict:
    from sim.world import pool_workers
    jobs = jobs_for(name)
    t0 = time.time()
    with Pool(min(len(jobs), workers or pool_workers()), maxtasksperchild=4) as p:
        rows = p.map(run_one, jobs, chunksize=1)
    out = dict(study=name, duration_s=T_RUN, init_roll_deg=ROLL0, wall_s=round(time.time() - t0, 1), runs=rows)
    f = ROOT / "out" / "A" / "sim" / f"study_{name}.json"
    f.write_text(json.dumps(out, indent=1))
    for r in rows:
        if "roll_amp_last3s_deg" in r:
            print(f"  {r['label']:<44} roll amplitude after 12 s of pumping {r['roll_amp_last3s_deg']:5.2f} deg "
                  f"(design {r['phi_max_deg']:.2f})")
            continue
        fell = "walks 20 s" if r["fell_at_s"] is None else f"falls at {r['fell_at_s']:5.2f} s"
        print(f"  {r['label']:<44} {fell}   {r['steps']:3d} steps   x {r['distance_x_m']:+.2f} m")
    print(f"wrote {f.relative_to(ROOT)}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("study", choices=("factors", "r_s", "pitch-loop", "pump", "slope", "all"))
    ap.add_argument("--workers", type=int, default=None)
    a = ap.parse_args()
    for n in (("factors", "r_s", "pitch-loop", "pump", "slope") if a.study == "all" else (a.study,)):
        print(n)
        run(n, a.workers)


if __name__ == "__main__":
    main()
