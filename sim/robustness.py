"""Robustness benchmark: the walk in many random "real rooms" (docs/REAL_WORLD_PLAN.md).

    .venv/bin/python -m sim.robustness --label baseline                  # 100 worlds, default gains
    .venv/bin/python -m sim.robustness --label ds --gait design-speed
    .venv/bin/python -m sim.robustness --label x --gains out/A/sim/tune_real.json --sole tread
    .venv/bin/python -m sim.robustness --label baseline-push --pushes

Every run draws a World (sim.world: floor, servos, IMU, build tolerances, hand start), starts
the walk from a hand release (mode walk-from-tilt) and lasts --duration seconds or until the
torso hits the floor. Seeds 0..n-1 by default, so two gain sets or two designs meet the same
rooms. Writes out/<v>/sim/robustness_<label>.json: the configuration, one row per run, and
the summary against the pass mark PASS.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from multiprocessing import Pool

import mujoco
import numpy as np

from sim import world as W
from sim.model import ROOT

D = 180 / math.pi

# The pass mark of docs/REAL_WORLD_PLAN.md
PASS = dict(
    survive=0.90,          # share of runs that do not fall
    speed_median=0.10,     # m/s, median over the runs that do not fall
    heading_deg=30.0,      # max |heading| ...
    heading_share=0.90,    # ... in this share of the runs that do not fall
    clear_mm=3.0,          # swing clearance ...
    clear_share=0.95,      # ... in this share of the steps
    tau_rms=0.30,          # RMS motor torque / stall over a run (heating) ...
    tau_rms_share=0.90,    # ... at most this in this share of the runs. ASSUMPTION: a hobby servo
                           # runs continuously at about a third of stall; measure (checklist).
                           # The per-step PEAK is reported but not marked: a position servo
                           # saturates its motor on every error over stall/kp (~3 deg), by design.
)


def gains(gait: str | None, gains_file: str | None) -> dict:
    """GaitParams keyword overrides: a controller.PRESETS name or a sim.tune output file."""
    from sim.controller import PRESETS
    if gains_file:
        g = json.loads((ROOT / gains_file).read_text() if not gains_file.startswith("/")
                       else open(gains_file).read())
        g = dict(g.get("gait", g))
        if "alpha" in g:            # old tune files call a_walk "alpha"
            g["a_walk"] = g.pop("alpha")
        return g
    return dict(PRESETS[gait or "default"])


def run_world(job) -> dict:
    """One world: returns the per-run metrics."""
    seed, sole, pushes, T, gait_kw, variant, groups, design, ranges = job
    import sim.model as SM
    from sim.run import Sim
    SM._CACHE.clear()                              # one compiled model per world
    w = W.sample(seed, sole, pushes, T, groups=groups, design=design, ranges=ranges)
    s = Sim(variant, "walk-from-tilt", gait_kw=gait_kw, **w.sim_kwargs())
    m, d, hw, ctl = s.m, s.d, s.hw, s.ctl
    dt = m.opt.timestep
    stall = s.rb.stall
    x0 = float(d.xpos[hw.torso][0])
    pushes_left = list(w.pushes)
    steps = {}                                     # step index -> dict(tau, clear)
    yaw_max = 0.0
    tau_sq, n_tau = 0.0, 0
    k = 0
    while d.time < T:
        if pushes_left and d.time >= pushes_left[0][0]:
            _, fx, fy = pushes_left.pop(0)
            s.push(fx, fy)
        s.step()
        k += 1
        ctl = s.ctl
        if s.fell_at is not None or ctl.fallen:
            # either the torso touched the floor (Sim.fell_at) or the controller saw a
            # tip-over (roll or pitch past its limit); stop shortly after either
            t_f = min(x for x in (s.fell_at, getattr(ctl, "fallen_at", None)) if x is not None)
            if d.time > t_f + 0.2:
                break
            continue
        tm = [abs(hw.motor_torque(d, side)) for side in "LR"]
        tau_sq += tm[0] ** 2 + tm[1] ** 2
        n_tau += 2
        if k % 20 == 0:
            wq, xq, yq, zq = d.xquat[hw.torso]
            yaw_max = max(yaw_max, abs(math.atan2(2 * (wq * zq + xq * yq), 1 - 2 * (yq * yq + zq * zq))) * D)
        if getattr(ctl, "state", None) != "walk":
            continue
        info = steps.setdefault(len(ctl.log_steps), dict(tau=0.0, clear=math.inf))
        info["tau"] = max(info["tau"], *tm)
        ph = (d.time - ctl.t0) / max(ctl.T_land, 1e-3)
        if 0.15 < ph < 0.85 and k % 4 == 0:
            sw = "R" if ctl.stance == "L" else "L"
            info["clear"] = min(info["clear"], hw.sole_height(d, sw) * 1e3)
    t_falls = [x for x in (s.fell_at, getattr(s.ctl, "fallen_at", None)) if x is not None]
    fell = bool(t_falls)
    t_end = min(t_falls) if fell else T
    dist = float(d.xpos[hw.torso][0] - x0)
    st = [steps[i] for i in sorted(steps) if i < len(s.ctl.log_steps)]   # completed steps only
    return dict(seed=seed, fell=fell, fell_at=(t_end if fell else None), walked_s=round(t_end, 3),
                started=getattr(s.ctl, "state", "") == "walk" or len(s.ctl.log_steps) > 0,
                steps=len(s.ctl.log_steps), dist_m=round(dist, 4), speed=round(dist / max(t_end, 1e-3), 4),
                yaw_max_deg=round(yaw_max, 2),
                clear_mm=[round(x["clear"], 2) for x in st if x["clear"] < math.inf],
                tau_peak=[round(x["tau"] / stall, 3) for x in st],
                tau_rms=round(math.sqrt(tau_sq / max(n_tau, 1)) / stall, 4),
                roll_peak_deg=[round(r["roll_peak"] * D, 2) for r in s.ctl.log_steps],
                world=w.summary())


def summarize(rows: list, pm: dict = PASS) -> dict:
    n = len(rows)
    ok = [r for r in rows if not r["fell"]]
    clear = np.concatenate([r["clear_mm"] for r in rows if r["clear_mm"]] or [np.zeros(0)])
    tau = np.concatenate([r["tau_peak"] for r in rows if r["tau_peak"]] or [np.zeros(0)])
    roll = np.concatenate([r["roll_peak_deg"][3:] for r in ok if len(r["roll_peak_deg"]) > 3] or [np.zeros(0)])
    speeds = [r["speed"] for r in ok]
    out = dict(
        n=n,
        survive=len(ok) / n,
        speed_median=float(np.median(speeds)) if speeds else 0.0,
        speed_p10=float(np.percentile(speeds, 10)) if speeds else 0.0,
        heading_share=(sum(r["yaw_max_deg"] <= pm["heading_deg"] for r in ok) / len(ok)) if ok else 0.0,
        heading_median_deg=float(np.median([r["yaw_max_deg"] for r in ok])) if ok else None,
        clear_share=float(np.mean(clear >= pm["clear_mm"])) if clear.size else 0.0,
        clear_p5_mm=float(np.percentile(clear, 5)) if clear.size else None,
        tau_share=float(np.mean(tau <= 0.5)) if tau.size else 0.0,
        tau_rms_share=float(np.mean([r["tau_rms"] <= pm["tau_rms"] for r in rows])),
        tau_p99=float(np.percentile(tau, 99)) if tau.size else None,
        tau_rms_median=float(np.median([r["tau_rms"] for r in rows])),
        roll_peak_median_deg=float(np.median(np.abs(roll))) if roll.size else None,
        fell_at_median_s=float(np.median([r["fell_at"] for r in rows if r["fell"]])) if n > len(ok) else None,
    )
    out["pass"] = dict(
        survive=out["survive"] >= pm["survive"],
        speed=out["speed_median"] >= pm["speed_median"],
        heading=out["heading_share"] >= pm["heading_share"],
        clearance=out["clear_share"] >= pm["clear_share"],
        torque=out["tau_rms_share"] >= pm["tau_rms_share"],
    )
    out["pass_all"] = all(out["pass"].values())
    return out


def run(label: str, n=100, seed0=0, sole="sim-default", pushes=False, T=30.0, gait=None, gains_file=None,
        variant="A", workers=None, write=True, verbose=True, gait_kw=None, groups=W.GROUPS,
        design="cad", stretch=False) -> dict:
    """stretch: pushes on and the STRETCH ranges (ramps) of sim.world; label it apart."""
    ranges = W.STRETCH if stretch else None
    pushes = pushes or stretch
    gk = gait_kw if gait_kw is not None else gains(gait, gains_file)
    jobs = [(seed0 + i, sole, pushes, T, gk, variant, tuple(groups), design, ranges) for i in range(n)]
    t0 = time.time()
    with Pool(workers or W.pool_workers(), maxtasksperchild=4) as p:
        rows = p.map(run_world, jobs, chunksize=1)
    summ = summarize(rows)
    out = dict(label=label, variant=variant, design=design, stretch=stretch, n=n, seed0=seed0, sole=sole,
               pushes=pushes,
               duration_s=T,
               groups=list(groups),
               gait=gait, gains_file=gains_file, gait_kw=gk, pass_mark=PASS, summary=summ,
               wall_s=round(time.time() - t0, 1), runs=rows)
    if write:
        f = ROOT / "out" / variant / "sim" / f"robustness_{label}.json"
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps(out, indent=1))
        if verbose:
            print(f"wrote {f.relative_to(ROOT)}")
    if verbose:
        print_summary(out)
    return out


def print_summary(out: dict):
    s = out["summary"]
    ok = lambda k: "PASS" if s["pass"][k] else "fail"   # noqa: E731
    print(f"{out['label']}: {out['n']} worlds, design {out.get('design', 'cad')}, sole {out['sole']}, "
          f"pushes {out['pushes']}, "
          f"{out['duration_s']} s each ({out['wall_s']} s wall)")
    print(f"  survive   {s['survive']:6.1%}  (>= {PASS['survive']:.0%})  {ok('survive')}"
          + (f"   median fall at {s['fell_at_median_s']:.1f} s" if s["fell_at_median_s"] else ""))
    print(f"  speed     median {s['speed_median']:.3f} m/s, p10 {s['speed_p10']:.3f}  (>= {PASS['speed_median']})  {ok('speed')}")
    print(f"  heading   {s['heading_share']:6.1%} within {PASS['heading_deg']:.0f} deg, median max "
          f"{s['heading_median_deg']} deg  {ok('heading')}")
    print(f"  clearance {s['clear_share']:6.1%} of steps >= {PASS['clear_mm']} mm, p5 {s['clear_p5_mm']}  {ok('clearance')}")
    print(f"  torque    {s['tau_rms_share']:6.1%} of runs with RMS <= {PASS['tau_rms']} stall (>= "
          f"{PASS['tau_rms_share']:.0%}), RMS median {s['tau_rms_median']:.3f}; step peaks <= 0.5 stall "
          f"{s['tau_share']:.1%}, p99 {s['tau_p99']:.2f}  {ok('torque')}")
    print(f"  roll peak median {s['roll_peak_median_deg']} deg   ALL: {'PASS' if s['pass_all'] else 'fail'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--label", required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--sole", default="sim-default", choices=sorted(W.SOLES))
    ap.add_argument("--design", default="cad", choices=sorted(W.DESIGNS))
    ap.add_argument("--pushes", action="store_true")
    ap.add_argument("--stretch", action="store_true", help="pushes and ramps up to 1.5 deg (sim.world.STRETCH)")
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--gait", default=None, help="controller.PRESETS name (default: the GaitParams defaults)")
    ap.add_argument("--gains", default=None, help="sim.tune output (its 'gait' entry)")
    ap.add_argument("--variant", default="A")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--only", default=",".join(W.GROUPS),
                    help=f"comma list of the random effect groups to switch on ({','.join(W.GROUPS)})")
    a = ap.parse_args()
    groups = tuple(g for g in a.only.split(",") if g)
    assert set(groups) <= set(W.GROUPS), groups
    run(a.label, a.n, a.seed0, a.sole, a.pushes, a.duration, a.gait, a.gains, a.variant, a.workers,
        groups=groups, design=a.design, stretch=a.stretch)


if __name__ == "__main__":
    main()
