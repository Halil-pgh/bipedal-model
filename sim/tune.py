"""Search the walk controller's gains (sim.controller.GaitParams) in simulation.

    .venv/bin/python -m sim.tune                    # default search, writes out/A/sim/tune.json
    .venv/bin/python -m sim.tune --gens 30 --pop 56 --torsion 0.002

A run starts on the nominal cycle (sim.run.Sim, mode "walk"; the hand-start scenario:
"walk-from-tilt") and lasts T_RUN
seconds or until the IMU fall latch trips. Every candidate is scored on the same
SCENARIOS (nominal, floor friction 0.3, lateral and fore-aft pushes, half the twist
friction, hand start), so a gain set must walk in all of them. The cost is, lower = better:

    sum over scenarios of
        w_fall  * (T_RUN - time walked)                survive first
      + w_v     * |mean speed - v_nom| / v_nom         the derivation's speed
      + w_phi   * mean |roll peak - Phi| / Phi          the derivation's roll (= swing clearance)
      + w_tau   * max(0, peak servo torque - TAU_OK)    keep SF >= 2
      + w_scuff * scuffs per step
      + w_yaw   * max |heading| / 30 deg                twist about the vertical (W1)
      + w_rstd  * std(roll peaks) / Phi                 steady sideways rocking
      + w_vmin  * max(0, V_MIN - mean speed) / V_MIN    the real-world pass mark's speed
                                                        (sim.robustness; 0 = off by default)
(weights: WEIGHTS, or --w-<name>; tune.json records the ones used)

Real-world mode (--worlds K): the scenarios are K random worlds of sim.world (seeds
WORLD_SEED0.., kept apart from sim.robustness's benchmark seeds 0..), each a hand start that
lasts --world-T seconds, with the two-mass servo and the filtered IMU. The torque term then
penalises the RMS motor torque above TAU_RMS_OK of stall (the servo fighting its own play)
instead of the peak.

The optimiser is a plain (mu, lambda) evolution strategy with per-parameter step
sizes in normalised [0, 1] coordinates, seeded with the GaitParams defaults or a
previous tune.json (--start). The best gains go to out/A/sim/<--out>; they are copied
into GaitParams / controller.PRESETS, which name the file they came from.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import time
from multiprocessing import Pool

import numpy as np

from sim.model import ROOT, SimParams

D2R = math.pi / 180
T_RUN = 12.0
# (name, lower, upper, unit). Angles in degrees here, radians in GaitParams.
SPACE = [
    ("k_psi", 0.3, 40.0, "log"), ("d_psi", 0.0, 0.3, ""), ("T_psi_f", 0.005, 0.15, ""),
    ("psi_des", -5.0, 15.0, "deg"), ("delta0", -2.0, 3.0, "deg"), ("k_phi", 0.0, 1.5, ""),
    ("k_v", -0.3, 0.3, ""), ("s_lift", 0.0, 0.25, ""), ("s_reach", 0.45, 1.0, ""),
    ("swing_p", 0.4, 2.5, ""), ("c_land", 0.9, 1.15, ""), ("a_walk", 6.0, 14.0, "deg"),
    ("k_lean", 0.0, 0.6, ""),
    ("k_head", -0.3, 0.3, ""), ("land_roll", 0.2, 2.5, "deg"), ("land_cross", 0.1, 1.5, "deg"),
    ("k_wff", 0.0, 1.0, ""), ("k_psi2", 0.0, 30.0, ""), ("delta_max", 2.0, 10.0, "deg"),
    ("k_lean_i", 0.0, 0.5, ""),
]
# Co-design (--codesign, real-world mode only): robot dimensions searched together with the
# gains. Unit "design" = a SimParams change, applied on top of the world's design.
CODESIGN = [("r_s_mm", 350.0, 450.0, "design")]
DESIGN_KEYS = {e[0] for e in CODESIGN}


def design_params(kw: dict) -> dict:
    """Co-design values -> SimParams keyword changes."""
    out = {}
    if "r_s_mm" in kw:
        out["rocker_override"] = (("r_s_mm", float(kw["r_s_mm"])),)
    return out


SCENARIOS = [
    dict(name="nominal"),
    dict(name="mu 0.3", sp=dict(mu=0.3)),
    dict(name="push left 6 N", push=(3.0, 0.0, 6.0)),
    dict(name="push right 6 N", push=(4.3, 0.0, -6.0)),
    dict(name="push forward 3 N", push=(5.0, 3.0, 0.0)),
    dict(name="push back 3 N", push=(6.1, -3.0, 0.0)),
    dict(name="half the twist friction", torsion_scale=0.5),
    dict(name="hand start", mode="walk-from-tilt", init_roll=5.7),
]
WEIGHTS = dict(fall=10.0, v=2.0, phi=2.0, tau=2.0, scuff=1.0, yaw=1.0, rstd=2.0, vmin=0.0)
V_MIN = 0.10              # m/s, sim.robustness.PASS["speed_median"]
TAU_OK = 1.5
TAU_RMS_OK = 0.2          # RMS motor torque / stall above which the world runs are penalised
WORLD_SEED0 = 1000        # training worlds; sim.robustness tests on seeds 0..


def to_gait(x: np.ndarray) -> dict:
    """Normalised vector -> GaitParams keyword arguments (radians)."""
    out = {}
    for (name, lo, hi, unit), u in zip(SPACE, np.clip(x, 0.0, 1.0)):
        v = lo * (hi / lo) ** u if unit == "log" else lo + u * (hi - lo)
        out[name] = v * D2R if unit == "deg" else float(v)
    return out


def to_unit(name: str, v: float) -> float:
    """GaitParams value (radians for angles) -> its normalised coordinate in SPACE."""
    _, lo, hi, unit = next(e for e in SPACE if e[0] == name)
    if unit == "log":
        return math.log(max(v, 1e-12) / lo) / math.log(hi / lo)
    return (v / (D2R if unit == "deg" else 1.0) - lo) / (hi - lo)


def from_gait(gp) -> np.ndarray:
    return np.clip(np.array([to_unit(name, getattr(gp, name)) if hasattr(gp, name) else 0.5
                             for name, *_ in SPACE]), 0.0, 1.0)


def run_walk(gait_kw: dict, sp_kw: dict | None = None, push=None, T=T_RUN, torsion=None, mode="walk",
             init_roll_deg=0.0):
    """One walk; returns the metrics the cost uses."""
    from sim.run import Sim
    sp = SimParams(**(sp_kw or {}), **({} if torsion is None else {"torsion": torsion}))
    s = Sim("A", mode, sp, gait_kw=gait_kw, init_roll_deg=init_roll_deg)
    m, d = s.m, s.d
    n = int(round(T / m.opt.timestep))
    x0 = float(d.xpos[s.hw.torso][0])
    pushed = push is None
    peak_tau = 0.0
    yaw_max = 0.0
    b = s.hw.torso
    for _ in range(n):
        if not pushed and d.time >= push[0]:
            s.push(push[1], push[2])
            pushed = True
        s.step()
        peak_tau = max(peak_tau, float(np.max(np.abs(d.ctrl))))
        w, x, y, z = d.xquat[b]
        yaw_max = max(yaw_max, abs(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))
        if s.ctl.fallen or s.fell_at is not None:
            break
    t_end = d.time
    steps = s.ctl.log_steps
    late = [r for r in steps if r["t0"] > 1.0] or steps
    return dict(t=t_end, fell=bool(s.ctl.fallen or s.fell_at is not None), steps=len(steps),
                v=(float(d.xpos[s.hw.torso][0]) - x0) / max(t_end, 1e-3),
                roll_err=float(np.mean([abs(r["roll_peak"] - s.gp.phi_target) for r in late]))
                if late else s.gp.phi_target,
                roll_std=float(np.std([r["roll_peak"] for r in late])) if len(late) > 2 else s.gp.phi_target,
                phi=s.gp.phi_target, v_nom=s.gp.v_nom, peak_tau=peak_tau, yaw_max_deg=math.degrees(yaw_max),
                scuffs=sum(r["scuffs"] for r in steps) / max(len(steps), 1))


def run_world(gait_kw: dict, seed: int, sole: str, T: float, design: str = "cad", design_kw=None):
    """One hand-started walk in random world `seed` (sim.world); same metrics as run_walk, plus
    the RMS motor torque."""
    import sim.model as SM
    from sim import world as Wo
    from sim.run import Sim
    SM._CACHE.clear()        # one compiled model at a time: K worlds x every worker would not fit in memory
    base = SimParams(**{**Wo.DESIGNS[design], **design_params(design_kw or {})})
    w = Wo.sample(seed, sole, False, T, design=design, base=base)
    s = Sim("A", "walk-from-tilt", gait_kw=gait_kw, **w.sim_kwargs())
    m, d, hw = s.m, s.d, s.hw
    n = int(round(T / m.opt.timestep))
    x0 = float(d.xpos[hw.torso][0])
    yaw_max, tsq, k = 0.0, 0.0, 0
    for k in range(1, n + 1):
        s.step()
        tsq += hw.motor_torque(d, "L") ** 2 + hw.motor_torque(d, "R") ** 2
        if k % 20 == 0:
            wq, xq, yq, zq = d.xquat[hw.torso]
            yaw_max = max(yaw_max, abs(math.atan2(2 * (wq * zq + xq * yq), 1 - 2 * (yq * yq + zq * zq))))
        if s.ctl.fallen or s.fell_at is not None:
            break
    t_end = d.time
    steps = s.ctl.log_steps
    late = [r for r in steps if r["t0"] > 1.0] or steps
    tau_rms = math.sqrt(tsq / max(2 * k, 1)) / s.rb.stall
    return dict(t=t_end, T=T, fell=bool(s.ctl.fallen or s.fell_at is not None), steps=len(steps),
                v=(float(d.xpos[hw.torso][0]) - x0) / max(t_end, 1e-3),
                roll_err=float(np.mean([abs(r["roll_peak"] - s.gp.phi_target) for r in late]))
                if late else s.gp.phi_target,
                roll_std=float(np.std([r["roll_peak"] for r in late])) if len(late) > 2 else s.gp.phi_target,
                phi=s.gp.phi_target, v_nom=s.gp.v_nom, peak_tau=0.0, tau_rms=tau_rms,
                tau_pen=10.0 * max(0.0, tau_rms - TAU_RMS_OK), yaw_max_deg=math.degrees(yaw_max),
                scuffs=sum(r["scuffs"] for r in steps) / max(len(steps), 1))


def cost_of(metrics: list[dict], w: dict | None = None) -> float:
    w = w or WEIGHTS
    c = 0.0
    for r in metrics:
        c += w["fall"] * (r.get("T", T_RUN) - r["t"]) + w["v"] * abs(r["v"] - r["v_nom"]) / r["v_nom"]
        c += w["phi"] * r["roll_err"] / r["phi"]
        c += w["tau"] * r.get("tau_pen", max(0.0, r["peak_tau"] - TAU_OK))
        c += w["scuff"] * r["scuffs"] + w["yaw"] * r["yaw_max_deg"] / 30.0 + w["rstd"] * r["roll_std"] / r["phi"]
        c += w.get("vmin", 0.0) * max(0.0, V_MIN - r["v"]) / V_MIN
    return c


FAILED = dict(t=0.0, fell=True, steps=0, v=0.0, roll_err=1.0, phi=1.0, v_nom=1.0,
              peak_tau=10.0, scuffs=10.0, yaw_max_deg=180.0, roll_std=1.0)


def evaluate(args):
    x, torsion, w = args[:3]
    kw = dict(x) if isinstance(x, dict) else to_gait(x)   # the parent converts (it knows --codesign)
    dkw = {k: kw.pop(k) for k in list(kw) if k in DESIGN_KEYS}
    ms = []
    if len(args) > 3 and args[3]:                 # real-world mode
        seeds, sole, T, design = args[3]
        for sd in seeds:
            try:
                ms.append(run_world(kw, sd, sole, T, design, dkw))
            except Exception:  # noqa: BLE001
                ms.append(dict(FAILED, T=T))
        return cost_of(ms, w), ms
    for sc in SCENARIOS:
        tq = (SimParams.torsion if torsion is None else torsion) * sc.get("torsion_scale", 1.0)
        try:
            ms.append(run_walk(kw, sc.get("sp"), sc.get("push"), torsion=tq, mode=sc.get("mode", "walk"),
                               init_roll_deg=sc.get("init_roll", 0.0)))
        except Exception:  # noqa: BLE001 - an unphysical gain set is just a bad candidate
            ms.append(dict(FAILED))
    return cost_of(ms, w), ms


def search(gens=25, pop=56, mu=8, sigma0=0.15, torsion=None, seed=0, x0=None, verbose=True, weights=None,
           worlds=None):
    """worlds: (seeds, sole, T, design) for the real-world mode, else the SCENARIOS."""
    from sim.controller import GaitParams
    from sim.model import load
    rng = np.random.default_rng(seed)
    if x0 is None:
        from sim.world import DESIGNS
        rb, _ = load("A", SimParams(visual=False, **DESIGNS[worlds[3] if worlds else "cad"]))
        x0 = from_gait(GaitParams.from_results(rb.results, rb.q_limit, rb.L))
    mean, sig = np.array(x0, float), np.full(len(SPACE), sigma0)
    best = (math.inf, None, None)
    hist = []
    from sim.world import pool_workers
    with Pool(pool_workers(), maxtasksperchild=20) as pool:
        for g in range(gens):
            X = np.clip(mean + sig * rng.standard_normal((pop, len(SPACE))), 0.0, 1.0)
            X[0] = mean if g == 0 else best[1]
            res = pool.map(evaluate, [(to_gait(x), torsion, weights or WEIGHTS, worlds) for x in X], chunksize=1)
            costs = np.array([r[0] for r in res])
            order = np.argsort(costs)
            if costs[order[0]] < best[0]:
                best = (float(costs[order[0]]), X[order[0]].copy(), res[order[0]][1])
            elite = X[order[:mu]]
            w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
            w /= w.sum()
            new_mean = w @ elite
            sig = np.clip(0.7 * sig + 0.3 * np.sqrt(w @ (elite - mean) ** 2) * 1.2, 0.01, 0.3)
            mean = new_mean
            walked = [round(m["t"], 1) for m in best[2]]
            hist.append(dict(gen=g, best=best[0], gen_best=float(costs[order[0]]), walked=walked))
            if verbose:
                print(f"gen {g:2d}: gen best {costs[order[0]]:8.2f}  overall {best[0]:8.2f}  walked {walked}",
                      flush=True)
    return best, hist


A_LAUNCH_DEG = np.arange(4.0, 22.1, 2.0)
T_LAUNCH_S = np.array([0.06, 0.1, 0.15, 0.2, 0.3])


def _launch_eval(args):
    gait, a, T, torsion = args
    kw = dict(gait, a_launch=a * D2R, T_launch=float(T))
    r = run_walk(kw, torsion=torsion, mode="walk-from-rest")
    return float(a), float(T), r


def tune_launch(gait: dict, torsion=None) -> dict:
    """Grid over the walk-from-rest launch (GaitParams.a_launch, T_launch) with the walk
    gains fixed; same cost as the walk search, one scenario (start from rest)."""
    jobs = [(gait, a, T, torsion) for a in A_LAUNCH_DEG for T in T_LAUNCH_S]
    with Pool() as pool:
        res = pool.map(_launch_eval, jobs)
    rows = [dict(a_launch_deg=a, T_launch_s=T, cost=cost_of([r]), **r) for a, T, r in res]
    rows.sort(key=lambda r: r["cost"])
    return dict(best=rows[0], grid=rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--gens", type=int, default=25)
    ap.add_argument("--pop", type=int, default=56)
    ap.add_argument("--sigma", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--torsion", type=float, default=None, help="override SimParams.torsion (m)")
    ap.add_argument("--start", default=None, help="tune.json to start from (default: GaitParams defaults)")
    for k, v in WEIGHTS.items():
        ap.add_argument(f"--w-{k}", type=float, default=v, help=f"cost weight '{k}' (default {v})")
    ap.add_argument("--out", default="tune.json", help="file name in out/A/sim/")
    ap.add_argument("--worlds", type=int, default=0,
                    help="real-world mode: tune on this many random worlds (sim.world) instead of SCENARIOS")
    ap.add_argument("--sole", default="sim-default", help="sim.world sole for --worlds")
    ap.add_argument("--design", default="cad", help="sim.world design for --worlds (sim.world.DESIGNS)")
    ap.add_argument("--codesign", action="store_true",
                    help="also search the robot dimensions in CODESIGN (with --worlds)")
    ap.add_argument("--world-T", type=float, default=15.0, help="seconds per world run")
    ap.add_argument("--launch", action="store_true",
                    help="grid-search the walk-from-rest launch with the current GaitParams walk gains "
                         "(writes out/A/sim/tune_launch.json)")
    a = ap.parse_args()
    if a.launch:
        from sim.controller import GaitParams
        from sim.model import load
        rb, _ = load("A")
        gp = GaitParams.from_results(rb.results, rb.q_limit, rb.L)
        gait = {k: getattr(gp, k) for k, *_ in SPACE}
        out = tune_launch(gait, a.torsion)
        out["torsion"] = a.torsion if a.torsion is not None else SimParams.torsion
        f = ROOT / "out" / "A" / "sim" / "tune_launch.json"
        f.write_text(json.dumps(out, indent=1))
        for r in out["grid"][:8]:
            print(f"  a_launch {r['a_launch_deg']:5.1f} deg  T_launch {r['T_launch_s']:.2f} s: walked {r['t']:5.2f} s, "
                  f"{r['steps']} steps, v {r['v']:.3f} m/s, cost {r['cost']:.1f}")
        print(f"wrote {f.relative_to(ROOT)}")
        return
    if a.codesign:
        assert a.worlds, "--codesign needs --worlds"
        SPACE.extend(CODESIGN)
    x0 = None
    if a.start:
        from sim.controller import GaitParams
        st = json.loads(open(a.start).read())
        g = dict(st["gait"], **st.get("design_params", {}))
        g.setdefault("a_walk", g.get("alpha", GaitParams.a_walk))   # older files: "alpha"
        x0 = np.clip(np.array([to_unit(name, g.get(name, getattr(GaitParams, name, lo)))
                               for name, lo, *_ in SPACE]), 0, 1)
    t0 = time.perf_counter()
    weights = {k: getattr(a, f"w_{k}") for k in WEIGHTS}
    worlds = ((list(range(WORLD_SEED0, WORLD_SEED0 + a.worlds)), a.sole, a.world_T, a.design)
              if a.worlds else None)
    (c, x, ms), hist = search(a.gens, a.pop, sigma0=a.sigma, torsion=a.torsion, seed=a.seed, x0=x0,
                              weights=weights, worlds=worlds)
    gait = to_gait(x)
    readable = {k: (round(v / D2R, 3) if u == "deg" else round(v, 4)) for (k, _, _, u), v in zip(SPACE, gait.values())}
    dparams = {k: gait.pop(k) for k in list(gait) if k in DESIGN_KEYS}
    out = dict(cost=c, torsion=a.torsion if a.torsion is not None else SimParams.torsion,
               seed=a.seed, gens=a.gens, pop=a.pop, weights=weights, start=a.start,
               start_gait=None if x0 is None else to_gait(x0),
               wall_s=time.perf_counter() - t0,
               gait=gait, design_params=dparams, gait_readable=readable,
               worlds=None if worlds is None else dict(seeds=worlds[0], sole=worlds[1], T=worlds[2],
                                                       design=worlds[3]),
               scenarios=([dict(name=f"world {sd}", **m) for sd, m in zip(worlds[0], ms)] if worlds else
                          [dict(name=sc["name"], **m) for sc, m in zip(SCENARIOS, ms)]),
               history=hist)
    f = ROOT / "out" / "A" / "sim" / a.out
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(out, indent=1))
    print(json.dumps(out["gait_readable"], indent=1))
    for sc in out["scenarios"]:
        print(f"  {sc['name']:<18} walked {sc['t']:5.2f} s  steps {sc['steps']:3d}  v {sc['v']:.3f} m/s  "
              f"roll err {math.degrees(sc['roll_err']):.2f} deg  peak tau {sc['peak_tau']:.2f} N m  "
              f"max yaw {sc['yaw_max_deg']:.1f} deg")
    print(f"wrote {f.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
