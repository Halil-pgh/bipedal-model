"""Random "real room" worlds for the simulator's real-world mode (docs/REAL_WORLD_PLAN.md).

    .venv/bin/python -m sim.world --seed 3            # print one world
    .venv/bin/python -m sim.world --seed 3 --sole tread

A World is one draw of everything the ideal simulation takes as exact: the floor (friction,
twist grip, slope, bumps), the two servos (gains, deadband, gear play, rotor inertia, battery
sag, 50 Hz command frames), the IMU (noise, bias, misalignment, filtered angles), the build
(masses, CoM, leg length mismatch, switch spring) and the hand start (tilt and pitch at the
release). sim.robustness runs many of them.

Every range is an ASSUMPTION until the measurements in docs/MEASUREMENT_CHECKLIST.md replace
it. The sole ranges come from sim.contact (twist grip) and typical friction values.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
from dataclasses import dataclass, field

import numpy as np

from sim.hardware import ImuParams, ServoParams
from sim.model import ROOT, SimParams

D2R = math.pi / 180

# Sole options: friction mu range, twist grip range (m) and contact time constant range (s).
# The twist grips come from sim.contact (out/<v>/sim/contact.json) and span -50 % / +20 % of
# its estimate (the estimates are upper bounds); the friction ranges are ASSUMPTIONS for
# common indoor floors (tile, laminate, sealed concrete).
def _soles(variant: str = "A") -> dict:
    out = {
        # today's SimParams default (mu 0.5, 2 mm), +-50 %: the world the gains were tuned near
        "sim-default": dict(mu=(0.4, 0.6), torsion=(1.0e-3, 3.0e-3), solref_t=(0.004, 0.006)),
    }
    f = ROOT / "out" / variant / "sim" / "contact.json"
    if f.exists():
        c = json.loads(f.read_text())
        span = lambda t: (0.5 * t, 1.2 * t)   # noqa: E731
        out["petg"] = dict(mu=(0.3, 0.5), torsion=span(c["petg"]["torsion_m"]), solref_t=(0.004, 0.006))
        out["rubber-strip"] = dict(mu=(0.5, 0.8), torsion=span(c["rubber"]["torsion_m"]), solref_t=(0.004, 0.008))
        if "treads" in c:
            t = c["treads"][c["chosen_tread"]]
            out["tread"] = dict(mu=(0.6, 1.0), torsion=span(t["torsion_m"]), solref_t=(0.006, 0.012),
                                name=c["chosen_tread"])
    return out


SOLES = _soles()

# Robot designs, as SimParams changes over the CAD robot in out/A (docs/REAL_WORLD_PLAN.md).
# "cad" is the robot as built: since 2026-12-11 the v2 redesign, i.e. a 4.5 mm tread under the
# shoe, 50 g of steel ballast in each shoe (the most the servo rule SF >= 2 allows) and sagittal
# sole radius r_s 416.3 mm (was 250; sim.tune --codesign, out/A/sim/tune_real_ballast.json).
# Ballast lowers the CoM height h, so the rocking chair's margin r_s - h grows: a CoM error d or a
# floor slope a then tilts the robot less (~ d / (r_s - h), a r_s / (r_s - h)).
# "no-ballast" takes it out again for comparison; "ballast-150" is more ballast, which the sim
# likes but which breaks SF >= 2 (docs/REAL_WORLD_PLAN.md, finding 7).
DESIGNS = {
    "cad": {},
    "no-ballast": dict(foot_mass_delta_g=-50.0),
    "ballast-150": dict(foot_mass_delta_g=100.0),
}

RANGES = dict(
    # floor
    slope_deg=(-0.5, 0.5),          # a room floor: ~5x the tilt a flatness spec allows (~0.1 deg);
                                    # gentle ramps (1.5 deg) are in STRETCH
    bump_mm=(0.0, 1.0),             # peak height of smooth bumps: tile lips, warped laminate
    bump_len_m=(0.10, 0.30),
    # build tolerances
    torso_mass_scale=(0.95, 1.05),
    torso_com_mm=(5.0, 3.0, 5.0),   # +- per axis
    leg_mass_scale=(0.95, 1.05),
    sole_dz_mm=0.5,                 # +- per sole: print and assembly tolerance on leg length
    switch_scale=(0.7, 1.3),        # shoe spring and switch force
    # servos, drawn per side (sim.hardware.ServoParams)
    kp=(40.0, 90.0), kd=(0.3, 0.8),
    deadband_deg=(0.1, 0.4),        # DS3235 dead band 3 us ~ 0.3 deg
    backlash_deg=(0.2, 0.8),        # metal-gear hobby servo play at the horn
    J_rotor=(0.0015, 0.007),        # kg m^2: 2e-8..1e-7 kg m^2 rotor x ratio ~270 squared
    k_gear=(40.0, 150.0),
    stall_scale=(0.85, 1.0), w0_scale=(0.85, 1.0),   # battery sag
    # IMU after the start-up calibration (held still on a level jig)
    gyro_bias_dps=0.1, acc_bias_ms2=0.05, mount_deg=0.3,
    # hand start (SIM_ISSUES B2)
    init_roll_deg=(4.0, 7.0), init_pitch_deg=(-1.0, 1.0),
    # optional pushes (W7): 0.1 s on the torso
    push_N=(1.0, 3.0), n_push=(1, 2),
)


@dataclass
class World:
    seed: int
    sole: str
    design: str
    sp: SimParams
    servo: dict
    imu: ImuParams
    switch_scale: float
    init_roll_deg: float
    init_pitch_deg: float
    pushes: list = field(default_factory=list)    # (t, fx, fy) in s, N, N

    def sim_kwargs(self) -> dict:
        """Keyword arguments for sim.run.Sim (besides variant, mode and gains)."""
        return dict(sp=self.sp, servo=self.servo, imu=self.imu, switch_scale=self.switch_scale,
                    init_roll_deg=self.init_roll_deg, init_pitch_deg=self.init_pitch_deg)

    def summary(self) -> dict:
        sp = self.sp
        out = dict(seed=self.seed, sole=self.sole, design=self.design, mu=sp.mu, torsion_mm=sp.torsion * 1e3,
                   slope_deg=sp.slope_deg, bump_mm=sp.bump_mm, bump_len_m=sp.bump_len_m,
                   solref_t=sp.solref[0], torso_mass_scale=sp.torso_mass_scale,
                   torso_com_shift_mm=list(sp.torso_com_shift_mm), leg_mass_scale=list(sp.leg_mass_scale),
                   sole_dz_mm=list(sp.sole_dz_mm), switch_scale=self.switch_scale,
                   init_roll_deg=self.init_roll_deg, init_pitch_deg=self.init_pitch_deg,
                   pushes=self.pushes)
        for s, p in (self.servo or {}).items():
            out[f"servo_{s}"] = dict(kp=p.kp, kd=p.kd, deadband_deg=p.deadband / D2R,
                                     backlash_deg=p.backlash / D2R, J_rotor=p.J_rotor, k_gear=p.k_gear,
                                     stall_scale=p.stall_scale, w0_scale=p.w0_scale)
        if self.imu is not None:
            out["imu"] = dict(gyro_bias_dps=[b / D2R for b in self.imu.gyro_bias],
                              acc_bias_ms2=list(self.imu.acc_bias), mount_deg=[m / D2R for m in self.imu.mount],
                              tau_s=self.imu.tau)
        return out


GROUPS = ("floor", "build", "servo", "imu", "start")

# The stretch test (sim.robustness --stretch): the same worlds plus pushes and ramps up to 1.5 deg.
# Not part of the pass mark: without an ankle, a rocker on a ramp rolls downhill like a wheel
# and only stepping can stop it (docs/REAL_WORLD_PLAN.md, results).
STRETCH = dict(slope_deg=(-1.5, 1.5))


def pool_workers(per_worker_mb: float = 600.0, share: float = 0.5) -> int:
    """Worker processes for a batch of world runs: at most one per CPU, and few enough that
    they use at most `share` of the memory available now. A lean world process (visual=False)
    peaks near 250 MB; 600 MB leaves room for the model cache and the pool's own copies."""
    import os
    n = os.cpu_count() or 1
    try:
        for line in open("/proc/meminfo"):
            if line.startswith("MemAvailable:"):
                avail_mb = int(line.split()[1]) / 1024
                n = min(n, int(avail_mb * share / per_worker_mb))
                break
    except OSError:
        pass
    return max(1, n)


def sample(seed: int, sole: str = "sim-default", pushes: bool = False, T: float = 30.0,
           base: SimParams | None = None, ranges: dict | None = None, soles: dict | None = None,
           groups=GROUPS, design: str = "cad") -> World:
    """One random world. The same seed gives the same world (common random numbers, so two
    designs or gain sets are compared on identical rooms). Groups left out of `groups` stay
    ideal (for finding which effect matters): floor = the sole's nominal mu and twist grip on
    a flat level plane, build = the CAD robot, servo/imu = the ideal models, start = a release
    at 5.7 deg tilt and 0 pitch."""
    r = {**RANGES, **(ranges or {})}
    so = {**SOLES, **(soles or {})}[sole]
    rng = np.random.default_rng(seed)
    U = lambda lo_hi: float(rng.uniform(*lo_hi))   # noqa: E731
    S = lambda a: float(rng.uniform(-a, a))        # noqa: E731
    sp = dataclasses.replace(
        base or SimParams(**DESIGNS[design]),
        mu=U(so["mu"]), torsion=U(so["torsion"]),
        slope_deg=U(r["slope_deg"]), bump_mm=U(r["bump_mm"]), bump_len_m=U(r["bump_len_m"]),
        bump_seed=int(seed), solref=(U(so["solref_t"]), 1.0),
        torso_mass_scale=U(r["torso_mass_scale"]),
        torso_com_shift_mm=tuple(S(a) for a in r["torso_com_mm"]),
        leg_mass_scale=(U(r["leg_mass_scale"]), U(r["leg_mass_scale"])),
        sole_dz_mm=(S(r["sole_dz_mm"]), S(r["sole_dz_mm"])),
        ctrl_scale=3.0, visual=False)
    servo = {s: ServoParams(kp=U(r["kp"]), kd=U(r["kd"]), deadband=U(r["deadband_deg"]) * D2R,
                            backlash=U(r["backlash_deg"]) * D2R, J_rotor=U(r["J_rotor"]),
                            k_gear=U(r["k_gear"]), stall_scale=U(r["stall_scale"]),
                            w0_scale=U(r["w0_scale"]), phase=float(rng.uniform(0.0, 0.02)))
             for s in "LR"}
    imu = ImuParams(gyro_bias=tuple(S(r["gyro_bias_dps"]) * D2R for _ in range(3)),
                    acc_bias=tuple(S(r["acc_bias_ms2"]) for _ in range(3)),
                    mount=(S(r["mount_deg"]) * D2R, S(r["mount_deg"]) * D2R), seed=int(seed))
    sw = U(r["switch_scale"])
    roll0 = U(r["init_roll_deg"]) * (1.0 if rng.random() < 0.5 else -1.0)
    pitch0 = U(r["init_pitch_deg"])
    # drawn even when pushes are off, so the rest of the world does not depend on the flag
    n_push = int(rng.integers(r["n_push"][0], r["n_push"][1] + 1))
    plist = []
    for _ in range(n_push):
        a = rng.uniform(0, 2 * math.pi)
        F = U(r["push_N"])
        plist.append((float(rng.uniform(5.0, max(5.0, T - 5.0))), F * math.cos(a), F * math.sin(a)))
    if "floor" not in groups:
        sp = dataclasses.replace(sp, mu=float(np.mean(so["mu"])), torsion=float(np.mean(so["torsion"])),
                                 slope_deg=0.0, bump_mm=0.0, solref=(float(np.mean(so["solref_t"])), 1.0))
    if "build" not in groups:
        sp = dataclasses.replace(sp, torso_mass_scale=1.0, torso_com_shift_mm=(0.0, 0.0, 0.0),
                                 leg_mass_scale=(1.0, 1.0), sole_dz_mm=(0.0, 0.0))
        sw = 1.0
    if "servo" not in groups:
        servo = None
        sp = dataclasses.replace(sp, ctrl_scale=1.0)
    if "imu" not in groups:
        imu = None
    if "start" not in groups:
        roll0, pitch0 = 5.7 * (1.0 if roll0 > 0 else -1.0), 0.0
    return World(seed=int(seed), sole=sole, design=design, sp=sp, servo=servo, imu=imu, switch_scale=sw,
                 init_roll_deg=roll0, init_pitch_deg=pitch0,
                 pushes=sorted(plist) if pushes else [])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sole", default="sim-default", choices=sorted(SOLES))
    ap.add_argument("--design", default="cad", choices=sorted(DESIGNS))
    ap.add_argument("--pushes", action="store_true")
    a = ap.parse_args()
    print(json.dumps(sample(a.seed, a.sole, a.pushes, design=a.design).summary(), indent=1))


if __name__ == "__main__":
    main()
