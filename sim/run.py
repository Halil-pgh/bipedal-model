"""Run the biped simulation in real time (viewer) or as fast as possible (headless).

    .venv/bin/python -m sim.run                       # viewer, walk baseline
    .venv/bin/python -m sim.run --mode stand          # scissor stance; push it with the arrow keys
    .venv/bin/python -m sim.run --mode passive --init-roll 5.7   # free rocking, hips held at 0
    .venv/bin/python -m sim.run --mode shift          # proposal Test 3 (weight-transfer pump)
    .venv/bin/python -m sim.run --mode walk --headless --duration 20 --log out/A/sim/walk.csv
    .venv/bin/python -m sim.run --mu 0.3 --slope 3    # different floor

The redesigned robot (docs/REAL_WORLD_PLAN.md) with its tuned gains, hand-started:
    .venv/bin/python -m sim.run --mode walk-from-tilt --init-roll 5.7 --gains out/A/sim/tune_real_ballast.json
and in random world 3 of the 100-world test (servo play, IMU noise, slope, bumps, tolerances):
    .venv/bin/python -m sim.run --world 3 --sole tread --gains out/A/sim/tune_real_ballast.json

Viewer keys: SPACE pause, DELETE reset, arrows push the torso
(LEFT/RIGHT lateral, UP/DOWN fore-aft), 8 / 9 slow down / speed up.
These avoid MuJoCo's own shortcuts: its Space (pause) and arrows (step) do
nothing in passive mode, and it uses Backspace (reset), [ ] (cameras) and
- = (speed) itself (mujoco/doc/programming/samples.rst, "Shortcuts").
MuJoCo's mouse perturbation also works: double-click a body, then
Ctrl + right-drag. Our pushes go through qfrc_applied, the mouse through
xfrc_applied, so neither cancels the other.

The physics runs at SimParams.timestep (0.5 ms) and the servo model at every
physics step. The controller runs at --ctrl-hz on the simulated clock, with
the command held between ticks, the way the ESP32 loop runs. In viewer mode the
simulated clock is locked to the wall clock (times --speed).
"""
from __future__ import annotations

import argparse
import csv
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from sim import controller as C
from sim.hardware import Hardware, Sensors
from sim.model import ROOT, SimParams, load

D2R = math.pi / 180

KEY_SPACE, KEY_DELETE = 32, 261
KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 262, 263, 264, 265
KEY_SLOWER, KEY_FASTER = ord("8"), ord("9")


@dataclass
class Log:
    rows: list = field(default_factory=list)
    header = ["t", "roll_deg", "pitch_deg", "roll_rate", "q_L_deg", "q_R_deg", "qcmd_L_deg",
              "qcmd_R_deg", "tau_L", "tau_R", "sw_L", "sw_R", "sole_L_mm", "sole_R_mm",
              "x", "y", "z_torso", "status"]


class Sim:
    def __init__(self, variant="A", mode="walk", sp: SimParams | None = None, ctrl_hz=100.0,
                 init_roll_deg=0.0, kp=None, kd=None, push_N=6.0, gait_kw=None,
                 init_pitch_deg=0.0, servo=None, imu=None, switch_scale=1.0):
        """servo (sim.hardware.ServoParams), imu (ImuParams) and switch_scale switch on the
        real-world hardware models; sim.world draws them. None = the ideal parts."""
        self.rb, self.m = load(variant, sp)
        self.d = mujoco.MjData(self.m)
        self._hw_args = dict(kp=kp, kd=kd, servo=servo, imu=imu, switch_scale=switch_scale)
        self.hw = Hardware(self.m, self.rb, **self._hw_args)
        self.mode = mode
        import dataclasses
        self.gp = dataclasses.replace(
            C.GaitParams.from_results(self.rb.results, self.rb.q_limit, self.rb.L), **(gait_kw or {}))
        self.ctrl_dt = 1.0 / ctrl_hz
        self.init_roll = init_roll_deg * D2R
        self.init_pitch = init_pitch_deg * D2R
        self.rig = (sp or SimParams()).rig
        self.push_N = push_N
        self.reset()

    # ------------------------------------------------------------------ setup
    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        self.hw = Hardware(self.m, self.rb, **self._hw_args)   # fresh servo and filter states
        self.ctl = C.make(self.mode, self.gp)
        self.log = Log()
        self.next_ctrl = 0.0
        self.push_until = -1.0
        self.push_force = np.zeros(3)
        d.qfrc_applied[:] = 0.0
        self.fell_at = None
        self.peak_tau = 0.0
        # first command defines the starting hip angles
        s0 = Sensors(0.0, 0.0, 0.0, 0.0, 0.0, True, True)
        self.q_cmd = self.ctl.update(s0)
        self.ctl = C.make(self.mode, self.gp)  # fresh state for the real run
        for s in "LR":
            d.qpos[self.hw.qadr[s]] = self.q_cmd[s]
        # torso orientation: roll phi (> 0 = onto the left foot) = rotation about -x,
        # then pitch psi (> 0 = forward lean) = rotation about +y
        phi, psi = self.init_roll, self.init_pitch
        jadr = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]  # noqa: E731
        if self.rig == "free":
            qr = np.array([math.cos(-phi / 2), math.sin(-phi / 2), 0.0, 0.0])
            qp = np.array([math.cos(psi / 2), 0.0, math.sin(psi / 2), 0.0])
            q = np.zeros(4)
            mujoco.mju_mulQuat(q, qp, qr)
            a = jadr("root")
            d.qpos[a:a + 3] = [0.0, 0.0, self.rb.L]
            d.qpos[a + 3:a + 7] = q
            zadr = a + 2
        elif self.rig == "frontal":
            d.qpos[jadr("rig_roll")] = -phi
            zadr = jadr("rig_z")
        else:
            d.qpos[jadr("rig_pitch")] = psi
            zadr = jadr("rig_z")
        mujoco.mj_kinematics(m, d)
        drop = min(self.hw.sole_height(d, "L"), self.hw.sole_height(d, "R"))
        d.qpos[zadr] -= drop - 1e-5
        if self.mode == "walk":
            self._start_on_cycle()
        mujoco.mj_forward(m, d)
        self.sens = self.hw.read(d)

    def _start_on_cycle(self):
        """Velocities of the nominal step at the start of single support (left
        stance at +a, right swing at -a, upright; a = GaitParams.walk_alpha):
          * stance-leg rate w0 from analysis.sagittal.simulate_step (shooting for
            the symmetric step +a -> -a in T_step), torso pitch rate 0;
          * roll rate at the gap crossing for the operating amplitude Phi, from
            energy: 1/2 J(0) phidot^2 = U(Phi) - U(0) (analysis.lateral.Frontal).
        The two planes are superposed (small-angle, asm. Plane decoupling)."""
        from analysis.sagittal import simulate_step
        from sim.validate import frontal_model
        res, gp, L = self.rb.results, self.gp, self.rb.L
        sp = C.sagittal_params(res, L)
        # the stance leg sweeps +a -> -a over the WHOLE step: rocker feet give
        # single support between the gap crossings (SIM_ISSUES W6), so shoot over T_step
        w0 = simulate_step(sp, gp.walk_alpha, gp.T_step, psi=0.0).dtheta1_0
        fr = frontal_model(res, L)
        phid = math.sqrt(2 * (fr.U(gp.phi_target) - fr.U(0.0)) / fr.J(0.0))
        a, r_s = gp.walk_alpha, sp.r_s
        vx = -w0 * (r_s + (L - r_s) * math.cos(a))
        vz = -w0 * (L - r_s) * math.sin(a)
        y_in = res["rocker"]["y_in_mm"] * 1e-3
        m, d = self.m, self.d
        dof = lambda n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]  # noqa: E731
        # torso-origin velocity: forward vault (vx, vz) + roll about the stance foot's
        # inner edge (y_in), as far as the rig allows
        if self.rig == "free":
            r = dof("root")
            d.qvel[r:r + 3] = [vx, phid * L, vz + phid * y_in]
            d.qvel[r + 3:r + 6] = [-phid, 0.0, 0.0]
        elif self.rig == "frontal":
            d.qvel[dof("rig_y")], d.qvel[dof("rig_z")], d.qvel[dof("rig_roll")] = phid * L, phid * y_in, -phid
        else:  # sagittal: no roll, so the swing foot scuffs at mid-swing (see SIM_ISSUES B1)
            d.qvel[dof("rig_x")], d.qvel[dof("rig_z")] = vx, vz
        d.qvel[self.hw.dadr["L"]] = w0
        self.cycle0 = dict(w0=w0, phidot0=phid, vx0=vx)

    def push(self, fx, fy, dur=0.1):
        """Horizontal force on the torso CoM for ``dur`` seconds."""
        self.push_force = np.array([fx, fy, 0.0])
        self.push_until = self.d.time + dur

    # ------------------------------------------------------------------ stepping
    def step(self):
        m, d = self.m, self.d
        if d.time >= self.next_ctrl - 1e-12:
            self.sens = self.hw.read(d)
            self.q_cmd = self.ctl.update(self.sens)
            self.next_ctrl += self.ctrl_dt
            self._log()
        if self.push_until >= 0:
            # our pushes own qfrc_applied; the viewer's mouse perturbation owns xfrc_applied
            d.qfrc_applied[:] = 0.0
            if d.time < self.push_until:
                b = self.hw.torso
                mujoco.mj_applyFT(m, d, self.push_force, np.zeros(3), d.xipos[b], b, d.qfrc_applied)
            else:
                self.push_until = -1.0
        self.hw.apply(d, self.q_cmd)
        mujoco.mj_step(m, d)
        self.hw.sense_step(d)
        if self.fell_at is None:  # metrics stop at the fall (SIM_ISSUES B4)
            self.peak_tau = max(self.peak_tau, *(abs(d.ctrl[i]) for i in range(self.m.nu)))
            if self._torso_on_floor():
                self.fell_at = d.time

    def _torso_on_floor(self):
        g = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, "torso_hull")
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if g in (c.geom1, c.geom2):
                return True
        return False

    def _log(self):
        d, s, hw = self.d, self.sens, self.hw
        q = {k: d.qpos[hw.qadr[k]] for k in "LR"}
        tau = {k: d.ctrl[hw.act[k]] for k in "LR"}
        self.log.rows.append([
            d.time, s.roll / D2R, s.pitch / D2R, s.roll_rate, q["L"] / D2R, q["R"] / D2R,
            self.q_cmd["L"] / D2R, self.q_cmd["R"] / D2R, tau["L"], tau["R"], int(s.sw_L),
            int(s.sw_R), hw.sole_height(d, "L") * 1e3, hw.sole_height(d, "R") * 1e3,
            *d.xpos[self.hw.torso], self.ctl.status])

    # ------------------------------------------------------------------ results
    def summary(self, wall_s=None) -> dict:
        """Metrics of the run up to the fall (if any); sim_time_s is the full run."""
        A_all = np.array([r[:-1] for r in self.log.rows], float)
        A = A_all if self.fell_at is None else A_all[A_all[:, 0] <= self.fell_at]
        t, roll = A[:, 0], A[:, 1]
        out = dict(mode=self.mode, rig=self.rig, sim_time_s=float(A_all[-1, 0]),
                   fell_at_s=self.fell_at,
                   max_abs_roll_deg=float(np.max(np.abs(roll))),
                   max_abs_pitch_deg=float(np.max(np.abs(A[:, 2]))),
                   distance_x_m=float(A[-1, 14] - A[0, 14]),
                   drift_y_m=float(A[-1, 15] - A[0, 15]),
                   peak_servo_torque_Nm=self.peak_tau,
                   servo_sf=self.rb.stall / self.peak_tau if self.peak_tau > 0 else None)
        # roll period from zero crossings (upward)
        zc = t[1:][(roll[:-1] < 0) & (roll[1:] >= 0)]
        if len(zc) >= 2:
            out["roll_period_s"] = float(np.mean(np.diff(zc)))
            out["roll_period_first_s"] = float(zc[1] - zc[0])
        # roll amplitude over the last 3 s
        last = t > t[-1] - 3.0
        out["roll_amp_last3s_deg"] = float(np.max(np.abs(roll[last])))
        if isinstance(self.ctl, C.Walk):
            out["steps"] = self.ctl.steps
        if hasattr(self, "cycle0"):
            out.update({f"start_{k}": v for k, v in self.cycle0.items()})
        if wall_s:
            out["real_time_factor"] = float(A_all[-1, 0] / wall_s)
        return out

    def write_log(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(Log.header)
            w.writerows(self.log.rows)


# ---------------------------------------------------------------------- drivers
def run_headless(sim: Sim, duration: float, stop_on_fall=True):
    n = int(round(duration / sim.m.opt.timestep))
    w0 = time.perf_counter()
    for _ in range(n):
        sim.step()
        if stop_on_fall and sim.fell_at is not None and sim.d.time > sim.fell_at + 0.5:
            break
    return sim.summary(time.perf_counter() - w0)


def run_viewer(sim: Sim, speed=1.0):
    import mujoco.viewer

    flags = {"pause": False, "reset": False, "push": None, "speed": speed}

    def on_key(k):
        if k == KEY_SPACE:
            flags["pause"] = not flags["pause"]
        elif k == KEY_DELETE:
            flags["reset"] = True
        elif k in (KEY_LEFT, KEY_RIGHT, KEY_UP, KEY_DOWN):
            F = sim.push_N
            flags["push"] = {KEY_LEFT: (0, F), KEY_RIGHT: (0, -F),
                             KEY_UP: (F, 0), KEY_DOWN: (-F, 0)}[k]
        elif k == KEY_SLOWER:
            flags["speed"] = max(0.05, flags["speed"] / 2)
        elif k == KEY_FASTER:
            flags["speed"] = min(4.0, flags["speed"] * 2)

    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=on_key) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = sim.hw.torso
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 1.6, -12, 140
        wall0, sim0 = time.perf_counter(), sim.d.time
        rtf_w, rtf_s = wall0, sim.d.time
        while v.is_running():
            frame = time.perf_counter()
            if flags["reset"]:
                flags["reset"] = False
                sim.reset()
                wall0, sim0 = frame, sim.d.time
            if flags["push"]:
                sim.push(*flags["push"])
                flags["push"] = None
            if flags["pause"]:
                wall0, sim0 = frame, sim.d.time
            else:
                target = sim0 + (frame - wall0) * flags["speed"]
                while sim.d.time < target:
                    sim.step()
                    if time.perf_counter() - frame > 1 / 30:  # can't keep up: drop sync
                        wall0, sim0 = time.perf_counter(), sim.d.time
                        break
            s = sim.sens
            if frame - rtf_w > 0.5:
                rtf = (sim.d.time - rtf_s) / (frame - rtf_w)
                rtf_w, rtf_s = frame, sim.d.time
                sim._rtf = rtf
            try:
                v.set_texts([(int(mujoco.mjtFontScale.mjFONTSCALE_150), int(mujoco.mjtGridPos.mjGRID_TOPLEFT),
                              "time\nroll / pitch\nswitch L R\nservo L R\nspeed\nstate",
                              f"{sim.d.time:7.2f} s{'  (paused)' if flags['pause'] else ''}\n"
                              f"{s.roll / D2R:+6.2f} / {s.pitch / D2R:+6.2f} deg\n"
                              f"{'#' if s.sw_L else '.'}  {'#' if s.sw_R else '.'}\n"
                              f"{sim.q_cmd['L'] / D2R:+6.1f} {sim.q_cmd['R'] / D2R:+6.1f} deg\n"
                              f"x{flags['speed']:.2f} (achieved {getattr(sim, '_rtf', 0):.2f})\n"
                              f"{sim.ctl.status}")])
            except (AttributeError, TypeError):  # overlay API differs in older MuJoCo
                pass
            v.sync()
            dt = 1 / 60 - (time.perf_counter() - frame)
            if dt > 0:
                time.sleep(dt)


def main():
    ap = argparse.ArgumentParser(description="Real-time MuJoCo simulation of the biped.")
    ap.add_argument("--variant", default="A")
    ap.add_argument("--mode", default="walk",
                    choices=["walk", "walk-from-rest", "walk-from-tilt", "stand", "shift", "shift-static", "passive"])
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--duration", type=float, default=15.0, help="headless run length (s)")
    ap.add_argument("--speed", type=float, default=1.0, help="viewer: sim seconds per wall second")
    ap.add_argument("--mu", type=float, default=SimParams.mu, help="sole-floor friction")
    ap.add_argument("--slope", type=float, default=0.0, help="floor slope (deg, + = uphill)")
    ap.add_argument("--torsion", type=float, default=SimParams.torsion,
                    help="torsional (yaw) friction of the sole contact, m (python -m sim.contact)")
    ap.add_argument("--init-roll", type=float, default=0.0, help="initial roll (deg, + = onto left foot)")
    ap.add_argument("--init-pitch", type=float, default=0.0, help="initial pitch (deg, + = forward lean)")
    ap.add_argument("--rig", default="free", choices=["free", "frontal", "sagittal"],
                    help="free robot, or a test rig holding it in the frontal / sagittal plane")
    ap.add_argument("--ctrl-hz", type=float, default=100.0)
    ap.add_argument("--kp", type=float, default=None, help="servo position gain (N m/rad)")
    ap.add_argument("--kd", type=float, default=None, help="servo damping (N m s/rad)")
    ap.add_argument("--a-shift", type=float, default=None, help="weight-shift half-angle (deg)")
    ap.add_argument("--gait", default="default", choices=sorted(C.PRESETS),
                    help="walk gain set (sim.controller.PRESETS)")
    ap.add_argument("--gains", default=None, help="walk gains from a sim.tune output file (overrides --gait)")
    ap.add_argument("--world", type=int, default=None, metavar="SEED",
                    help="run in random world SEED of sim.world (as sim.robustness does; seeds 0-99 are "
                         "its test worlds); the floor, start and hardware options above are then ignored")
    ap.add_argument("--sole", default="tread", help="with --world: sole (sim.world.SOLES)")
    ap.add_argument("--design", default="cad", help="with --world: design (sim.world.DESIGNS)")
    ap.add_argument("--push", type=float, default=None, nargs=3, metavar=("T", "FX", "FY"),
                    help="headless: push the torso at time T with force (FX, FY) N for 0.1 s")
    ap.add_argument("--log", type=Path, default=None, help="write a CSV log")
    a = ap.parse_args()

    if a.gains:
        from sim.robustness import gains
        gk = gains(None, a.gains)
    else:
        gk = dict(C.PRESETS[a.gait])
    if a.a_shift is not None:
        gk["a_shift"] = a.a_shift * D2R
    if a.world is not None:
        import dataclasses

        from sim import world as W
        w = W.sample(a.world, a.sole, False, a.duration, design=a.design)
        kw = w.sim_kwargs()
        kw["sp"] = dataclasses.replace(kw["sp"], visual=not a.headless)
        mode = "walk-from-tilt" if a.mode == "walk" else a.mode
        sim = Sim(a.variant, mode, gait_kw=gk, **kw)
        ws = w.summary()
        print(f"world {a.world} ({a.design}, sole {a.sole}): mu {ws['mu']:.2f}, twist grip {ws['torsion_mm']:.1f} mm, "
              f"slope {ws['slope_deg']:+.2f} deg, bumps {ws['bump_mm']:.2f} mm, torso CoM shift "
              f"{', '.join(f'{x:+.1f}' for x in ws['torso_com_shift_mm'])} mm, release roll "
              f"{ws['init_roll_deg']:+.1f} deg; mode {mode}, gains {a.gains or a.gait}")
    else:
        sp = SimParams(mu=a.mu, torsion=a.torsion, slope_deg=a.slope, rig=a.rig)
        sim = Sim(a.variant, a.mode, sp, a.ctrl_hz, a.init_roll, a.kp, a.kd, gait_kw=gk,
                  init_pitch_deg=a.init_pitch)
        print(f"variant {a.variant}, mode {a.mode}, gains {a.gains or a.gait}, rig {a.rig}, mu {a.mu}, "
              f"torsion {a.torsion * 1e3:.2f} mm, slope {a.slope} deg, "
              f"control {a.ctrl_hz:.0f} Hz, physics {1 / sim.m.opt.timestep:.0f} Hz")
    if a.headless:
        if a.push:
            t_p, fx, fy = a.push
            while sim.d.time < t_p:
                sim.step()
            sim.push(fx, fy)
        res = run_headless(sim, a.duration - sim.d.time)
        w = max(len(k) for k in res)
        for k, v in res.items():
            print(f"  {k:<{w}}  {v:.4g}" if isinstance(v, float) else f"  {k:<{w}}  {v}")
    else:
        run_viewer(sim, a.speed)
    if a.log:
        sim.write_log(a.log)
        print(f"log: {a.log}")


if __name__ == "__main__":
    main()
