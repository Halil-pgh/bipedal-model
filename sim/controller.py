"""Gait controllers. Each one sees only what the ESP32 sees (sim.hardware.Sensors) and
returns hip-angle commands, so its logic ports to the firmware unchanged.

Angles: q > 0 = foot forward relative to the torso (URDF joint convention).
Absolute leg angle theta = q - psi (derivation: theta > 0 = foot ahead of hip,
psi > 0 = forward torso lean).

Modes
  passive       hips held at 0.
  stand         scissor stance +-a_stand, held. With locked hips the robot can NOT
                stand: r_s < h makes every pose pitch-unstable (sim.validate check 5).
  shift-static  proposal Test 3 pose: one leg ramped to a_shift, the other vertical.
  shift         resonant weight-shift pump: the inclined side follows sign(roll rate),
                the energy-optimal way to pump a pendulum's equilibrium. The legs
                move at a_pump / T_pump_ramp, with hysteresis at the amplitude target Phi.
  walk          the derivation's nominal gait (asm. Gait timing), started ON the
                nominal step: left stance at +alpha with the shooting-method rate w0,
                and the roll rate of amplitude Phi (sim.run.Sim._start_on_cycle). Per
                step, the swing leg moves min-jerk to +alpha in T_sw (absolute,
                IMU-compensated). The stance hip holds the torso pitch: feedforward
                of the nominal sweep plus a correction on the IMU pitch. The step
                ends when the swing foot's switch closes after 0.6 T_sw, or at
                T_sw + T_timeout.
  walk-from-rest  pump first, then walk.
The walk is a BASELINE. It reproduces the derivation's first steps and then falls
within a few seconds (see the README, "Simulation"). Making it sustain itself is the
next control-design task.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from analysis.sagittal import min_jerk
from sim.hardware import Sensors

D2R = math.pi / 180


@dataclass
class GaitParams:
    alpha: float            # step half-angle (rad)
    T_step: float           # s
    T_sw: float             # s
    phi_min: float          # roll the clearance needs (rad)
    phi_target: float       # operating roll Phi (rad)
    q_limit: float          # hip hard stop (rad)
    v_nom: float = 0.0      # nominal walking speed (m/s)
    w0: float = 0.0         # stance-leg rate at the start of the nominal step (rad/s)
    a_stand: float = 8 * D2R
    a_shift: float = 20 * D2R  # static weight-shift pose
    a_pump: float = 0.0        # resonant pump half-angle (0 -> alpha, the gait's own asymmetry)
    T_pump_ramp: float = 0.12  # s, leg transition time while pumping
    k_v: float = 0.0           # rad per (m/s): step-length feedback on speed (0 = off)
    delta: float = 2 * D2R     # swing lands at -theta_stance + delta (leading leg shorter -> rolls onto it)
    mirror: bool = False       # True: land at the mirrored stance angle + delta instead of +alpha
    psi_des: float = 0.0
    k_psi: float = 15.0     # 1/s: stance-hip torso-pitch loop (integrating command)
    d_psi: float = 0.3      # s
    T_timeout: float = 0.25 # s
    L_eff: float = 0.45     # m, hip height (speed estimate)

    @classmethod
    def from_results(cls, res: dict, q_limit: float, L: float, **kw):
        rk = res["rocker"]
        return cls(alpha=math.radians(res["alpha_deg"]), T_step=res["step_period_s"],
                   T_sw=res["swing_time_s"], phi_min=phi_min(res, L),
                   phi_target=math.radians(rk["phi_max_deg"]), q_limit=q_limit,
                   v_nom=res["speed_m_s"], L_eff=L, **kw)


def sagittal_params(res: dict, L: float):
    """analysis.sagittal.SagittalParams from results.json (same as analysis.evaluate)."""
    from analysis.sagittal import SagittalParams
    g = res["groups"]
    return SagittalParams(L=L, r_s=res["rocker"]["r_s_mm"] * 1e-3, m_l=g["leg_L"]["mass_kg"],
                          d_l=res["leg_com_below_hip_m"], I_l=res["leg_I_pitch_kgm2"],
                          m_t=g["torso"]["mass_kg"], l_t=res["torso_com_above_hip_m"],
                          I_t=res["torso_I_pitch_kgm2"])


def phi_min(res: dict, L: float) -> float:
    """Smallest roll whose rocking clearance, minus the timing-error penetration,
    still meets the clearance requirement. Same formula as analysis.derivation_A
    (section 6, check 'min roll for requirement')."""
    from analysis.evaluate import TIMING_ERR_DEG
    from common.params import SWING_CLEARANCE_TARGET
    rk = res["rocker"]
    R, y_in, r_s = rk["R_mm"] * 1e-3, rk["y_in_mm"] * 1e-3, rk["r_s_mm"] * 1e-3
    pen = (L - r_s) * (1 - math.cos(math.radians(TIMING_ERR_DEG)))
    need = SWING_CLEARANCE_TARGET * 1e-3 + pen
    return math.acos(1 - need / R) - math.asin(y_in / R)


class Controller:
    name = "base"

    def __init__(self, gp: GaitParams):
        self.gp = gp
        self.status = ""

    def clip(self, q):
        lim = self.gp.q_limit - 1 * D2R
        return max(-lim, min(lim, q))

    def update(self, s: Sensors) -> dict:
        raise NotImplementedError


class Stand(Controller):
    name = "stand"

    def update(self, s):
        self.status = "scissor stance"
        return {"L": self.gp.a_stand, "R": -self.gp.a_stand}


class Shift(Controller):
    """Proposal Test 3. 'static' holds the left leg inclined forward. 'pump'
    swaps sides with sign(roll rate) until the roll peaks reach phi_target."""
    name = "shift"

    def __init__(self, gp, style="pump"):
        super().__init__(gp)
        self.style = style
        self.side = "L"
        self.peak = 0.0
        self.last_peak = 0.0
        self.coast = False
        self.q = {"L": 0.0, "R": 0.0}
        self.prev_t = None

    T_RAMP = 3.0  # s, quasi-static ramp for the static pose (no rocking excited)

    def update(self, s):
        a = self.gp.a_shift
        if self.style == "static":
            a_t = min_jerk(s.t, self.T_RAMP, 0.0, a)[0]
            self.status = f"static shift onto L, a={math.degrees(a_t):.1f} deg"
            return {"L": a_t, "R": 0.0}
        dt = 0.0 if self.prev_t is None else s.t - self.prev_t
        self.prev_t = s.t
        a = self.gp.a_pump or self.gp.alpha
        self.peak = max(self.peak, abs(s.roll))
        # side to roll towards = direction of motion (energy-optimal pumping)
        want = "L" if s.roll_rate > 0 else "R"
        if want != self.side:
            self.last_peak, self.peak, self.side = self.peak, 0.0, want
            # hysteresis: stop at the target amplitude, resume below 90 % of it
            if self.last_peak >= self.gp.phi_target:
                self.coast = True
            elif self.last_peak < 0.9 * self.gp.phi_target:
                self.coast = False
        tgt = {"L": 0.0, "R": 0.0}
        if not self.coast:
            tgt[self.side] = a
        step = a / self.gp.T_pump_ramp * dt
        for k in "LR":
            self.q[k] += max(-step, min(step, tgt[k] - self.q[k]))
        self.status = (f"{'coasting' if self.coast else 'pumping ' + self.side}, "
                       f"last peak {math.degrees(self.last_peak):.2f} deg")
        return dict(self.q)


class Walk(Controller):
    name = "walk"

    def __init__(self, gp, start="cycle"):
        super().__init__(gp)
        self.pump = Shift(gp)
        self.q = {"L": 0.0, "R": 0.0}
        self.stance = None
        self.t0 = 0.0
        self.th0 = 0.0
        self.steps = 0
        self.prev_t = None
        self.alpha_k = gp.alpha
        self.th1_start = gp.alpha
        if start == "cycle":
            # on the derivation's nominal step: left stance at +alpha, right swing at -alpha
            self.state, self.stance, self.th0 = "walk", "L", -gp.alpha
            self.q = {"L": gp.alpha, "R": -gp.alpha}
        else:
            self.state = "pump"

    def _other(self, s):
        return "R" if s == "L" else "L"

    def update(self, s):
        gp = self.gp
        dt = 0.0 if self.prev_t is None else s.t - self.prev_t
        self.prev_t = s.t
        sw = {"L": s.sw_L, "R": s.sw_R}

        if self.state == "pump":
            self.q = self.pump.update(s)
            self.status = "start: " + self.pump.status
            # go when rolled far enough onto one foot and moving back towards upright
            if abs(s.roll) >= gp.phi_min * 0.8 and s.roll * s.roll_rate < 0 and self.pump.last_peak > 0:
                st = "L" if s.roll > 0 else "R"
                self._begin_swing(st, s)
            return dict(self.q)

        sl = self._other(self.stance)
        t = s.t - self.t0
        # swing leg: absolute min-jerk, IMU-compensated. Target: +alpha_k, or (mirror)
        # the stance leg's current angle mirrored plus delta, so that at the weight
        # transfer the leading leg is the shorter one and the robot rolls onto it
        # (the static-pump effect, derivation Prop. "Static roll from hip-angle asymmetry").
        target = self.alpha_k
        if gp.mirror:
            th1 = self.q[self.stance] - s.pitch
            target = min(gp.q_limit - 4 * D2R, max(target, -th1 + gp.delta))
        sfrac = min_jerk(t, gp.T_sw, 0.0, 1.0)[0]
        th = self.th0 + (target - self.th0) * sfrac
        self.q[sl] = self.clip(th + s.pitch)
        # stance leg: hold the torso pitch. q = theta + psi, so the hip must follow the
        # stance leg's sweep (feedforward, nominal +alpha -> -alpha in T_sw) plus a
        # correction on the pitch error. Without the feedforward the sweep needs a
        # standing pitch error of sweep_rate / k_psi (~3 deg).
        e = gp.psi_des - s.pitch
        ff = -2 * gp.alpha / gp.T_sw if t < gp.T_sw else 0.0
        self.q[self.stance] = self.clip(self.q[self.stance]
                                        + dt * (ff + gp.k_psi * (e - gp.d_psi * s.pitch_rate)))
        self.status = f"step {self.steps}: stance {self.stance}, t={t:.2f}s"

        landed = sw[sl] and t > 0.6 * gp.T_sw
        if landed or t > gp.T_sw + gp.T_timeout:
            # speed estimate from the stance leg's sweep (absolute angle) over the step
            th1_end = self.q[self.stance] - s.pitch
            v = gp.L_eff * (self.th1_start - th1_end) / max(t, 1e-3)
            self.v_est = v
            self.alpha_k = max(0.5 * gp.alpha, min(2.0 * gp.alpha, gp.alpha + gp.k_v * (v - gp.v_nom)))
            self.steps += 1
            self._begin_swing(sl, s)   # landed foot becomes the stance foot
        return dict(self.q)

    def _begin_swing(self, stance, s):
        self.state = "walk"
        self.stance = stance
        self.t0 = s.t
        sl = self._other(stance)
        self.th0 = self.q[sl] - s.pitch
        self.th1_start = self.q[stance] - s.pitch


def make(mode: str, gp: GaitParams, **kw) -> Controller:
    if mode == "stand":
        return Stand(gp)
    if mode == "shift":
        return Shift(gp, style=kw.get("style", "pump"))
    if mode == "shift-static":
        return Shift(gp, style="static")
    if mode == "walk":
        return Walk(gp, start="cycle")
    if mode == "walk-from-rest":
        return Walk(gp, start="rest")
    if mode == "passive":
        c = Controller(gp)
        c.update = lambda s: (setattr(c, "status", "hips held at 0") or {"L": 0.0, "R": 0.0})
        return c
    raise ValueError(mode)
