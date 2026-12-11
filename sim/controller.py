"""Gait controllers. Each one sees only what the ESP32 sees (sim.hardware.Sensors) and
returns hip-angle commands, so its logic ports to the firmware unchanged.

Angles: q > 0 = foot forward relative to the torso (URDF joint convention).
Absolute leg angle theta = q - psi (derivation: theta > 0 = foot ahead of hip,
psi > 0 = forward torso lean).

Modes
  passive       hips held at 0.
  stand         scissor stance +-a_stand, held. With the original sole (r_s 250 < h) the
                robot could NOT stand with locked hips: every pose was pitch-unstable. The v2
                sole (r_s > h, docs/REAL_WORLD_PLAN.md) stands like a rocking chair
                (sim.validate check 5).
  shift-static  proposal Test 3 pose: one leg ramped to a_shift, the other vertical.
  shift         resonant weight-shift pump: the inclined side follows sign(roll rate),
                the energy-optimal way to pump a pendulum's equilibrium. The legs
                move at a_pump / T_pump_ramp, with hysteresis at the amplitude target Phi.
  walk          phase-based walk (class Walk), started ON the nominal cycle: left
                stance at +a_walk with the stance rate w0 of a T_step stance, and the
                roll rate of amplitude Phi (sim.run.Sim._start_on_cycle).
  walk-from-rest  the same walk, started from rest by a launch into the first step
                (does not work yet: SIM_ISSUES B2).
  walk-from-tilt  hand start: released tilted onto one foot (--init-roll), the walk
                begins at the first gap crossing with its speed ramp at zero.
Every mode latches a fall from the IMU and then holds the hips at 0 (Controller.update).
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
    # ---- walk (phase-based; see Walk) ----
    # Tuned defaults: out/A/sim/tune_default.json (python -m sim.tune --seed 5 --w-phi 8
    # --w-v 1 at the default SimParams.torsion, 2026-12-07; see SIM_ISSUES "Gait tuning").
    # The design-speed gains are PRESETS["design-speed"].
    a_walk: float = 6.922 * D2R  # rad, step half-angle of the walk (0 -> alpha, the derivation's). The
                               # derivation's 12 deg needs more yaw grip than the soles have (SIM_ISSUES W1)
    psi_des: float = 15.0 * D2R  # torso pitch set point (rad): a forward lean feeds energy into the stance phase
    k_lean: float = 0.3499     # rad of extra lean per rad/s the last step was slower than nominal (speed loop)
    lean_max: float = 20 * D2R
    k_psi: float = 8.952       # 1/s: stance-hip torso-pitch loop (integrating command)
    d_psi: float = 0.2786      # s: pitch-rate damping of that loop
    delta0: float = -1.153 * D2R  # rad: leading leg inclined this much more than the trailing one at touchdown
    k_phi: float = 0.0755      # rad of delta per rad of roll-peak error (lateral amplitude loop)
    delta_max: float = 4 * D2R
    k_v: float = 0.0731        # rad of step angle per rad/s of stance-rate error: > 0 steps SHORTER than the
                               # mirror when fast (fixed step time: pure mirroring is period-2 unstable)
    s_lift: float = 0.1434     # lateral phase at which the swing leg starts moving
    s_reach: float = 0.9392    # lateral phase at which it reaches its touchdown angle
    swing_p: float = 1.4637    # min-jerk in u**swing_p: < 1 swings early (feeds energy into the stance leg)
    c_land: float = 1.0897     # predicted touchdown = c_land * 2 * (time of the roll peak)
    n_debounce: int = 3        # control ticks the swing foot's switch must stay closed
    land_roll: float = 1.0 * D2R  # a switch closing counts as touchdown only once the roll is back within this of the gap
    land_cross: float = 0.5 * D2R # rolled this far past the gap towards the swing side = on the swing foot, switch or not
    T_psi_f: float = 0.1011    # s: low-pass on the pitch used by the swing leg (decouples it from the pitch loop)
    k_head: float = 0.0        # rad of step asymmetry per rad of heading error (0 = off). The robot can only
                               # turn by slipping a foot, and a longer swing slips it more (docs/REAL_WORLD_PLAN.md)
    k_lean_i: float = 0.0      # s per step: the speed loop's integral (trim). It learns the extra lean that a
                               # constant push needs: the torso CoM off centre, a slope (docs/REAL_WORLD_PLAN.md)
    k_psi2: float = 0.0        # 1/(rad s): pitch loop term k_psi2 * e * |e|: nothing near the set point (where
                               # servo play makes a stiff loop shake), strong for a large pitch error
    k_wff: float = 0.0         # 0..1: speed anchor. The stance-hip feedforward is the last step's leg rate
                               # pulled this far towards the nominal rate (0 = off, the tuned behaviour)
    # ---- start from rest (walk-from-rest, SIM_ISSUES B2) ----
    a_launch: float = 12 * D2R # the first stance leg is swung BACK by this: shorter leg -> rolls onto it,
                               # CoM ahead of its foot -> falls forward into the first step
    T_launch: float = 0.12     # s, min-jerk time of that move
    n_ramp: int = 8            # steps over which the speed reference and the lean rise from zero
                               # (walk-from-tilt / -from-rest; 8: sim.diagnose "B2", SIM_ISSUES B2)
    L_eff: float = 0.45        # m, hip height (speed estimate)

    @property
    def walk_alpha(self) -> float:
        return self.a_walk or self.alpha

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
    (section 6, check 'min roll for requirement'). The timing penetration
    (L - r_s)(1 - cos TIMING_ERR) is read from results.json, which analysis.evaluate
    wrote with that formula, so the simulator does not load the CAD-side modules."""
    from common.params import SWING_CLEARANCE_TARGET
    rk = res["rocker"]
    R, y_in = rk["R_mm"] * 1e-3, rk["y_in_mm"] * 1e-3
    pen = res["clearance"]["sagittal_timing_penetration_mm"] * 1e-3
    need = SWING_CLEARANCE_TARGET * 1e-3 + pen
    return math.acos(1 - need / R) - math.asin(y_in / R)


FALL_ROLL = 25 * D2R   # past the outer sole edge's tipping angle: no recovery
FALL_PITCH = 35 * D2R


class Controller:
    """Base class. update() is what the firmware loop calls: it latches a fall from
    the IMU (SIM_ISSUES B3) and then holds the hips at 0 instead of stepping."""
    name = "base"

    def __init__(self, gp: GaitParams):
        self.gp = gp
        self.status = ""
        self.fallen = False

    def clip(self, q):
        lim = self.gp.q_limit - 1 * D2R
        return max(-lim, min(lim, q))

    def update(self, s: Sensors) -> dict:
        if not self.fallen and (abs(s.roll) > FALL_ROLL or abs(s.pitch) > FALL_PITCH):
            self.fallen = True
            self.fallen_at = s.t
            self.status = f"FALLEN at {s.t:.2f} s: hips held at 0"
        if self.fallen:
            return {"L": 0.0, "R": 0.0}
        return self.step(s)

    def step(self, s: Sensors) -> dict:
        raise NotImplementedError


class Stand(Controller):
    name = "stand"

    def step(self, s):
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

    def step(self, s):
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
    """Phase-based walk. Every step is one half of the lateral rocking cycle.

    * Phase. The rocking on one foot is conservative (no impact between the gap
      crossings), so its descent mirrors its ascent: the touchdown comes at about
      twice the time of the roll peak. Until the peak is seen the previous step's
      duration is the prediction. The swing leg is driven by phase = t / T_land, not
      by a fixed T_sw (SIM_ISSUES W6).
    * Swing. min-jerk in phase, absolute (IMU-compensated) angle, from its lift-off
      angle to the touchdown angle
          -theta_stance(predicted at touchdown) + delta + k_v (w_stance - w_nom):
      the mirror of the stance leg, so both legs have the same effective length at the
      transfer (W2), plus delta, plus sagittal foot placement on the stance-leg rate.
    * delta (lateral amplitude, W5). delta > 0 makes the leading leg the shorter one,
      so the robot drops onto it and the roll grows (derivation Prop. "Static roll from
      hip-angle asymmetry"). It is set per step from the last roll peak:
          delta = delta0 + k_phi (Phi - peak).
    * Stance hip. Integrating pitch loop with the previous step's stance-leg rate as
      feedforward, so the torso stays at its set point for any step duration (W2).
    * Speed (W4). Every touchdown loses forward energy; a forward torso lean puts it
      back (the CoM sits ahead of the hip). The lean set point follows the last step's
      speed: psi = psi_des + k_lean (w_last - w_ref).
    * Start from rest (B2). The speed reference w_ref = ramp * w_nom and the lean
      ramp * psi_des rise from zero over n_ramp steps; with the full reference at once,
      the speed loop answers "speed 0" with the maximum lean and tips the robot over.
    * Touchdown (W3, B5). After half the phase, either the swing switch has been closed
      for n_debounce ticks with the roll back within land_roll of the gap, or the roll
      has passed the gap by land_cross towards the swing foot (which only that foot can
      carry; its switch bounces while it lands on the sole edge). A switch closing
      earlier or further out is a scuff and the swing goes on.
    Per-step records are in self.log_steps (used by sim.diagnose and sim.tune)."""
    name = "walk"

    def __init__(self, gp, start="cycle"):
        super().__init__(gp)
        self.q = {"L": 0.0, "R": 0.0}
        self.stance = None
        self.steps = 0
        self.log_steps = []
        self.prev_t = None
        self.w_nom = -2 * gp.walk_alpha / gp.T_step  # nominal stance-leg rate (rad/s)
        self.w_ff = self.w_nom                       # stance-hip feedforward
        self.T_next = gp.T_step                      # touchdown prediction for the next step
        self.delta = gp.delta0
        self.psi_f = 0.0
        self.yaw_ref = None                          # heading to hold: the one at the first step
        self.ramp = 1.0 if start == "cycle" else 0.0  # start-from-rest speed ramp (B2)
        self.psi_cmd = self.ramp * gp.psi_des
        self.lean_i = 0.0                            # speed-loop trim (k_lean_i)
        self.status = ""
        if start == "cycle":
            # on the nominal step: left stance at +a_walk, right swing at -a_walk
            self.q = {"L": gp.walk_alpha, "R": -gp.walk_alpha}
            self._begin("L", Sensors(0.0, 0.0, 0.0, 0.0, 0.0, True, True))
        elif start == "tilt":
            self.state = "release"
            self.side0 = 0.0
        else:
            self.state = "launch"

    @staticmethod
    def _other(s):
        return "R" if s == "L" else "L"

    def _begin(self, stance, s):
        self.state = "walk"
        if self.yaw_ref is None:
            self.yaw_ref = s.yaw
        self.stance = stance
        self.t0 = s.t
        sl = self._other(stance)
        self.th0 = self.q[sl] - self.psi_f              # swing leg's lift-off angle
        self.th_st0 = self.th_st_prev = self.q[stance] - self.psi_f
        self.w_st = self.w_ff
        self.x_peak, self.t_peak, self.peaked = -1.0, 0.0, False
        self.T_land = self.T_next
        self.db = 0
        self.scuffs = 0

    def step(self, s):
        gp = self.gp
        dt = 0.0 if self.prev_t is None else s.t - self.prev_t
        self.prev_t = s.t
        sw = {"L": s.sw_L, "R": s.sw_R}

        if self.state == "release":
            # Hand start: the robot is held tilted onto one foot and let go. Hips at 0 until
            # it rolls through the gap; the walk starts on the foot it rolls onto, with the
            # speed reference at zero (ramp).
            if not self.side0 and abs(s.roll) > 0.5 * D2R:
                self.side0 = math.copysign(1.0, s.roll)
            self.status = "release: waiting for the gap crossing" if self.side0 else "release: tilt me"
            if self.side0 and self.side0 * s.roll < 0.0:
                self.w_ff = 0.0
                self.T_next = gp.T_step
                self._begin("L" if s.roll > 0 else "R", s)
            return dict(self.q)

        if self.state == "launch":
            # Designed for the original sole, on which standing is pitch-unstable (r_s < h)
            # and the start is a fall into the first step; the v2 sole uses walk-from-tilt.
            # Here the start is a fall into the first
            # step: the left leg swings back by a_launch. As the shorter leg it takes the
            # weight (a fast asymmetry overshoots to ~2x the static roll of derivation Prop.
            # "Static roll from hip-angle asymmetry"), and with its foot behind the hip the
            # robot tips forward. The walk takes over at once, with L as the stance leg.
            self.q = {"L": -gp.a_launch * min_jerk(s.t, gp.T_launch, 0.0, 1.0)[0], "R": 0.0}
            self.status = "launch"
            if s.t >= gp.T_launch:
                self.w_ff = 0.0
                self.T_next = gp.T_step
                self._begin("L", s)
                self.t0 = 0.0
            return dict(self.q)

        st, sl = self.stance, self._other(self.stance)
        sg = 1.0 if st == "L" else -1.0
        t = s.t - self.t0
        x = sg * s.roll                                  # roll towards the stance foot

        # ---- lateral phase ----
        if x > self.x_peak:
            self.x_peak, self.t_peak = x, t
        elif not self.peaked and x < self.x_peak - 0.2 * D2R and t > 0.1:
            self.peaked = True
            self.T_land = gp.c_land * 2 * self.t_peak
        ph = min(1.0, t / max(self.T_land, 1e-3))

        # ---- stance leg (absolute angle from the command and the filtered IMU pitch) ----
        self.psi_f += (s.pitch - self.psi_f) * min(1.0, dt / gp.T_psi_f)
        th_st = self.q[st] - self.psi_f
        if dt > 0:
            self.w_st += ((th_st - self.th_st_prev) / dt - self.w_st) * min(1.0, dt / 0.1)
        self.th_st_prev = th_st
        e = self.psi_cmd - s.pitch
        self.q[st] = self.clip(self.q[st] + dt * (self.w_ff + gp.k_psi * (e - gp.d_psi * s.pitch_rate)
                                                  + gp.k_psi2 * e * abs(e)))

        # ---- swing leg ----
        # predicted with the previous step's mean rate: the instantaneous estimate carries
        # the pitch response to the swing leg itself and closes an unstable loop
        th_land = th_st + self.w_ff * max(0.0, self.T_land - t)
        target = -th_land + self.delta + gp.k_v * (self.w_st - self.ramp * self.w_nom)
        if gp.k_head:
            # heading hold: + yaw = turned left; the left and right steps get opposite corrections
            e = math.remainder(s.yaw - self.yaw_ref, 2 * math.pi)
            target += gp.k_head * max(-0.5, min(0.5, e)) * (1.0 if sl == "L" else -1.0)
        target = max(-gp.q_limit + 4 * D2R, min(gp.q_limit - 4 * D2R, target))
        u = min(1.0, max(0.0, (ph - gp.s_lift) / max(gp.s_reach - gp.s_lift, 1e-3)))
        th = self.th0 + (target - self.th0) * min_jerk(u ** gp.swing_p, 1.0, 0.0, 1.0)[0]
        self.q[sl] = self.clip(th + self.psi_f)

        # ---- touchdown ----
        self.db = self.db + 1 if sw[sl] else 0
        if self.db == 1 and (ph <= 0.5 or x >= gp.land_roll):
            self.scuffs += 1
        # Rolling past the gap towards the swing side is only possible on the swing foot, so
        # it is a touchdown even while the switch still bounces (the foot lands on its edge).
        landed = ph > 0.5 and ((self.db >= gp.n_debounce and x < gp.land_roll) or x < -gp.land_cross)
        self.status = (f"step {self.steps}: stance {st}, phase {ph:.2f}, "
                       f"delta {math.degrees(self.delta):+.1f} deg")
        if landed:
            self._touchdown(s, t, th_st, th)
        return dict(self.q)

    def _touchdown(self, s, t, th_st, th_sw):
        gp = self.gp
        w_avg = (th_st - self.th_st0) / max(t, 1e-3)
        # stance-hip feedforward for the next step: the measured rate, pulled towards the
        # reference by k_wff (0: the robot keeps whatever speed it has; 1: it is told the
        # nominal sweep every step, a speed anchor against slopes and pushes)
        self.w_ff = w_avg + gp.k_wff * (self.ramp * self.w_nom - w_avg)
        self.log_steps.append(dict(
            t0=self.t0, duration=t, stance=self.stance, roll_peak=self.x_peak, t_peak=self.t_peak,
            delta=self.delta, th_st_start=self.th_st0, th_st_end=th_st, th_sw_land=th_sw,
            w_avg=w_avg, scuffs=self.scuffs))
        err = gp.phi_target - self.x_peak
        self.delta = max(-gp.delta_max, min(gp.delta_max, gp.delta0 + gp.k_phi * err))
        self.steps += 1
        if self.ramp < 1.0:
            self.ramp = min(1.0, self.steps / max(gp.n_ramp, 1))
        # speed loop: lean more after a slow step (stance rate less negative than the reference),
        # plus the trim, which sums the error once the start ramp is over
        w_err = w_avg - self.ramp * self.w_nom
        if self.ramp >= 1.0 and gp.k_lean_i:
            self.lean_i = max(-gp.lean_max, min(gp.lean_max, self.lean_i + gp.k_lean_i * w_err))
        self.psi_cmd = max(-5 * D2R, min(gp.lean_max, self.ramp * gp.psi_des + gp.k_lean * w_err + self.lean_i))
        self.T_next = t
        self._begin(self._other(self.stance), s)   # the landed foot becomes the stance foot


# Named gain sets for GaitParams (keyword overrides, radians). "default" is the
# GaitParams defaults themselves. Each one names the sim.tune run it came from.
# (out/A/sim/tune_*.json files written before a_walk existed call it "alpha".)
PRESETS: dict[str, dict] = {
    "default": {},
    # Design speed (alpha ~13 deg, ~0.22 m/s). Needs yaw grip the rocker sole does not
    # have (SIM_ISSUES W1): walks with SimParams(torsion >= ~0.02 m), e.g.
    #   python -m sim.run --gait design-speed --torsion 0.03
    # From out/A/sim/tune_design_speed.json (sim.tune --torsion 0.03 --seed 4, 2026-12-07).
    # Not robust to a 6 N push to the right (falls; see that file's scenarios).
    "design-speed": dict(
        k_psi=5.0, d_psi=0.1456, T_psi_f=0.1241, psi_des=14.107 * D2R, delta0=-1.601 * D2R,
        k_phi=1.1283, k_v=0.1006, s_lift=0.0305, s_reach=0.8889, swing_p=0.8664, c_land=1.1002,
        a_walk=13.239 * D2R, k_lean=0.1222),
}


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
    if mode == "walk-from-tilt":
        return Walk(gp, start="tilt")
    if mode == "passive":
        c = Controller(gp)
        c.step = lambda s: (setattr(c, "status", "hips held at 0") or {"L": 0.0, "R": 0.0})
        return c
    raise ValueError(mode)
