"""Sagittal-plane hip-torque analysis (task brief Sec. 4.2).

Model: planar 3-link robot (stance leg, torso, swing leg) with
  * a stance foot that rolls without slip on a sagittal arc of radius r_s
    (r_s = 0 is a point foot), no ankle torque (proposal Sec. 2);
  * hip servo torques tau1 (torso -> stance leg) and tau2 (torso -> swing
    leg), positive in the +theta direction;
  * torso pitch psi(t) and swing-leg angle theta2(t) PRESCRIBED (servos are
    position sources); the stance-leg angle theta1(t) is free and integrated
    from the unactuated equation (sum of the three Lagrange rows = 0).
The hip torques then follow from inverse dynamics.

Angles are absolute, from vertical; theta > 0 puts the foot AHEAD of the hip;
psi > 0 is a forward torso lean. SI units.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import sympy as sp
from scipy.integrate import solve_ivp
from scipy.optimize import brentq

from common.params import G


@dataclass
class SagittalParams:
    L: float        # hip axis to ground, legs vertical (m)
    r_s: float      # sagittal foot radius (m)
    m_l: float      # one leg mass (kg)
    d_l: float      # hip axis -> leg CoM, along leg (m, >0 = below hip)
    I_l: float      # leg pitch inertia about its CoM (kg m^2)
    m_t: float      # torso mass incl. servos (kg)
    l_t: float      # hip axis -> torso CoM (m, >0 = above hip)
    I_t: float      # torso pitch inertia about its CoM (kg m^2)


@lru_cache(maxsize=1)
def _derive():
    t1, ps, t2 = sp.symbols("t1 ps t2")
    d1, dps, d2 = sp.symbols("d1 dps d2")
    L, rs, ml, dl, Il, mt, lt, It, g = sp.symbols("L rs ml dl Il mt lt It g")
    q = [t1, ps, t2]
    dq = [d1, dps, d2]

    xc = -rs * t1
    hip = sp.Matrix([xc - (L - rs) * sp.sin(t1), rs + (L - rs) * sp.cos(t1)])
    p1 = hip + dl * sp.Matrix([sp.sin(t1), -sp.cos(t1)])
    pt = hip + lt * sp.Matrix([sp.sin(ps), sp.cos(ps)])
    p2 = hip + dl * sp.Matrix([sp.sin(t2), -sp.cos(t2)])

    def vel(p):
        J = p.jacobian(q)
        return J * sp.Matrix(dq)

    T = (ml * (vel(p1).dot(vel(p1))) + mt * (vel(pt).dot(vel(pt))) + ml * (vel(p2).dot(vel(p2)))) / 2
    T += (Il * d1**2 + It * dps**2 + Il * d2**2) / 2
    V = g * (ml * p1[1] + mt * pt[1] + ml * p2[1])

    M = sp.Matrix(3, 3, lambda i, j: sp.diff(T, dq[i], dq[j]))
    # c = dM/dt dq - dT/dq
    c = sp.zeros(3, 1)
    for i in range(3):
        dTi = sp.diff(T, dq[i])
        c[i] = sum(sp.diff(dTi, q[j]) * dq[j] for j in range(3)) - sp.diff(T, q[i])
    gv = sp.Matrix([sp.diff(V, qi) for qi in q])

    args = (q, dq, (L, rs, ml, dl, Il, mt, lt, It, g))
    fM = sp.lambdify(args, sp.simplify(M), "numpy")
    fc = sp.lambdify(args, sp.simplify(c), "numpy")
    fg = sp.lambdify(args, gv, "numpy")
    # CoM acceleration pieces for ground reaction: total momentum
    mtot = 2 * ml + mt
    pcom = (ml * p1 + mt * pt + ml * p2) / mtot
    Jc = pcom.jacobian(q)
    dJc = sp.Matrix(2, 3, lambda i, j: sum(sp.diff(Jc[i, j], q[k]) * dq[k] for k in range(3)))
    fJc = sp.lambdify(args, Jc, "numpy")
    fdJc = sp.lambdify(args, dJc, "numpy")
    fhip = sp.lambdify(args, hip, "numpy")
    return fM, fc, fg, fJc, fdJc, fhip


def _pargs(p: SagittalParams):
    return (p.L, p.r_s, p.m_l, p.d_l, p.I_l, p.m_t, p.l_t, p.I_t, G)


def min_jerk(t, T, a, b):
    """Minimum-jerk profile from a to b in T: (pos, vel, acc)."""
    s = np.clip(t / T, 0.0, 1.0)
    d = b - a
    pos = a + d * (10 * s**3 - 15 * s**4 + 6 * s**5)
    vel = d * (30 * s**2 - 60 * s**3 + 30 * s**4) / T
    acc = d * (60 * s - 180 * s**2 + 120 * s**3) / T**2
    return pos, vel, acc


@dataclass
class StepResult:
    t: np.ndarray
    theta1: np.ndarray
    theta2: np.ndarray
    tau_stance: np.ndarray
    tau_swing: np.ndarray
    Fx: np.ndarray
    Fz: np.ndarray
    dtheta1_0: float
    dtheta1: np.ndarray = None
    dtheta2: np.ndarray = None

    @property
    def peak_swing(self):
        return float(np.max(np.abs(self.tau_swing)))

    @property
    def peak_stance(self):
        return float(np.max(np.abs(self.tau_stance)))

    @property
    def max_friction_ratio(self):
        return float(np.max(np.abs(self.Fx) / np.maximum(self.Fz, 1e-9)))

    @property
    def min_Fz(self):
        return float(np.min(self.Fz))


def simulate_step(p: SagittalParams, alpha: float, T_sw: float, psi: float = 0.0,
                  n: int = 400) -> StepResult:
    """One single-support phase.

    The stance leg starts at +alpha; the swing leg moves -alpha -> +alpha with a
    minimum-jerk profile in T_sw; torso held at constant pitch ``psi``. The
    initial stance-leg rate is found by shooting so that theta1(T_sw) = -alpha
    (symmetric, period-one step).
    """
    fM, fc, fg, fJc, fdJc, _ = _derive()
    pa = _pargs(p)

    def rhs(t, y):
        th1, dth1 = y
        th2, dth2, ddth2 = min_jerk(t, T_sw, -alpha, alpha)
        q = (th1, psi, th2)
        dq = (dth1, 0.0, dth2)
        M = np.asarray(fM(q, dq, pa), float)
        c = np.asarray(fc(q, dq, pa), float).ravel()
        gv = np.asarray(fg(q, dq, pa), float).ravel()
        r = M.sum(axis=0)
        # sum of rows: r . qdd + sum(c+g) = 0, with qdd = [dd1, 0, ddth2]
        dd1 = -(r[2] * ddth2 + np.sum(c + gv)) / r[0]
        return [dth1, dd1]

    def end_angle(w0):
        sol = solve_ivp(rhs, (0, T_sw), [alpha, w0], rtol=1e-8, atol=1e-10)
        return sol.y[0, -1] + alpha

    # bracket: from slow to fast forward rotation (theta1 decreasing)
    w_lo, w_hi = -0.05, -20.0
    f_lo, f_hi = end_angle(w_lo), end_angle(w_hi)
    if f_lo * f_hi > 0:
        raise RuntimeError("could not bracket the stance-leg initial rate")
    w0 = brentq(end_angle, w_hi, w_lo, xtol=1e-6)

    t = np.linspace(0, T_sw, n)
    sol = solve_ivp(rhs, (0, T_sw), [alpha, w0], t_eval=t, rtol=1e-9, atol=1e-11)
    tau1 = np.zeros(n); tau2 = np.zeros(n); Fx = np.zeros(n); Fz = np.zeros(n)
    th2s = np.zeros(n); dth2s = np.zeros(n)
    mtot = 2 * p.m_l + p.m_t
    for k, tk in enumerate(t):
        th1, dth1 = sol.y[:, k]
        th2, dth2, ddth2 = min_jerk(tk, T_sw, -alpha, alpha)
        dd1 = rhs(tk, [th1, dth1])[1]
        q = (th1, psi, th2); dq = (dth1, 0.0, dth2)
        qdd = np.array([dd1, 0.0, ddth2])
        M = np.asarray(fM(q, dq, pa), float)
        c = np.asarray(fc(q, dq, pa), float).ravel()
        gv = np.asarray(fg(q, dq, pa), float).ravel()
        Q = M @ qdd + c + gv
        tau1[k], tau2[k] = Q[0], Q[2]
        Jc = np.asarray(fJc(q, dq, pa), float)
        dJc = np.asarray(fdJc(q, dq, pa), float)
        acom = Jc @ qdd + dJc @ np.array(dq)
        Fx[k] = mtot * acom[0]
        Fz[k] = mtot * (acom[1] + G)
        th2s[k] = th2; dth2s[k] = dth2
    return StepResult(t, sol.y[0], th2s, tau1, tau2, Fx, Fz, w0, sol.y[1], dth2s)


def suspended_swing(p: SagittalParams, sweep: float, T: float, n: int = 400):
    """Proposal Test 1: robot suspended, hip fixed, one leg swung -sweep/2 ->
    +sweep/2 in T (min-jerk). tau = I_hip qdd + m g d sin q.
    Returns (tau array, qdot array)."""
    I_hip = p.I_l + p.m_l * p.d_l**2
    t = np.linspace(0, T, n)
    q, qd, qdd = min_jerk(t, T, -sweep / 2, sweep / 2)
    tau = I_hip * qdd + p.m_l * G * p.d_l * np.sin(q)
    return tau, qd


def suspended_swing_peak(p: SagittalParams, sweep: float, T: float, n: int = 400) -> float:
    return float(np.max(np.abs(suspended_swing(p, sweep, T, n)[0])))


def speed_utilisation(tau, qdot, stall_Nm, w0_rad_s):
    """max over the motion of |qdot| / available speed, using the linear
    DC-motor torque-speed line w = w0 (1 - |tau|/stall) (ASSUMPTION).
    > 1 means the servo cannot follow the trajectory."""
    avail = w0_rad_s * np.clip(1 - np.abs(tau) / stall_Nm, 1e-6, None)
    return float(np.max(np.abs(qdot) / avail))


def static_hold(p: SagittalParams, psi: float, theta_swing: float) -> float:
    """Single-support static torque on the stance servo: torso leaning psi
    plus the swing leg held at theta_swing (its gravity moment is reacted
    through the torso)."""
    return abs(p.m_t * G * p.l_t * np.sin(psi)) + abs(p.m_l * G * p.d_l * np.sin(theta_swing))


def natural_swing_half_period(p: SagittalParams) -> float:
    """Half period of the free leg as a compound pendulum (small angle)."""
    I_hip = p.I_l + p.m_l * p.d_l**2
    return float(np.pi * np.sqrt(I_hip / (p.m_l * G * p.d_l)))
