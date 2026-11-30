"""Sanity checks of the analysis models against closed-form limits."""
import numpy as np
from scipy.integrate import solve_ivp

from analysis.sagittal import SagittalParams, _derive, _pargs, suspended_swing_peak
from analysis.lateral import Frontal
from common.params import G

P = SagittalParams(L=0.45, r_s=0.25, m_l=0.25, d_l=0.26, I_l=0.004,
                   m_t=0.85, l_t=0.05, I_t=0.006)


def _energy(p, q, dq):
    fM, fc, fg, *_ = _derive()
    # kinetic energy from M; potential by integrating g is awkward -> rebuild V directly
    M = np.asarray(fM(q, dq, _pargs(p)), float)
    T = 0.5 * dq @ M @ dq
    t1, ps, t2 = q
    hipz = p.r_s + (p.L - p.r_s) * np.cos(t1)
    V = G * (p.m_l * (hipz - p.d_l * np.cos(t1)) + p.m_t * (hipz + p.l_t * np.cos(ps))
             + p.m_l * (hipz - p.d_l * np.cos(t2)))
    return T + V


def test_passive_energy_conserved():
    fM, fc, fg, *_ = _derive()
    pa = _pargs(P)

    def rhs(t, y):
        q, dq = y[:3], y[3:]
        M = np.asarray(fM(q, dq, pa), float)
        h = (np.asarray(fc(q, dq, pa), float) + np.asarray(fg(q, dq, pa), float)).ravel()
        return np.concatenate([dq, np.linalg.solve(M, -h)])

    y0 = np.array([0.15, 0.1, -0.2, -0.8, 0.3, 1.0])
    sol = solve_ivp(rhs, (0, 0.4), y0, rtol=1e-10, atol=1e-12)
    E = [_energy(P, sol.y[:3, k], sol.y[3:, k]) for k in range(sol.y.shape[1])]
    assert np.ptp(E) < 1e-6 * abs(E[0]) + 1e-9


def test_static_swing_gravity_term():
    fM, fc, fg, *_ = _derive()
    th2 = 0.3
    g = np.asarray(fg((0.0, 0.0, th2), (0, 0, 0), _pargs(P)), float).ravel()
    assert np.isclose(g[2], P.m_l * G * P.d_l * np.sin(th2))


def test_suspended_static_limit():
    # very slow swing -> torque -> pure gravity at the end points
    pk = suspended_swing_peak(P, np.radians(40), 50.0)
    assert np.isclose(pk, P.m_l * G * P.d_l * np.sin(np.radians(20)), rtol=1e-3)


def test_rocking_small_angle_limit():
    # no gap, small amplitude -> exact period equals the brief's formula
    fr = Frontal(m=1.3, h=0.34, I=0.05, R=0.7, y_in=1e-4, y_out=0.12)
    T_small = 2 * np.pi / fr.omega_small()
    assert np.isclose(fr.period(np.radians(1.0)), T_small, rtol=2e-3)


def test_rocking_clearance_geometry():
    # rolled exactly onto +y foot point y_c, swing inner edge height = R(1-cos(a_c + a_in))
    R, yin = 0.7, 0.04
    fr = Frontal(1.3, 0.34, 0.05, R, yin, 0.11)
    phi = np.arcsin(0.075 / R)
    expect = R * (1 - np.cos(phi + np.arcsin(yin / R)))
    assert np.isclose(fr.clearance(phi), expect, rtol=1e-9)
