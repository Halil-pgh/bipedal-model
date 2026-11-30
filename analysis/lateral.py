"""Frontal-plane rocking, rocker-foot sizing and swing-foot clearance
(task brief Sec. 4.3).

Rocker geometry (Tedrake et al. 2004 style): the soles of BOTH feet are
arcs of ONE circle of radius R whose centre lies on the robot mid-plane at
height R when the robot is upright. Each foot covers lateral positions
|y| in [y_in, y_out]; between the inner edges there is no sole (gap). The
robot rolls without slip on the arc; inside the gap it pivots on an inner
edge. All of this is handled by sampling the sole points and taking the
lowest one, so the same code gives the exact (not small-angle) potential,
contact point, swing-foot clearance and rocking period.

SI units (m, kg, s, rad).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.integrate import quad
from scipy.optimize import brentq, minimize_scalar

from common.params import G


@dataclass
class Frontal:
    m: float      # total mass
    h: float      # CoM height above ground (upright)
    I: float      # frontal-plane inertia about CoM (I_xx)
    R: float      # rocker radius
    y_in: float   # inner edge of each foot (lateral, from mid-plane)
    y_out: float  # outer edge
    dz_right: float = 0.0  # body-frame drop of the +y foot (leg-length asymmetry)

    def _feet(self, n=1500):
        b_in, b_out = np.arcsin(self.y_in / self.R), np.arcsin(self.y_out / self.R)
        b = np.linspace(b_in, b_out, n)
        # points relative to the circle centre (body frame): (R sin b, -R cos b)
        right = np.stack([self.R * np.sin(b), -self.R * np.cos(b) - self.dz_right], 1)
        left = np.stack([-self.R * np.sin(b), -self.R * np.cos(b)], 1)
        return right, left

    def _arcs(self):
        b1, b2 = np.arcsin(self.y_in / self.R), np.arcsin(self.y_out / self.R)
        return b1, b2

    def state(self, phi):
        """Analytic contact for roll phi (>0 rolls onto the +y foot).

        Returns (centre height, CoM height, lateral CoM->contact offset,
        clearance of the unloaded foot). A sole point at arc angle b sits at
        z' = -R cos(b - phi) (minus the asymmetry drop for the +y foot)
        relative to the circle centre; each foot's lowest point is the arc
        point nearest phi."""
        R = self.R
        b1, b2 = self._arcs()
        s, c = np.sin(phi), np.cos(phi)
        br = np.clip(phi, b1, b2)
        bl = np.clip(phi, -b2, -b1)
        zr = -R * np.cos(br - phi) - c * self.dz_right
        zl = -R * np.cos(bl - phi)
        if zr <= zl:
            Py, Pz = R * np.sin(br), -R * np.cos(br) - self.dz_right
            zmin, zother = zr, zl
        else:
            Py, Pz = R * np.sin(bl), -R * np.cos(bl)
            zmin, zother = zl, zr
        zC = -zmin
        zG = zC + (self.h - R) * c
        yG = s * (self.h - R)
        yP = c * Py + s * Pz
        return zC, zG, yP - yG, zC + zother

    def U(self, phi):
        return self.m * G * self.state(phi)[1]

    def J(self, phi):
        zC, zG, dy, _ = self.state(phi)
        return self.I + self.m * (dy**2 + zG**2)

    def clearance(self, phi):
        """Lowest point of the unloaded foot above ground (m) at roll phi."""
        return self.state(phi)[3]

    # ---- dynamics ----
    def omega_small(self):
        """Task-brief formula: w^2 = m g (R-h) / (I + m h^2)."""
        return np.sqrt(self.m * G * (self.R - self.h) / (self.I + self.m * self.h**2))

    def period(self, amp):
        """Exact conservative rolling period for amplitude ``amp`` (rad)."""
        Ua = self.U(amp)

        def f(u):
            phi = amp * np.sin(u)
            dU = max(Ua - self.U(phi), 1e-15)
            return np.sqrt(self.J(phi) / (2 * dU)) * amp * np.cos(u)

        b1 = self._arcs()[0]
        pts = [np.arcsin(b1 / amp)] if b1 < amp else None
        val, _ = quad(f, 0, np.pi / 2 * (1 - 1e-9), limit=400, points=pts)
        return 4 * val

    def gap_restitution(self):
        """Angular-velocity ratio when the pivot switches between the two
        inner edges at phi = 0 (rocking-block impact, angular momentum about
        the new pivot conserved)."""
        b = self.y_in
        hp = self.h - (self.R - np.sqrt(self.R**2 - b**2))  # CoM above edge line
        Jo = self.I + self.m * (b**2 + hp**2)
        return (Jo - 2 * self.m * b**2) / Jo

    def static_roll(self, lim=0.3):
        """Equilibrium roll (min potential) - used with dz_right != 0."""
        r = minimize_scalar(lambda p: self.U(p), bounds=(-lim, lim), method="bounded",
                            options={"xatol": 1e-6})
        return r.x


def R_for_period(m, h, I, T):
    """Small-angle R giving full rocking period T."""
    w = 2 * np.pi / T
    return h + w**2 * (I + m * h**2) / (m * G)


@dataclass
class RockerDesign:
    R: float
    y_in: float
    y_out: float
    y_contact: float   # contact at max roll (on stance foot)
    phi_max: float
    clearance: float   # rocking-only swing-foot clearance at phi_max
    T_small: float     # small-angle full period
    T_exact: float     # exact period at amplitude phi_max
    restitution: float
    note: str


def design_rocker(m, h, I, T_target, d_leg, foot_w, clear_target, mode,
                  y_shift=(-10e-3, 15e-3), unload_margin=12e-3) -> RockerDesign:
    """Pick R and foot lateral placement.

    mode 'rock'   : clearance must come from rocking (variant A). Try foot
                    centres d_leg+y_shift; if no placement reaches the target
                    at the period-matched R, reduce R (slower gait) until it does.
    mode 'unload' : rocking only unloads the swing foot (contact sits
                    ``unload_margin`` inside the stance foot); R period-matched.
    """
    R = R_for_period(m, h, I, T_target)
    note = "R period-matched"

    def make(R, yf):
        y_in, y_out = yf - foot_w / 2, yf + foot_w / 2
        yc = yf if mode == "rock" else y_in + unload_margin
        phi = np.arcsin(yc / R)
        fr = Frontal(m, h, I, R, y_in, y_out)
        return fr, y_in, y_out, yc, phi, fr.clearance(phi)

    if mode == "rock":
        chosen = None
        for yf in np.linspace(d_leg + y_shift[0], d_leg + y_shift[1], 26):
            fr, y_in, y_out, yc, phi, c = make(R, yf)
            if c >= clear_target:
                chosen = yf
                break
        if chosen is None:
            yf = d_leg + y_shift[1]
            Rhi = R
            Rlo = h + 0.02
            f = lambda Rx: make(Rx, yf)[5] - clear_target
            if f(Rlo) < 0:
                raise RuntimeError("clearance target unreachable with R > h")
            R = brentq(f, Rlo, Rhi, xtol=1e-5)
            chosen = yf
            note = "R reduced below period-matched value to reach clearance"
        yf = chosen
    else:
        yf = d_leg
    fr, y_in, y_out, yc, phi, c = make(R, yf)
    T_s = 2 * np.pi / fr.omega_small()
    T_e = fr.period(phi)
    return RockerDesign(R, y_in, y_out, yc, phi, c, T_s, T_e, fr.gap_restitution(), note)


def pumping_roll(m, h, I, rd: RockerDesign, dz):
    """Quasi-static roll produced in double support when one leg's effective
    length changes by dz (hip-angle asymmetry, (L - r_s)(1 - cos a))."""
    fr = Frontal(m, h, I, rd.R, rd.y_in, rd.y_out, dz_right=dz)
    return abs(fr.static_roll())
