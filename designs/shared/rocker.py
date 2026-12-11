"""Rocker sole surface: pure geometry, no CAD kernel.

Frontal profile = arc of the single circle (radius R, centre on the robot mid-plane),
sagittal = surface of revolution about a lateral axis at height r_s. Neutral pose: inner
sole edge at z = 0 under x = 0. The CAD (designs.shared.foot) and the simulator
(sim.model) both evaluate this formula, so they cannot disagree. It lives apart from the CAD
so that the simulator does not have to load build123d.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Rocker:
    R: float
    y_in: float
    y_out: float
    r_s: float
    length: float = 164.0
    skin: float = 2.4
    min_t: float = 3.5
    tread: float = 0.0     # tread insert thickness under the shoe (0 = none); the outer surface
                           # stays this rocker, the shoe's bottom moves up by `tread`
    tread_w: float = 0.0   # tread band width from the inner edge (0 = the whole sole)
    ballast_g: float = 0.0 # steel ballast in the shoe, per foot (lowers the CoM; 0 = none)

    @property
    def zc(self):
        return math.sqrt(self.R**2 - self.y_in**2)

    def z_f(self, y):
        return self.zc - math.sqrt(self.R**2 - y**2)

    def z_bottom(self, x, y):
        rho = self.r_s - self.z_f(y)
        return self.r_s - math.sqrt(rho**2 - x**2)

    @property
    def z_top(self):
        return self.z_bottom(self.length / 2 - 5, self.y_out - 5) + self.tread + self.min_t

    @property
    def y_hinge(self):
        return self.y_out - 6.0

    @property
    def z_hinge(self):
        return self.z_top + 4.5

    @property
    def y_sw(self):
        return self.y_in + 10.0
