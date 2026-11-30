"""Primitive-based lumped mass model (Phase 1, before CAD exists).

Each component is a box / cylinder / tube primitive with a known volume,
surface area and centroidal inertia. Printed components get their mass from
the shell+infill model in ``common.params``; purchased components take their
mass from ``parts.dimensions``. Phase 2 replaces the printed primitives with
the real CAD solids (same aggregation code, see ``analysis/massprops.py``).

Frame: x forward, y left, z up; origin on the ground midway between the feet;
robot upright with both legs vertical (neutral pose). Units mm, g.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from common.params import PrintProfile, printed_mass_g, DENSITY_G_CM3


# --------------------------------------------------------------------------
# primitives: return (volume, area, unit-density inertia about centroid)
# --------------------------------------------------------------------------
def _box(dx, dy, dz):
    V = dx * dy * dz
    A = 2 * (dx * dy + dy * dz + dx * dz)
    I = (V / 12.0) * np.diag([dy**2 + dz**2, dx**2 + dz**2, dx**2 + dy**2])
    return V, A, I


def box(dx, dy, dz):
    return _box(dx, dy, dz)


def box_shell(dx, dy, dz, wall, solidity=1.0):
    """Closed box shell; ``solidity`` < 1 models lightening cut-outs."""
    Vo, Ao, Io = _box(dx, dy, dz)
    Vi, Ai, Ii = _box(dx - 2 * wall, dy - 2 * wall, dz - 2 * wall)
    return solidity * (Vo - Vi), solidity * (Ao + Ai), solidity * (Io - Ii)


def cylinder(r, h, axis="z"):
    V = np.pi * r**2 * h
    A = 2 * np.pi * r * (r + h)
    Ia = 0.5 * V * r**2
    It = V * (3 * r**2 + h**2) / 12.0
    I = _axis_diag(Ia, It, axis)
    return V, A, I


def tube(ro, ri, h, axis="z"):
    V = np.pi * (ro**2 - ri**2) * h
    A = 2 * np.pi * (ro + ri) * h + 2 * np.pi * (ro**2 - ri**2)
    Ia = 0.5 * V * (ro**2 + ri**2)
    It = V * (3 * (ro**2 + ri**2) + h**2) / 12.0
    return V, A, _axis_diag(Ia, It, axis)


def _axis_diag(Ia, It, axis):
    d = {"x": [Ia, It, It], "y": [It, Ia, It], "z": [It, It, Ia]}[axis]
    return np.diag(d)


# --------------------------------------------------------------------------
@dataclass
class Component:
    name: str
    group: str               # "torso", "leg_L", "leg_R"
    mass_g: float
    pos: np.ndarray          # centroid (mm)
    I_gmm2: np.ndarray       # inertia about own centroid (g*mm^2)
    source: str              # PRINTED:<mat>@<infill>, DATASHEET, UNVERIFIED, ...
    printed: bool = False

    @staticmethod
    def printed_part(name, group, prim, pos, profile: PrintProfile):
        V, A, Iu = prim
        m = printed_mass_g(V, A, profile)
        return Component(name, group, m, np.asarray(pos, float), Iu * (m / V),
                         f"PRINTED:{profile.material}@{int(profile.infill*100)}%", True)

    @staticmethod
    def solid_part(name, group, prim, pos, material: str, source="MATERIAL"):
        V, A, Iu = prim
        rho = DENSITY_G_CM3[material] * 1e-3
        m = rho * V
        return Component(name, group, m, np.asarray(pos, float), Iu * rho, f"{source}:{material}")

    @staticmethod
    def bought(name, group, mass_g, prim, pos, source):
        V, A, Iu = prim
        return Component(name, group, float(mass_g), np.asarray(pos, float),
                         Iu * (float(mass_g) / V), source)


@dataclass
class BodyProps:
    mass_kg: float
    com_m: np.ndarray        # in robot frame (m)
    I_com_kgm2: np.ndarray   # about CoM, robot-frame axes


def aggregate(components: list[Component]) -> BodyProps:
    m = sum(c.mass_g for c in components)
    com = sum(c.mass_g * c.pos for c in components) / m
    I = np.zeros((3, 3))
    for c in components:
        r = c.pos - com
        I += c.I_gmm2 + c.mass_g * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return BodyProps(m * 1e-3, com * 1e-3, I * 1e-9)


@dataclass
class LumpedRobot:
    name: str
    components: list[Component] = field(default_factory=list)

    def add(self, c: Component):
        self.components.append(c)
        return c

    def group(self, g) -> BodyProps:
        return aggregate([c for c in self.components if c.group == g])

    def whole(self) -> BodyProps:
        return aggregate(self.components)

    def printed_mass_g(self) -> float:
        return sum(c.mass_g for c in self.components if c.printed)

    def table(self):
        return [(c.group, c.name, c.mass_g, *c.pos, c.source) for c in self.components]
