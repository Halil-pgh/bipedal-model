"""Mass properties from the CAD solids (task brief 4.1).

Printed parts: mass from the shell + infill model (common.params.printed_mass_g)
using the solid's exact volume and surface area; inertia = the solid's
uniform-density inertia scaled to that mass (ASSUMPTION: the dense shell is
spread uniformly; slightly underestimates inertia of thin-walled parts).
Purchased parts: datasheet / nominal mass, inertia of their envelope solid
scaled to that mass. Lumped wiring / fasteners: point masses (ASSUMED).

Frames: robot frame (x fwd, y left, z up, mm, origin on ground between feet).
Link frames for URDF: torso origin at the hip-axis midpoint (0, 0, L);
leg_L / leg_R origins on the hip axis at (0, +-LEG_Y, L).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from common.params import printed_mass_g
from designs.assembly import Assembly
from designs.shared import layout as Lo


@dataclass
class PartMass:
    name: str
    group: str
    kind: str
    mass_g: float
    com: np.ndarray        # mm, robot frame
    I_com: np.ndarray      # g mm^2, about own CoM
    volume: float
    area: float
    source: str


def part_mass(it) -> PartMass:
    s = it.shape
    V, A = s.volume, s.area
    com = np.array(tuple(s.center(__import__("build123d").CenterOf.MASS)))
    Iu = np.array(s.matrix_of_inertia)  # unit density, about CoM
    if it.kind == "printed":
        m = printed_mass_g(V, A, it.profile)
        src = f"PRINTED:{it.profile.material}@{int(it.profile.infill * 100)}%/{it.profile.perimeters}w"
    else:
        m = float(it.mass_g)
        src = it.source or "BOUGHT"
    return PartMass(it.name, it.group, it.kind, m, com, Iu * (m / V), V, A, src)


@dataclass
class Body:
    mass_kg: float
    com_m: np.ndarray
    I_kgm2: np.ndarray   # about CoM, robot-frame axes


def combine(parts: list[PartMass], lumped=()) -> Body:
    m = sum(p.mass_g for p in parts) + sum(l.mass_g for l in lumped)
    c = (sum(p.mass_g * p.com for p in parts) + sum(l.mass_g * np.array(l.pos) for l in lumped)) / m
    I = np.zeros((3, 3))
    for p in parts:
        r = p.com - c
        I += p.I_com + p.mass_g * (r @ r * np.eye(3) - np.outer(r, r))
    for l in lumped:
        r = np.array(l.pos) - c
        I += l.mass_g * (r @ r * np.eye(3) - np.outer(r, r))
    return Body(m * 1e-3, c * 1e-3, I * 1e-9)


def mass_properties(asm: Assembly):
    parts = [part_mass(it) for it in asm.items]
    groups = {}
    for g in ("torso", "leg_L", "leg_R"):
        groups[g] = combine([p for p in parts if p.group == g], [l for l in asm.lumped if l.group == g])
    whole = combine(parts, asm.lumped)
    return parts, groups, whole


def link_origin_m(group):
    L = Lo.L * 1e-3
    if group == "torso":
        return np.array([0.0, 0.0, L])
    s = 1 if group == "leg_L" else -1
    return np.array([0.0, s * Lo.LEG_Y * 1e-3, L])
