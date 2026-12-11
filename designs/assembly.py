"""Assembly container shared by all variants.

Every item is a solid in the robot frame at the NEUTRAL pose (legs vertical,
upright, inner sole edges on z = 0) plus metadata used by the exporters and
the analyses (mass model, print orientation, colour, explode direction).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import build123d as bd
from build123d import Axis

from common.params import PrintProfile
from designs.shared import layout as Lo

HIP_AXIS = Axis((0, 0, Lo.L), (0, 1, 0))

COLORS = {
    "struct": (0.30, 0.50, 0.72),
    "impact": (0.90, 0.47, 0.18),
    "pla": (0.78, 0.82, 0.86),
    "pla_dark": (0.35, 0.38, 0.42),
    "led": (0.95, 0.95, 0.85),
    "servo": (0.12, 0.22, 0.55),
    "alu": (0.78, 0.79, 0.82),
    "steel": (0.55, 0.56, 0.58),
    "pcb": (0.10, 0.40, 0.20),
    "battery": (0.85, 0.75, 0.15),
    "power": (0.20, 0.20, 0.22),
    "red": (0.80, 0.08, 0.08),
    "switch": (0.08, 0.08, 0.08),
    "tread": (0.20, 0.22, 0.24),
}


@dataclass
class Item:
    name: str
    shape: bd.Shape
    group: str                      # torso | leg_L | leg_R
    kind: str                       # printed | bought | hardware
    profile: PrintProfile | None = None
    mass_g: float | None = None     # bought / hardware: fixed mass
    color: tuple = (0.7, 0.7, 0.7)
    print_rot: tuple | None = None  # (rx, ry, rz) deg; printed parts only
    explode: tuple = (0.0, 0.0, 0.0)
    note: str = ""
    source: str = ""
    check: bool = True              # include in interference checks
    stl_name: str | None = None     # identical parts share one STL (e.g. mirrored pair)


@dataclass
class Lumped:
    """ASSUMED lumped mass (wiring, small fasteners) - point mass."""
    name: str
    group: str
    mass_g: float
    pos: tuple
    note: str = "ASSUMED"


@dataclass
class Assembly:
    key: str
    name: str
    items: list[Item] = field(default_factory=list)
    lumped: list[Lumped] = field(default_factory=list)
    meta: dict = field(default_factory=dict)

    def add(self, item: Item) -> Item:
        assert all(i.name != item.name for i in self.items), item.name
        self.items.append(item)
        return item

    def get(self, name):
        return next(i for i in self.items if i.name == name)

    def printed(self):
        return [i for i in self.items if i.kind == "printed"]

    def posed(self, q_left_deg=0.0, q_right_deg=0.0):
        """Shapes at hip angles q (deg, + = foot forward)."""
        out = []
        for it in self.items:
            s = it.shape
            if it.group == "leg_L" and q_left_deg:
                s = s.rotate(HIP_AXIS, -q_left_deg)
            elif it.group == "leg_R" and q_right_deg:
                s = s.rotate(HIP_AXIS, -q_right_deg)
            out.append((it, s))
        return out
