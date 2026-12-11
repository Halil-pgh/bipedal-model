"""Global parameters shared by every design variant and analysis script.

Units: millimetres, grams, seconds, unless a name says otherwise
(e.g. ``*_m`` metres, ``*_kg`` kilograms, ``*_Nm`` newton-metres).

Every value here is either a project constraint (from the proposal / task
brief), a fabrication setting we chose, or an ASSUMPTION that must be listed
in the report. Purchased-part dimensions do NOT live here; they live in
``parts/dimensions.py`` with source tags.
"""
from __future__ import annotations

from dataclasses import dataclass

# --------------------------------------------------------------------------
# Physics
# --------------------------------------------------------------------------
G = 9.81  # m/s^2

# --------------------------------------------------------------------------
# Project constraints (proposal Sec. 1, 2, 4.1; task brief Sec. 1)
# --------------------------------------------------------------------------
HEIGHT_MIN = 700.0  # mm, total robot height
HEIGHT_MAX = 800.0
SWING_CLEARANCE_TARGET = 8.0  # mm, task brief Sec. 4.3 minimum
SERVO_SAFETY_FACTOR_MIN = 2.0  # task brief Sec. 4.2 (vs stall torque)

# --------------------------------------------------------------------------
# Fabrication: Bambu Lab A1, 0.4 mm nozzle
# --------------------------------------------------------------------------
BED_XY_USABLE = 240.0  # mm, task brief: 256 mm bed minus margin
BED_Z_USABLE = 250.0   # mm, 256 mm build height minus margin

#: One global fit clearance (per side, mm) applied to every printed feature
#: that mates with a purchased part or another printed part. Tuned with the
#: fit-test coupons; change it here only.
FIT_CLEARANCE = 0.20

NOZZLE = 0.4
LINE_WIDTH = 0.42
LAYER_HEIGHT = 0.20


@dataclass(frozen=True)
class PrintProfile:
    """Slicer settings used by the printed-part mass model."""

    material: str
    perimeters: int
    top_bottom_layers: int
    infill: float  # 0..1

    @property
    def wall_mm(self) -> float:
        return self.perimeters * LINE_WIDTH

    @property
    def skin_mm(self) -> float:
        return self.top_bottom_layers * LAYER_HEIGHT

    @property
    def shell_mm(self) -> float:
        """Average solid-skin thickness used by the shell+infill mass model."""
        return 0.5 * (self.wall_mm + self.skin_mm)


# ASSUMPTION: filament densities (typical manufacturer TDS values for
# generic PLA / PETG). Listed in DESIGN_REPORT "assumptions".
DENSITY_G_CM3 = {
    "PLA": 1.24,
    "PETG": 1.27,
    "AL6063": 2.70,   # aluminium tube stock
    "STEEL": 7.85,    # fasteners, shafts
    "CFRP": 1.55,     # pultruded carbon tube (only if chosen)
    "TPU": 1.21,      # TPU 95A (tread lattice, docs/REAL_WORLD_PLAN.md)
    "SILICONE": 1.10, # tread skin (cast or glued sheet)
}

# Print profiles. Structural / impact parts get PETG with 4 walls (>= 3
# perimeters at load paths, task brief Sec. 4.8).
PROFILE_STRUCT_PETG = PrintProfile("PETG", perimeters=4, top_bottom_layers=5, infill=0.40)
PROFILE_FRAME_PETG = PrintProfile("PETG", perimeters=4, top_bottom_layers=4, infill=0.25)
PROFILE_IMPACT_PETG = PrintProfile("PETG", perimeters=4, top_bottom_layers=5, infill=0.25)
PROFILE_STIFF_PLA = PrintProfile("PLA", perimeters=4, top_bottom_layers=5, infill=0.30)
PROFILE_LIGHT_PLA = PrintProfile("PLA", perimeters=3, top_bottom_layers=4, infill=0.15)
# Tread insert under the shoe: a soft compressible TPU lattice (gyroid). ASSUMPTION: ~1 MPa
# effective modulus at 15 % infill (sim.contact TREADS); check with the tread coupon.
PROFILE_TREAD_TPU = PrintProfile("TPU", perimeters=1, top_bottom_layers=2, infill=0.15)


def printed_mass_g(volume_mm3: float, area_mm2: float, profile: PrintProfile) -> float:
    """Shell + infill mass model for an FDM part.

    The outer skin (walls / top / bottom) of thickness ``profile.shell_mm`` is
    solid; the remaining interior is filled at ``profile.infill``. For thin
    parts whose whole volume is skin, the part is solid.
    """
    rho = DENSITY_G_CM3[profile.material] * 1e-3  # g/mm^3
    shell = min(volume_mm3, area_mm2 * profile.shell_mm)
    core = max(0.0, volume_mm3 - shell)
    return rho * (shell + profile.infill * core)


# ASSUMPTION: Bambu A1 throughput used for print-time estimates
# (mass-flow based; checked against a slicer in Phase 2).
PRINT_RATE_G_PER_H = 18.0
