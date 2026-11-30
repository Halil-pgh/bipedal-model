"""Why variant C does not use the hip-clutch + Bowden folding sole proposed in
Phase 1 (numbers for DESIGN_REPORT.md, Sec. "Decisions").

The fold has to finish early in the swing and release during a short
swing-leg retraction before touchdown, so the clutch lost motion must be no
larger than that retraction. The drum must fit inside the yoke arms (stop
noses start at HUB_R + 1.2 from the hip axis). The cable travel this gives is
compared with the sole lift needed at the inner edge.
"""
from __future__ import annotations

import math

from designs.shared import layout as Lo

RETRACTION_DEG = 5.0        # ASSUMPTION: max swing-leg retraction that does not disturb the gait
FOLD_DEG = 10.0             # Phase-1 fold angle
FOOT_W = 70.0               # mm
RETURN_FORCE_N = 2.0        # ASSUMPTION: sole return spring + sole weight to overcome
BOWDEN_EFF = 0.7            # ASSUMPTION: Bowden cable efficiency over ~450 mm with bends
SLACK_MM = 0.5              # ASSUMPTION: typical slack/stretch of a printed-anchor Bowden run


def run():
    r_drum = Lo.HUB_R - 1.0                       # mm, largest drum inside the stop noses
    travel = r_drum * math.radians(RETRACTION_DEG)
    lift = FOOT_W * math.sin(math.radians(FOLD_DEG))
    ratio = lift / travel
    tension = ratio * RETURN_FORCE_N / BOWDEN_EFF
    clutch_T = tension * r_drum * 1e-3
    return dict(retraction_deg=RETRACTION_DEG, drum_radius_mm=r_drum, cable_travel_mm=travel,
                fold_deg=FOLD_DEG, required_lift_mm=lift, amplification=ratio,
                cable_tension_N=tension, clutch_drag_torque_Nm=clutch_T,
                slack_share_of_travel=SLACK_MM / travel,
                assumptions=dict(return_force_N=RETURN_FORCE_N, bowden_eff=BOWDEN_EFF, slack_mm=SLACK_MM))


if __name__ == "__main__":
    for k, v in run().items():
        print(k, v)
