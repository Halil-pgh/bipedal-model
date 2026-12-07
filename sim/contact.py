"""Torsional (yaw) friction of the rocker sole on the floor: SIM_ISSUES W1.

    .venv/bin/python -m sim.contact        -> prints the table, writes out/A/sim/contact.json

MuJoCo's torsional friction coefficient (SimParams.torsion, metres) is the largest yaw
moment the contact can carry per newton of normal force. For a contact patch with
pressure p over area A and full slip:

    torsion = mu * (integral of p * r dA) / (integral of p dA)

where r is the distance from the patch centre. The rocker sole is a torus segment: its
radii at the contact are r_s (fore-aft) and R (lateral) (designs.shared.foot.Rocker).

Two sole options (docs/DESIGN_REPORT.md suggests the rubber strip if mu is too low):

  * bare PETG on a rigid floor: Hertz elliptical contact, equivalent radius
    sqrt(r_s R), Hertz pressure; torsion = (3 pi / 16) mu a.
  * 1 mm rubber strip: thin-layer (Winkler) model, pressure = E_eff * penetration / t
    over the paraboloid footprint. E_eff = E (unconfined): this underestimates the
    stiffness of a thin bonded layer, so the patch and the torsion are UPPER bounds.

Material values are ASSUMPTIONS (typical datasheet values) until the twist test
(docs/MEASUREMENT_CHECKLIST.md, section 6) measures the torsion directly.
"""
from __future__ import annotations

import json
import math

import numpy as np

from sim.model import ROOT, SimParams

E_PETG, NU_PETG = 2.0e9, 0.40        # Pa, -   ASSUMPTION (PETG datasheets: 1.9-2.1 GPa)
E_RUBBER, T_RUBBER = 3.0e6, 1.0e-3   # Pa, m   ASSUMPTION (~ Shore 60A, 1 mm strip)
MU_PETG = SimParams.mu               # ASSUMPTION, same as the sim floor
MU_RUBBER = 0.6                      # ASSUMPTION, same as analysis/phase1_run.py


def hertz(N: float, Rx: float, Ry: float, E: float, nu: float, mu: float) -> dict:
    """Hertz contact of an elastic body with radii (Rx, Ry) on a rigid plane."""
    Es = E / (1 - nu ** 2)
    Re = math.sqrt(Rx * Ry)
    a = (3 * N * Re / (4 * Es)) ** (1 / 3)
    return dict(model="Hertz", patch_radius_mm=a * 1e3, torsion_m=3 * math.pi / 16 * mu * a)


def thin_layer(N: float, Rx: float, Ry: float, E: float, t: float, mu: float, n=401) -> dict:
    """Winkler layer: p = E (d - x^2/2Rx - y^2/2Ry) / t on the footprint where it is > 0."""
    # N = (E/t) * pi * sqrt(Rx Ry) * d^2  (volume of the paraboloid cap)
    d = math.sqrt(N * t / (E * math.pi * math.sqrt(Rx * Ry)))
    ax, ay = math.sqrt(2 * Rx * d), math.sqrt(2 * Ry * d)
    x = np.linspace(-ax, ax, n)
    y = np.linspace(-ay, ay, n)
    X, Y = np.meshgrid(x, y)
    p = np.clip(E / t * (d - X ** 2 / (2 * Rx) - Y ** 2 / (2 * Ry)), 0.0, None)
    r = np.hypot(X, Y)
    return dict(model="thin layer (upper bound)", patch_mm=[2 * ax * 1e3, 2 * ay * 1e3],
                penetration_mm=d * 1e3, torsion_m=mu * float((p * r).sum() / p.sum()))


def estimates(variant="A") -> dict:
    res = json.loads((ROOT / "out" / variant / "results.json").read_text())
    rk = res["rocker"]
    N = res["mass_total_kg"] * 9.81                     # single support
    Rx, Ry = rk["r_s_mm"] * 1e-3, rk["R_mm"] * 1e-3
    return dict(load_N=N, radii_m=[Rx, Ry],
                petg=hertz(N, Rx, Ry, E_PETG, NU_PETG, MU_PETG),
                rubber=thin_layer(N, Rx, Ry, E_RUBBER, T_RUBBER, MU_RUBBER),
                sim_default_m=SimParams.torsion)


def main():
    out = estimates()
    d = ROOT / "out" / "A" / "sim"
    d.mkdir(parents=True, exist_ok=True)
    (d / "contact.json").write_text(json.dumps(out, indent=1))
    N = out["load_N"]
    print(f"single-support load {N:.2f} N, sole radii fore-aft {out['radii_m'][0] * 1e3:.0f} mm, "
          f"lateral {out['radii_m'][1] * 1e3:.0f} mm")
    for k in ("petg", "rubber"):
        e = out[k]
        print(f"  {k:<7} {e['model']:<26} torsion {e['torsion_m'] * 1e3:.3f} mm "
              f"-> max yaw moment {e['torsion_m'] * N:.4f} N m")
    print(f"  sim default SimParams.torsion = {out['sim_default_m'] * 1e3:.3f} mm "
          f"-> {out['sim_default_m'] * N:.4f} N m")
    print("wrote out/A/sim/contact.json")


if __name__ == "__main__":
    main()
