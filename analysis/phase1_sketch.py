"""Schematic front/side views of the three Phase-1 concepts (lumped model).

Run: .venv/bin/python -m analysis.phase1_sketch  ->  out/phase1/concepts_schematic.png
Boxes are the lumped primitives (not CAD). The dashed circle is the frontal
rocker (radius R from phase1_results.json); the red dot is the whole-robot CoM.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle, Circle, Arc  # noqa: E402
import numpy as np  # noqa: E402

from analysis.concepts import CONCEPTS  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "out" / "phase1"

COLORS = {"PRINTED:PETG": "#7aa6c2", "PRINTED:PLA": "#b9cfdd", "DATASHEET": "#444444",
          "UNVERIFIED": "#d9a441", "TO_BUY": "#c96f5b", "STANDARD": "#888888",
          "ASSUMED": "#cccccc"}


def colour(src):
    for k, v in COLORS.items():
        if src.startswith(k):
            return v
    return "#999999"


def extent(c):
    """Recover the primitive's box extents from its unit inertia (dims ~ sqrt(12 I/m))."""
    I = np.diag(c.I_gmm2) / max(c.mass_g, 1e-9)
    # for a solid box: Ixx = (dy^2+dz^2)/12 ...
    s = 12 * I
    dx2 = max((s[1] + s[2] - s[0]) / 2, 1)
    dy2 = max((s[0] + s[2] - s[1]) / 2, 1)
    dz2 = max((s[0] + s[1] - s[2]) / 2, 1)
    return np.sqrt(dx2), np.sqrt(dy2), np.sqrt(dz2)


def main():
    res = json.loads((OUT / "phase1_results.json").read_text())
    fig, axes = plt.subplots(2, 3, figsize=(15, 11))
    for col, (key, make) in enumerate(CONCEPTS.items()):
        k = make()
        r = res[key]
        for row, (view, ax) in enumerate((("front", axes[0, col]), ("side", axes[1, col]))):
            for c in sorted(k.robot.components, key=lambda c: c.mass_g, reverse=True):
                dx, dy, dz = extent(c)
                x, y, z = c.pos
                u, w = (y, dy) if view == "front" else (x, dx)
                ax.add_patch(Rectangle((u - w / 2, z - dz / 2), w, dz, fc=colour(c.source),
                                       ec="k", lw=0.4, alpha=0.85))
            com = np.array(r["com_xyz_m"]) * 1e3
            ax.plot(com[1] if view == "front" else com[0], com[2], "o", color="red", ms=8, zorder=5)
            ax.axhline(0, color="k", lw=1)
            if view == "front":
                R = r["rocker"]["R_m"] * 1e3
                ax.add_patch(Arc((0, R), 2 * R, 2 * R, theta1=250, theta2=290, ls="--", color="g"))
                ax.plot([0, 0], [0, R], ":", color="g", lw=0.8)
                ax.set_title(f"{key}: {r['name']} - front (y-z)\nR={R:.0f} mm, CoM h={r['com_height_m']*1e3:.0f} mm",
                             fontsize=10)
                ax.set_xlim(-200, 200)
            else:
                ax.set_title(f"{key}: side (x-z), legs vertical", fontsize=10)
                ax.set_xlim(-200, 200)
            ax.set_ylim(-20, 800)
            ax.set_aspect("equal")
            ax.grid(alpha=0.2)
    handles = [Rectangle((0, 0), 1, 1, fc=v) for v in COLORS.values()]
    fig.legend(handles, list(COLORS), loc="lower center", ncol=7, fontsize=9)
    fig.suptitle("Phase-1 lumped concepts (schematic, not CAD). Red dot = CoM; green dashed = frontal rocker circle",
                 fontsize=12)
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    fig.savefig(OUT / "concepts_schematic.png", dpi=110)
    print("wrote", OUT / "concepts_schematic.png")


if __name__ == "__main__":
    main()
