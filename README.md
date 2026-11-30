# CENG483 two-servo biped: mechanical design (build123d)

Three parametric design variants of the 70–80 cm, two-hip-servo, knee-less biped from the
proposal. Each comes with CAD-derived mass properties, torque, rocking and clearance analysis,
print-ready STLs, a STEP assembly, a URDF and renders. The results and the recommendation
are in **`DESIGN_REPORT.md`**.

| Variant | Legs | Battery | Swing clearance |
|---|---|---|---|
| A – Keel Rocker | 16×1 Al tube + PETG nodes | keel below the hips | lateral rocking |
| B – Tower Glider | printed PLA truss | on top | shuffling on PTFE soles |
| C – Shell Rocker | printed PETG closed shell | just above the hips | lateral rocking |

## Setup

```bash
python3 -m venv .venv
.venv/bin/pip install build123d numpy scipy sympy matplotlib vtk pytest
# optional interactive viewer:
.venv/bin/pip install ocp_vscode
```

Tested with Python 3.14, build123d 0.13.0, VTK 9.7 (headless off-screen rendering).

## Build everything

```bash
.venv/bin/python build.py                  # all variants + coupons + report (~10-15 min)
.venv/bin/python build.py --variants A     # one variant (no report)
.venv/bin/python build.py --quick          # skip interference sweep and renders
.venv/bin/python build.py --variants A --quick --show   # also send to the OCP CAD Viewer
```

`build.py` runs headless. Only `--show` imports `ocp_vscode`. For each variant it:

1. Builds the CAD.
2. Tunes the rocker radius and foot span from the CAD mass properties (`out/<v>/tuned_rocker.json`).
3. Evaluates torque, rocking and the foot switch.
4. Exports STL, STEP and URDF.
5. Runs the checks.
6. Renders the PNGs.

It then builds the coupons and writes `DESIGN_REPORT.md`.

## Viewing

- **OCP CAD Viewer** (VS Code extension "OCP CAD Viewer"): `--show` as above.
- **STEP** (`out/<v>/step/*.step`): FreeCAD, Fusion 360, Onshape. Parts are named and coloured.
- **URDF** (`out/<v>/urdf/biped_<v>.urdf`): PyBullet / Webots / RViz. Meshes are in mm with
  `scale="0.001"`. Positive hip angle = foot forward (joint axis 0 −1 0).
- **Renders**: `out/<v>/renders/` (iso, iso_back, front, side, exploded, stride, rolled_front).

## Outputs

```
out/<v>/stl/        one STL per unique printed part, already in print orientation
out/<v>/step/       full assembly STEP (neutral pose)
out/<v>/urdf/       URDF + per-link meshes (CAD-derived mass, CoM, inertia)
out/<v>/renders/    PNG renders
out/<v>/results.json  every number the report uses
out/coupons/        fit-test coupons + coupons.json (what to check)
out/fold_feasibility.json  numbers behind the "C does not fold" decision
out/phase1/         Phase-1 lumped-model results (superseded by CAD values)
```

## Changing the design

| What | Where |
|---|---|
| Purchased-part dimensions (send measurements here) | `parts/dimensions.py` (source-tagged) |
| Global fit clearance, print profiles, densities, bed size | `common/params.py` |
| Hip-module stack (derived from part dims), hip range | `designs/shared/layout.py` |
| Variant key dimensions | `designs/<A_keel|B_glider|C_shell>/params.py` |

Change a value and rerun `build.py`. Every part, the URDF and the report regenerate.

## Source tags in `parts/dimensions.py`

- `MEASURED`: team caliper measurement.
- `DATASHEET:<url>`: manufacturer datasheet or drawing.
- `STANDARD:<ISO no.>`: ISO bearing and fastener boundary dimensions. This tag was added: these values are not guesses, but they are not part-specific either.
- `UNVERIFIED`: nominal value. It appears in the report, and coupons cover every mating feature that depends on it.

`.venv/bin/python -m parts.dimensions` prints the open UNVERIFIED list.

## Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q -p no:cacheprovider tests
```

The tests check the analysis models against closed-form limits: energy conservation, the
static torque limit, the small-angle rocking period and the clearance geometry.
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` keeps pytest from loading ROS plugins that ROS puts on
`PYTHONPATH`.

## Code layout

| Path | Content |
|---|---|
| `parts/` | purchased-part models (servo, horn, switch, boards, power, bearing, bolts, tube) |
| `common/cad.py` | CAD helpers (holes, inserts, fillets, print orientation, bed check) |
| `designs/shared/` | hip module, rocker foot with switch, electronics head, bumpers |
| `designs/A_keel`, `B_glider`, `C_shell` | variant-specific parts and assembly |
| `designs/coupons.py` | fit-test coupons |
| `analysis/massprops.py` | CAD mass properties (shell + infill model) |
| `analysis/sagittal.py` | 3-link inverse dynamics (hip torques) |
| `analysis/lateral.py` | frontal rocker: exact period, clearance, rocker sizing |
| `analysis/evaluate.py` | per-variant engineering evaluation |
| `analysis/checks.py` | validity, bed fit, interference sweep, CAD clearance |
| `analysis/urdf.py`, `analysis/render.py`, `analysis/report.py` | exporters |
| `analysis/phase1_*.py` | Phase-1 lumped analysis (kept for the record) |
