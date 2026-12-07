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
.venv/bin/pip install build123d numpy scipy sympy matplotlib vtk pytest mujoco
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

## Simulation (MuJoCo, real time)

```bash
.venv/bin/pip install mujoco                       # 4.1, once
.venv/bin/python -m sim.run                        # viewer, tuned walk, real time
.venv/bin/python -m sim.run --gait design-speed --torsion 0.03  # the derivation's speed (needs yaw grip, W1)
.venv/bin/python -m sim.run --mode walk-from-rest  # start from standing
.venv/bin/python -m sim.run --mode shift --rig frontal          # resonant weight-shift pump
.venv/bin/python -m sim.run --mode passive --rig frontal --init-roll 5.7   # free rocking
.venv/bin/python -m sim.run --mode stand           # scissor stance (watch it tip: see below)
.venv/bin/python -m sim.run --mode walk --headless --duration 10 --log out/A/sim/walk.csv
.venv/bin/python -m sim.run --mu 0.3 --slope 3 --torsion 0.0004 # other floor / sole
.venv/bin/python -m sim.validate                   # sim vs derivation -> out/A/sim/validation.json
.venv/bin/python -m sim.diagnose                   # evidence for docs/SIM_ISSUES.md -> out/A/sim/diagnosis.json
.venv/bin/python -m sim.contact                    # yaw (twist) friction estimates -> out/A/sim/contact.json
.venv/bin/python -m sim.tune --out tune.json       # gait gain search (28 cores: ~10-30 min) -> out/A/sim/
```

Viewer keys: SPACE pause, DELETE reset, arrows push the torso (6 N for 0.1 s; headless: `--push T FX FY`),
`8` `9` slow down / speed up. These avoid MuJoCo's own viewer shortcuts.
MuJoCo's own mouse perturbation also works (double-click a body, then Ctrl + right-drag).
Run `.venv/bin/python -m sim.run -h` for every option.

What the model contains (`sim/model.py` writes `out/<v>/mjcf/biped_<v>.xml`):

- **Bodies**: masses, CoMs, inertias and joints read from the URDF (CAD-derived). Visual meshes come from `out/<v>/urdf/meshes`.
- **Feet**: the collider is the convex hull of the *analytic* rocker surface (`designs/shared/foot.Rocker.z_bottom` with R, y_in, y_out, r_s from `results.json`), the same formula the CAD uses.
- **Servo** (`sim/hardware.py`): a position loop clipped by the DS3235 torque-speed line, with stall torque and speed from the datasheet values in the URDF. The loop gains are ASSUMPTIONS until checklist item 4.7.
- **Sensors**: MPU6050 at its pocket on the hip block, plus the hinged-shoe switch as a moment balance about the hinge. The opening moment and hinge position come from `results.json["switch"]`.
- **Controller** (`sim/controller.py`): it sees only what the ESP32 sees (IMU and switches) and outputs hip angles at `--ctrl-hz`. Its logic ports to the firmware unchanged.
- **Floor friction** (`--mu`) is an ASSUMPTION until the inclined-plane test (checklist 6).
- **Twist (yaw) friction** of the sole contact (`--torsion`, metres: torque capacity = torsion x
  normal force) is an ASSUMPTION too. `sim.contact` estimates it from contact mechanics:
  bare PETG about 0.0004 m, a 1 mm rubber strip at most 0.0025 m; the default is 0.002 m.
  It decides how fast the robot can walk (SIM_ISSUES W1).
- **Collisions**: soles and leg tubes (capsules) collide with the floor and with the other
  leg; the torso hull collides with the floor.
- **Gaits** (`--gait`): the walk gains are tuned by `sim.tune` and named in
  `sim.controller.PRESETS`; each preset cites the `out/A/sim/tune_*.json` run it came from.
- **Test rigs** (`--rig frontal|sagittal`): they hold the torso in one plane, like the planar models of the derivation. Use them to separate lateral and sagittal effects.

`sim.validate` (also run by `tests/test_sim.py`) compares the sim with the derivation's closed forms: mass,
rocking period, gap-crossing loss, static weight-shift roll, and the standing pitch divergence rate.

Status: the tuned walk sustains itself (20 s, no falls, no scuffs) on every sole grip from bare PETG
up, and starts from a hand release (`--mode walk-from-tilt`). With locked hips the robot cannot
stand still (r_s < h, so every pose tips in pitch).

It walks at about 16 % of the derivation's speed. The derivation's 12° stride needs more yaw (twist)
grip than a rocker sole has, so the default gains take 6.9° steps. With grip, the `design-speed`
gains reach 68 %.

Open: fore-aft push recovery, a self-start, and the measurements M1/M2.
Every issue, with its fix and the current numbers, is in `docs/SIM_ISSUES.md`
(numbers from `.venv/bin/python -m sim.diagnose`).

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
`tests/test_sim.py` checks the simulation against the derivation (`sim.validate`), runs every
controller mode, and holds regression tests for `docs/SIM_ISSUES.md`: the tuned walk sustains
itself, the hand start works, and the defaults match their `tune_default.json` run.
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
| `sim/model.py` | MJCF from the URDF + analytic rocker soles (`SimParams`: floor, contact, rigs) |
| `sim/hardware.py` | servo model, IMU and foot switches as the ESP32 sees them |
| `sim/controller.py` | gait controllers (`GaitParams`, `PRESETS`), firmware-portable |
| `sim/run.py` | real-time viewer and headless runner |
| `sim/validate.py` | sim against the derivation's closed forms |
| `sim/diagnose.py`, `sim/contact.py`, `sim/tune.py` | issue evidence, twist-friction estimates, gain search |
