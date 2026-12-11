# CENG483 two-servo biped: mechanical design (build123d)

Three parametric design variants of the 70–80 cm, two-hip-servo, knee-less biped from the
proposal. Each comes with CAD-derived mass properties, torque, rocking and clearance analysis,
print-ready STLs, a STEP assembly, a URDF and renders. The results and the recommendation
are in **`DESIGN_REPORT.md`**. Variant A was then redesigned to walk in a real room, with a
flatter sole, a grippy tread and steel ballast in the soles: **`docs/REAL_WORLD_PLAN.md`**.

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
.venv/bin/python -m sim.run                        # viewer, default walk gains (tuned on the original sole), real time
.venv/bin/python -m sim.run --gait design-speed --torsion 0.03  # the derivation's speed (original sole; needs yaw grip, W1)
.venv/bin/python -m sim.run --mode walk-from-rest  # start from standing
.venv/bin/python -m sim.run --mode shift --rig frontal          # resonant weight-shift pump
.venv/bin/python -m sim.run --mode passive --rig frontal --init-roll 5.7   # free rocking
.venv/bin/python -m sim.run --mode stand           # scissor stance (the redesigned sole stands; r_s 250 tipped)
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

### The redesigned robot in a real room

`docs/REAL_WORLD_PLAN.md` adds what a real room does to the robot: servo play and lag, IMU
noise and bias, floor slope and bumps, mass and CoM tolerances, and a hand release. Each run
draws a new random world (`sim.world`). The redesigned robot uses its own tuned gains, which
were tuned for a hand release (`walk-from-tilt`):

```bash
# the redesigned robot on a perfect floor, released 5.7 deg onto one foot
.venv/bin/python -m sim.run --mode walk-from-tilt --init-roll 5.7 --gains out/A/sim/tune_real_ballast.json
# the same robot in random world 0 (seeds 0-99 are the test worlds; world 0 walks, world 3 falls after ~10 s)
.venv/bin/python -m sim.run --world 0 --gains out/A/sim/tune_real_ballast.json
.venv/bin/python -m sim.run --world 0 --gains out/A/sim/tune_real_ballast.json --design no-ballast   # without the ballast
.venv/bin/python -m sim.run --world 3 --gains out/A/sim/tune_real_ballast.json --headless --duration 30  # print the result
# all 100 test worlds and the pass mark (~1 min) -> out/A/sim/robustness_<label>.json
.venv/bin/python -m sim.robustness --label mine --design cad --sole tread --gains out/A/sim/tune_real_ballast.json
.venv/bin/python -m sim.robustness --label mine-stretch --design cad --sole tread --gains out/A/sim/tune_real_ballast.json --stretch  # + ramps and pushes
.venv/bin/python -m sim.world --seed 3 --sole tread   # print what is in world 3
```

`--world` prints the world's friction, twist grip, slope, bumps, CoM shift and release tilt
when it starts; the viewer keys work as above. Leave out `--gains` and the robot runs with the
default gains, which were tuned for the original sole: they fall in all 100 test worlds.
Tuning in random worlds (memory-safe, about an hour):

```bash
.venv/bin/python -m sim.tune --worlds 24 --world-T 20 --gens 18 --pop 32 --design cad --sole tread \
    --start out/A/sim/tune_real_ballast.json --w-vmin 3 --w-yaw 3 --out tune_mine.json
```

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
rocking period, gap-crossing loss, static weight-shift roll, and standing pitch (the divergence
rate when r_s < CoM height, no drift when r_s > CoM height, as with the redesigned sole).

Status (2026-12-11): variant A in `out/A` is the redesigned robot. It has a sagittal sole
radius of 416.3 mm (was 250), a 4.5 mm TPU tread and 50 g of steel ballast per shoe. In the
100 random test worlds it survives 75 % of the 30 s runs (the original design: 0 %) and walks
at 0.12 m/s; the pass mark is 90 %. Its CoM is below the sole's centre of curvature, so it
stands with locked hips like a rocking chair. Its hips can no longer pump the side-to-side
rocking up from rest, so the tested start is a hand release. On a perfect floor the launch
step (`--mode walk-from-rest`) still starts it with the default gains, but not with the tuned
ones. What still fails and what to do next: `docs/REAL_WORLD_PLAN.md`.

The ideal-simulation issues (perfect servos and sensors, a flat floor) were found on the
original design, and each one, with its fix, is in `docs/SIM_ISSUES.md` (numbers from
`.venv/bin/python -m sim.diagnose`).

## Outputs

```
out/<v>/stl/        one STL per unique printed part, already in print orientation
out/<v>/step/       full assembly STEP (neutral pose)
out/<v>/urdf/       URDF + per-link meshes (CAD-derived mass, CoM, inertia)
out/<v>/renders/    PNG renders
out/<v>/results.json  every number the report uses
out/A/sim/          simulation results: validation, tune runs (tune_*.json), robustness_*.json, study_*.json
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
`tests/test_real_world.py` checks the random worlds (same seed gives the same world, the ranges hold),
the servo and IMU models, the tread model and the tuner's helpers.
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
| `sim/diagnose.py`, `sim/contact.py`, `sim/tune.py` | issue evidence, twist-friction and tread estimates, gain search (also in random worlds) |
| `sim/world.py` | random real-room worlds (`sample`), the soles and the designs to compare |
| `sim/robustness.py` | runs 100 worlds and checks the pass mark |
| `sim/study.py` | one-effect-at-a-time studies (factors, sole radius, pitch loop, pump, slope) |
