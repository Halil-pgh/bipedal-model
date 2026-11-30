# Phase 1: first-pass analysis and three concepts

Status: approved 2026-11-29. **Superseded by `DESIGN_REPORT.md`**: Phase 2 uses CAD-derived
numbers. Concept C no longer folds its feet; it uses lateral rocking. B's soles are fully PTFE-faced.

All numbers below are produced by `analysis/phase1_run.py`. Raw output:
`out/phase1/phase1_results.json`. The tables between the markers are regenerated
on every run. Schematic: `out/phase1/concepts_schematic.png` (from
`analysis/phase1_sketch.py`). Model sanity checks: `tests/test_analysis.py` (5 pass).
They cover energy conservation, the static limit and the small-angle rocking limit.

These are **lumped-primitive** estimates. Printed parts are boxes and cylinders
put through the shell+infill mass model. Phase 2 recomputes everything from
the CAD solids.

## 1. Missing inputs

* **No caliper data yet.** See `docs/MEASUREMENT_CHECKLIST.md`. The C-168 has no
  datasheet. The only source is a retailer listing (robotistan.com): body
  19.8 × 10.6 × 6.4 mm, lever 14.5 mm, holes Ø2.4. That makes it a
  subminiature switch, smaller than a standard V-type. Pretravel, overtravel and
  force are unknown.
* **Servo variant.** The DS3235 datasheet (DS SERVO PDF, mirrored at
  hajim.rochester.edu) gives 29 / 32 / 35 kg·cm stall at 5 / 6 / 7.4 V and the
  case drawing. Resellers also list an SG "Red" version rated 4.8–6.8 V with
  different numbers. We need to see the label of the unit you buy.
* **Unbought parts** (battery, UBEC, buck, e-stop, tube) are envelopes tagged
  `UNVERIFIED`.
* **Test-floor friction** is unknown. It matters most for concept B.

## 2. Small decisions I made (change any of them if you disagree)

| Decision | Reason |
|---|---|
| Servo rail = **6.0 V** from the UBEC | A 2S pack runs 8.4 → ~6.6 V, so a buck cannot hold 7.4 V over the discharge. 6.0 V is the highest datasheet point that stays regulated, and it is inside both variants' ranges. Stall = 3.14 N·m. |
| Full lateral rocking period = **2 × step period** | One rock to each side per stride; peak roll at mid-swing. |
| Intended step period = **leg's natural pendulum half-period** | Lowest-effort swing; R is then chosen to match it. |
| Clearance target **10 mm** (8 mm + 2 mm margin) | Margin for the 4° mid-step timing error, which sinks the swing foot 0.2–0.5 mm. |
| Rocker = **one circle for both feet** (Tedrake-style) | Gives the brief's linear formula ω² = mg(R−h)/(I+mh²). The exact model with the gap between the feet is also computed. |
| Extra source tag `STANDARD:<ISO no.>` | For ISO bearing and fastener dimensions. Not a guess, but not a part datasheet either. |
| Leg length L = 450 mm (hip axis to ground) for all three | Matches your "~45 cm"; total height 750 mm. |

## 3. Results

<!-- BEGIN PHASE1_TABLES -->
| Quantity | A: Keel Rocker | B: Tower Glider | C: Shell Folder |
|---|---|---|---|
| Total mass (kg) | 1.29 | 1.53 | 1.55 |
| CoM height h (mm) | 344 | 432 | 393 |
| Torso mass (kg) / CoM above hip (mm) | 0.84 / -20 | 0.99 / +127 | 0.94 / +73 |
| One leg mass (kg) / CoM below hip (mm) | 0.226 / 264 | 0.268 / 286 | 0.305 / 259 |
| Frontal inertia I_xx about CoM (kg m^2) | 0.0507 | 0.0930 | 0.0691 |
| Leg natural swing half-period (s) | 0.630 | 0.628 | 0.613 |
| Rocker radius R (mm) / R - h (mm) | 708 / 364 | 1063 / 631 | 925 / 532 |
| Foot lateral span y_in..y_out (mm) | 42..112 | 25..99 | 27..97 |
| Roll amplitude needed (deg) | 6.2 | 2.0 | 2.4 |
| Lateral period small-angle / exact (s) | 1.32 / 1.29 | 1.26 / 1.20 | 1.23 / 1.17 |
| Step period = T_lat/2 (s) | 0.65 | 0.60 | 0.58 |
| Step length (mm) / speed (m/s) | 187 / 0.29 | 125 / 0.21 | 187 / 0.32 |
| Swing clearance: rocking (mm) | 10.0 | 1.8 | 2.4 |
| Swing clearance: with folded sole (mm) | - | - | 10.0 |
| Sagittal timing penetration, 4 deg (mm) | 0.5 | 0.2 | 0.5 |
| Net mid-swing clearance (mm) | 9.5 | 1.6 | 9.5 |
| Pumping: static roll from hip asymmetry (deg) | 3.0 | 0.8 | 3.9 |
| Peak hip torque, all cases (N m) | 0.88 | 1.13 | 1.09 |
| Stall @ 6.0 V (N m) / safety factor | 3.14 / 3.56 | 3.14 / 2.79 | 3.14 / 2.88 |
| SF if MG996R class (~10 kg cm) / 20 kg cm class | 1.11 / 2.22 | 0.87 / 1.74 | 0.90 / 1.80 |
| Servo speed use, worst case (req/avail) | 0.54 | 0.57 | 0.56 |
| Gap impact restitution (per crossing) | 0.978 | 0.995 | 0.993 |
| Foot length x width (mm) | 170 x 70 | 195 x 74 | 170 x 70 |
| Printed mass (g) / print time est. (h) | 677 / 38 | 999 / 55 | 989 / 55 |

Torque cases (N m, swing / stance servo):

| Case | A | B | C |
|---|---|---|---|
| nominal step | 0.18 / 0.16 | 0.13 / 0.18 | 0.26 / 0.35 |
| nominal step, torso lean 10 deg | 0.18 / 0.19 | 0.17 / 0.49 | 0.27 / 0.49 |
| recovery step 40 deg in 0.30 s | 0.84 / 0.86 | 1.06 / 0.94 | 0.99 / 0.88 |
| suspended swing 40 deg in 0.30 s (Test 1) | 0.88 / 0.00 | 1.13 / 0.00 | 1.09 / 0.00 |
| static hold: lean 15 deg + swing leg at 20 deg | 0.00 / 0.24 | 0.00 / 0.58 | 0.00 / 0.44 |

B shuffle: swing-foot drag torque 0.152 N m; max stance |Fx/Fz| 0.033 vs mu_rubber 0.6 (margin x18.2).
<!-- END PHASE1_TABLES -->

**Servo verdict.** The DS3235 class is **confirmed**. The worst case for every
concept is your Test-1 reference swing (40° in 0.30 s, leg suspended). It gives
0.88–1.13 N·m, close to your 1.2 N·m estimate. That is a safety factor of
2.79–3.56 against stall at 6.0 V, with ≤ 57 % of the loaded speed used. An
MG996R-class servo would give a safety factor of about 1 (rejected). A 20 kg·cm
class would fail the ×2 rule for B and C. Normal walking needs only 0.13–0.49 N·m.

## 4. The three concepts

All three share the hip module. The two servos sit back to back in a PETG hip
block. Each leg is driven through a metal 25T horn on one side and an M8 shaft
in a 608ZZ bearing on the other. The bearing sits in an outboard PETG yoke that
is part of the torso. The yoke also shields the horn and leg hub in sideways
falls, and the servos sit inside the block, so they never take a direct hit.
Foot contact uses a sole plate hinged along the foot's outer edge. The roller
switch sits near the inner edge, next to a hard stop. The rocker contact moves
from the inner edge to the foot centre, so every load point has at least
~30 mm of lever arm about the hinge and always closes the switch. The switch
never carries the robot's weight.

### A — "Keel Rocker" (tube legs · battery low in a keel · lateral rocking)

* **Intent:** the classic rocker walker, made as stable as possible. The battery
  hangs in a narrow keel between the legs, below the hips. That puts the torso
  CoM 20 mm *below* the hip axis and the robot CoM at 344 mm. The legs are
  16 × 1 mm aluminium tube with PETG hub and foot nodes. A light mast carries
  a head with the ESP32 (antenna on top, far from the battery), the LED and the
  e-stop on the back.
* **Numbers:** R = 708 mm (R − h = 364 mm). The feet sit 14 mm outboard of the
  legs. A 6.2° roll gives 10.0 mm of lift (9.5 mm net). Lateral period 1.29 s,
  so a 0.65 s step against a natural leg swing of 0.630 s. Mass 1.29 kg, the
  lowest of the three. Safety factor 3.56, the highest. 677 g printed, the least.
* **Trade-off:** clearance comes **only** from rocking. Changing the hip angles
  in double support rolls the robot only 3.0° quasi-statically, and it needs
  6.2°. So the rocking has to build up by resonance over a few strides before
  the first full step. Little energy is lost when the contact crosses between
  the feet (restitution 0.978 per crossing), so this is feasible. It is still
  the main timing risk. The step period is fixed by R; changing it means
  reprinting the soles.
* **Serves best:** standing stability, servo margin, cost and robustness. Tube
  legs are cut with a hacksaw and the nodes are small reprints.

### B — "Tower Glider" (printed truss legs · battery high · shuffling)

* **Intent:** don't lift the foot; let it slide. The battery sits on top of a
  torso tower (CoM 432 mm). The large torso inertia damps the pitch reaction
  from the swinging leg, and the high CoM slows the forward fall. Feet are flat
  rockers (R = 1063 mm, sagittal radius 380 mm) with **dual-zone soles**: a PTFE
  skid on the inner strip and rubber under the outer stance zone. The rocker
  moves the contact inward when a foot is lightly loaded (sliding on PTFE) and
  outward when it carries the robot (gripping on rubber). Legs are fully
  printed PLA trusses in two segments with a PETG splice; nothing to buy for
  the legs.
* **Numbers:** a 2.0° roll unloads the swing foot; the lift is only 1.6 mm net,
  so it shuffles. Assuming 15 % of the weight stays on the sliding foot, drag
  costs 0.152 N·m. The stance zone has a ×18 slip margin. Step 125 mm at
  0.60 s (0.21 m/s, the slowest). Safety factor 2.79. Holding a 15° lean takes
  0.58 N·m, the most of the three. 999 g printed.
* **Trade-off:** it doesn't depend on rocking timing; scuffing is the normal
  mode. But it depends on floor friction, and it can't step over anything. Hip
  asymmetry gives only 0.8° of quasi-static roll, because the large sagittal
  radius leaves little effective leg-length change. So unloading the swing
  foot relies on the 15 % residual-load assumption. Highest CoM, so the hardest
  falls.
* **Serves best:** repeatability on one known floor; no extra purchased stock
  for the legs.

### C — "Shell Folder" (printed shell legs · battery just above hips · folding sole)

* **Intent:** get clearance from a folding sole, so the robot only needs to rock
  enough to *unload* the foot (2.4°). Hip asymmetry alone gives 3.9°, so C can
  step **quasi-statically**, with no resonance needed. Legs are PETG clamshells
  (monocoque) that enclose a Bowden cable and the switch wires.
* **Folding mechanism (needs your OK, see Q2):** a sole that "folds when
  unloaded" with only a spring cannot work. The ground pushes the sole the same
  way the spring folds it, so it would also fold under load. Something has to
  re-extend it just before touchdown, which needs a timing signal. I propose
  using the hip motion itself. A drum on the idler side is dragged by an O-ring
  friction clutch against the torso yoke. When the leg rotates **forward** (swing),
  the drum pulls the Bowden cable and the sole folds 10° about its outer edge,
  lifting the inner edge. When the leg rotates **backward** (stance, or a 3–5°
  swing-leg retraction just before touchdown; Wisse et al. 2005, already in your
  references), it releases and a spring extends the sole. No actuator is added.
* **Numbers:** clearance 10.0 mm folded (9.5 mm net). R = 925 mm. Step 0.58 s.
  Safety factor 2.88. 1.55 kg; legs 0.305 kg each, the heaviest. 989 g printed.
* **Trade-off:** the most parts and the most mechanical risk (clutch friction
  setting, cable stretch, hinge wear), but the least dependent on rocking timing.
* **Serves best:** walking distance and step-to-step robustness, if the
  mechanism proves reliable.

## 5. Findings about the proposal itself (constraints kept, flagged only)

1. **Nothing actuates the rocking on level ground.** With two parallel sagittal
   hip axes, no actuator works in the frontal plane. As far as I can tell from
   Tedrake et al. (2004), Toddler's level-ground rocking was pumped by its
   actuated ankles. Here the roll can only be driven indirectly. In double
   support, the hip angles change each leg's effective length,
   (L − r_s)·cos θ. Push-off adds a little. The quasi-static numbers above (A:
   3.0°, B: 0.8°, C: 3.9°) are the honest measure of this. It is the main reason
   C exists. A larger sagittal foot radius smooths walking but *reduces* this
   authority.
2. **A "passive spring-loaded folding foot" needs timing** (see C). The
   proposal lists it as a free alternative; it isn't.
3. **Step period is set by the feet, not by the controller.** Eq. (1) changes
   step *length*, which fits. Changing cadence means changing R.

## 6. Questions before Phase 2

1. Approve the three concepts as defined (or name one to swap)?
2. Concept C: OK to build the hip-clutch + Bowden-cable fold mechanism? The
   cable and spring go on the to-buy list. The alternative is to keep C's shell
   legs and mid battery and use rocking only. At this R, rocking gives 2.4 mm, so
   C would need a smaller R and a larger roll, like A.
3. Confirm the 6.0 V servo rail.
4. Leg stock for A: can you get 16 × 1 mm aluminium round tube (or tell me what
   OD and wall is available locally)?

## 7. Assumptions used (all in code)

Densities PLA 1.24, PETG 1.27, Al 2.70, steel 7.85 g/cm³. Print profiles:
structural PETG 4 walls / 40 % infill, impact PETG 4 walls / 25 %, stiff PLA
4 walls / 30 %, light PLA 3 walls / 15 % (`common/params.py`). Assumed masses:
torso wiring 50 g, torso fasteners 30 g, 8 g fasteners and 6 g switch wire per
leg. The battery, UBEC, buck, e-stop, ESP32, IMU, horn and 608 masses are
`UNVERIFIED` nominal values (`parts/dimensions.py`). μ(PTFE) = 0.15 and
μ(rubber) = 0.6. 15 % residual load on a shuffling foot. 4° mid-step timing
error. Servo speed follows a linear torque–speed line from the no-load speed
(0.12 s/60° at 6 V) to stall. Print time assumes 18 g/h (rough; Phase 2 uses
slicer estimates).
