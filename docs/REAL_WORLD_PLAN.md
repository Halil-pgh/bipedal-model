# Plan: a robot that walks in a real room

Status on 2026-12-11, variant A (Keel Rocker). Every number comes from a script named next
to it; rerun the script to check it.

## The short answer

The original robot would not walk in a real room. In the simulator's test world (random floor,
servo play, IMU noise, build tolerances), it falls in all 100 test worlds, at a median of
1.9 s (`sim.robustness`, `out/A/sim/robustness_today-default.json`). In a perfect world it
walks. The difference is the real-world effects.

The fixes, in order of importance:

1. **A flatter sole, front to back (r_s 250 mm → 416.3 mm).** The original robot balanced on
   its sole like a pencil on its tip, because the sole's curve was tighter than the height of
   the centre of mass (CoM, 370 mm). Any lean, slope or CoM error made it fall forward or
   back. A sole curve larger than the CoM height (now 345 mm) makes it a rocking chair: it
   stays where it is put. It must stay below the leg length (450 mm), or the hips can no
   longer pump the side-to-side rocking.
2. **A gentle pitch controller.** Real servos have about 0.5° of gear play and take a new
   command only every 20 ms. The stiff pitch loop shakes in that play at about 20 Hz until
   the robot falls. With the flatter sole the robot needs much less pitch control, so the
   loop is now about 20 times softer for small errors (it still acts firmly on large ones).
3. **A grippy sole (tread).** A soft, compressible layer under a high-friction skin. It
   resists the foot twisting about 3.6 times better than the sole the gains were tuned on,
   and about 17 times better than bare plastic (7.26 mm of twist grip against 2 mm and
   0.43 mm, `out/A/sim/contact.json` of the final CAD). Then the robot can take longer steps
   without spinning on its standing foot.
4. **Steel ballast in the soles (50 g per foot).** A rocking chair whose CoM sits only a
   little below the sole's centre of curvature tips far for a small error: with 12 mm of
   margin, a 4 mm CoM error or a 0.3° floor slope tilts it 9–12°, the sole's whole rolling
   range. Ballast at the bottom of the feet lowers the CoM (365 → 345 mm). With the sole
   radius the co-design then chose (416.3 mm), the margin grows from 12 to 71 mm. More ballast
   would help a little more, but 50 g is what the servo rule (safety factor ≥ 2) allows. The plan first aimed for *lighter* feet; the tread
   made them heavier, and the ballast turned out to be the better direction.
5. **Controller changes for a real room.** A speed anchor against slopes, a heading hold
   from the gyro, and gains tuned in many random worlds instead of one perfect one.

**Result.** In the same 100 test worlds, the redesigned robot survives 75 % of the runs (the
original: 0 %) and walks at a median 0.12 m/s. That is not yet the 90 % pass mark.
[Results](#results) lists what still fails and what to do next. The CAD in `out/A` is the
redesigned robot.

## What "a real room" means: the test world

`sim.world` draws a new world for every run. The ranges are ASSUMPTIONS until the team
measures them (`docs/MEASUREMENT_CHECKLIST.md`).

| Part | What changes in every run | Why |
|---|---|---|
| Floor | friction μ and twist grip (from the sole's estimate), contact softness, slope up to ±0.5°, bumps up to ±1 mm | tile, laminate, sealed concrete, a door sill |
| Servo | gains, deadband 0.1–0.4°, gear play 0.2–0.8°, 50 Hz command updates, rotor inertia, gear stiffness, torque and speed down to −15 % (battery sag) | a hobby servo is not an ideal joint |
| IMU | gyro and accelerometer noise and bias, mounting error up to 0.3°; angles from a complementary filter, as the ESP32 computes them | the controller never sees the true angles |
| Robot | masses ±5 %, torso CoM ±5 mm, sole height ±0.5 mm, foot-switch force ±30 % | printing and assembly tolerances |
| Start | hand release at 4–7° tilt (either side), pitch ±1° | the real start procedure |

**Stretch test** (`--stretch`, not part of the pass mark): the same worlds plus ramps up
to ±1.5° and one or two pushes of 1–3 N.

**Pass mark** (`sim.robustness`, 100 worlds, 30 s each, seeds 0–99; the tuner trains on
other seeds, 1000 and up):
- at least 90 % of runs do not fall;
- median speed at least 0.10 m/s;
- heading stays within ±30° in at least 90 % of the runs that do not fall;
- swing clearance at least 3 mm in 95 % of steps;
- RMS motor torque at most 0.3 of stall in 90 % of runs (heating; ASSUMPTION).

Peak torque is reported but does not count. A position servo hits stall torque for a moment
whenever its position error is more than about 3°. That is how it works, not an overload.

## What we found

Studies 1–5 ran on the original CAD (r_s 250 mm, no tread), before the v2 rebuild. Their JSON
files record those runs. Rerunning `sim.study` now uses the v2 robot in `out/A`. The original
CAD is the `out/A` of commit 241602f.

### 1. Which effect knocks the original robot over?

`sim.study factors` (`out/A/sim/study_factors.json`) changes one thing at a time from the
perfect world. Each run uses the default gains and a hand start and lasts 20 s:

| Change | Result |
|---|---|
| none | walks 20 s |
| torso mass ±5 %, leg mass +5 %, torso CoM 3–5 mm sideways or up | walks |
| bumps 1 mm, μ 0.4, twist grip 1–3 mm, soft contact, switch force ±30 % | walks |
| left sole 0.5 mm higher | falls at 18.2 s |
| **torso CoM 5 mm forward or back** | **falls at 3.0–3.1 s** |
| **slope ±1.5°** | **falls at 2.1–2.2 s** |
| **servo play and lag** | **falls at 2.4 s** |

There are two root causes:
- **Fore-aft balance.** The robot rests on a 250 mm curve with its CoM 370 mm high. That is
  an inverted pendulum, so a small fore-aft error is enough to tip it.
- **The stiff pitch loop with servo play.** Together they make an oscillation that grows.

### 2. A flatter sole fixes the fore-aft balance

`sim.study r_s` (`out/A/sim/study_r_s.json`), default gains:

| Sole radius r_s | CoM 5 mm forward | CoM 5 mm back | servo play |
|---|---|---|---|
| 250 mm (today) | falls 3.0 s | falls 3.1 s | falls 2.4 s |
| 370 mm (= CoM height) | walks | falls 14.3 s | falls 3.0 s |
| 450 mm (= leg length) | walks | walks | falls 2.1 s |

Servo play still knocks it over, so the pitch loop has to change too.

### 3. A gentle pitch loop survives servo play, but only with the flatter sole

`sim.study pitch-loop` (`out/A/sim/study_pitch-loop.json`), nominal servo (0.5° play,
50 Hz), no rate term (d_psi 0):

| | k_psi 8.95 (today) | k_psi 3 | k_psi 1 |
|---|---|---|---|
| r_s 250 mm | falls 3.8 s | falls 5.0 s | falls 6.0 s |
| r_s 450 mm | falls 4.1 s | falls 14.1 s | falls 15.2 s |

With today's rate term (d_psi 0.28), five of the six cases fall within 2–4 s. The rate term
causes most of the shaking: its gyro feedback reaches the leg 20 ms late, so at about
20 Hz it pushes the wrong way.

### 4. The catch: a flat sole cannot pump the rocking

The robot keeps its side-to-side rocking going by tilting its hips unevenly. That makes one
leg effectively shorter, by (L − r_s)(1 − cos α), and the robot drops onto it. When the
sole radius r_s equals the leg length L, that effect is gone. `sim.study pump`
(`out/A/sim/study_pump.json`) runs the v2 feet on the frontal rig, pumping from rest for 12 s.
It reaches this rocking amplitude:

| r_s | 250 | 350 | 400 | 420 | 450 mm |
|---|---|---|---|---|---|
| rocking reached | 8.96° | 3.98° | 1.50° | 0.68° | 0.00° |

So r_s has a sweet spot. It should be above the CoM height, so the robot is stable fore-aft,
and below the leg length, so the hips can still pump. `sim.tune --codesign` searches r_s from
350 to 450 mm together with the gains. On the original CAD with feet 40 g lighter (an
assumption the CAD did not reach) it chose 377.7 mm (`out/A/sim/tune_real_v2.json`). Finding 7
shows how much margin above the CoM that left, and what it cost.

### 5. Slopes: a rocker rolls downhill

A curved sole on a slope is a wheel, so the robot rolls downhill. With no ankle motor, only
stepping can stop it. `sim.study slope` (`out/A/sim/study_slope.json`, default gains):

| Slope | −1° | −0.5° | −0.25° | +0.25° | +0.5° | +1° |
|---|---|---|---|---|---|---|
| r_s 250 | falls 2.0 s | 5.7 s | 5.8 s | 14.8 s | 10.5 s | 2.3 s |
| r_s 450 | falls 11.7 s | walks | walks | 14.9 s | 10.2 s | 7.6 s |

Uphill, the robot walks backwards. It walks at only about 0.03 m/s, and on a 0.25° slope
gravity alone (g·sin 0.25° ≈ 0.04 m/s²) changes that speed by more than itself in one
second. So:
- the test world uses room-floor slopes of ±0.5°, about five times what a floor-flatness
  spec allows;
- ramps up to 1.5° moved to the stretch test;
- the controller got a **speed anchor** (`k_wff`): each step, the stance hip is given the
  nominal sweep rate instead of copying the last step's rate.

### 6. Which tread? (estimates for the original sole; the final sole gives 7.26 mm)

`sim.contact` (`out/A/sim/contact.json`) uses a thin-layer contact model. Twist grip is the
largest twisting moment the foot can resist before it slips, divided by the load:

| Sole | Contact patch | Twist grip |
|---|---|---|
| bare PETG (today's print) | spot of 1.3 mm radius | 0.39 mm |
| rubber strip, 1 mm | | 2.54 mm |
| solid silicone 3 mm, bonded | 14 × 26 mm | 4.90 mm |
| **TPU lattice 4 mm + 0.5 mm silicone skin (chosen)** | **21 × 37 mm** | **7.09 mm** |
| closed-cell sponge 3 mm + skin | 23 × 41 mm | 7.85 mm |
| closed-cell sponge 5 mm + skin | 26 × 47 mm | 8.92 mm |

Solid silicone loses because it cannot get thinner without bulging out sideways. A thin
bonded layer of it acts about 5 times stiffer than the material (3.3 MPa instead of 0.6),
so the contact patch stays small. A lattice or a sponge just gets thinner under load. The
TPU lattice wins over the sponge because:
- the team can print it on the A1;
- its stiffness is set by the infill.

### 7. Too little margin: the rocking chair tips far, so the feet get ballast

After the v2 rebuild, the CoM was at 365 mm and r_s at 377.7 mm, so the CoM sat only 12.5 mm
below the sole's centre of curvature. A rocking chair settles where its CoM is above the
contact point. With so little margin, it settles far from upright:
- a fore-aft CoM error d tilts the legs by about (torso mass share) · d / (r_s − h), so 4 mm
  of the torso's CoM gives 0.64 · 4 / 12.5 rad ≈ 12°;
- a floor slope a tilts it by about a · r_s / (r_s − h) ≈ 30 a, so 0.3° gives 9°.

12° is the whole rolling range of the sole (asin(82 mm / 377.7 mm) ≈ 12.5°). Then the
robot stands on its heel or toe edge. Replays of 16 falls with the tuned gains of
`out/A/sim/tune_real_cad.json` showed exactly this: in 8, the torso CoM was 3–5 mm behind
centre, the robot walked 0.4–0.8 m *backwards* with the torso leaning at the 20° limit, the
rocking died out and it fell. Leaning cannot fix it, because the torso's CoM is only 11 mm
above the hips, so a 20° lean moves it 4 mm. A speed-loop trim (`k_lean_i`) and a larger
lean limit did not help either (56–64 % survival against 61 %).

The fix is to lower the CoM with ballast at the bottom of the feet. That widens r_s − h and
leaves the pump's lever L − r_s alone. The ballast adds to the swinging leg's inertia,
though, and the task brief requires a servo safety factor of at least 2 on the 40°-in-0.3 s
swing. 150 g per foot gives 1.39. The CAD now carries 50 g per foot: a ~0.6 mm steel sheet
rolled to the sole, or steel shot in epoxy poured into the shoe's rib cells.

| | no ballast | 50 g per foot (built) |
|---|---|---|
| CoM height h | 365.2 mm | 344.6 mm |
| margin r_s − h | 12.5 mm | 33.1 mm |
| tilt from a 4 mm torso CoM error | ≈ 12° | ≈ 4° |
| tilt on a 0.5° slope | ≈ 15° | ≈ 6° |
| frontal arc R (re-derived by the build) | 811 mm | 757 mm |
| servo safety factor (≥ 2) | 2.74 | 2.07 |

(From `out/A/results.json` of each build; the tilt rows use the two formulas above.)

With the ballast in, the co-design run (`sim.tune --codesign`, 24 worlds) moved the sole
radius to 416.3 mm. The final build has h = 344.8 mm, so r_s − h = 71.5 mm: a 4 mm CoM error
now tilts it about 2° and a 0.5° slope about 3°. The pump's lever L − r_s shrinks from 72 to
34 mm, and the tuned gains make up for it. See Results.

## The phases

### Phase 1: the test world and a baseline ✔

- [x] `sim/hardware.py`:
  - a two-mass servo with deadband, gear play, 50 Hz updates, rotor inertia and a
    torque-speed limit;
  - an IMU with noise, bias, a low-pass filter and the complementary filter the ESP32 will
    run.
- [x] `sim/model.py`:
  - floor slope and bumps (a height field);
  - mass and CoM changes;
  - sole height mismatch;
  - a lean mode without visual meshes: about 170 MB per process instead of about 700 MB,
    same physics.
- [x] `sim.world` draws worlds. `sim.robustness` runs them in parallel and checks the pass
      mark. `sim.study` changes one thing at a time.
- [x] Baseline: today's robot, 0 % survive (above).

### Phase 2: a sole that grips

- [x] `sim.contact`: a two-layer tread model, with a compressible or a bonded-solid core.
- [x] Chosen: TPU lattice 4 mm + 0.5 mm silicone skin, twist grip about 7 mm. In `sim.world`
      this is the `tread` sole: μ 0.6–1.0, grip 3.5–8.5 mm, softer contact.
- [x] CAD (`designs/shared/foot.py`, `designs/A_keel/params.py`): the shoe's bottom moves up
      by 4.5 mm over a 55 mm band from the inner edge, where the contact patch runs. A TPU
      tread part (`tread_A_L/R.stl`) fills the gap, so the outside is still the rocker. The shoe
      skin is 1.6 mm instead of 2.4 mm, because the tread takes the wear.
- [ ] A tread coupon for the twist test (checklist).

### Phase 3: a flatter foot with ballast

- [x] Design study in the simulator: `SimParams.rocker_override` and `foot_mass_delta_g`;
      `sim.world.DESIGNS["v2"]`.
- [x] CAD: `R_S` from the co-design runs (377.7 mm, then 416.3 mm with the ballast); rebuilt
      with `build.py`, all variants and the report (all 44 solids of A valid; B and C
      unchanged).
- [x] `sim.validate`: with r_s > h, standing no longer diverges, so check 5 now checks for no
      drift. The static-roll checks moved to 8° and 12°, inside the new sole's rolling range.
- [x] Ballast (finding 7): `Rocker.ballast_g`, `designs/A_keel/params.py` `BALLAST_G = 50`, a
      lumped steel mass in each shoe; rebuilt. `sim.world.DESIGNS` has `no-ballast` and
      `ballast-150` to compare.

### Phase 4: a controller for the real world

- [x] The walk uses the filtered IMU angles in the test world.
- [x] Heading hold `k_head`: the left and right steps get slightly different lengths. The
      robot has no yaw motor, so this is the only way it can steer.
- [x] Speed anchor `k_wff`.
- [x] Nonlinear pitch catch `k_psi2` (adds k_psi2 · e · |e|: nothing near the set point,
      where servo play makes a stiff loop shake, strong for a large pitch error), the roll
      pump's limit `delta_max`, and a speed-loop trim `k_lean_i`, all in the tuner's search.
- [x] The tuner's cost can include the pass mark's speed (`--w-vmin`).
- [x] `sim.tune --worlds K --design v2 --sole tread --codesign` tunes the gains and r_s in
      12 random worlds. It searches the pitch-loop gain on a log scale from 0.3 to 40.
- [ ] If pushes still cause falls: foot placement from an IMU speed estimate.

### Phase 5: check, document, measure

- [x] `sim.robustness` on v2, on the same 100 worlds as the baseline (Results).
- [x] `sim.validate`, `analysis/derivation_A.py` (38 cross-checks) and the tests (52) pass.
      Two of them got weaker, and say so in their code. The static-roll check now tests a
      0.2–0.5° roll, which is the size of the soft contact's own error, so it allows 0.1°.
      Pumping from rest only checks "does not tip", since the short lever cannot pump.
- [x] The derivation (`docs/A_keel_derivation`) is regenerated for the final CAD and its PDF
      recompiled. The static weight-shift start no longer works with this sole, and the text
      now says the walk starts dynamically: from a hand release (the tested start), or with
      the launch step of `--mode walk-from-rest`. That still works on a perfect floor with
      the default gains, but not with the tuned ones.
- [x] `docs/SIM_ISSUES.md` points here; `docs/MEASUREMENT_CHECKLIST.md` section 7 lists the
      measurements.

## What the team has to do with real parts

The simulator cannot settle these. Each one narrows a range in the test world.

1. **Servo step response.** Command a 10° step with the leg on and film it at 240 fps, or
   read the servo's potentiometer. This gives the gain, the play and the rotor inertia. Play
   above 0.8° is outside the tested range.
2. **Servo heating.** Hold a leg at about a third of stall for 5 minutes, then feel or
   measure the case. This checks the 0.3 RMS limit.
3. **Tread twist test.** Load one foot with the robot's weight on the test floor and twist
   it with a spring scale on a lever. Twist grip = torque at slip ÷ load.
4. **Friction.** Tilt a board with the tread on it until the tread slides: μ = tan(angle).
5. **IMU noise.** Leave the robot still for one minute and log the gyro and accelerometer.
6. **Floor slope.** Put a phone inclinometer on the test floor. If it shows more than 0.5°,
   use a flatter room, or rerun with `--stretch`.
7. **Torso CoM, fore-aft.** Balance the assembled torso on a knife edge under the hip axis.
   This matters most of all (finding 7): if it is more than 2–3 mm off the CAD, move the
   battery in the keel to trim it.
8. **Ballast.** Weigh the steel before gluing it in: 50 ± 5 g per foot. Then rerun the
   servo step test (1), since the leg is heavier.

## Results

Every row runs the same 100 worlds (seeds 0–99), which the tuner never saw (it trains on seeds
1000 and up). The numbers come from `out/A/sim/robustness_<label>.json`; the labels are
`today-default`, `v2-tuned`, `v2cad-tuned`, `cad-tuned` and `ballast-tuned`.

| Design and gains | survive (≥ 90 %) | median fall | speed m/s (≥ 0.10) | heading ±30° (≥ 90 %) | clearance ≥ 3 mm (≥ 95 %) | RMS torque ≤ 0.3 (≥ 90 %) |
|---|---|---|---|---|---|---|
| original robot (r_s 250, PETG sole), its gains | 0 % | 1.9 s | 0.000 | 0 % | 43 % | 0 % |
| sim override on the original CAD: r_s 377.7, feet −40 g, tread; tune_real_v2 | 30 % | 12.2 s | 0.087 | 47 % | 40 % | 74 % |
| v2 CAD rebuilt: r_s 377.7, tread, no ballast; tune_real_v2 | 36 % | 11.5 s | 0.060 | 19 % | 39 % | 71 % |
| same CAD, retuned in it: tune_real_cad | 61 % | 6.8 s | 0.108 | 72 % | 22 % | 78 % |
| **final: r_s 416.3, tread, 50 g ballast; tune_real_ballast** | 75 % | 9.2 s | 0.124 | 88 % | 50 % | 80 % |

From one row to the next:
1. **Flatter sole, tread, soft pitch loop**, tuned in 12 worlds, as a simulator override on
   the original CAD with feet 40 g lighter (`tune_real_v2.json`): 0 → 30 %.
2. **The real CAD.** The rebuilt foot came out 11 g *heavier*, not 40 g lighter: 36 %.
3. **Retuned in that CAD** (16 worlds × 25 s), with the new controller terms and the
   speed and heading in the tuner's cost (`tune_real_cad.json`): 61 %. Speed now passes.
4. **50 g ballast per foot**, and the co-design run again in 24 worlds × 20 s. It moved
   the sole radius to 416.3 mm, so r_s − h = 71.5 mm (`tune_real_ballast.json`); the CAD was
   rebuilt with it: **75 %**.

**How precise are these numbers?** With 100 worlds, a survival rate is uncertain by about
±4 points (one binomial standard error at 75 %). A walking robot with contacts is also
chaotic: rebuilding the same CAD changed the model at rounding level and moved the final
result from 77 % to 75 %, because single worlds flipped. Read differences of a few points as
noise. The steps in the table above are bigger than that; the ballast rows below are not all.

Ballast on the final robot, same gains (`robustness_ballast-tuned-*.json`):

| Design and gains | survive (≥ 90 %) | median fall | speed m/s (≥ 0.10) | heading ±30° (≥ 90 %) | clearance ≥ 3 mm (≥ 95 %) | RMS torque ≤ 0.3 (≥ 90 %) |
|---|---|---|---|---|---|---|
| final robot and gains, ballast taken out | 70 % | 9.6 s | 0.122 | 79 % | 45 % | 79 % |
| final robot and gains, 50 g per foot (built) | 75 % | 9.2 s | 0.124 | 88 % | 50 % | 80 % |
| final robot and gains, 150 g per foot (breaks SF ≥ 2) | 78 % | 9.1 s | 0.125 | 81 % | 54 % | 78 % |

With the flatter final sole the robot needs less ballast than at 377.7 mm, where it was
decisive (finding 7). Here 50 g adds 5 points, about one standard error.

Stretch test (`--stretch`: ramps up to ±1.5° and one or two pushes of 1–3 N):

| Design and gains | survive (≥ 90 %) | median fall | speed m/s (≥ 0.10) | heading ±30° (≥ 90 %) | clearance ≥ 3 mm (≥ 95 %) | RMS torque ≤ 0.3 (≥ 90 %) |
|---|---|---|---|---|---|---|
| no ballast, r_s 377.7; tune_real_cad | 17 % | 4.4 s | 0.087 | 65 % | 21 % | 52 % |
| **final** | 36 % | 6.4 s | 0.098 | 94 % | 40 % | 67 % |

### Where the final robot stands against the pass mark

- **Speed: passes** (median 0.124 m/s).
- **Survival: 75 %, the mark is 90 %.**
- **Heading: 88 %, the mark is 90 %.**
- **Torque: passes for the runs that do not fall.** All 75 surviving runs stay under 0.3 of
  stall RMS. The runs over the limit are the ones that fall, since a falling robot drives its
  servos into the stops.
- **Clearance: 50 %, the mark is 95 %.** Every design has failed this one (22–54 %). The
  measure is the lowest point of the swing sole between 15 % and 85 % of each step. A rocking
  gait lifts the foot mainly around mid-step, so the mark may be too strict for this gait.
  The simulator already counts what a scuff does (the floor has bumps), and the mark was set
  before the results, so it stays until the team decides otherwise.

### What still knocks it over

Replays of 16 of the 25 falls (scratch script, same worlds and gains):
- **the rocking grows too large (9):** roll peaks of 10–18° against a 6° target. The pump's
  correction sits at its limit; a larger limit gave 78–79 % on the earlier build, which is
  within the noise;
- **backward pitch falls while the rocking looks normal (3)**;
- **sudden sideways collapse after normal steps (2)**;
- the rocking dies out (1); a forward pitch fall (1).

No single world effect dominates any more (fall rates of 10–40 % in every fifth of slope, CoM
offset, servo play, grip and friction). The ballast removed the one that did.

### Next steps

1. **Build it and measure** (the list above, items 1, 4, 7 and 8). The servo's real play and
   the torso's real CoM decide which of the remaining failures matter.
2. **A roll limiter** that is not bounded by `delta_max`, for the rocking that grows too large:
   for example, a shorter step when a roll peak is over 1.5 times the target.
3. **A restart for dead rocking:** when two roll peaks in a row are under a third of the
   target, pump once with a launch-like hip move.
4. Retune with 2 and 3 in the search, on more worlds (the tuner still does better on its
   training worlds: all 24 survive, against 75 % of the test worlds).

## Run it yourself

The final robot with its tuned gains, started by hand (released at 5.7° of roll) on a perfect
floor, in the 3D viewer:

    .venv/bin/python -m sim.run --mode walk-from-tilt --init-roll 5.7 --gains out/A/sim/tune_real_ballast.json

In one of the 100 test worlds (seeds 0–99; the world's floor, servos, IMU, tolerances and
release are printed at the start; world 0 walks, world 3 falls after about 10 s):

    .venv/bin/python -m sim.run --world 0 --gains out/A/sim/tune_real_ballast.json

`--headless --duration 30` runs without the viewer and prints the result; `--design
no-ballast` takes the ballast out. The whole 100-world test (about a minute):

    .venv/bin/python -m sim.robustness --label mine --design cad --sole tread --gains out/A/sim/tune_real_ballast.json
