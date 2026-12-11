# Simulation: issues and status

Status on 2026-12-07, variant A, MuJoCo simulation in `sim/`.

Every number below comes from a script:

| Script | Writes | Used for |
|---|---|---|
| `.venv/bin/python -m sim.diagnose` (about 30 s) | `out/A/sim/diagnosis.json` | all "now" numbers |
| `git show d0fccc2:out/A/sim/diagnosis.json` | (the first diagnosis) | all "before" numbers |
| `.venv/bin/python -m sim.contact` | `out/A/sim/contact.json` | twist-friction estimates (W1, M1) |
| `.venv/bin/python -m sim.tune` | `out/A/sim/tune_*.json` | the gains and their scenario results |
| `.venv/bin/python -m sim.validate` | `out/A/sim/validation.json` | physics against the derivation |

The issue IDs are the same in the script output and in this file.

> **2026-12-11: real-world mode.** Everything below is about the ideal simulation (perfect
> servos and sensors, a flat floor). `docs/REAL_WORLD_PLAN.md` adds servo play and lag, IMU
> noise, floor slope and bumps, and build tolerances (`sim.world`, `sim.robustness`,
> `sim.study`). There, the original robot falls in every test world. That plan holds the
> redesign (flatter sole, tread, sole ballast, gentle pitch loop), which is now the CAD in
> `out/A`, and its results (75 % of the test worlds survived, against a 90 % pass mark).

## Summary

**The robot walks.** With the default settings (`python -m sim.run`) it walks 20 s without
falling: 49 steps, 0.98 m, no floor scuffs. The original controller fell at 2.06 s after
5 steps. It also starts from a hand release (`--mode walk-from-tilt --init-roll 5.7`).

It walks much slower than the derivation. The reason is a **design finding**, not a bug:

- **W1: the rocker sole has too little twist grip for the design stride.** Swinging a leg
  twists the robot about the vertical axis.
  - The derivation-speed gait walks with a twist-friction coefficient of 10 mm and falls
    at 5 mm.
  - A bare PETG sole has about 0.39 mm, and a 1 mm rubber strip at most 2.54 mm.
- The default gains are therefore tuned for short steps: 6.9° instead of 12°.
  - They walk at 0.049 m/s, which is 16.3 % of the derivation's 0.302 m/s.
  - But they walk on every sole tested, bare PETG included.
- With enough grip (30 mm, effectively a yaw-locked floor), the `design-speed` gains walk
  at 0.206 m/s (68.3 %).

Status per issue:

| ID | Issue | Status | Before → now (diagnose) |
|---|---|---|---|
| [W1](#w1-the-stance-foot-spins-about-the-vertical-axis) | Stance foot spins about the vertical axis | **design finding**; gait adapted | fell at 2.06 s → walks 20 s at any grip tested, at a cost in speed |
| [W2](#w2-the-trailing-leg-overshoots-and-the-leading-foot-hits-early) | Trailing leg overshoots, leading foot hits early | **fixed** | roll at touchdown +1.21° → 0.03° (mean) |
| [W3](#w3-floor-scuffs-are-counted-as-landings) | Floor scuffs are counted as landings | **fixed** | 2 false landings in 7 steps → 0 scuffs in 49 steps |
| [W4](#w4-forward-speed-is-never-restored) | Forward speed is never restored | **fixed, but slow** (W1) | 0.387 → −0.295 m/s, fell → 0.049 m/s held for 20 s |
| [W5](#w5-roll-amplitude-is-not-controlled-while-walking) | Roll amplitude is not controlled | **bounded, below Φ**; δ is a weak lever | 1.50 … 9.70° → 1.70 … 4.12° (Φ = 5.70°) |
| [W6](#w6-the-derivations-double-support-phase-does-not-exist) | Double support does not exist | **handled in the controller**; derivation to revise | swing timed on the roll phase |
| [W7](#w7-fore-aft-pushes-are-not-recovered) | Fore-aft pushes are not recovered | **open** (new) | every 2–6 N fore-aft push → fall |
| [B1](#b1---mode-walk-crashes-in-a-test-rig) | `--mode walk` crashes in a test rig | **fixed** | ValueError → runs |
| [B2](#b2-walk-from-rest-falls-before-the-first-step) | `walk-from-rest` falls | **hand start works**; self-start open | fell at 1.27 s → hand start walks 20 s |
| [B3](#b3-after-a-fall-the-controller-keeps-stepping-and-the-legs-go-through-the-floor) | Steps after a fall; legs go through the floor | **fixed** | 12 post-fall steps → 0 |
| [B4](#b4-the-run-summary-reports-post-fall-numbers) | Summary reports post-fall numbers | **fixed** | metrics cut at the fall |
| [B5](#b5-the-foot-switch-flickers-during-stance) | Foot switch flickers in stance | **fixed** | 18.7 % dropouts, 9 flips → 0.01 %, 0 flips |
| [B6](#b6-viewer-keys-are-shared-with-mujocos-own-shortcuts) | Viewer keys clash with MuJoCo | **fixed** | DELETE, 8, 9 |
| [B7](#b7-the-end-of-an-arrow-key-push-cancels-a-mouse-drag) | End of a push cancels a mouse drag | **fixed** | mouse force kept (1.234 N) |
| [M1–M6](#model-assumptions-that-change-the-motion) | Model assumptions | to measure; M1 and M2 matter most | – |

`sim.validate` still passes 6/6 with the new leg colliders included. The checks are mass,
rocking period, gap-crossing loss, static roll at 12° and 20°, and standing pitch
divergence.

## What you see in the viewer now

- `python -m sim.run`: the default walk.
  - The first steps rock to about 5.45°, because it starts on the design cycle.
  - It then settles to short, quick steps (0.33–0.59 s) with about 2° of roll.
  - It creeps forward at about 5 cm/s and keeps its heading within 13.2°.
- `python -m sim.run --gait design-speed --torsion 0.03`: the derivation's gait, at
  0.206 m/s, on a floor that does not let the feet twist.
- `python -m sim.run --gait design-speed`: the same gains on the default sole twist, which
  fall after 6.07 s. That is W1.
- `python -m sim.run --mode walk-from-tilt --init-roll 5.7`: released from a sideways
  tilt; it rocks across and starts walking.

---

## The walking problems

### W1. The stance foot spins about the vertical axis

**Status: design finding.** The default gait copes with it, at a cost in speed.

**What it was.** During single support the robot turned about the vertical axis, more on
every step. The yaw swing was 6.9, 37.0, 69.5 and 64.8° per step, and the robot fell at
**2.06 s**.

**Cause.**
- The legs are offset sideways, so accelerating the swing leg forward produces a yaw
  reaction on the body.
- Only the twist friction of the stance sole's contact patch resists it. Its torque
  capacity is `SimParams.torsion` (a length) times the normal force.
- The robot has no yaw actuator.

**How much grip there is** (`sim.contact`, `contact.json`). The contact load is 15.89 N.

| Sole | Model | Contact patch | Twist friction |
|---|---|---|---|
| bare PETG | Hertz, radii 250 mm × 825 mm | radius 1.31 mm | **0.39 mm** |
| 1 mm rubber strip | thin layer (upper bound) | 11.0 × 20.1 mm | **≤ 2.54 mm** |
| sim default | – | – | 2.0 mm |

The inputs are textbook values and are ASSUMPTIONS until measured: PETG E 2.0 GPa and
ν 0.40; rubber E 3 MPa, 1 mm thick, μ 0.6. See `sim/contact.py`.

**How much the gait needs** (`W1_torsion_sweep`: each gain set run for 20 s at each twist
friction):

| Twist friction (mm) | 30 | 20 | 15 | 10 | 5 | 2.54 (rubber) | 2.0 (default) | 1.0 | 0.39 (PETG) |
|---|---|---|---|---|---|---|---|---|---|
| `default` gains: speed (m/s) | 0.087 | 0.088 | 0.085 | 0.079 | 0.065 | 0.053 | 0.049 | 0.048 | 0.025 |
| `design-speed` gains: speed (m/s) | 0.206 | 0.218 | 0.196 | 0.153 | fell 14.2 s | fell 9.6 s | fell 6.1 s | fell 3.4 s | fell 3.6 s |

- On a yaw-locked floor (30 mm), the default gait's yaw-moment demand is 5.2 mm at the
  median and 26.4 mm at p99 (`walk_locked.yaw_demand_torsion_m`).
- On the default sole it slips and turns instead, and its heading stays within 13.2°.
- On bare PETG the heading drifts to 77.6°, but the gait does not fall.

**Conclusion.**
- The derivation's 12° stride needs a twist friction between 5 and 10 mm. A rubber strip
  gives at most 2.54 mm and bare PETG 0.39 mm. This is the real physics of a single
  rocker contact, not a simulation artefact.
- The defaults therefore take 6.9° steps (`GaitParams.a_walk`). The gain search chose that
  at the default 2.0 mm, and it walks at every grip down to bare PETG.

**Still open (design decisions).**
1. Measure the twist friction: twist a loaded shoe on the test floor, then set
   `--torsion`.
2. Put a rubber strip on the soles: 0.053 m/s against 0.025 m/s for bare PETG. It also
   helps μ.
3. Reduce the yaw demand at its source:
   - legs closer to the centre line;
   - lighter legs;
   - a slower swing.
4. Heading drifts, and the IMU (no magnetometer) cannot hold it. Gyro-z feedback through
   step asymmetry is not implemented.

### W2. The trailing leg overshoots and the leading foot hits early

**Status: fixed.**

**What it was.** At the first touchdown the leading leg was at +12.0° and the trailing leg
at −14.0°, so the trailing leg was 1.58 mm shorter. The leading foot hit at roll +1.21°,
while the robot was still on the old foot. The next roll peak was 1.50° instead of 5.72°.

**Fix** (`sim/controller.py`, class `Walk`):
- **Mirror landing.** The swing leg lands at the mirror of the stance leg's predicted
  touchdown angle, plus δ (W5) and a speed term (W4). Both legs have the same effective
  length at the transfer.
- **Stance hip.** An integrating torso-pitch loop drives it. Its feedforward is the
  previous step's measured stance-leg rate, so the torso holds its set point for any step
  duration.
- **Filtered pitch.** The swing leg uses a low-passed pitch (`T_psi_f`). Without it, the
  pitch loop and the swing leg coupled into a 5 Hz oscillation.

**Now** (steady state, default):
- The trailing leg is 0.02 mm shorter on average (range −0.03 to 0.06 mm).
- The roll at touchdown is 0.03° (range −0.68 to 0.74°).

The transfer happens at the gap.

### W3. Floor scuffs are counted as landings

**Status: fixed.**

**What it was.** The swing foot grazed the floor (clearance −0.02 and −0.03 mm) and closed
its switch for a moment, and the controller swapped legs. Steps 2 and 6 of 7 ended early.

**Fix.** A touchdown now needs one of the following, and only after half the predicted
step:
- the swing switch has been closed for `n_debounce` = 3 ticks while the roll is back
  within `land_roll` = 1° of the gap; or
- the robot has rolled past the gap towards the swing foot by `land_cross` = 0.5°. Only
  that foot can carry this roll, even while its switch bounces on the sole edge.

Any other switch closing counts as a scuff, and the swing goes on.

**Now:** 0 scuffs in 49 steps. The minimum swing clearance per step is 1.74 mm on average
and 1.28 mm at the worst.

**Note.** The clearance is smaller than the design's, because the roll is smaller (W5) and
the steps are shorter. 1.3 mm is a small margin for an uneven floor.

### W4. Forward speed is never restored

**Status: fixed, but the speed level is limited by W1.**

**What it was.** Every touchdown lost forward energy and nothing put it back. The speed at
step start fell 0.387 → 0.26 → 0.084 → −0.295 m/s, and the robot fell backwards.

**Fix.**
- **Forward lean.** The torso set point `psi_des` is 15°. The CoM then sits ahead of the
  hip, which feeds energy into every stance phase.
- **Speed loop on the lean.** After a slow step the lean grows:
  `psi = psi_des + k_lean (w_last − w_ref)`, clipped to `lean_max` = 20°.
- **Foot placement.** `k_v` makes the step shorter when the robot is fast. Pure mirroring
  at a fixed step time is period-2 unstable: the stride alternates long and short until
  the robot falls.

**Now:** the speed is held for 20 s, at 0.049 m/s on average (0.98 m in 20 s). The speed at
step start averages 0.032 m/s (range 0.007 to 0.104). Speed against grip
(`W1_torsion_sweep`, `share_of_v_nom_pct`):

| Gains | Twist friction | Speed | Share of v_nom |
|---|---|---|---|
| `default` | 2.0 mm | 0.049 m/s | 16.3 % |
| `default` | 30 mm | 0.087 m/s | 28.7 % |
| `design-speed` | 30 mm | 0.206 m/s | 68.3 % |

### W5. Roll amplitude is not controlled while walking

**Status: bounded, but well below Φ.** The intended lever, δ, turned out to be weak.

**What it was.** The roll peaks were whatever the touchdowns left: 5.72, 1.50, 3.71,
6.07 and 9.70°.

**Fix.**
- δ is set per step from the last roll peak: `delta = delta0 + k_phi (Phi − peak)`.
- With δ > 0 the leading leg is the shorter one, so the robot drops onto it (derivation,
  Prop. "Static roll from hip-angle asymmetry").
- Together with the clean transfers of W2, the roll no longer runs away.

**Now** (default):
- The roll peaks start at 5.45° and settle to 2.26° on average (range 1.70 to 4.12°).
- Φ is 5.70°, and the clearance roll φ_min is 4.97°.
- The swing still clears the floor (W3), because the steps are shorter.

**Why δ cannot hold Φ.** The δ0 sweep with the amplitude loop off (`k_phi` 0,
`W5_delta0_sweep`):

| δ0 | −2° | −1° | 0° | +1° | +2° |
|---|---|---|---|---|---|
| mean roll peak | 0.54° | 2.38° | 1.51° | 1.74° | 1.12° |
| walked | 3.6 s | 20 s | 18.1 s | 7.2 s | 4.7 s |

- The response is weak and not even monotonic.
- The leg-length change that δ makes grows with the sine of the step angle. At these short
  steps it is a small fraction of the frontal pump's asymmetry (one leg at 12°, the other
  vertical), which is the asymmetry that reaches Φ in the frontal rig
  (`test_frontal_pump_builds_roll_without_tipping`).
- The gain search chose a small loop gain (`k_phi` 0.076).

**Still open.** Either find a stronger lateral lever, such as a pump-style asymmetry around
the gap crossing, or accept the low roll and keep the steps short.

### W6. The derivation's double-support phase does not exist

**Status: handled in the controller. The derivation should be revised.**

**What it was.**
- The derivation assumes a swing of 0.85·T_step, with double support for the rest
  (T_step 0.620 s, T_sw 0.527 s).
- Rocker soles with a lateral gap give single support except at the instant of the gap
  crossing.

**Fix.**
- **Swing timing on the measured roll phase.** Single-support rocking is conservative, so
  the descent mirrors the ascent. Touchdown therefore comes at about
  `c_land` × 2 × (time of the roll peak). Until the peak is seen, the previous step's
  duration is the prediction.
- **Stance sweep over the whole step.** The stance leg sweeps the whole step, and the
  start-on-cycle stance rate is shot over T_step instead of T_sw (`Sim._start_on_cycle`).

**Now:** the steps last 0.391 s on average (range 0.33 to 0.59 s), shorter than T_step.
- The rocking half-period shrinks with the amplitude: the first steps, with roll falling
  from 5.45 to 3.95°, last 0.63, 0.60 and 0.60 s.
- The swing follows the steps, whatever their length.

**Still open.** Revisit the derivation's asm. "Gait timing": the step time is a function of
the roll amplitude, not a free parameter.

### W7. Fore-aft pushes are not recovered

**Status: open** (found while tuning).

`W7_push_sweep`: 0.1 s pushes on the torso at t = 5 s, default gait.

| Direction | 2 N | 3 N | 4 N | 6 N |
|---|---|---|---|---|
| forward | fell 6.28 s | fell 6.13 s | fell 6.05 s | fell 5.86 s |
| back | fell 6.54 s | fell 6.13 s | fell 5.95 s | fell 5.78 s |
| left | walks | fell 6.02 s | fell 6.20 s | fell 6.38 s |
| right | walks | walks | walks | fell 6.05 s |

- A 0.2 N·s fore-aft impulse is enough. The robot falls about 1 s after the push.
- Survival also depends on the phase of the push. The tuning runs survive 6 N side pushes
  at 3.0 s and 4.3 s (`tune_default.json`).
- No gain search found gains that survive the fore-aft pushes. The stride correction `k_v`
  works from the stance-leg rate, which is a slow and indirect speed estimate.

**Direction.** Place the foot from a proper speed estimate, for example a capture-point
style placement from the IMU. Then retune with the push scenarios, which `sim.tune`
already contains.

---

## Other bugs

### B1. `--mode walk` crashes in a test rig

**Fixed.**

**What it was.** It raised `ValueError: could not broadcast …`. `_start_on_cycle` looked up
the free joint `root`, which the rigs do not have.

**Fix.** The start velocities are set per rig: `rig_y`, `rig_z` and `rig_roll` in the
frontal rig; `rig_x` and `rig_z` in the sagittal rig.

**Now:** both rigs run (`B1_walk_in_rig`; test `test_B1_walk_starts_in_test_rigs`). The
sagittal rig has no roll, so the swing foot scuffs there, as expected.

### B2. `walk-from-rest` falls before the first step

**Status: a hand start works. A self-start is still open.**

**What it was.** The robot fell at 1.27 s, still in the pump phase, with the pitch at
−60.9°. The free robot is pitch-unstable (e-fold time 0.40 s), so it cannot pump in place.

**What was tried for a self-start** (`walk-from-rest`): a launch that swings one leg back
by `a_launch`, so that the robot falls into stepping.
- The steps never rock. The launch gives only a small roll, and the walk cannot pump more
  (W5).
- With no forward speed, the speed loop asked for the maximum lean and tipped the robot
  over. The speed ramp below fixes that part.
- The best launch in the grid (`tune_launch.json`) walks 4.23 s (`a_launch` 4°, 0.15 s).
  With the defaults the robot falls at 1.21 s (`B2_from_rest_default`).

**Fix: hand start** (`--mode walk-from-tilt --init-roll 5.7`). Hold the robot tilted onto
one foot and let go.
- The hips stay at 0 until the robot rolls through the gap.
- The walk then starts on the foot it rolls onto.
- Its speed reference and lean ramp up from zero over `n_ramp` = 8 steps.

This is the usual way to start a rocker walker.

**Now** (`B2_hand_start`). Releases at tilt +4, +5.7, +7 and −5.7°, at pitch 0, 1 and 3°:

| Release pitch | `n_ramp` 8 (default) | `n_ramp` 1 (no ramp) |
|---|---|---|
| 0° or 1° (8 releases) | all 8 walk 20 s | 3 of 8 walk 20 s |
| 3° (4 releases) | all fall, at 1.66–1.98 s | all fall, at 1.66–3.33 s |

**Still open.** A self-start needs a pump that also balances pitch, which is a design task.
For the real robot, a hand start is the operating procedure.

### B3. After a fall the controller keeps stepping and the legs go through the floor

**Fixed.**
- **Fall latch.** Every controller latches a fall from the IMU (|roll| > 25° or
  |pitch| > 35°) and then holds the hips at 0. The firmware needs this too.
- **Colliders.** The leg tubes have capsule colliders (radius 8.2 mm, taken from the leg
  STL). Soles and tubes collide with the floor and with the other leg.

**Now:** 0 controller steps after a fall (`B3_B4_knocked_over`; test
`test_B3_fall_latch_stops_stepping`).

### B4. The run summary reports post-fall numbers

**Fixed.** `summary()` computes every metric on the samples up to `fell_at`. Only the run
time and the real-time factor use the whole run. Per-step peak torques are in
`diagnosis.json` (M4). Test: `test_B4_summary_stops_at_the_fall`.

### B5. The foot switch flickers during stance

**Fixed.**

| Run | Dropouts in single support | Switch flips |
|---|---|---|
| before, default | 18.7 % | 9 |
| before, torsion 0.03 | 7.6 % | 5 |
| now, default | 0.01 % | 0 |

- The flicker came from the stance foot spinning and stumbling (W1, W3), not from the
  collider.
- The landing debounce of W3 covers what is left. The firmware needs the same debounce.

### B6. Viewer keys are shared with MuJoCo's own shortcuts

**Fixed.** The keys are now SPACE pause, DELETE reset, arrows push, `8`/`9` slower/faster.
None of them is a MuJoCo shortcut (`samples.rst`, "Shortcuts"). Test:
`test_B6_viewer_keys_avoid_mujoco_shortcuts`.

### B7. The end of an arrow-key push cancels a mouse drag

**Fixed.** Our push now goes through `qfrc_applied` (`mj_applyFT`) and removes only itself.
`xfrc_applied` is left to the mouse.

**Now:** a mouse force of 1.234 N set before a push is still there after it
(`B7_mouse_force_after_push_N`; test `test_B7_push_leaves_mouse_perturbation_alone`).

---

## Gait tuning

The walk gains come from `sim.tune`, a (μ, λ) evolution strategy that runs in parallel.
Every candidate must walk 12 s in each scenario:
- nominal;
- floor friction μ 0.3;
- 6 N pushes left and right;
- 3 N pushes forward and back;
- half the twist friction;
- a hand start. This one was added after the recorded runs, so it is not in them.

The cost puts time walked first. It then counts speed and roll against the derivation,
and finally servo torque, scuffs, heading and roll steadiness. Each `tune_*.json` records
the weights it used.

| Gains | Run (`out/A/sim/`) | Started from | Notes |
|---|---|---|---|
| `GaitParams` defaults | `tune_default.json`: `--seed 5 --w-phi 8 --w-v 1`, twist friction 2.0 mm | `tune_stage2_rubber.json`, which started from `tune_stage1_locked_yaw.json` | rounded to 4 significant digits (test `test_tuned_defaults_are_the_recorded_tune_run`) |
| `PRESETS["design-speed"]` | `tune_design_speed.json`: `--seed 4 --torsion 0.03` | `tune_stage1_locked_yaw.json` | walks at ≥ 10 mm, falls at ≤ 5 mm (W1); falls after the 6 N right push |

Scenario results of the recorded runs (time walked, out of 12 s):

| Scenario | `default` | `design-speed` |
|---|---|---|
| nominal | 12 s, 0.055 m/s | 12 s, 0.222 m/s |
| μ 0.3 | 12 s | 12 s |
| push left 6 N | 12 s | 12 s |
| push right 6 N | 12 s | 5.1 s |
| push forward 3 N | 5.8 s | 12 s |
| push back 3 N | 7.5 s | 7.4 s |
| half the twist friction | 12 s | 12 s |

The two stage files come from earlier versions of the tuner (4 scenarios, no `k_lean`).
They are kept as start points, but the current code does not reproduce them exactly.

---

## Model assumptions that change the motion

These are not bugs, but each one changes how the robot moves. Measure them, then update
`SimParams` or `sim/hardware.py`.

| ID | Assumption | Where | Effect / how to settle |
|---|---|---|---|
| M1 | Twist friction 0.002 m | `SimParams.torsion`, `--torsion` | Sets the walking speed (W1). `sim.contact` brackets it between 0.39 mm (PETG) and ≤ 2.54 mm (rubber). Twist test on the real floor. |
| M2 | Servo gains kp 60 N·m/rad, kd 0.5 N·m·s/rad. Damping acts on joint velocity. No rotor inertia, backlash, deadband, PWM rate or quantisation. | `sim/hardware.py` | **Matters**; see the table below. Checklist 4.7, plus a step-response test. |
| M3 | Ideal IMU: no noise, bias, latency or filter. Body gyro rates are used as roll and pitch rates. | `sim/hardware.py` | Optimistic. The walk uses filtered pitch (W2), but sensor noise has not been tested. |
| M4 | Touchdown torque peaks | `sim.diagnose` | Default gait: 0.57 N·m mean and 0.88 N·m max per step, so SF ≥ 3.55 against the 3.138 N·m stall. The design-speed gait peaks at 2.15 N·m (`tune_design_speed.json`, nominal). Both depend on M2. |
| M5 | The hinged shoe (≤ 2.5 mm travel) is rigid. The switch is computed from the contact moment. | `sim/hardware.py` | Compliance at touchdown is missing. |
| M6 | `stand` cannot stand: r_s < h makes every pose pitch-unstable. | `sim.validate` check 5 | Expected physics. It is also why B2 needs a hand start. |

**M2 sensitivity** (`M4_servo_sensitivity`, default gait, 10 s):

| kp (N·m/rad) | kd (N·m·s/rad) | Walked | Per-step peak, median / max (N·m) |
|---|---|---|---|
| 60 | 0.2 | **fell at 4.3 s** | 3.138 / 3.138 (stall) |
| 60 | 0.5 (assumed) | 10 s | 0.53 / 1.27 |
| 60 | 1.0 | 10 s | 0.52 / 1.32 |
| 30 | 0.5 | 10 s | 0.24 / 0.60 |
| 120 | 0.5 | 10 s | 0.90 / 3.138 |

A lightly damped servo rings up to stall at touchdown and loses the gait. Measure the
real servo's step response before trusting the torque margins.

## Checked and fine

- **Physics against the derivation:** `sim.validate` passes 6/6 (`validation.json`).
- **Sign conventions** (q = θ + ψ, roll > 0 onto the left foot, pitch > 0 forward): the
  first step reproduces the derivation's roll (5.45° on the default start, against
  Φ = 5.70°).
- **Sole collider:** it is the CAD's analytic rocker surface. No CAD vertex lies below it.
- **Parallel runs:** each parameter set writes its own hashed MJCF (`biped_A_<hash>.xml`)
  atomically, and models are cached per process.

## Next steps

1. **Measure** the twist friction (M1), the sole μ (checklist 6) and the servo step
   response (M2). M1 decides the walking speed and M2 the torque margin.
2. **Decide on the sole and legs** (W1): a rubber strip, legs closer to the centre line,
   or lighter legs.
3. **Controller:**
   1. push recovery from a proper fore-aft speed estimate (W7);
   2. a stronger roll lever, for more clearance (W5);
   3. heading feedback from the gyro (W1).
4. **Derivation:** the step time as a function of the roll amplitude (W6), and the twist
   limit on the stride (W1).
5. After every change, run `python -m sim.diagnose`, `python -m sim.validate` and the
   tests.
