# Simulation: what is wrong

Status on 2026-12-07, variant A, MuJoCo simulation in `sim/`. Nothing here has been fixed yet.

Every number below comes from `.venv/bin/python -m sim.diagnose`, which writes
`out/A/sim/diagnosis.json`. The issue IDs are the same in the script output and in this
file. After a fix, rerun the script and check that the number for that issue changes.

## Summary

**The physics model is fine.** `sim.validate` passes all six checks against the derivation
(mass, rocking period, gap-crossing loss, weight-shift roll at 12° and 20°, standing
pitch divergence). The robot falls because of the **walking controller**, one **guessed
contact parameter**, and one **timing assumption of the derivation** that does not hold for
rocker feet.

What you see in the viewer (`python -m sim.run`):

1. Two clean steps. The roll peaks at about 6° (design value Φ = 5.70°).
2. The robot twists left and right about the vertical axis, more with every step.
3. The swing foot starts brushing the floor and the robot stumbles.
4. It falls at about 2 s.
5. After the fall the legs keep kicking and pass through the floor.

## How the fall develops

With default settings, **W1** (yaw spin) dominates. The robot falls at **2.06 s after 5
steps**, with a yaw swing of 6.9°, 37.0°, 69.5° and 64.8° per step.

Removing W1 (torsional friction 0.03 m instead of 0.002 m) delays the fall to **3.31 s after
7 steps** and exposes the next chain:

```
W6 timing assumption wrong ──► W2 trailing leg overshoots ──► leading foot hits early
                                                               │  (robot still on old foot)
                                                               ▼
                       W5 roll collapses (5.72° → 1.50°) ──► swing foot has no clearance
                                                               │
                                                               ▼
                      W3 floor scuff taken as a landing ──► step ends at 0.42 s
                                                               │
W4 every touchdown loses forward energy, nothing restores it ─┴─► speed 0.39 → 0.08 → −0.30 m/s
                                                                   robot falls backwards
```

## Overview

| ID | Issue | Kind | Severity |
|---|---|---|---|
| [W1](#w1-the-stance-foot-spins-about-the-vertical-axis) | Stance foot spins about the vertical axis | guessed model parameter; no yaw control | **high** |
| [W2](#w2-the-trailing-leg-overshoots-and-the-leading-foot-hits-early) | Trailing leg overshoots, so the leading foot hits early | controller design | **high** |
| [W3](#w3-floor-scuffs-are-counted-as-landings) | Floor scuffs are counted as landings | controller bug | **high** |
| [W4](#w4-forward-speed-is-never-restored) | Forward speed is never restored | controller design gap | **high** |
| [W5](#w5-roll-amplitude-is-not-controlled-while-walking) | Roll amplitude is not controlled while walking | controller design gap | medium |
| [W6](#w6-the-derivations-double-support-phase-does-not-exist) | The derivation's double-support phase does not exist | derivation assumption (root of W2) | medium |
| [B1](#b1---mode-walk-crashes-in-a-test-rig) | `--mode walk` crashes in a test rig | code bug | medium |
| [B2](#b2-walk-from-rest-falls-before-the-first-step) | `walk-from-rest` falls before the first step | controller bug | medium |
| [B3](#b3-after-a-fall-the-controller-keeps-stepping-and-the-legs-go-through-the-floor) | After a fall the controller keeps stepping and the legs go through the floor | code bug | low (visual) |
| [B4](#b4-the-run-summary-reports-post-fall-numbers) | The run summary reports post-fall numbers | code bug | medium (misleading) |
| [B5](#b5-the-foot-switch-flickers-during-stance) | The foot switch flickers during stance | contact model + missing debounce | medium |
| [B6](#b6-viewer-keys-are-shared-with-mujocos-own-shortcuts) | Viewer keys are shared with MuJoCo's own shortcuts | code bug | low |
| [B7](#b7-the-end-of-an-arrow-key-push-cancels-a-mouse-drag) | The end of an arrow-key push cancels a mouse drag | code bug | low |
| [M1–M6](#model-assumptions-that-change-the-motion) | Model assumptions that change the motion | to measure | – |

---

## Why it falls while walking

### W1. The stance foot spins about the vertical axis

**What you see.** During single support the whole robot turns about the vertical axis,
alternately left and right, and each swing is larger than the last.

**Evidence.** Yaw range per step:

| Torsional friction | Yaw per step (°) | Fall |
|---|---|---|
| default 0.002 m | 6.9, 37.0, 69.5, 64.8 | 2.06 s (5 steps) |
| 0.03 m | 1.7, 0.4, 0.7, 0.7, 1.2 | 3.31 s (7 steps) |

**Cause.**
- The legs are offset sideways, so accelerating the swing leg forward produces a yaw
  reaction on the body.
- The only thing that resists yaw is the torsional friction of the single rocker contact,
  `SimParams.torsion = 0.002` m (`sim/model.py:45`). Its capacity is that coefficient times
  the normal force, and 0.002 m was a guess.
- Nothing in the controller can correct the heading: the robot has no yaw actuator.
- A hard PETG rocker on a hard floor really has a small contact patch. This may therefore
  be a **real design problem** and not only a simulation artefact.

**Fix direction.**
1. Measure the torsional friction: twist a loaded shoe on the test floor and add the result
   to the checklist.
2. If it is low, consider a rubber strip on the sole (it also helps μ) or a wider contact.
3. In the controller: limit the swing acceleration, and correct the heading with step
   asymmetry using the gyro z rate. The MPU6050 has no magnetometer, so heading drifts.
4. Add a `--torsion` CLI flag so W2–W5 can be developed with W1 switched off.

### W2. The trailing leg overshoots and the leading foot hits early

**What you see.** At the weight transfer the robot does not roll over onto the new foot,
and the next sideways rock is small.

**Evidence** (torsion 0.03 run, first touchdown):
- The leading leg is at +12.0° and the trailing leg at −14.0°.
- The trailing leg is therefore **1.58 mm shorter** than the leading one.
- The leading foot hits at roll **+1.21°**, while the robot is still on the old foot.
- The next roll peak is **1.50°** instead of 5.72°.

**Cause.**
- The stance hip is driven open-loop in time: feedforward −2α/T_sw for T_sw only
  (`sim/controller.py:222`).
- The step actually lasts until touchdown, about half a lateral period (0.58 s vs T_sw
  0.527 s), because the swing foot can only land once the robot rolls back (see W6).
- During that extra time the robot keeps falling forward over the stance foot, so the
  stance leg ends past −α.
- An inclined leg is effectively shorter by (L − r_s)(1 − cos θ). The leading leg is
  therefore the longer one and touches down before the robot is upright. That impact, in
  the wrong place, absorbs the sideways motion.
- The derivation's pumping mechanism needs the **opposite**: a leading leg that is shorter,
  so the robot rolls onto it.

**Fix direction.**
- Land the swing leg at the mirrored stance angle plus δ. The `mirror` option
  (`sim/controller.py:56`) does this, but on its own it made the steps too long; it needs
  the speed control of W4.
- Time the swing on the measured roll phase (IMU) instead of a fixed T_sw (see W6).
- Drive the stance hip from the measured pitch, not a time-based feedforward.

### W3. Floor scuffs are counted as landings

**What you see.** Some steps end halfway: the swing foot taps the floor and the controller
swaps legs.

**Evidence.**
- Torsion 0.03 run: step durations are 0.579, **0.419**, 0.569, 0.650, 0.540 and **0.320** s
  (T_sw = 0.527 s). The two short steps have a minimum mid-swing clearance of **−0.02** and
  **−0.03** mm, i.e. the swing foot touched the floor.
- Default run: step 2 lasts 0.349 s with a clearance of −0.05 mm.

**Cause.**
- A landing is "swing switch closed and t > 0.6·T_sw" (`sim/controller.py:227`).
- When the roll is small (W2, W5), the passing foot grazes the floor, closes its switch for
  a moment, and the controller makes it the stance foot. The robot is not actually standing
  on it.
- There is no debounce and no check that the robot is rolling towards that foot.

**Fix direction.**
- Require the switch to stay closed for several ticks.
- Require the roll (or roll rate) to point towards the new foot.
- Otherwise treat the contact as a scuff and continue the swing.
- The real cure is enough roll (W2, W5).

### W4. Forward speed is never restored

**What you see.** Each step is slower than the one before. The robot finally stops,
rocks backwards and falls on its back.

**Evidence** (torsion 0.03 run):
- CoM forward speed at each step start: 0.387, 0.26, 0.26, 0.084, −0.295 m/s.
- Share of forward kinetic energy kept across the first four touchdowns: 0.90, 0.81, 0.82,
  0.49.

**Cause.**
- The derivation's nominal step is a single-support solution, and heel strike is
  explicitly left out (asm. "Load cases").
- Every touchdown loses energy, and nothing puts it back:
  - step-length feedback is off (`k_v = 0`, `sim/controller.py:54`);
  - there is no push-off (no ankles);
  - the torso lean is not used (`psi_des = 0`).

**Fix direction.** This is the central gait-design task:
- Add speed regulation by step length. It needs a speed estimate: the current one in
  `Walk.update` uses commanded rather than measured angles.
- Use shorter steps (smaller impact loss).
- Use torso lean or swing timing to inject energy.

### W5. Roll amplitude is not controlled while walking

**Evidence.** Roll peak per step (torsion 0.03 run): 5.72, 1.50, 3.71, 6.07, 9.70 and 7.15°,
against a target Φ of 5.70°.

**Cause.**
- In `walk` mode nothing measures or corrects the sideways amplitude; it is whatever the
  touchdowns leave behind.
- The resonant pump (`Shift`), which works in the frontal rig, is only used in
  `walk-from-rest`.

**Fix direction.** Control the amplitude per step:
- Choose the leg-length asymmetry at the transfer (δ in W2) from the last measured roll
  peak.
- Use the same hysteresis logic as the `Shift` pump.

### W6. The derivation's double-support phase does not exist

**Evidence.**
- The derivation assumes a swing of 0.85·T_step, with the rest of the step in double
  support (asm. "Gait timing"; `results.json`: T_step 0.620 s, T_sw 0.527 s).
- In the simulation, at every touchdown the controller registers, the old stance foot is
  already off the floor (0.0 ms in every step of both runs).
- The full steps last 0.54–0.66 s in the two runs.

**Cause.**
- Rocker soles with a lateral gap carry the robot on one foot, except at the instant it
  crosses the gap.
- The "double-support" 15 % is really more single support, during which the stance leg
  keeps rotating. That rotation is the overshoot in W2.
- The sagittal model (stance +α → −α in T_sw) and the lateral model (step = half the
  rocking period) therefore disagree by T_step − T_sw.

**Fix direction.**
- In the controller: end the swing at the predicted gap crossing (from the roll phase).
- In the derivation: revisit asm. "Gait timing", and recompute the stance rate w₀ for a
  single support that lasts T_step.

---

## Other bugs

### B1. `--mode walk` crashes in a test rig
`--mode walk --rig frontal` (or `sagittal`) raises
`ValueError: could not broadcast input array from shape (3,) into shape (1,)`.

`Sim._start_on_cycle` (`sim/run.py:132`) looks up the free joint `root`. The rigs have no
such joint, so `mj_name2id` returns −1 and `jnt_dofadr[-1]` points at the last hip joint.

**Fix.** Set the start velocities per rig (`rig_y`, `rig_z`, `rig_roll` / `rig_x`, `rig_pitch`),
or refuse with a clear message.

### B2. `walk-from-rest` falls before the first step
The robot falls at **1.27 s**, still in the pump phase (status "start: pumping L"), with
pitch reaching **−60.9°**.

The pump moves the legs to rock the robot sideways, but nothing balances pitch, and the
free robot is pitch-unstable (validate check 5: e-folding time 0.40 s). Even if the pump
finished, the first step would start with no forward speed. The stance feedforward assumes
the nominal +α → −α sweep.

**Fix.** Design the gait start: pump on a support or with pitch balance, then lean and step.

### B3. After a fall the controller keeps stepping and the legs go through the floor
In the default run the walk controller executes **12 more "steps"** after the torso hits the
floor. The legs kick between the hard stops and sink into the floor.

- Only the soles and the torso hull collide (`sim/model.py:167–168, 216`).
- Leg tubes, foot frames and the two feet do not collide with the floor or with each other.

**Fix.**
- Fall detection in the controller (|roll| or |pitch| past a limit → limp or safe pose).
  The firmware needs this anyway.
- Capsule colliders on the leg tubes.
- Sole–sole contact.

### B4. The run summary reports post-fall numbers
After a fall, `summary()` reports a peak servo torque of **3.138 N·m**, equal to stall, and
therefore **SF 1.0**. It also reports a "roll period" of 0.665 s. All of these include the
tumble and the 0.5 s that `run_headless` keeps running after the fall (`sim/run.py:160`,
`183–208`).

During the first two clean steps the per-step peak is 0.864 and 1.613 N·m (see M4).

**Fix.** Cut every metric at `fell_at` and report per-step peaks.

### B5. The foot switch flickers during stance
- Default run: in **18.7 %** of single-support physics steps the stance foot has no contact
  at all, and its switch flips open and closed **9** times.
- Torsion 0.03 run: 7.6 % and 5 flips.

**Cause.**
- The sole collider is a convex hull. As the sole rolls and spins, the active contact hops
  from one hull vertex to the next, and for single steps none of them penetrates, so the
  contact force is zero.
- The controller reads the switch raw, with no debounce. That feeds W3.

**Fix.**
- Debounce in the controller (the firmware needs this too).
- In the model: a contact `margin`/`gap`, a finer hull, or a switch computed from filtered
  force.

### B6. Viewer keys are shared with MuJoCo's own shortcuts
Our viewer binds `[`, `]`, Backspace and the arrow keys (`sim/run.py:38–40`). In MuJoCo's UI
(`mujoco/doc/programming/samples.rst`, "Shortcuts"):
- `[` and `]` cycle the fixed cameras;
- Backspace resets;
- the arrows step forward and back through history.

The docs say the step and pause shortcuts have no effect in passive mode. Whether MuJoCo's
own reset also fires is **not verified**.

**Fix.** Move our bindings to keys MuJoCo does not use (press F1 in the viewer for the list).

### B7. The end of an arrow-key push cancels a mouse drag
When an arrow-key push ends, `Sim.step` writes zero into `xfrc_applied` for the torso
(`sim/run.py:151–157`). A mouse perturbation active on the torso at that instant is wiped
for that frame.

**Fix.** Add and remove only our own force.

---

## Model assumptions that change the motion

These are not bugs, but each one changes how the robot moves. Measure them, then update
`SimParams` or `sim/hardware.py`.

| ID | Assumption | Where | Effect / how to settle |
|---|---|---|---|
| M1 | Torsional friction 0.002 m | `sim/model.py:45` | Drives W1. Twist test on the real floor. |
| M2 | Servo gains kp 60 N·m/rad, kd 0.5 N·m·s/rad. Damping acts on joint velocity, not on the error rate. No rotor inertia (`armature = 0`), backlash, deadband, PWM update rate or quantisation. | `sim/hardware.py:36–40`, `sim/model.py` | Affects swing tracking and impact torques. Checklist 4.7 (backlash/stiffness), plus a step-response test. |
| M3 | Ideal IMU: no noise, bias, latency or filter. Body gyro rates are used directly as roll/pitch rates. | `sim/hardware.py:122` | Optimistic. Fine at small angles, wrong once the robot is yawed or rolled far. |
| M4 | Touchdown torque peaks: 0.864 → 1.613 N·m in the first two steps (default run), 0.884 → 1.755 N·m (torsion 0.03 run). | `sim.diagnose` | Above half the stall torque, so SF < 2. They happen at touchdown, which the derivation excludes. Depends on M2. |
| M5 | The hinged shoe (≤ 2.5 mm travel) is rigid. The switch is computed from the contact moment. | `sim/hardware.py` | Compliance at touchdown is missing. |
| M6 | `stand` cannot stand: r_s < h makes every pose pitch-unstable. | `sim.validate` check 5 | Expected physics, not a bug, but the mode name is misleading. |

## Checked and fine

- **Physics against the derivation:** `sim.validate` passes 6/6 (`out/A/sim/validation.json`).
- **Sign conventions** (q = θ + ψ, roll > 0 onto the left foot, pitch > 0 forward): the first
  step reproduces the derivation's roll (5.72–6.11° against Φ = 5.70°).
- **Sole collider:** it is the CAD's analytic rocker surface. No CAD vertex lies below it.
- **Start state** of `walk`: the swing foot leaves the floor at once, with no initial drag.
- **Weight transfer:** the old stance foot is unloaded when a touchdown is registered (W6),
  so the swing never drags a loaded foot.

## Suggested order of fixing

1. **Quick code fixes:** B1, B3, B4, the B5 debounce, B6 and B7, plus a `--torsion` flag.
2. **Measure** torsional friction, sole friction μ (checklist 6) and servo stiffness
   (checklist 4.7). M1 decides whether W1 is real.
3. **Controller**, in this order:
   1. W3: landing detection.
   2. W6 + W2: swing timed on the roll phase, stance hip from measured pitch.
   3. W5: roll-amplitude control.
   4. W4: speed control.
4. **B2:** gait start from rest.
5. After every fix, run `python -m sim.diagnose`, `python -m sim.validate` and the tests.
