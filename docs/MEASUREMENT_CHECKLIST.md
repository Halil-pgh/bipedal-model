# Measurement checklist (Phase 1)

Please measure with calipers (0.05 mm resolution is fine). Send back the numbers, plus a
photo of each board's top and bottom next to a ruler. Every value you send replaces an
`UNVERIFIED` entry in `parts/dimensions.py`.

Reference conventions: "bottom edge" = the face opposite the lever / roller (switch), or the
case bottom opposite the output shaft (servo).

## 1. C-168 roller micro switch (owned). Measure both, they may differ.

| # | Item | Why |
|---|---|---|
| 1 | Body length × height × thickness | switch pocket |
| 2 | Mounting holes: diameter, centre-to-centre pitch, distance of hole centres from the bottom edge and from the nearest body end | screw bosses |
| 3 | Lever pivot position (from body end and from bottom edge); lever length pivot → roller axle | lever geometry |
| 4 | Roller OD and width | strike-plate track width |
| 5 | **Free height**: bottom edge → top of roller, not pressed | sets the strike plate gap |
| 6 | **Operating height**: same, at the moment it clicks (push the roller down slowly with the caliper depth rod or a flat jaw) | pretravel = (5) − (6) |
| 7 | **Bottomed height**: same, pressed until the lever stops | overtravel = (6) − (7); the hard stop must sit inside this |
| 8 | Release height (raise slowly until it clicks back) | differential travel |
| 9 | Operating force: switch upside-down on a kitchen scale, press until click, note grams | sole return spring sizing |
| 10 | Terminals: count (COM/NO/NC?), pitch, length below body, PCB pin or solder tab | wire exit slot |

## 2. ESP32-WROOM-32D dev board (owned)

| # | Item |
|---|---|
| 1 | PCB length × width × thickness; **pin count (30 or 38)**; row-to-row pitch of the two headers |
| 2 | Mounting holes: number, diameter, centre positions from one PCB corner (or "none") |
| 3 | Tallest part above the PCB (module shield / USB / buttons); pin length below the PCB |
| 4 | USB: type (micro-USB / USB-C), its centre along the short edge, its height above the PCB underside, overhang past the PCB edge |
| 5 | Which end the module antenna is at; how far the module overhangs the PCB |
| 6 | EN and BOOT button positions (we leave finger holes) |

## 3. MPU6050 breakout (owned, probably GY-521)

| # | Item |
|---|---|
| 1 | PCB length × width × thickness |
| 2 | Holes: number, diameter, centre positions from one corner |
| 3 | Header: pin count, which edge, straight or right-angle, soldered yet? |
| 4 | Photo showing the silkscreen X/Y arrows relative to the header edge |
| 5 | Tallest component height (top side), any parts on the bottom side |

## 4. Servo, as soon as it is bought (DS3235 / DS3235SG)

| # | Item | Why |
|---|---|---|
| 1 | **Exact model on the label and the voltage range printed on it** (resellers sell an SG "Red" 4.8–6.8 V version and a 5–7.4 V version with different torque tables) | sets the stall torque at our 6.0 V rail |
| 2 | Case L × W × H, ear tip-to-tip, ear hole pitch along and across, ear hole diameter, ear thickness, ear top-face height from case bottom (datasheet: 27.7) | pocket and ear clamp |
| 3 | Output axis distance from the nearest case end; spline OD; spline height above the boss; boss OD and height; centre screw thread | hip axis location, horn fit |
| 4 | Metal horn (bundled or bought): disc OD, plate thickness, hub OD and total height, bolt circle diameter, hole count and thread | leg hub bolt pattern, hip spacing |
| 5 | Mass (kitchen scale) | mass model |
| 6 | Angle for 500 / 1500 / 2500 µs (180° or 270° version?) | hard-stop placement |
| 7 | Backlash: 100 mm pointer on the horn, tip play in mm (powered, holding 1500 µs) | simulation servo model |

## 5. Not owned yet: send the product link or L × W × H + mass when chosen

2S 2200 mAh LiPo · ≥10 A UBEC · 5 V buck · e-stop switch · LED · aluminium tube for legs
(actual OD and wall, e.g. 16 × 1 mm) · 608ZZ bearings · M3 heat-set inserts (length, OD).

## 6. Floor and soles (for B's shuffle soles and the simulator)

On the actual test floor, run the inclined-plane test from proposal Sec. 7.1. Use printed PLA and
PETG coupons and, if you have them, PTFE tape and a rubber strip. Record the slip angle for each
(μ = tan angle).
