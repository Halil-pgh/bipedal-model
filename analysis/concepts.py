"""Phase-1 concept definitions of the three variants as lumped-mass models.

Every printed component is a primitive with explicit dimensions; its mass
comes from the shell+infill model (common.params). Purchased parts use the
masses in parts.dimensions. Phase 2 replaces this with CAD-derived values.

Frame: x forward, y left, z up, origin on ground between the feet, neutral
upright pose. mm / g.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from analysis.lumped import (Component as C, LumpedRobot, box, box_shell,
                             cylinder, tube)
from common.params import (PROFILE_IMPACT_PETG, PROFILE_LIGHT_PLA,
                           PROFILE_STIFF_PLA, PROFILE_STRUCT_PETG)
from parts.dimensions import (BATTERY_2S, BEARING_608, BUCK_5V, C168,
                              ESP32_BOARD, ESTOP, HORN, LED, MPU6050, SERVO,
                              UBEC)

D = lambda dim: float(dim.value)  # noqa: E731


@dataclass
class Concept:
    key: str
    name: str
    L: float               # hip axis height (mm)
    d_leg: float           # leg centre plane |y| (mm)
    foot_w: float          # foot lateral width (mm)
    r_s: float             # sagittal sole radius (mm)
    alpha_deg: float       # step half-angle
    clearance_mode: str    # 'rock' | 'unload'
    swing_strategy: str
    leg_structure: str
    mass_layout: str
    robot: LumpedRobot = field(default=None)
    extra: dict = field(default_factory=dict)


# ---------------------------------------------------------------------------
# shared hip module (servos back to back, 6 mm web, 608 outboard yokes)
# ---------------------------------------------------------------------------
WEB = 6.0
SERVO_CY = WEB / 2 + D(SERVO["case_height"]) / 2          # servo case centre |y|
HORN_FACE = WEB / 2 + D(SERVO["case_height"]) + D(HORN["hub_h"])
HUB_T = 22.0                                              # leg hub thickness (y)
LEG_Y = HORN_FACE + 0.6 + HUB_T / 2                       # leg centre plane |y|
YOKE_Y = HORN_FACE + 0.6 + HUB_T + 1.0 + 5.0              # yoke plate mid |y|


def _hip_module(r: LumpedRobot, L: float, servo_mass_src: str = "DATASHEET"):
    sl, sw = D(SERVO["case_length"]), D(SERVO["case_width"])
    sh = D(SERVO["case_height"])
    zc = L - (sl / 2 - D(SERVO["shaft_offset_from_end"]))   # case hangs below axis
    for s in (+1, -1):
        r.add(C.bought(f"servo_{'L' if s>0 else 'R'}", "torso", D(SERVO["mass_g"]),
                       box(sw, sh, sl), (0, s * SERVO_CY, zc), servo_mass_src))
        r.add(C.bought(f"bearing608_{'L' if s>0 else 'R'}", "torso", D(BEARING_608["mass_g"]),
                       cylinder(11, 7, "y"), (0, s * YOKE_Y, L), "UNVERIFIED"))
        # outboard yoke: plate + bridge over the leg hub back to the hip block
        r.add(C.printed_part(f"yoke_{'L' if s>0 else 'R'}", "torso",
                             box_shell(56, 10, 78, 3.0, 0.8), (0, s * YOKE_Y, L + 6),
                             PROFILE_STRUCT_PETG))
        r.add(C.printed_part(f"yoke_bridge_{'L' if s>0 else 'R'}", "torso",
                             box_shell(44, YOKE_Y - 40, 10, 3.0, 1.0),
                             (0, s * (40 + (YOKE_Y - 40) / 2), L + 40), PROFILE_STRUCT_PETG))
    r.add(C.printed_part("hip_block", "torso", box_shell(66, 2 * (HORN_FACE - 8), 66, 3.5, 0.85),
                         (0, 0, L - 6), PROFILE_STRUCT_PETG))
    r.add(C.bought("imu", "torso", D(MPU6050["mass_g"]), box(16, 21, 3), (0, 0, L + 30),
                   "UNVERIFIED"))
    r.add(C.bought("fasteners_torso", "torso", 30.0, box(60, 100, 60), (0, 0, L), "ASSUMED"))
    for sx in (+1, -1):
        r.add(C.printed_part(f"hip_bumper_{'F' if sx>0 else 'B'}", "torso",
                             box_shell(14, 96, 48, 2.0, 0.8), (sx * 42, 0, L - 6),
                             PROFILE_IMPACT_PETG))


def _leg_common(r: LumpedRobot, L: float, s: int, tag: str):
    g = f"leg_{tag}"
    r.add(C.printed_part(f"hip_hub_{tag}", g, cylinder(21, HUB_T, "y"), (0, s * LEG_Y, L),
                         PROFILE_STRUCT_PETG))
    r.add(C.bought(f"horn_{tag}", g, D(HORN["mass_g"]), cylinder(12.5, 7, "y"),
                   (0, s * (HORN_FACE - 3.5), L), "UNVERIFIED"))
    r.add(C.solid_part(f"shaft_M8_{tag}", g, cylinder(4, 34, "y"), (0, s * (YOKE_Y - 2), L),
                       "STEEL", "STANDARD"))
    r.add(C.bought(f"c168_{tag}", g, D(C168["mass_g"]), box(10.6, 6.4, 19.8),
                   (0, s * LEG_Y, 24), "UNVERIFIED"))
    r.add(C.bought(f"fasteners_{tag}", g, 8.0, box(20, 20, 20), (0, s * LEG_Y, 80), "ASSUMED"))
    r.add(C.bought(f"switch_wire_{tag}", g, 6.0, box(4, 4, 380), (0, s * LEG_Y, 240), "ASSUMED"))


def _foot(r, s, tag, length, width, y_c, extra_g=0.0, extra_name=None):
    g = f"leg_{tag}"
    r.add(C.printed_part(f"foot_frame_{tag}", g, box_shell(length - 20, width - 6, 24, 2.5, 0.45),
                         (0, s * y_c, 28), PROFILE_STRUCT_PETG))
    r.add(C.printed_part(f"foot_shoe_{tag}", g, box_shell(length, width, 9, 2.0, 0.7),
                         (0, s * y_c, 5), PROFILE_IMPACT_PETG))
    r.add(C.printed_part(f"foot_socket_{tag}", g, box_shell(32, 26, 42, 3.0, 1.0),
                         (0, s * LEG_Y, 61), PROFILE_STRUCT_PETG))
    if extra_g:
        r.add(C.bought(f"{extra_name}_{tag}", g, extra_g, box(length, width, 6),
                       (0, s * y_c, 3), "TO_BUY"))


# ---------------------------------------------------------------------------
def concept_A() -> Concept:
    """KEEL: Al tube legs, battery in a keel below the hips, lateral rocking."""
    L = 450.0
    k = Concept("A", "Keel Rocker", L, LEG_Y, 70.0, 250.0, 12.0, "rock",
                "lateral rocking (single-circle rocker feet)",
                "16x1 mm aluminium tube + printed PETG hub/foot nodes",
                "battery low in a keel between the legs, below the hip axis")
    r = LumpedRobot("A")
    _hip_module(r, L)
    hb_bottom = L - 6 - 33
    keel_top, keel_bot = hb_bottom, 235.0
    kz = (keel_top + keel_bot) / 2
    r.add(C.printed_part("keel", "torso", box_shell(112, 44, keel_top - keel_bot, 2.5, 0.5),
                         (0, 0, kz), PROFILE_STRUCT_PETG))
    bl, bw, bt = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    r.add(C.bought("battery", "torso", D(BATTERY_2S["mass_g"]), box(bl, bt, bw),
                   (0, 0, keel_bot + 3 + bw / 2), "UNVERIFIED"))
    r.add(C.bought("ubec", "torso", D(UBEC["mass_g"]), box(50, 16, 30), (0, 0, 315), "UNVERIFIED"))
    r.add(C.bought("buck5v", "torso", D(BUCK_5V["mass_g"]), box(45, 14, 21), (0, 0, 355), "UNVERIFIED"))
    r.add(C.bought("wiring_torso", "torso", 50.0, box(60, 30, 150), (0, 0, 380), "ASSUMED"))
    top = 750.0
    head_h = 46.0
    mast_bot, mast_top = L + 33, top - head_h
    r.add(C.printed_part("mast", "torso", box_shell(22, 16, mast_top - mast_bot, 1.6, 1.0),
                         (0, 0, (mast_bot + mast_top) / 2), PROFILE_STIFF_PLA))
    r.add(C.printed_part("head", "torso", box_shell(56, 72, head_h, 2.0, 0.9),
                         (0, 0, top - head_h / 2), PROFILE_IMPACT_PETG))
    r.add(C.bought("esp32", "torso", D(ESP32_BOARD["mass_g"]), box(13, 28.5, 55),
                   (0, 0, top - head_h / 2), "UNVERIFIED"))
    r.add(C.bought("estop", "torso", D(ESTOP["mass_g"]), cylinder(16, 45, "x"),
                   (-28 - 12, 0, top - head_h / 2), "UNVERIFIED"))
    r.add(C.bought("led", "torso", D(LED["mass_g"]), box(10, 10, 10), (20, 0, top), "UNVERIFIED"))
    for s, tag in ((+1, "L"), (-1, "R")):
        _leg_common(r, L, s, tag)
        r.add(C.printed_part(f"hub_socket_{tag}", f"leg_{tag}", box_shell(28, 22, 38, 3.0, 1.0),
                             (0, s * LEG_Y, L - 21 - 15), PROFILE_STRUCT_PETG))
        t_top, t_bot = L - 25, 62.0
        r.add(C.solid_part(f"tube_{tag}", f"leg_{tag}", tube(8, 7, t_top - t_bot),
                           (0, s * LEG_Y, (t_top + t_bot) / 2), "AL6063", "UNVERIFIED"))
        _foot(r, s, tag, 170.0, 70.0, LEG_Y + 14)  # matches rocker design (outboard shift)
    k.robot = r
    return k


def concept_B() -> Concept:
    """GLIDER: printed truss legs, battery high on a torso tower, shuffling."""
    L = 450.0
    k = Concept("B", "Tower Glider", L, LEG_Y, 74.0, 380.0, 8.0, "unload",
                "shuffling on dual-zone soles (PTFE inner skid + rubber stance pad)",
                "fully printed PLA truss legs, 2 segments per leg, PETG splice",
                "battery high on a torso tower (~280 mm above the hip axis)")
    r = LumpedRobot("B")
    _hip_module(r, L)
    tow_bot, tow_top = L + 33, 712.0
    r.add(C.printed_part("tower", "torso", box_shell(70, 100, tow_top - tow_bot, 2.4, 0.6),
                         (0, 0, (tow_bot + tow_top) / 2), PROFILE_STIFF_PLA))
    r.add(C.printed_part("top_deck", "torso", box_shell(84, 120, 14, 2.4, 1.0), (0, 0, tow_top + 7),
                         PROFILE_STRUCT_PETG))
    bl, bw, bt = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    r.add(C.bought("battery", "torso", D(BATTERY_2S["mass_g"]), box(bw, bl, bt),
                   (0, 0, tow_top + 14 + bt / 2), "UNVERIFIED"))
    r.add(C.printed_part("battery_cover", "torso", box_shell(84, 120, 10, 1.6, 0.8),
                         (0, 0, 745), PROFILE_LIGHT_PLA))
    r.add(C.bought("ubec", "torso", D(UBEC["mass_g"]), box(16, 50, 30), (20, 0, 660), "UNVERIFIED"))
    r.add(C.bought("buck5v", "torso", D(BUCK_5V["mass_g"]), box(14, 45, 21), (20, 0, 620), "UNVERIFIED"))
    r.add(C.bought("esp32", "torso", D(ESP32_BOARD["mass_g"]), box(13, 28.5, 55), (-30, 0, 580),
                   "UNVERIFIED"))
    r.add(C.bought("estop", "torso", D(ESTOP["mass_g"]), cylinder(16, 45, "x"), (-45, 0, 690),
                   "UNVERIFIED"))
    r.add(C.bought("led", "torso", D(LED["mass_g"]), box(10, 10, 10), (40, 0, 748), "UNVERIFIED"))
    r.add(C.bought("wiring_torso", "torso", 50.0, box(60, 60, 200), (0, 0, 600), "ASSUMED"))
    for sx in (+1, -1):
        r.add(C.printed_part(f"tower_bumper_{'F' if sx>0 else 'B'}", "torso",
                             box_shell(14, 100, 60, 2.0, 0.8), (sx * 43, 0, 640), PROFILE_IMPACT_PETG))
    for s, tag in ((+1, "L"), (-1, "R")):
        _leg_common(r, L, s, tag)
        lt, lb = L - 21, 62.0
        r.add(C.printed_part(f"truss_{tag}", f"leg_{tag}", box_shell(30, 22, lt - lb, 2.2, 0.55),
                             (0, s * LEG_Y, (lt + lb) / 2), PROFILE_STIFF_PLA))
        r.add(C.printed_part(f"splice_{tag}", f"leg_{tag}", box_shell(36, 28, 44, 3.0, 1.0),
                             (0, s * LEG_Y, (lt + lb) / 2), PROFILE_STRUCT_PETG))
        _foot(r, s, tag, 200.0, 74.0, LEG_Y, extra_g=6.0, extra_name="ptfe_rubber_soles")
    k.robot = r
    return k


def concept_C() -> Concept:
    """FOLDER: printed shell legs, battery just above the hips, folding foot."""
    L = 450.0
    k = Concept("C", "Shell Folder", L, LEG_Y, 70.0, 250.0, 12.0, "unload",
                "spring-loaded folding sole, timed by a hip slip-clutch + Bowden cable; "
                "small rocking only unloads the swing foot",
                "printed PETG clamshell (monocoque) legs, 2 halves x 2 segments",
                "battery directly above the hip axis (mid height)")
    r = LumpedRobot("C")
    _hip_module(r, L)
    bl, bw, bt = D(BATTERY_2S["l"]), D(BATTERY_2S["w"]), D(BATTERY_2S["t"])
    bay_z = L + 33 + 20
    r.add(C.printed_part("battery_bay", "torso", box_shell(118, 64, 34, 2.5, 0.8), (0, 0, bay_z),
                         PROFILE_STRUCT_PETG))
    r.add(C.bought("battery", "torso", D(BATTERY_2S["mass_g"]), box(bl, bw, bt), (0, 0, bay_z),
                   "UNVERIFIED"))
    deck_bot, deck_top = bay_z + 17, 660.0
    r.add(C.printed_part("electronics_deck", "torso",
                         box_shell(90, 100, deck_top - deck_bot, 2.0, 0.55),
                         (0, 0, (deck_bot + deck_top) / 2), PROFILE_LIGHT_PLA))
    r.add(C.printed_part("head", "torso", box_shell(60, 80, 88, 2.0, 0.7), (0, 0, 705),
                         PROFILE_IMPACT_PETG))
    r.add(C.bought("ubec", "torso", D(UBEC["mass_g"]), box(16, 50, 30), (20, 0, 560), "UNVERIFIED"))
    r.add(C.bought("buck5v", "torso", D(BUCK_5V["mass_g"]), box(14, 45, 21), (20, 0, 600), "UNVERIFIED"))
    r.add(C.bought("esp32", "torso", D(ESP32_BOARD["mass_g"]), box(13, 28.5, 55), (-30, 0, 625),
                   "UNVERIFIED"))
    r.add(C.bought("estop", "torso", D(ESTOP["mass_g"]), cylinder(16, 45, "x"), (-45, 0, 715),
                   "UNVERIFIED"))
    r.add(C.bought("led", "torso", D(LED["mass_g"]), box(10, 10, 10), (30, 0, 749), "UNVERIFIED"))
    r.add(C.bought("wiring_torso", "torso", 50.0, box(60, 60, 150), (0, 0, 560), "ASSUMED"))
    for sx in (+1, -1):
        r.add(C.printed_part(f"deck_bumper_{'F' if sx>0 else 'B'}", "torso",
                             box_shell(14, 100, 60, 2.0, 0.8), (sx * 52, 0, 600), PROFILE_IMPACT_PETG))
    for s, tag in ((+1, "L"), (-1, "R")):
        _leg_common(r, L, s, tag)
        lt, lb = L - 21, 62.0
        r.add(C.printed_part(f"shell_{tag}", f"leg_{tag}", box_shell(36, 26, lt - lb, 2.0, 1.0),
                             (0, s * LEG_Y, (lt + lb) / 2), PROFILE_IMPACT_PETG))
        r.add(C.printed_part(f"clutch_drum_{tag}", f"leg_{tag}", cylinder(16, 8, "y"),
                             (0, s * (YOKE_Y - 9), L), PROFILE_STRUCT_PETG))
        r.add(C.bought(f"bowden_{tag}", f"leg_{tag}", 14.0, box(5, 5, 400), (0, s * LEG_Y, 250),
                       "TO_BUY"))
        _foot(r, s, tag, 170.0, 70.0, LEG_Y, extra_g=8.0, extra_name="fold_hinge_spring")
    k.robot = r
    return k


CONCEPTS = {"A": concept_A, "B": concept_B, "C": concept_C}
