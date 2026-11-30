"""Hip-module layout shared by all variants, derived from purchased-part
dimensions (parts/dimensions.py). Robot frame, mm, neutral pose.

Lateral stack (left side, y > 0), from the mid-plane outward:
  servo case bottom | servo body | ears | case top | horn | horn adapter |
  leg hub (+ socket) | hub boss | 608 bearing in yoke plate | spacer + nut
"""
from __future__ import annotations

from parts.dimensions import BEARING_608, HORN, SERVO

D = lambda d: float(d.value)  # noqa: E731

L = 450.0                    # hip axis height above ground, legs vertical
TOTAL_HEIGHT_TARGET = 760.0  # top of head/handle (constraint 700..800)

# servo stack
WEB = 6.0                                                   # web between servo bottoms
SERVO_BOT_Y = WEB / 2
EAR_T = D(SERVO["flange_thickness"])
EAR_FACE_Y = SERVO_BOT_Y + D(SERVO["flange_top_z"]) - EAR_T  # inboard face of ears
CASE_TOP_Y = SERVO_BOT_Y + D(SERVO["case_height"])
SHAFT_OFF = D(SERVO["shaft_offset_from_end"])
CASE_LEN = D(SERVO["case_length"])
CASE_W = D(SERVO["case_width"])
CASE_Z1 = L + SHAFT_OFF                    # case end at the shaft (top)
CASE_Z0 = CASE_Z1 - CASE_LEN               # case end away from shaft (bottom)
CASE_ZC = (CASE_Z0 + CASE_Z1) / 2
EAR_Z1 = CASE_ZC + D(SERVO["flange_span"]) / 2
EAR_Z0 = CASE_ZC - D(SERVO["flange_span"]) / 2
EAR_HOLE_Z = (CASE_ZC + D(SERVO["hole_span"]) / 2, CASE_ZC - D(SERVO["hole_span"]) / 2)
EAR_HOLE_X = (D(SERVO["hole_pair_pitch"]) / 2, -D(SERVO["hole_pair_pitch"]) / 2)

HORN_GAP = 0.5
HORN_IN_Y = CASE_TOP_Y + HORN_GAP
HORN_FACE_Y = HORN_IN_Y + D(HORN["hub_h"])
ADAPTER_T = 7.0
HUB_IN_Y = HORN_FACE_Y + ADAPTER_T
HUB_T = 24.0
HUB_OUT_Y = HUB_IN_Y + HUB_T
LEG_Y = (HUB_IN_Y + HUB_OUT_Y) / 2          # leg centre plane |y|
HUB_R = 22.0
ADAPTER_R = 21.0
BOSS_D, BOSS_H = 10.0, 3.0
BRG_IN_Y = HUB_OUT_Y + BOSS_H
BRG_OUT_Y = BRG_IN_Y + D(BEARING_608["B"])
YOKE_IN_Y = HUB_OUT_Y + 2.5
YOKE_T = 8.5
YOKE_OUT_Y = YOKE_IN_Y + YOKE_T

# hip block envelope
HB_X = 30.0
HB_Y = 42.0
HB_Z0 = L - 44.0
HB_Z1 = L + 26.0
HB_TOP_INSERTS = [(22.0, 22.0), (22.0, -22.0), (-22.0, 22.0), (-22.0, -22.0)]
YOKE_TOP_INSERT_X = 17.0
YOKE_SIDE_Y = 36.0          # |y| of yoke-arm screws (top and front/back)
BUMPER_INSERT_Y = 24.0
BUMPER_INSERT_Z = L - 10.0
IMU_X0, IMU_X1 = 7.0, 29.0  # IMU pocket on top face (x range), centred in y
CABLE_HOLE = (-19.0, 0.0, 6.5)  # x, y, radius of vertical cable channel

# hip range (Sec. 4.4): gait +-12..20 deg + torso lean +-10 -> operating +-30
HIP_RANGE_DEG = 30.0
HIP_STOP_DEG = 34.0

# yoke arms
ARM_X0, ARM_X1 = 30.0, 40.0
ARM_ZH = 8.0                # arm half-height about the hip axis
TOP_ARM_Z0, TOP_ARM_Z1 = HB_Z1, HB_Z1 + 10.0
TOP_ARM_X = 22.0            # half-width in x

# upper-structure footprint on hip block top (between yoke top arms)
UPPER_Y = 28.0
