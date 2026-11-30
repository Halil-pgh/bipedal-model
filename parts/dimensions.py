"""Dimensions and masses of every purchased part, each with its source.

Source tags
-----------
``MEASURED``             caliper measurement supplied by the team (none yet).
``DATASHEET:<url>``      manufacturer datasheet or drawing.
``STANDARD:<std>``       international standard dimension (ISO bearing /
                         fastener boundary dimensions). Not part-specific, but
                         not a guess either. (Added tag; see README.)
``UNVERIFIED``           nominal value we could not verify. Every mating
                         feature that depends on one has a fit-test coupon.
                         Retailer listings count as UNVERIFIED and are noted
                         in ``note``.

Units: mm, g, kg*cm (servo torque as printed in the datasheet), V, A, s.

Nothing in the CAD may hard-code a purchased-part dimension; import it from
here. When the team sends a measurement, change the value, set the source to
``MEASURED`` and rebuild.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Dim:
    value: float
    source: str
    note: str = ""

    def __float__(self) -> float:  # allows float(dim)
        return float(self.value)

    @property
    def verified(self) -> bool:
        return not self.source.startswith("UNVERIFIED")


U = "UNVERIFIED"
MEAS = "MEASURED"

DS3235_URL = "https://hajim.rochester.edu/me/sites/kelley/me240/DS3235-270_datasheet.pdf"
ROBOTISTAN_C168_URL = "https://www.robotistan.com/micro-switch-with-pulley-5a-250v-c-168"
SMB_608_URL = (
    "https://www.smbbearings.com/firebrick/ckeditor/plugins/upload/Uploads/Documents/"
    "bearingpdfs/608ZZ-miniature-bearing-8x22x7mm.pdf"
)
DS = f"DATASHEET:{DS3235_URL}"

# ---------------------------------------------------------------------------
# Hip servo candidate: DSSERVO DS3235(SG), standard size, 25T spline.
# Datasheet "DS3235 / DS3235-180 / DS3235-270" (DS SERVO, mirrored by Univ.
# of Rochester ME240). The product photo in it is labelled DS3235SG.
# Resellers also list an SG "Red" variant rated 4.8-6.8 V with different
# torque figures -> the variant actually bought must be checked (checklist).
# ---------------------------------------------------------------------------
SERVO = {
    "case_length": Dim(40.0, DS, "body length, drawing"),
    "case_width": Dim(20.0, DS, "body width, drawing"),
    "case_height": Dim(40.4, DS, "bottom to top of case boss, drawing"),
    "flange_span": Dim(54.5, DS, "ear tip to ear tip, drawing"),
    "hole_span": Dim(49.5, DS, "ear hole centre to centre (along length), drawing"),
    "hole_pair_pitch": Dim(10.0, DS, "two holes per ear, across width, drawing"),
    "flange_top_z": Dim(27.7, DS, "case bottom to top face of ears, drawing"),
    "mass_g": Dim(60.0, DS, "weight"),
    "spline_teeth": Dim(25, DS, "25T spline"),
    "stall_kgcm_5V": Dim(29.0, DS),
    "stall_kgcm_6V": Dim(32.0, DS),
    "stall_kgcm_7V4": Dim(35.0, DS),
    "speed_s60_5V": Dim(0.13, DS, "no-load s/60deg"),
    "speed_s60_6V": Dim(0.12, DS),
    "speed_s60_7V4": Dim(0.11, DS),
    "stall_A_6V": Dim(2.1, DS),
    "stall_A_7V4": Dim(2.3, DS),
    "v_min": Dim(5.0, DS),
    "v_max": Dim(7.4, DS),
    "deadband_us": Dim(2.0, DS),
    # --- not in the datasheet ---
    "shaft_offset_from_end": Dim(10.0, U, "output axis to near case end; typical std servo"),
    "spline_protrusion": Dim(4.0, U, "spline top above case boss"),
    "spline_od": Dim(5.9, U, "25T spline outside diameter"),
    "flange_thickness": Dim(2.5, U),
    "ear_hole_d": Dim(4.5, U, "ear hole/slot width"),
    "boss_d": Dim(13.0, U, "round boss around output on top face"),
}

# Aluminium 25T disc horn (often bundled; else to buy). All UNVERIFIED.
HORN = {
    "disc_od": Dim(25.0, U),
    "disc_t": Dim(3.0, U, "flange plate thickness"),
    "hub_h": Dim(7.0, U, "total height incl. hub over spline"),
    "bolt_circle_d": Dim(16.0, U, "M3 holes on this circle"),
    "n_bolts": Dim(4, U),
    "bolt": Dim(3.0, U, "thread size of horn holes (M3)"),
    "centre_screw": Dim(3.0, U, "M3 centre screw into spline"),
    "mass_g": Dim(10.0, U),
}

# 608ZZ deep-groove ball bearing (boundary dims are ISO 15 standard)
BEARING_608 = {
    "d": Dim(8.0, f"DATASHEET:{SMB_608_URL}", "bore; ISO 15"),
    "D": Dim(22.0, f"DATASHEET:{SMB_608_URL}", "outer diameter; ISO 15"),
    "B": Dim(7.0, f"DATASHEET:{SMB_608_URL}", "width; ISO 15"),
    "mass_g": Dim(12.0, U),
}

# Roller lever micro switch "Mikro Switch Tekerlekli 5A 250V C-168" (owned).
# Only a retailer listing exists -> everything UNVERIFIED; coupon + checklist.
C168 = {
    "body_l": Dim(19.8, U, f"retailer listing {ROBOTISTAN_C168_URL}"),
    "body_h": Dim(10.6, U, "retailer listing"),
    "body_t": Dim(6.4, U, "retailer listing"),
    "lever_l": Dim(14.5, U, "retailer listing"),
    "hole_d": Dim(2.4, U, "retailer listing; fits M2 / 2.2 mm self-tapper"),
    "hole_pitch": Dim(9.5, U, "typical subminiature pitch; not in listing"),
    "hole_from_bottom": Dim(2.9, U, "typical; not in listing"),
    "roller_d": Dim(4.8, U),
    "roller_w": Dim(2.4, U),
    "free_height": Dim(15.0, U, "body bottom to roller top, unpressed"),
    "pretravel": Dim(1.5, U, "roller travel to click"),
    "overtravel": Dim(1.0, U, "safe travel after click"),
    "operating_force_N": Dim(0.5, U),
    "mass_g": Dim(2.0, U),
}

# ESP32-WROOM-32D dev board (owned; maker / pin count unknown) -> envelope.
ESP32_BOARD = {
    "pcb_l": Dim(55.0, U, "38-pin boards ~55, 30-pin ~51.5"),
    "pcb_w": Dim(28.5, U),
    "pcb_t": Dim(1.6, U),
    "height_top": Dim(4.5, U, "module/shield height above PCB"),
    "pin_depth": Dim(8.5, U, "header pins below PCB"),
    "usb_w": Dim(8.0, U, "micro-USB / USB-C receptacle width"),
    "usb_h": Dim(3.5, U),
    "antenna_l": Dim(6.0, U, "PCB antenna overhang end"),
    "mass_g": Dim(10.0, U),
}

# MPU6050 breakout (owned), likely GY-521.
MPU6050 = {
    "pcb_l": Dim(21.0, U),
    "pcb_w": Dim(16.0, U),
    "pcb_t": Dim(1.6, U),
    "hole_d": Dim(3.0, U),
    "hole_pitch": Dim(15.2, U, "two holes along one 21 mm edge"),
    "hole_inset": Dim(2.5, U),
    "mass_g": Dim(2.0, U),
}

# ---------------- candidate parts (not bought) ----------------
BATTERY_2S = {  # 2S 2200 mAh LiPo
    "l": Dim(106.0, U, "typ. 2S2200 retailer listings 104-106"),
    "w": Dim(35.0, U),
    "t": Dim(17.0, U),
    "mass_g": Dim(122.0, U),
}
UBEC = {  # >=10 A buck, set to 6.0 V
    "l": Dim(50.0, U), "w": Dim(30.0, U), "t": Dim(16.0, U), "mass_g": Dim(35.0, U),
}
BUCK_5V = {
    "l": Dim(45.0, U), "w": Dim(21.0, U), "t": Dim(14.0, U), "mass_g": Dim(10.0, U),
}
ESTOP = {  # panel-mount latching mushroom, 22 mm panel hole class
    "panel_hole_d": Dim(22.3, U),
    "head_d": Dim(40.0, U),
    "head_h": Dim(20.0, U),
    "body_depth": Dim(45.0, U, "below panel incl. contact block"),
    "body_w": Dim(32.0, U),
    "mass_g": Dim(35.0, U),
}
LED = {"d": Dim(10.0, U, "10 mm diffused LED"), "mass_g": Dim(1.0, U)}
INSERT_M3 = {  # brass heat-set insert, short
    "hole_d": Dim(4.0, U, "printed hole for the insert"),
    "length": Dim(5.7, U),
}
TUBE_AL16 = {  # leg stock if used
    "od": Dim(16.0, U, "nominal; check stock tolerance"),
    "wall": Dim(1.0, U),
}

# Standard metric hardware (ISO dims)
M3 = {"clear_d": Dim(3.4, "STANDARD:ISO 273 medium"), "head_d": Dim(5.5, "STANDARD:ISO 4762"),
      "head_h": Dim(3.0, "STANDARD:ISO 4762"), "nut_af": Dim(5.5, "STANDARD:ISO 4032"),
      "nyloc_h": Dim(4.0, "STANDARD:ISO 7040")}
M4 = {"clear_d": Dim(4.5, "STANDARD:ISO 273 medium"), "head_d": Dim(7.0, "STANDARD:ISO 4762"),
      "head_h": Dim(4.0, "STANDARD:ISO 4762"), "nut_af": Dim(7.0, "STANDARD:ISO 4032"),
      "nyloc_h": Dim(5.0, "STANDARD:ISO 7040")}
M8 = {"clear_d": Dim(8.4, "STANDARD:ISO 273 fine"), "head_af": Dim(13.0, "STANDARD:ISO 4017"),
      "nyloc_h": Dim(8.0, "STANDARD:ISO 7040")}


ALL_PARTS = {
    "SERVO": SERVO, "HORN": HORN, "BEARING_608": BEARING_608, "C168": C168,
    "ESP32_BOARD": ESP32_BOARD, "MPU6050": MPU6050, "BATTERY_2S": BATTERY_2S,
    "UBEC": UBEC, "BUCK_5V": BUCK_5V, "ESTOP": ESTOP, "LED": LED,
    "INSERT_M3": INSERT_M3, "TUBE_AL16": TUBE_AL16, "M3": M3, "M4": M4, "M8": M8,
}


def unverified() -> list[tuple[str, str, float, str]]:
    """All UNVERIFIED entries as (part, key, value, note)."""
    out = []
    for part, table in ALL_PARTS.items():
        for key, dim in table.items():
            if not dim.verified:
                out.append((part, key, dim.value, dim.note))
    return out


def servo_stall_Nm(volts: float) -> float:
    """Datasheet stall torque at a supply voltage the datasheet lists."""
    key = {5.0: "stall_kgcm_5V", 6.0: "stall_kgcm_6V", 7.4: "stall_kgcm_7V4"}[volts]
    return SERVO[key].value * 9.80665 / 100.0


if __name__ == "__main__":
    for p, k, v, n in unverified():
        print(f"{p:12s} {k:22s} {v:8.2f}  {n}")
