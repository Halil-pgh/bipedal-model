"""Adds the shared sub-assemblies (hip module, feet, head) to an Assembly."""
from __future__ import annotations

import build123d as bd
from build123d import Plane

from common.cad import engrave, mirror_y
from common.params import (DENSITY_G_CM3, PROFILE_FRAME_PETG, PROFILE_IMPACT_PETG,
                           PROFILE_LIGHT_PLA, PROFILE_STRUCT_PETG, PROFILE_TREAD_TPU)
from designs.assembly import COLORS, Assembly, Item, Lumped
from designs.shared import foot as F
from designs.shared import head as H
from designs.shared import hip
from designs.shared import layout as Lo
from parts.boards import esp32, mpu6050
from parts.dimensions import (BEARING_608, C168, ESP32_BOARD, ESTOP, HORN, LED,
                              MPU6050, SERVO)
from parts.mechanical import bearing_608, m8_bolt, m8_nyloc
from parts.power import estop, led
from parts.servo import horn, servo
from parts.switch import c168

D = lambda d: float(d.value)  # noqa: E731
L = Lo.L
SIDES = (("L", 1), ("R", -1))


def _side(shape, s):
    return shape if s > 0 else mirror_y(shape)


def _rot_out(s):
    """Print rotation putting the outboard (+-y) face on the bed."""
    return (-90, 0, 0) if s > 0 else (90, 0, 0)


def _rot_in(s):
    return (90, 0, 0) if s > 0 else (-90, 0, 0)


def add_hip_module(asm: Assembly, sk: hip.Socket, tag: str):
    asm.add(Item("hip_block", hip.hip_block(), "torso", "printed", PROFILE_FRAME_PETG,
                 color=COLORS["struct"], print_rot=(0, 0, 0), explode=(0, 0, 0),
                 note="servos slide in from the sides; 8 ear inserts + 4 top + 4 bottom + 4 yoke + 4 bumper inserts"))
    yk = hip.yoke(sk.stop_hw)
    ad = hip.horn_adapter()
    hb = hip.hub(sk)
    spc = hip.spacer()
    for t, s in SIDES:
        g = f"leg_{t}"
        yks = engrave(_side(yk, s), f"STOP {Lo.HIP_STOP_DEG:.0f}", (0, s * Lo.YOKE_OUT_Y, L - 20), (0, s, 0),
                      (-s, 0, 0), size=3.5, depth=0.5)
        asm.add(Item(f"yoke_{t}", yks, "torso", "printed", PROFILE_FRAME_PETG,
                     color=COLORS["struct"], print_rot=_rot_out(s), explode=(0, s * 70, 0),
                     note=f"608 seat + hard stops at +-{Lo.HIP_STOP_DEG:.0f} deg; sacrificial in side falls",
                     stl_name=f"yoke_{tag}_{t}"))
        asm.add(Item(f"horn_adapter_{t}", _side(ad, s), g, "printed", PROFILE_STRUCT_PETG,
                     color=COLORS["struct"], print_rot=_rot_out(s), explode=(0, s * 30, 0),
                     note="carries the horn bolt pattern (reprint after horn measured)",
                     stl_name="horn_adapter"))
        asm.add(Item(f"hub_{t}", _side(hb, s), g, "printed", PROFILE_STRUCT_PETG,
                     color=COLORS["struct"], print_rot=_rot_in(s), explode=(0, s * 45, 0),
                     note="M8 head captured between hub and adapter", stl_name=f"hub_{tag}"))
        asm.add(Item(f"spacer_{t}", _side(spc, s), g, "printed", PROFILE_STRUCT_PETG,
                     color=COLORS["struct"], print_rot=_rot_out(s), explode=(0, s * 95, 0),
                     stl_name="spacer"))
        # purchased
        sv = servo().moved(bd.Location(Plane(origin=(0, s * Lo.SERVO_BOT_Y, L), x_dir=(0, 0, 1),
                                             z_dir=(0, s, 0))))
        asm.add(Item(f"servo_{t}", sv, "torso", "bought", mass_g=D(SERVO["mass_g"]),
                     color=COLORS["servo"], explode=(0, s * 15, 0), source="DATASHEET"))
        hn = horn().moved(bd.Location(Plane(origin=(0, s * Lo.HORN_IN_Y, L), x_dir=(1, 0, 0),
                                            z_dir=(0, s, 0))))
        asm.add(Item(f"horn_{t}", hn, g, "bought", mass_g=D(HORN["mass_g"]), color=COLORS["alu"],
                     explode=(0, s * 22, 0), source="UNVERIFIED"))
        br = bearing_608().moved(bd.Location(Plane(origin=(0, s * Lo.BRG_IN_Y, L), x_dir=(1, 0, 0),
                                                   z_dir=(0, s, 0))))
        asm.add(Item(f"bearing_{t}", br, "torso", "bought", mass_g=D(BEARING_608["mass_g"]),
                     color=COLORS["steel"], explode=(0, s * 80, 0), source="UNVERIFIED"))
        bolt = m8_bolt(50.0).moved(bd.Location(Plane(origin=(0, s * (Lo.HUB_IN_Y + 5.3), L),
                                                     x_dir=(1, 0, 0), z_dir=(0, s, 0))))
        asm.add(Item(f"m8_bolt_{t}", bolt, g, "hardware", mass_g=24.0, color=COLORS["steel"],
                     explode=(0, s * 120, 0), source="STANDARD", check=False,
                     note="ISO 4014 M8x50 (plain shank in the bearing)"))
        nut = m8_nyloc().moved(bd.Location(Plane(origin=(0, s * hip.spacer_end_y(), L), x_dir=(1, 0, 0),
                                                 z_dir=(0, s, 0))))
        asm.add(Item(f"m8_nyloc_{t}", nut, g, "hardware", mass_g=5.0, color=COLORS["steel"],
                     explode=(0, s * 110, 0), source="STANDARD"))
    for sx, t in ((1, "F"), (-1, "B")):
        asm.add(Item(f"hip_bumper_{t}", hip.hip_bumper(sx), "torso", "printed", PROFILE_IMPACT_PETG,
                     color=COLORS["impact"], print_rot=(0, -90 * sx, 0), explode=(sx * 40, 0, 0),
                     note="sacrificial crush zone", stl_name="hip_bumper"))
    imu_x = (Lo.IMU_X0 + Lo.IMU_X1) / 2
    asm.add(Item("imu", mpu6050().moved(bd.Location((imu_x, 0, Lo.HB_Z1 - 2.2))), "torso", "bought",
                 mass_g=D(MPU6050["mass_g"]), color=COLORS["pcb"], explode=(0, 0, 30), source="UNVERIFIED"))
    asm.lumped += [Lumped("fasteners_hip", "torso", 30.0, (0, 0, L)),
                   Lumped("wiring_torso", "torso", 50.0, (0, 0, L + 60))]


def add_feet(asm: Assembly, rk: F.Rocker, sk: hip.Socket, tag: str):
    fr = F.frame(rk, sk)
    sh = F.shoe(rk)
    delta = D(C168["pretravel"]) + 0.5 * D(C168["overtravel"])
    sw = c168(pressed=delta).moved(F.switch_location(rk))
    for t, s in SIDES:
        g = f"leg_{t}"
        frs = engrave(_side(fr, s), f"{tag}{t}", (40.0, s * (rk.y_in + rk.y_out) / 2 - s * 6, rk.z_top + 7.0),
                      (0, 0, 1), (1, 0, 0), size=6)
        asm.add(Item(f"foot_frame_{t}", frs, g, "printed", PROFILE_FRAME_PETG,
                     color=COLORS["struct"], print_rot=(0, 0, 0), explode=(0, 0, -40),
                     note="socket + switch housing + M3 set-screw hard stop", stl_name=f"foot_frame_{tag}_{t}"))
        asm.add(Item(f"shoe_{t}", _side(sh, s), g, "printed", PROFILE_IMPACT_PETG,
                     color=COLORS["impact"], print_rot=_rot_out(s), explode=(0, 0, -80),
                     note=f"rocker sole R={rk.R:.0f} r_s={rk.r_s:.0f}; sacrificial; hinged at outer edge",
                     stl_name=f"shoe_{tag}_{t}"))
        if F.tread_t(rk) > 0:
            tr = F.tread(rk)
            asm.add(Item(f"tread_{t}", _side(tr, s), g, "printed", PROFILE_TREAD_TPU,
                         color=COLORS["tread"], print_rot=(0, 0, 0), explode=(0, 0, -110),
                         note=f"{F.tread_t(rk):.1f} mm TPU lattice under the shoe (glued); outer face = rocker",
                         stl_name=f"tread_{tag}_{t}"))
            # skin: TREAD_SKIN mm of silicone over the bottom face (area ~ volume / thickness)
            skin_g = DENSITY_G_CM3["SILICONE"] * 1e-3 * F.TREAD_SKIN * tr.volume / F.tread_t(rk)
            asm.lumped.append(Lumped(f"tread_skin_{t}", g, skin_g, (0.0, s * (rk.y_in + rk.y_out) / 2, 1.0),
                                     note=f"ASSUMED {F.TREAD_SKIN} mm silicone skin"))
        if getattr(rk, "ballast_g", 0.0) > 0:
            # on the shoe's cell floor; +3 mm: the plate follows the sole, which curves up to the ends
            asm.lumped.append(Lumped(f"ballast_{t}", g, rk.ballast_g,
                                     (0.0, s * (rk.y_in + rk.y_out) / 2, rk.tread + rk.skin + 4.0),
                                     note="ASSUMED steel ballast: 2 mm plate rolled to the sole, or steel shot in epoxy"))
        asm.add(Item(f"switch_{t}", _side(sw, s), g, "bought", mass_g=D(C168["mass_g"]),
                     color=COLORS["switch"], explode=(0, 0, -20), source="UNVERIFIED"))
        asm.lumped += [Lumped(f"fasteners_{t}", g, 8.0, (0, s * Lo.LEG_Y, 60.0)),
                       Lumped(f"switch_wire_{t}", g, 6.0, (0, s * Lo.LEG_Y, 240.0))]


def add_head(asm: Assembly, h: H.HeadDims, mount_holes, label, wire_hole=(0.0, 0.0), lid_battery=False):
    asm.add(Item("head", H.head_body(h, mount_holes, label, wire_hole), "torso", "printed",
                 PROFILE_IMPACT_PETG, color=COLORS["impact"], print_rot=(0, 0, 0), explode=(0, 0, 60),
                 note="electronics bay; USB opening in -y wall"))
    asm.add(Item("head_lid", H.head_lid(h, battery_rails=lid_battery), "torso", "printed",
                 PROFILE_IMPACT_PETG, color=COLORS["impact"], print_rot=(0, 0, 0), explode=(0, 0, 110),
                 note="e-stop guard + carry/tether handle; first impact point in falls (sacrificial)"))
    asm.add(Item("led_dome", H.led_dome(h), "torso", "printed", PROFILE_LIGHT_PLA,
                 color=COLORS["led"], print_rot=(0, 0, 0), explode=(0, 0, 140),
                 note="print in natural/white PLA (diffuser)"))
    asm.add(Item("perfboard", H.perfboard(h), "torso", "bought", mass_g=12.0, color=COLORS["pcb"],
                 explode=(-30, 0, 60), source="UNVERIFIED", note="40x60 prototype board + female headers"))
    asm.add(Item("esp32", esp32(pins=False).moved(H.esp32_location(h)), "torso", "bought",
                 mass_g=D(ESP32_BOARD["mass_g"]), color=COLORS["pcb"], explode=(-10, 0, 60),
                 source="UNVERIFIED"))
    lx, ly, lz = H.led_location(h)
    asm.add(Item("led", led().moved(bd.Location((lx, ly, H.led_base_z(h) + 0.6))), "torso", "bought",
                 mass_g=D(LED["mass_g"]), color=COLORS["led"], explode=(0, 0, 130), source="UNVERIFIED",
                 check=False))
    if h.estop_top:
        ex, ey = H.estop_xy(h)
        asm.add(Item("estop", estop().moved(bd.Location((ex, ey, h.lid_z1))), "torso", "bought",
                     mass_g=D(ESTOP["mass_g"]), color=COLORS["red"], explode=(0, 0, 150), source="UNVERIFIED"))
