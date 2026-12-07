"""MJCF generator for the biped simulation.

Everything physical comes from the build pipeline, nothing is typed here:

  * masses, CoMs, inertias, joint placement, limits, servo effort/speed:
    out/<v>/urdf/biped_<v>.urdf  (CAD-derived, written by build.py)
  * rocker sole geometry (R, y_in, y_out, r_s, length): out/<v>/results.json,
    evaluated with the same formula the CAD uses (designs.shared.foot.Rocker
    .z_bottom). The sole collider is the convex hull of that analytic
    surface, so the contact geometry is exact to the grid chord error
    (< 0.02 mm at the default grid), not a CAD tessellation.
  * visual meshes: out/<v>/urdf/meshes/*.stl.

Contact model (contype / conaffinity bits):
  floor  <-> soles       walking contact
  floor  <-> torso hull  only touches when the robot has fallen
  floor  <-> leg tubes   capsules fitted to the leg STL's tube (falls only)
  sole / tube L <-> sole / tube R   the legs cannot pass through each other
  The soles are the only parts that touch the floor while walking, so the foot
  switch (sim.hardware) sees exactly the sole contacts.

Simulation-only parameters (floor friction, contact softness, time step) are
in SimParams; they are ASSUMPTIONS until measured (docs/MEASUREMENT_CHECKLIST.md
section 6 gives the friction test).

Run ``.venv/bin/python -m sim.model --variant A`` to write out/A/mjcf/biped_A.xml,
which also opens in MuJoCo's standalone viewer (python -m mujoco.viewer --mjcf=...).
"""
from __future__ import annotations

import argparse
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


@dataclass
class SimParams:
    # ---- environment (ASSUMPTIONS until the inclined-plane test, checklist 6) ----
    mu: float = 0.5               # sole-floor Coulomb friction. Derivation needs >= 0.11 (nominal) / 0.17 (recovery)
    torsion: float = 0.002        # m, torsional (yaw) friction of the contact patch; see sim.contact
    slope_deg: float = 0.0        # floor slope, + = uphill when walking in +x
    # ---- test rig ----
    # 'free'     : 6-DOF floating torso (the real robot)
    # 'frontal'  : torso restricted to y, z, roll (the derivation's frontal model)
    # 'sagittal' : torso restricted to x, z, pitch (the derivation's sagittal model)
    rig: str = "free"
    rig_damping: float = 0.0      # N m s/rad on the rig's hinge (test only: lets static poses settle)
    # ---- numerics ----
    timestep: float = 0.0005      # s
    solref: tuple = (0.004, 1.0)  # contact time constant (s), damping ratio. Stiff, critically damped
    solimp: tuple = (0.95, 0.99, 0.001)
    sole_grid: tuple = (41, 15)   # (n_x, n_y) sample points on each sole
    # ---- servo extras not in the URDF (ASSUMPTIONS, see sim/hardware.py) ----
    armature: float = 0.0         # reflected rotor inertia, kg m^2 (DS3235 value unknown)


@dataclass
class Robot:
    """Everything the runtime needs besides the MjModel."""
    key: str
    xml: str
    results: dict
    urdf_path: Path
    L: float                      # hip height above ground, neutral pose (m)
    leg_y: float                  # |y| of each leg plane (m)
    q_limit: float                # hip hard stop (rad)
    stall: float                  # servo stall torque (N m)
    w0: float                     # servo no-load speed (rad/s)
    sole_pts: dict                # 'L'/'R' -> (n,3) sole sample points in the LEG frame (m)
    imu_pos: tuple                # IMU site in the torso frame (m)


def _rocker_from_results(rk: dict):
    from designs.shared.foot import Rocker
    return Rocker(R=rk["R_mm"], y_in=rk["y_in_mm"], y_out=rk["y_out_mm"],
                  r_s=rk["r_s_mm"], length=rk["length_mm"])


def sole_points(rk: dict, side: str, leg_y_mm: float, L_mm: float, grid=(41, 15)):
    """Sample the rocker sole of one foot (designs.shared.foot.Rocker.z_bottom)
    and close it with a flat top at z_top, in the LEG frame, metres."""
    rocker = _rocker_from_results(rk)
    nx, ny = grid
    xs = np.linspace(-rocker.length / 2, rocker.length / 2, nx)
    ys = np.linspace(rocker.y_in, rocker.y_out, ny)
    pts = [(x, y, rocker.z_bottom(x, y)) for x in xs for y in ys]
    zt = rk.get("z_top_mm", rocker.z_top)
    for x in (xs[0], xs[-1]):
        for y in (ys[0], ys[-1]):
            pts.append((x, y, zt))
    P = np.array(pts)
    s = 1.0 if side == "L" else -1.0
    P[:, 1] = s * P[:, 1] - s * leg_y_mm      # mirror right foot, shift to leg frame
    P[:, 2] -= L_mm
    return P * 1e-3


def _stl_vertices(path: Path) -> np.ndarray:
    """Vertices (n, 3) of a binary STL, in the file's units."""
    import struct
    b = path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    tri = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return tri["v"].reshape(-1, 3).astype(float)


def leg_tube(stl: Path, L_mm: float, r_max_mm: float = 9.0):
    """Capsule (radius, z_top, z_bottom), mm in the leg frame, around the leg tube of the
    leg STL. The tube is the only geometry within r_max_mm of the leg axis between 10 %
    and 90 % of the leg length, so it is found without knowing the variant's part list."""
    V = _stl_vertices(stl)
    r = np.hypot(V[:, 0], V[:, 1])
    band = (V[:, 2] < -0.1 * L_mm) & (V[:, 2] > -0.9 * L_mm) & (r < r_max_mm)
    return float(r[band].max()), float(V[band, 2].max()), float(V[band, 2].min())


def _parse_urdf(path: Path):
    root = ET.parse(path).getroot()
    links, joints = {}, {}
    for ln in root.findall("link"):
        ine = ln.find("inertial")
        I = ine.find("inertia").attrib
        links[ln.get("name")] = dict(
            com=[float(v) for v in ine.find("origin").get("xyz").split()],
            mass=float(ine.find("mass").get("value")),
            I={k: float(v) for k, v in I.items()},
            mesh=ln.find("visual/geometry/mesh").get("filename"),
        )
    for j in root.findall("joint"):
        lim = j.find("limit").attrib
        joints[j.get("name")] = dict(
            parent=j.find("parent").get("link"), child=j.find("child").get("link"),
            xyz=[float(v) for v in j.find("origin").get("xyz").split()],
            axis=j.find("axis").get("xyz"),
            lower=float(lim["lower"]), upper=float(lim["upper"]),
            effort=float(lim["effort"]), velocity=float(lim["velocity"]),
        )
    return links, joints


def _fmt(a):
    return " ".join(f"{v:.6g}" for v in a)


def build(variant: str = "A", p: SimParams | None = None) -> Robot:
    p = p or SimParams()
    out = ROOT / "out" / variant
    res = json.loads((out / "results.json").read_text())
    urdf = out / "urdf" / f"biped_{variant}.urdf"
    links, joints = _parse_urdf(urdf)

    from designs.shared import layout as Lo
    L_mm = Lo.L
    leg_y = abs(joints["hip_L"]["xyz"][1])
    rk = res["rocker"]
    soles = {s: sole_points(rk, s, leg_y * 1e3, L_mm, p.sole_grid) for s in "LR"}
    # IMU: MPU6050 pocket on the hip-block top face, centred in y (designs/shared/layout.py)
    imu = ((Lo.IMU_X0 + Lo.IMU_X1) / 2e3, 0.0, (Lo.HB_Z1 - L_mm) / 1e3)

    def inertial(ln):
        I = ln["I"]
        return (f'<inertial pos="{_fmt(ln["com"])}" mass="{ln["mass"]:.6g}" '
                f'fullinertia="{I["ixx"]:.6e} {I["iyy"]:.6e} {I["izz"]:.6e} '
                f'{I["ixy"]:.6e} {I["ixz"]:.6e} {I["iyz"]:.6e}"/>')

    sl = math.radians(p.slope_deg)
    floor_quat = (math.cos(-sl / 2), 0.0, math.sin(-sl / 2), 0.0)  # +slope rises along +x

    mu = p.mu
    # the MJCF is written to out/<v>/mjcf/; meshes are referenced relative to the URDF
    meshdir = "../urdf"
    legs_xml = []
    for side, col in (("L", "0.80 0.82 0.85 1"), ("R", "0.80 0.82 0.85 1")):
        j = joints[f"hip_{side}"]
        ln = links[f"leg_{side}"]
        r_t, z0_t, z1_t = leg_tube(urdf.parent / ln["mesh"], L_mm)
        legs_xml.append(f'''
      <body name="leg_{side}" pos="{_fmt(j["xyz"])}">
        <joint name="hip_{side}" type="hinge" axis="{j["axis"]}" range="{j["lower"]:.6g} {j["upper"]:.6g}"
               armature="{p.armature:.6g}" limited="true"/>
        {inertial(ln)}
        <geom name="leg_{side}_vis" type="mesh" mesh="leg_{side}" class="visual" rgba="{col}"/>
        <geom name="sole_{side}" type="mesh" mesh="sole_{side}" class="sole"/>
        <geom name="tube_{side}" type="capsule" size="{r_t / 1e3:.6g}" fromto="0 0 {z0_t / 1e3:.6g} 0 0 {z1_t / 1e3:.6g}"
              contype="3" conaffinity="2" group="3" rgba="0.2 0.8 0.2 0.3"/>
      </body>''')

    tor = links["torso"]
    root = {
        "free": '<freejoint name="root"/>',
        "frontal": '<joint name="rig_y" type="slide" axis="0 1 0" limited="false"/>'
                   '<joint name="rig_z" type="slide" axis="0 0 1" limited="false"/>'
                   f'<joint name="rig_roll" type="hinge" axis="1 0 0" limited="false" damping="{p.rig_damping}"/>',
        "sagittal": '<joint name="rig_x" type="slide" axis="1 0 0" limited="false"/>'
                    '<joint name="rig_z" type="slide" axis="0 0 1" limited="false"/>'
                    f'<joint name="rig_pitch" type="hinge" axis="0 1 0" limited="false" damping="{p.rig_damping}"/>',
    }[p.rig]
    xml = f'''<mujoco model="biped_{variant}">
  <!-- Generated by sim/model.py from {urdf.relative_to(ROOT)} and results.json. Do not edit. -->
  <compiler angle="radian" meshdir="{meshdir}" inertiafromgeom="false" autolimits="true"/>
  <option timestep="{p.timestep}" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <size memory="20M"/>
  <visual>
    <global offwidth="1600" offheight="1000" azimuth="135" elevation="-15"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.6 0.6 0.6"/>
    <map znear="0.01"/>
  </visual>
  <default>
    <default class="visual"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="sole">
      <geom contype="3" conaffinity="2" group="3" condim="4" friction="{mu} {p.torsion} 0.0001"
            solref="{_fmt(p.solref)}" solimp="{_fmt(p.solimp)}" rgba="0.9 0.5 0.1 0.6"/>
    </default>
  </default>
  <asset>
    <mesh name="torso" file="{tor["mesh"]}" scale="0.001 0.001 0.001"/>
    <mesh name="leg_L" file="{links["leg_L"]["mesh"]}" scale="0.001 0.001 0.001"/>
    <mesh name="leg_R" file="{links["leg_R"]["mesh"]}" scale="0.001 0.001 0.001"/>
    <mesh name="sole_L" vertex="{_fmt(soles["L"].ravel())}"/>
    <mesh name="sole_R" vertex="{_fmt(soles["R"].ravel())}"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.22 0.26 0.30" rgb2="0.17 0.20 0.24"
             width="512" height="512" mark="edge" markrgb="0.35 0.40 0.45"/>
    <material name="grid" texture="grid" texrepeat="1 1" texuniform="true" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="1 -1 3" dir="-0.3 0.3 -1" directional="true" diffuse="0.5 0.5 0.5"/>
    <geom name="floor" type="plane" size="0 0 0.05" quat="{_fmt(floor_quat)}" material="grid"
          contype="1" conaffinity="1" friction="{mu} {p.torsion} 0.0001" solref="{_fmt(p.solref)}" solimp="{_fmt(p.solimp)}"/>
    <body name="torso" pos="0 0 {L_mm / 1e3:.6g}">
      {root}
      {inertial(tor)}
      <geom name="torso_vis" type="mesh" mesh="torso" class="visual" rgba="0.30 0.45 0.65 1"/>
      <geom name="torso_hull" type="mesh" mesh="torso" contype="1" conaffinity="0" group="3" rgba="1 0 0 0.2"/>
      <site name="imu" pos="{_fmt(imu)}" size="0.006" rgba="1 0.2 0.2 1"/>{"".join(legs_xml)}
    </body>
  </worldbody>
  <actuator>
    <motor name="servo_L" joint="hip_L" ctrlrange="{-joints["hip_L"]["effort"]:.6g} {joints["hip_L"]["effort"]:.6g}"/>
    <motor name="servo_R" joint="hip_R" ctrlrange="{-joints["hip_R"]["effort"]:.6g} {joints["hip_R"]["effort"]:.6g}"/>
  </actuator>
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
    <jointpos name="q_L" joint="hip_L"/>
    <jointpos name="q_R" joint="hip_R"/>
  </sensor>
</mujoco>
'''
    return Robot(
        key=variant, xml=xml, results=res, urdf_path=urdf, L=L_mm / 1e3, leg_y=leg_y,
        q_limit=joints["hip_L"]["upper"], stall=joints["hip_L"]["effort"],
        w0=joints["hip_L"]["velocity"], sole_pts=soles, imu_pos=imu,
    )


def write(rb: Robot, name: str | None = None) -> Path:
    """Write the MJCF next to the URDF (out/<v>/mjcf/) so relative mesh paths resolve.
    Atomic (temp file + rename), so parallel runs (sim.tune) never read a half-written file."""
    import os
    import tempfile
    d = ROOT / "out" / rb.key / "mjcf"
    d.mkdir(parents=True, exist_ok=True)
    f = d / (name or f"biped_{rb.key}.xml")
    fd, tmp = tempfile.mkstemp(dir=d, suffix=".tmp")
    with os.fdopen(fd, "w") as fh:
        fh.write(rb.xml)
    os.replace(tmp, f)
    return f


_CACHE: dict = {}


def load(variant: str = "A", p: SimParams | None = None):
    """Build, write and compile. Returns (Robot, MjModel). Non-default SimParams go to
    biped_<v>_<hash>.xml, one file per parameter set (gitignored).
    The pair is cached per process: callers share the MjModel and must not modify it
    (each Sim has its own MjData)."""
    import hashlib
    import mujoco
    key = (variant, repr(p or SimParams()))
    if key not in _CACHE:
        rb = build(variant, p)
        default = p is None or p == SimParams()
        name = None if default else f"biped_{variant}_{hashlib.sha1(rb.xml.encode()).hexdigest()[:10]}.xml"
        f = write(rb, name)
        _CACHE[key] = (rb, mujoco.MjModel.from_xml_path(str(f)))
    return _CACHE[key]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--variant", default="A")
    a = ap.parse_args()
    rb, m = load(a.variant)
    f = ROOT / "out" / a.variant / "mjcf" / f"biped_{a.variant}.xml"
    print(f"wrote {f.relative_to(ROOT)}: nbody={m.nbody} nq={m.nq} nu={m.nu} "
          f"mass={sum(m.body_mass):.4f} kg")


if __name__ == "__main__":
    main()
