"""MJCF generator for the biped simulation.

Everything physical comes from the build pipeline, nothing is typed here:

  * masses, CoMs, inertias, joint placement, limits, servo effort/speed:
    out/<v>/urdf/biped_<v>.urdf  (CAD-derived, written by build.py)
  * rocker sole geometry (R, y_in, y_out, r_s, length): out/<v>/results.json,
    evaluated with the same formula the CAD uses (designs.shared.rocker.Rocker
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
    ctrl_scale: float = 1.0       # actuator range = ctrl_scale * stall. The two-mass servo (sim.hardware.
                                  # ServoParams) passes gear torques above stall, so sim.world sets 3.
    # ---- real-world mode (sim.world draws these per run; the defaults are the ideal robot) ----
    bump_mm: float = 0.0          # floor bumps: peak height (mm) of a smooth random height field; 0 = plane
    bump_len_m: float = 0.15      # bump size (Gaussian correlation length, m)
    bump_seed: int = 0
    torso_mass_scale: float = 1.0           # torso mass and inertia x this
    torso_com_shift_mm: tuple = (0.0, 0.0, 0.0)
    leg_mass_scale: tuple = (1.0, 1.0)      # (L, R) leg mass and inertia x this
    sole_dz_mm: tuple = (0.0, 0.0)          # (L, R) > 0 lowers that sole: a longer leg
    # ---- design studies, before the CAD is rebuilt ----
    foot_mass_delta_g: float = 0.0          # g added to each foot (< 0: a lighter foot), as a point
                                            # mass 20 mm above the sole bottom under the foot centre
    rocker_override: tuple = ()   # ((key, value), ...) over results.json["rocker"], e.g. (("r_s_mm", 450.0),
                                  # ("length_mm", 220.0)): design studies before the CAD is rebuilt
    # ---- memory ----
    visual: bool = True           # False: no visual meshes, and the torso collider is the convex hull
                                  # computed here (~1/3 of the memory per process; sim.world sets False
                                  # for batch runs, where nothing is drawn)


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
    from designs.shared.rocker import Rocker
    return Rocker(R=rk["R_mm"], y_in=rk["y_in_mm"], y_out=rk["y_out_mm"],
                  r_s=rk["r_s_mm"], length=rk["length_mm"])


def sole_points(rk: dict, side: str, leg_y_mm: float, L_mm: float, grid=(41, 15)):
    """Sample the rocker sole of one foot (designs.shared.rocker.Rocker.z_bottom)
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


_HULLS: dict = {}


def torso_hull_vertices(stl: Path) -> np.ndarray:
    """Vertices (m) of the convex hull of the torso STL: the same collider MuJoCo builds from the
    full mesh, without loading the 88k-vertex mesh. Cached per process."""
    key = (str(stl), stl.stat().st_mtime)
    if key not in _HULLS:
        from scipy.spatial import ConvexHull
        V = np.unique(np.round(_stl_vertices(stl), 4), axis=0)
        _HULLS[key] = V[ConvexHull(V).vertices] * 1e-3
    return _HULLS[key]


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


# Height field of the bumpy floor: x from -8 m to +12 m, y from -8 m to +8 m (the start is at
# the origin; a 30 s run covers well under 8 m in any direction), 30 mm spacing (bumps of 0.1 m
# and up are resolved; finer costs ~2x run time, because the sole meets more height-field prisms).
HF_RX, HF_RY = 10.0, 8.0     # half sizes (m)
HF_CENTER_X = 2.0
HF_DX = 0.03
HF_NX = int(round(2 * HF_RX / HF_DX)) + 1    # columns (along x)
HF_NY = int(round(2 * HF_RY / HF_DX)) + 1    # rows (along y)


def bump_field(p: "SimParams") -> np.ndarray:
    """Normalised (0..1) heights, row-major (rows along y, columns along x), of a smooth random
    floor: Gaussian-filtered white noise with correlation length bump_len_m, scaled so that its
    largest deviation is bump_mm. The 0.3 m around the start are flattened smoothly, so every
    run starts on the same level. Height = (value - 0.5) * 2 * bump_mm about the slope plane."""
    rng = np.random.default_rng(p.bump_seed)
    h = rng.standard_normal((HF_NY, HF_NX))
    kx = np.fft.fftfreq(HF_NX, d=HF_DX) * 2 * np.pi
    ky = np.fft.fftfreq(HF_NY, d=HF_DX) * 2 * np.pi
    KX, KY = np.meshgrid(kx, ky)
    h = np.real(np.fft.ifft2(np.fft.fft2(h) * np.exp(-0.5 * (KX ** 2 + KY ** 2) * p.bump_len_m ** 2)))
    X, Y = np.meshgrid(np.linspace(-HF_RX, HF_RX, HF_NX) + HF_CENTER_X, np.linspace(-HF_RY, HF_RY, HF_NY))
    h *= np.clip((np.hypot(X, Y) - 0.15) / 0.15, 0.0, 1.0)   # flat start pad (r < 0.15 m), blend to 0.3 m
    h /= max(np.abs(h).max(), 1e-12)
    return 0.5 + 0.5 * h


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
    r_s0 = res["rocker"]["r_s_mm"]
    rk = dict(res["rocker"], **dict(p.rocker_override))
    if p.rocker_override:
        if "z_top_mm" not in dict(p.rocker_override):
            rk.pop("z_top_mm", None)          # the CAD value belongs to the old shape
        res = dict(res, rocker=rk)
        if rk["r_s_mm"] != r_s0:
            # sagittal timing penetration (L - r_s)(1 - cos err) for the new radius, without
            # importing analysis.evaluate for err
            cl = dict(res["clearance"])
            cl["sagittal_timing_penetration_mm"] *= (L_mm - rk["r_s_mm"]) / (L_mm - r_s0)
            res = dict(res, clearance=cl)
    soles = {s: sole_points(rk, s, leg_y * 1e3, L_mm, p.sole_grid) for s in "LR"}
    for k, s in enumerate("LR"):
        soles[s][:, 2] -= p.sole_dz_mm[k] * 1e-3
    # IMU: MPU6050 pocket on the hip-block top face, centred in y (designs/shared/layout.py)
    imu = ((Lo.IMU_X0 + Lo.IMU_X1) / 2e3, 0.0, (Lo.HB_Z1 - L_mm) / 1e3)

    def add_point_mass(ln, dm, pt):
        """Link ln with a point mass dm (kg, may be < 0) at pt (m, link frame): parallel-axis
        theorem about the link origin, then back to the new CoM."""
        if not dm:
            return ln
        E = np.eye(3)
        I = ln["I"]
        Ic = np.array([[I["ixx"], I["ixy"], I["ixz"]], [I["ixy"], I["iyy"], I["iyz"]],
                       [I["ixz"], I["iyz"], I["izz"]]])
        m, c, q = ln["mass"], np.array(ln["com"]), np.array(pt)
        IO = Ic + m * (c @ c * E - np.outer(c, c)) + dm * (q @ q * E - np.outer(q, q))
        m2 = m + dm
        c2 = (m * c + dm * q) / m2
        I2 = IO - m2 * (c2 @ c2 * E - np.outer(c2, c2))
        return dict(ln, mass=m2, com=c2.tolist(), I=dict(ixx=I2[0, 0], iyy=I2[1, 1], izz=I2[2, 2],
                                                         ixy=I2[0, 1], ixz=I2[0, 2], iyz=I2[1, 2]))

    def inertial(ln, scale=1.0, shift=(0.0, 0.0, 0.0)):
        """Inertial element; scale multiplies mass and inertia (same shape, other density),
        shift moves the CoM (mm)."""
        I = {k: v * scale for k, v in ln["I"].items()}
        com = [c + d * 1e-3 for c, d in zip(ln["com"], shift)]
        return (f'<inertial pos="{_fmt(com)}" mass="{ln["mass"] * scale:.6g}" '
                f'fullinertia="{I["ixx"]:.6e} {I["iyy"]:.6e} {I["izz"]:.6e} '
                f'{I["ixy"]:.6e} {I["ixz"]:.6e} {I["iyz"]:.6e}"/>')

    sl = math.radians(p.slope_deg)
    floor_quat = (math.cos(-sl / 2), 0.0, math.sin(-sl / 2), 0.0)  # +slope rises along +x
    if p.bump_mm > 0:
        # height field (data filled in load()): heights -A..+A about the slope plane
        A = p.bump_mm * 1e-3
        c, s_ = math.cos(-sl), math.sin(-sl)
        cx = HF_CENTER_X
        floor_pos = (cx * c - A * s_, 0.0, -cx * s_ - A * c)   # R_y(-sl) @ (cx, 0, -A)
        floor_geom = (f'<geom name="floor" type="hfield" hfield="bumps" pos="{_fmt(floor_pos)}" '
                      f'quat="{_fmt(floor_quat)}" material="grid"')
        hfield_asset = (f'<hfield name="bumps" nrow="{HF_NY}" ncol="{HF_NX}" '
                        f'size="{HF_RX} {HF_RY} {2 * A:.6g} 0.05"/>')
    else:
        floor_geom = f'<geom name="floor" type="plane" size="0 0 0.05" quat="{_fmt(floor_quat)}" material="grid"'
        hfield_asset = ""

    mu = p.mu
    # the MJCF is written to out/<v>/mjcf/; meshes are referenced relative to the URDF
    meshdir = "../urdf"
    legs_xml = []
    for side, col in (("L", "0.80 0.82 0.85 1"), ("R", "0.80 0.82 0.85 1")):
        j = joints[f"hip_{side}"]
        ln = links[f"leg_{side}"]
        sg = 1.0 if side == "L" else -1.0
        y_foot = 0.5 * (rk["y_in_mm"] + rk["y_out_mm"]) - leg_y * 1e3      # foot centre, outward of the leg axis
        ln = add_point_mass(ln, p.foot_mass_delta_g * 1e-3, (0.0, sg * y_foot * 1e-3, -(L_mm - 20.0) * 1e-3))
        r_t, z0_t, z1_t = leg_tube(urdf.parent / ln["mesh"], L_mm)
        legs_xml.append(f'''
      <body name="leg_{side}" pos="{_fmt(j["xyz"])}">
        <joint name="hip_{side}" type="hinge" axis="{j["axis"]}" range="{j["lower"]:.6g} {j["upper"]:.6g}"
               armature="{p.armature:.6g}" limited="true"/>
        {inertial(ln, p.leg_mass_scale["LR".index(side)])}
        {f'<geom name="leg_{side}_vis" type="mesh" mesh="leg_{side}" class="visual" rgba="{col}"/>' if p.visual else ""}
        <geom name="sole_{side}" type="mesh" mesh="sole_{side}" class="sole"/>
        <geom name="tube_{side}" type="capsule" size="{r_t / 1e3:.6g}" fromto="0 0 {z0_t / 1e3:.6g} 0 0 {z1_t / 1e3:.6g}"
              contype="3" conaffinity="2" group="3" rgba="0.2 0.8 0.2 0.3"/>
      </body>''')

    tor = links["torso"]
    if p.visual:
        mesh_assets = "\n    ".join(
            f'<mesh name="{n}" file="{links[n]["mesh"]}" scale="0.001 0.001 0.001"/>' for n in ("torso", "leg_L", "leg_R"))
        torso_geoms = ('<geom name="torso_vis" type="mesh" mesh="torso" class="visual" rgba="0.30 0.45 0.65 1"/>\n'
                       '      <geom name="torso_hull" type="mesh" mesh="torso" contype="1" conaffinity="0" group="3" '
                       'rgba="1 0 0 0.2"/>')
    else:
        hull = torso_hull_vertices(urdf.parent / tor["mesh"])
        mesh_assets = f'<mesh name="torso_hull" vertex="{_fmt(hull.ravel())}"/>'
        torso_geoms = ('<geom name="torso_hull" type="mesh" mesh="torso_hull" contype="1" conaffinity="0" group="3" '
                       'rgba="1 0 0 0.2"/>')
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
    {hfield_asset}
    {mesh_assets}
    <mesh name="sole_L" vertex="{_fmt(soles["L"].ravel())}"/>
    <mesh name="sole_R" vertex="{_fmt(soles["R"].ravel())}"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.22 0.26 0.30" rgb2="0.17 0.20 0.24"
             width="512" height="512" mark="edge" markrgb="0.35 0.40 0.45"/>
    <material name="grid" texture="grid" texrepeat="1 1" texuniform="true" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="1 -1 3" dir="-0.3 0.3 -1" directional="true" diffuse="0.5 0.5 0.5"/>
    {floor_geom}
          contype="1" conaffinity="1" friction="{mu} {p.torsion} 0.0001" solref="{_fmt(p.solref)}" solimp="{_fmt(p.solimp)}"/>
    <body name="torso" pos="0 0 {L_mm / 1e3:.6g}">
      {root}
      {inertial(tor, p.torso_mass_scale, p.torso_com_shift_mm)}
      {torso_geoms}
      <site name="imu" pos="{_fmt(imu)}" size="0.006" rgba="1 0.2 0.2 1"/>{"".join(legs_xml)}
    </body>
  </worldbody>
  <actuator>
    <motor name="servo_L" joint="hip_L" ctrlrange="{-p.ctrl_scale * joints["hip_L"]["effort"]:.6g} {p.ctrl_scale * joints["hip_L"]["effort"]:.6g}"/>
    <motor name="servo_R" joint="hip_R" ctrlrange="{-p.ctrl_scale * joints["hip_R"]["effort"]:.6g} {p.ctrl_scale * joints["hip_R"]["effort"]:.6g}"/>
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
    """Build, write and compile. Returns (Robot, MjModel). The default SimParams go to
    biped_<v>.xml; any other set to a temporary file in the same folder (the mesh paths are
    relative to it), deleted once compiled: one per call, so parallel runs (sim.tune) that
    compile the same set never delete each other's file.
    The pair is cached per process: callers share the MjModel and must not modify it
    (each Sim has its own MjData)."""
    import os
    import tempfile

    import mujoco
    key = (variant, repr(p or SimParams()))
    if key not in _CACHE:
        rb = build(variant, p)
        default = p is None or p == SimParams()
        if default:
            m = mujoco.MjModel.from_xml_path(str(write(rb)))
        else:
            d = ROOT / "out" / rb.key / "mjcf"
            d.mkdir(parents=True, exist_ok=True)
            fd, tmp = tempfile.mkstemp(dir=d, prefix=f"biped_{variant}_", suffix=".xml")
            try:
                with os.fdopen(fd, "w") as fh:
                    fh.write(rb.xml)
                m = mujoco.MjModel.from_xml_path(tmp)
            finally:
                os.unlink(tmp)
        if (p or SimParams()).bump_mm > 0:
            m.hfield_data[:] = bump_field(p).ravel()
        _CACHE[key] = (rb, m)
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
