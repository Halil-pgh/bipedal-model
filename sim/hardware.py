"""Models of the robot's hardware as the controller sees it.

Servo (DS3235 at the URDF's voltage). The servo is a position loop whose output
is clipped by the linear DC-motor torque-speed line,
    |tau| <= tau_stall * (1 - |w| / w0)   while driving,
    |tau| <= tau_stall                    while braking.
That is the same ASSUMPTION analysis.sagittal.speed_utilisation makes. tau_stall and w0
come from the URDF (datasheet). The loop gains are ASSUMPTIONS until the
backlash/stiffness test (docs/MEASUREMENT_CHECKLIST.md 4.7). The default
reaches stall torque at a 3 deg error.

IMU (MPU6050 in the hip-block pocket). It returns the derivation's angles: roll phi > 0 rolls
onto the LEFT (+y) foot, and pitch psi > 0 is a forward lean (docs/A_keel_derivation,
Def. "Robot frame and angles").

Foot switch (hinged shoe, designs/shared/foot.py). The shoe closes the switch
when the ground load's moment about the outer hinge beats the constant opening
moment (spring + switch force + shoe weight):
    sum_i N_i (y_hinge - |y_i|) >= M0.
y_hinge and M0 are recovered from results.json["switch"]["rows"], whose rows are
N_required = M0 / (y_hinge - y_c).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass
class Servo:
    stall: float          # N m
    w0: float             # rad/s, no-load speed
    kp: float = 60.0      # N m / rad  (ASSUMPTION: stall at 3 deg error)
    kd: float = 0.5       # N m s / rad (ASSUMPTION)

    def torque(self, q_cmd: float, q: float, qd: float) -> float:
        tau = self.kp * (q_cmd - q) - self.kd * qd
        lim = self.stall * max(0.0, 1.0 - abs(qd) / self.w0) if tau * qd > 0 else self.stall
        return min(max(tau, -lim), lim)


@dataclass
class Sensors:
    """What the ESP32 reads each control tick."""
    t: float
    roll: float           # phi, rad, + = rolled onto the left (+y) foot
    pitch: float          # psi, rad, + = forward lean
    roll_rate: float      # rad/s
    pitch_rate: float     # rad/s
    sw_L: bool
    sw_R: bool


def quat_to_roll_pitch(q):
    """MuJoCo quaternion (w,x,y,z) -> (roll about +x, pitch about +y), ZYX Euler."""
    w, x, y, z = q
    roll_x = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch_y = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll_x, pitch_y


class Hardware:
    """Reads sensors from and writes servo torques to a MuJoCo model."""

    def __init__(self, m: mujoco.MjModel, robot, kp=None, kd=None):
        self.m, self.rb = m, robot
        kw = {k: v for k, v in (("kp", kp), ("kd", kd)) if v is not None}
        self.servo = Servo(robot.stall, robot.w0, **kw)
        n2 = lambda t, n: mujoco.mj_name2id(m, t, n)  # noqa: E731
        G, B, J, S = (mujoco.mjtObj.mjOBJ_GEOM, mujoco.mjtObj.mjOBJ_BODY,
                      mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_SENSOR)
        self.floor = n2(G, "floor")
        self.sole = {s: n2(G, f"sole_{s}") for s in "LR"}
        self.leg = {s: n2(B, f"leg_{s}") for s in "LR"}
        self.torso = n2(B, "torso")
        self.qadr = {s: m.jnt_qposadr[n2(J, f"hip_{s}")] for s in "LR"}
        self.dadr = {s: m.jnt_dofadr[n2(J, f"hip_{s}")] for s in "LR"}
        self.act = {s: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"servo_{s}") for s in "LR"}
        self.s_quat = m.sensor_adr[n2(S, "imu_quat")]
        self.s_gyro = m.sensor_adr[n2(S, "imu_gyro")]
        rows = robot.results["switch"]["rows"]
        self.y_hinge = float(np.mean([r["y_contact_mm"] + r["lever_mm"] for r in rows])) * 1e-3
        self.M0 = float(np.mean([r["N_required"] * r["lever_mm"] for r in rows])) * 1e-3   # N m
        # floor plane (for slope): normal and a point
        self.floor_n = None
        self._f6 = np.zeros(6)

    # ---------------- actuators ----------------
    def apply(self, d: mujoco.MjData, q_cmd: dict):
        """Servo torques for the commanded hip angles (call every physics step)."""
        for s in "LR":
            q = d.qpos[self.qadr[s]]
            qd = d.qvel[self.dadr[s]]
            d.ctrl[self.act[s]] = self.servo.torque(q_cmd[s], q, qd)

    # ---------------- sensors ----------------
    def sole_load(self, d: mujoco.MjData):
        """Per foot: (total normal force N, hinge moment N m, list of lateral contact |y|)."""
        out = {s: [0.0, 0.0] for s in "LR"}
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            for s in "LR":
                if {g1, g2} == {self.sole[s], self.floor}:
                    mujoco.mj_contactForce(self.m, d, i, self._f6)
                    N = abs(self._f6[0])
                    b = self.leg[s]
                    p_leg = d.xmat[b].reshape(3, 3).T @ (c.pos - d.xpos[b])
                    y_abs = abs(p_leg[1] + (1 if s == "L" else -1) * self.rb.leg_y)
                    out[s][0] += N
                    out[s][1] += N * (self.y_hinge - y_abs)
        return out

    def read(self, d: mujoco.MjData) -> Sensors:
        roll_x, pitch_y = quat_to_roll_pitch(d.sensordata[self.s_quat:self.s_quat + 4])
        gyro = d.sensordata[self.s_gyro:self.s_gyro + 3]  # IMU (torso) frame
        load = self.sole_load(d)
        return Sensors(t=d.time, roll=-roll_x, pitch=pitch_y,
                       roll_rate=-float(gyro[0]), pitch_rate=float(gyro[1]),
                       sw_L=load["L"][1] >= self.M0, sw_R=load["R"][1] >= self.M0)

    # ---------------- ground truth for logging ----------------
    def sole_height(self, d: mujoco.MjData, s: str) -> float:
        """Lowest sole point above the floor plane (m); negative = penetration."""
        b = self.leg[s]
        P = self.rb.sole_pts[s] @ d.xmat[b].reshape(3, 3).T + d.xpos[b]
        n = d.geom_xmat[self.floor].reshape(3, 3)[:, 2]
        return float(np.min((P - d.geom_xpos[self.floor]) @ n))
