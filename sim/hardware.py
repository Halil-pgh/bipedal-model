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

Real-world mode (sim.world draws the parameters; None = the ideal parts above):
  * ServoParams: a two-mass servo. The motor side (reflected rotor inertia J_rotor) is
    driven by a P loop on the OUTPUT potentiometer with a deadband, damped on the motor
    speed (back-EMF + the servo's D term) and clipped by the torque-speed line. The gear
    train couples it to the leg through a stiffness k_gear with total play `backlash`.
    The servo reads a new command once per PWM frame (50 Hz), so commands wait up to 20 ms.
  * ImuParams: gyro and accelerometer noise and bias, a board misalignment, and the
    angles from a complementary filter on gyro + accelerometer, the way the ESP32 will
    compute them. The controller never sees the true angles.
  * switch_scale: spring and switch force variation of the foot switch.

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
class ServoParams:
    """Two-mass hobby servo (real-world mode). ASSUMPTIONS until the step-response test
    (docs/MEASUREMENT_CHECKLIST.md 4.7)."""
    kp: float = 60.0                 # N m/rad on the output-pot error
    kd: float = 0.5                  # N m s/rad on the motor-side speed
    deadband: float = 0.3 * math.pi / 180   # rad, half-width
    backlash: float = 0.5 * math.pi / 180   # rad, total play
    J_rotor: float = 0.003           # kg m^2, rotor inertia reflected through the gearbox
    k_gear: float = 60.0             # N m/rad, gear-train stiffness once the play is taken up
    c_gear: float = 0.05             # N m s/rad, gear-train damping
    stall_scale: float = 1.0         # battery sag
    w0_scale: float = 1.0
    frame: float = 0.02              # s, PWM frame: a new command is read this often
    phase: float = 0.0               # s, offset of the servo's frame clock


@dataclass
class ImuParams:
    """MPU6050 read at the control rate (real-world mode). ASSUMPTIONS until the
    one-minute still log (docs/MEASUREMENT_CHECKLIST.md)."""
    gyro_noise: float = 0.05 * math.pi / 180  # rad/s rms per sample (datasheet 0.005 dps/sqrt(Hz), 44 Hz DLPF, x1.5)
    gyro_bias: tuple = (0.0, 0.0, 0.0)        # rad/s left after the start-up calibration
    acc_noise: float = 0.03                   # m/s^2 rms per sample (~3 mg)
    acc_bias: tuple = (0.0, 0.0, 0.0)         # m/s^2
    mount: tuple = (0.0, 0.0)                 # rad, board misalignment (roll, pitch) in the derivation's signs
    tau: float = 5.0                          # s, complementary-filter time constant. Slow on purpose: the
                                              # rocking shakes the accelerometer sideways by ~1.25x the roll
    dlpf_hz: float = 44.0                     # MPU6050 digital low-pass (DLPF_CFG 3)
    acc_range_g: float = 8.0                  # accelerometer full scale
    acc_gate_g: float = 0.15                  # the filter ignores the accelerometer while | |f| - g | > this
    seed: int = 0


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
    yaw: float = 0.0      # rad, heading (+ = turned left); integrated gyro in real-world mode
    yaw_rate: float = 0.0  # rad/s


def quat_to_roll_pitch(q):
    """MuJoCo quaternion (w,x,y,z) -> (roll about +x, pitch about +y), ZYX Euler."""
    w, x, y, z = q
    roll_x = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch_y = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll_x, pitch_y


class Hardware:
    """Reads sensors from and writes servo torques to a MuJoCo model."""

    def __init__(self, m: mujoco.MjModel, robot, kp=None, kd=None, servo: ServoParams | None = None,
                 imu: ImuParams | None = None, switch_scale: float = 1.0):
        self.m, self.rb = m, robot
        kw = {k: v for k, v in (("kp", kp), ("kd", kd)) if v is not None}
        self.servo = Servo(robot.stall, robot.w0, **kw)
        self.sp = servo
        self.imu = imu
        if servo is not None:
            # one ServoParams for both, or {"L": ..., "R": ...}: no two servos are the same
            self.sp = servo if isinstance(servo, dict) else {"L": servo, "R": servo}
            self.sv = {s: dict(th=None, w=0.0, cmd=0.0, next=self.sp[s].phase, tau_m=0.0) for s in "LR"}
        if imu is not None:
            self.rng = np.random.default_rng(imu.seed)
            self.est = None          # (roll_x, pitch_y, yaw) of the complementary filter
            self.t_imu = None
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
        self.s_acc = m.sensor_adr[n2(S, "imu_acc")]
        rows = robot.results["switch"]["rows"]
        self.y_hinge = float(np.mean([r["y_contact_mm"] + r["lever_mm"] for r in rows])) * 1e-3
        self.M0 = float(np.mean([r["N_required"] * r["lever_mm"] for r in rows])) * 1e-3 * switch_scale  # N m
        self.hfield = m.geom_type[self.floor] == mujoco.mjtGeom.mjGEOM_HFIELD
        self._ray_gid = np.array([-1], dtype=np.int32)
        self._ray_grp = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)   # the floor is the only group-0 geom
        # floor plane (for slope): normal and a point
        self.floor_n = None
        self._f6 = np.zeros(6)

    # ---------------- actuators ----------------
    def apply(self, d: mujoco.MjData, q_cmd: dict):
        """Servo torques for the commanded hip angles (call every physics step)."""
        if self.sp is not None:
            return self._apply_two_mass(d, q_cmd)
        for s in "LR":
            q = d.qpos[self.qadr[s]]
            qd = d.qvel[self.dadr[s]]
            d.ctrl[self.act[s]] = self.servo.torque(q_cmd[s], q, qd)

    def _apply_two_mass(self, d, q_cmd):
        dt = self.m.opt.timestep
        for s in "LR":
            p = self.sp[s]
            stall, w0 = self.rb.stall * p.stall_scale, self.rb.w0 * p.w0_scale
            hb = 0.5 * p.backlash
            v = self.sv[s]
            q, qd = d.qpos[self.qadr[s]], d.qvel[self.dadr[s]]
            if v["th"] is None:                      # start engaged, moving with the leg
                v["th"], v["w"], v["cmd"] = q, qd, q_cmd[s]
            if d.time >= v["next"] - 1e-12:          # a new PWM frame: latch the command
                v["cmd"] = q_cmd[s]
                v["next"] += p.frame
            e = v["cmd"] - q
            e = 0.0 if abs(e) <= p.deadband else e - math.copysign(p.deadband, e)
            tau = p.kp * e - p.kd * v["w"]
            lim = stall * max(0.0, 1.0 - abs(v["w"]) / w0) if tau * v["w"] > 0 else stall
            tau_m = min(max(tau, -lim), lim)
            x = v["th"] - q
            engaged = abs(x) > hb
            k_s = p.k_gear * (x - math.copysign(hb, x)) if engaged else 0.0
            c = p.c_gear if engaged else 0.0
            # rotor: J dw/dt = tau_m - k_s - c (w - qd); the damping (kd and c) is implicit, so
            # a small rotor inertia stays stable at the physics time step
            tau_m0 = tau_m + p.kd * v["w"] if tau_m == tau else tau_m   # kd part, if not clipped
            kd = p.kd if tau_m == tau else 0.0
            w = (v["w"] + dt / p.J_rotor * (tau_m0 - k_s + c * qd)) / (1.0 + dt * (kd + c) / p.J_rotor)
            v["w"] = w
            v["th"] += dt * w
            v["tau_m"] = tau_m0 - kd * w
            d.ctrl[self.act[s]] = k_s + c * (w - qd)

    def motor_torque(self, d, s: str) -> float:
        """Torque the servo motor produces (what the stall rating limits)."""
        return self.sv[s]["tau_m"] if self.sp is not None else float(d.ctrl[self.act[s]])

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
        quat = d.sensordata[self.s_quat:self.s_quat + 4]
        gyro = d.sensordata[self.s_gyro:self.s_gyro + 3]  # IMU (torso) frame
        load = self.sole_load(d)
        sw_L, sw_R = load["L"][1] >= self.M0, load["R"][1] >= self.M0
        if self.imu is None:
            roll_x, pitch_y = quat_to_roll_pitch(quat)
            w, x, y, z = quat
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            return Sensors(t=d.time, roll=-roll_x, pitch=pitch_y,
                           roll_rate=-float(gyro[0]), pitch_rate=float(gyro[1]),
                           sw_L=sw_L, sw_R=sw_R, yaw=yaw, yaw_rate=float(gyro[2]))
        return self._read_imu(d, gyro, sw_L, sw_R)

    def sense_step(self, d: mujoco.MjData):
        """The MPU6050's own low-pass filter, run at every physics step (real-world mode)."""
        if self.imu is None:
            return
        raw = np.concatenate([d.sensordata[self.s_gyro:self.s_gyro + 3], d.sensordata[self.s_acc:self.s_acc + 3]])
        lim = self.imu.acc_range_g * 9.81
        raw[3:] = np.clip(raw[3:], -lim, lim)
        if getattr(self, "lp", None) is None:
            self.lp = raw
        else:
            a = min(1.0, 2 * math.pi * self.imu.dlpf_hz * self.m.opt.timestep)
            self.lp = self.lp + a * (raw - self.lp)

    def _read_imu(self, d, gyro_true, sw_L, sw_R) -> Sensors:
        """Noisy MPU6050 + complementary filter (ZYX Euler angles: roll about x, pitch about y)."""
        p = self.imu
        if getattr(self, "lp", None) is None:
            self.sense_step(d)
        g = self.lp[:3] + np.asarray(p.gyro_bias) + self.rng.normal(0.0, p.gyro_noise, 3)
        f = self.lp[3:] + np.asarray(p.acc_bias) + self.rng.normal(0.0, p.acc_noise, 3)
        r_acc = math.atan2(f[1], f[2])
        p_acc = math.atan2(-f[0], math.hypot(f[1], f[2]))
        if self.est is None:
            # start-up: the robot was held still, so the filter has settled on the accelerometer
            # angle of the true pose (plus the accelerometer bias)
            rx, py = quat_to_roll_pitch(d.sensordata[self.s_quat:self.s_quat + 4])
            f0 = 9.81 * np.array([-math.sin(py), math.sin(rx) * math.cos(py), math.cos(rx) * math.cos(py)])
            f0 = f0 + np.asarray(p.acc_bias)
            self.est = [math.atan2(f0[1], f0[2]), math.atan2(-f0[0], math.hypot(f0[1], f0[2])), 0.0]
            self.t_imu = d.time
        dt = d.time - self.t_imu
        self.t_imu = d.time
        r, pt, yw = self.est
        cr, sr, ct = math.cos(r), math.sin(r), max(math.cos(pt), 1e-3)
        r_dot = g[0] + (sr * g[1] + cr * g[2]) * math.tan(pt)
        p_dot = cr * g[1] - sr * g[2]
        y_dot = (sr * g[1] + cr * g[2]) / ct
        trust = abs(np.linalg.norm(f) - 9.81) <= p.acc_gate_g * 9.81
        a = p.tau / (p.tau + dt) if (dt > 0 and trust) else 1.0
        r = a * (r + r_dot * dt) + (1 - a) * r_acc
        pt = a * (pt + p_dot * dt) + (1 - a) * p_acc
        yw = yw + y_dot * dt
        self.est = [r, pt, yw]
        return Sensors(t=d.time, roll=-r + p.mount[0], pitch=pt + p.mount[1],
                       roll_rate=-float(g[0]), pitch_rate=float(g[1]), sw_L=sw_L, sw_R=sw_R,
                       yaw=yw, yaw_rate=float(g[2]))

    # ---------------- ground truth for logging ----------------
    def sole_height(self, d: mujoco.MjData, s: str) -> float:
        """Lowest sole point above the floor (m); negative = penetration. On a height field
        the floor under the 8 lowest points (relative to the slope plane) is found by ray casts."""
        b = self.leg[s]
        P = self.rb.sole_pts[s] @ d.xmat[b].reshape(3, 3).T + d.xpos[b]
        R = d.geom_xmat[self.floor].reshape(3, 3)
        n = R[:, 2]
        if not self.hfield:
            return float(np.min((P - d.geom_xpos[self.floor]) @ n))
        # height-field origin is the -A level; the slope plane is half the elevation above it
        z0 = d.geom_xpos[self.floor] + n * 0.5 * self.m.hfield_size[self.m.geom_dataid[self.floor]][2]
        h = (P - z0) @ n
        best = math.inf
        for i in np.argsort(h)[:8]:
            top = P[i] + n * 0.05
            dist = mujoco.mj_ray(self.m, d, top, -n, self._ray_grp, 1, -1, self._ray_gid)
            if dist >= 0:
                best = min(best, dist - 0.05)
        return float(best if best < math.inf else h.min())
