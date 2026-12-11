"""Real-world mode (docs/REAL_WORLD_PLAN.md): random worlds, design studies, the tread
model, the servo and IMU models, and the lean (memory-saving) model."""
import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from sim import world as W  # noqa: E402
from sim.model import SimParams, load  # noqa: E402
from sim.run import Sim, run_headless  # noqa: E402


def test_same_seed_same_world():
    a, b = W.sample(7).summary(), W.sample(7).summary()
    assert a == b
    assert W.sample(8).summary() != a


def test_left_out_groups_stay_ideal():
    w = W.sample(3, groups=())
    assert w.servo is None and w.imu is None and w.switch_scale == 1.0
    assert w.sp.slope_deg == 0.0 and w.sp.bump_mm == 0.0
    assert w.sp.torso_com_shift_mm == (0.0, 0.0, 0.0)
    assert abs(w.init_roll_deg) == pytest.approx(5.7)


def test_world_ranges_are_respected():
    for seed in range(20):
        sp = W.sample(seed).sp
        assert abs(sp.slope_deg) <= W.RANGES["slope_deg"][1]
        assert 0.0 <= sp.bump_mm <= W.RANGES["bump_mm"][1]
        lo, hi = W.SOLES["sim-default"]["torsion"]
        assert lo <= sp.torsion <= hi


def test_lean_model_has_the_same_physics():
    """visual=False drops the meshes but not the walk: same distance to the millimetre."""
    out = []
    for vis in (True, False):
        s = Sim("A", "walk", SimParams(visual=vis))
        out.append(run_headless(s, 4.0)["distance_x_m"])
    assert out[0] == pytest.approx(out[1], abs=1e-3)


def test_design_overrides_reach_the_model():
    rb, m = load("A", SimParams(visual=False, rocker_override=(("r_s_mm", 400.0),), foot_mass_delta_g=-40.0))
    rb0, m0 = load("A", SimParams(visual=False))
    assert rb.results["rocker"]["r_s_mm"] == 400.0
    assert m.body_subtreemass[1] == pytest.approx(m0.body_subtreemass[1] - 0.080, abs=1e-6)
    # timing penetration (L - r_s)(1 - cos err) scales with L - r_s
    p0 = rb0.results["clearance"]["sagittal_timing_penetration_mm"]
    p1 = rb.results["clearance"]["sagittal_timing_penetration_mm"]
    r_s0 = rb0.results["rocker"]["r_s_mm"] * 1e-3
    assert p1 == pytest.approx(p0 * (rb.L - 0.400) / (rb.L - r_s0), rel=1e-9)
    # a flatter sole sits lower at the toe (first sole point: x = -length/2 at the inner edge)
    assert (rb.sole_pts["L"][0, 2] < rb0.sole_pts["L"][0, 2]) == (0.400 > r_s0)


def test_designs():
    assert W.DESIGNS["cad"] == {}
    w = W.sample(0, design="no-ballast")
    assert w.sp.foot_mass_delta_g < 0


def test_cad_is_the_v2_redesign():
    """The CAD in out/A carries the v2 sole: r_s just above the CoM height (pitch-stable,
    docs/REAL_WORLD_PLAN.md) and below the leg length (the hips can still pump), and a tread."""
    rb, _ = load("A", SimParams(visual=False))
    res = rb.results
    r_s = res["rocker"]["r_s_mm"] * 1e-3
    assert res["com_height_m"] < r_s < rb.L
    assert res["rocker"]["tread_mm"] > 0


def test_tread_model():
    """Compressible tread grips best; a bonded solid layer of similar modulus is stiffened by
    its shape factor; every tread beats the hard PETG sole."""
    from sim.contact import estimates
    e = estimates()
    t = e["treads"]
    assert t["sponge 3 mm + skin"]["torsion_m"] > t["silicone 3 mm, solid"]["torsion_m"]
    assert t["silicone 3 mm, solid"]["E_eff_MPa"] > t["silicone 3 mm, solid"]["E_MPa"]
    for v in t.values():
        assert v["torsion_m"] > 5 * e["petg"]["torsion_m"]
    assert e["chosen_tread"] in t


def test_tune_log_scale_round_trip():
    from sim import tune as T
    for v in (0.3, 1.0, 8.952, 40.0):
        assert T.to_gait(np.array([T.to_unit("k_psi", v)] + [0.5] * (len(T.SPACE) - 1)))["k_psi"] == \
            pytest.approx(v, rel=1e-9)


def test_pool_workers_is_bounded():
    import os
    n = W.pool_workers()
    assert 1 <= n <= (os.cpu_count() or 1)
    assert W.pool_workers(per_worker_mb=1e9) == 1


def test_imu_filter_tracks_the_true_roll():
    """Complementary filter on a hand-started walk: mean |error| well under a degree."""
    from sim.hardware import ImuParams, quat_to_roll_pitch
    s = Sim("A", "walk-from-tilt", SimParams(visual=False), init_roll_deg=5.7, imu=ImuParams(seed=1))
    errs = []
    while s.d.time < 4.0:
        s.step()
        roll = -quat_to_roll_pitch(s.d.xquat[s.hw.torso])[0]   # sign: sim.hardware.Hardware.read
        errs.append(abs(s.sens.roll - roll))
    assert np.mean(errs) < math.radians(1.0)


def test_servo_holds_a_pose_without_chatter():
    """The two-mass servo with play holds the standing pose on the frontal rig."""
    from sim.hardware import ServoParams
    s = Sim("A", "stand", SimParams(visual=False, rig="frontal", ctrl_scale=3.0), servo=ServoParams())
    run_headless(s, 2.0)
    qd = []
    while s.d.time < 3.0:
        s.step()
        qd.append(abs(s.d.qvel[s.m.joint("hip_L").dofadr[0]]))
    assert max(qd) < 0.05


def test_speed_anchor_off_is_the_tuned_walk():
    """k_wff = 0 (the default) changes nothing: the anchor only acts when it is switched on."""
    a = run_headless(Sim("A", "walk", SimParams(visual=False)), 4.0)["distance_x_m"]
    b = run_headless(Sim("A", "walk", SimParams(visual=False), gait_kw=dict(k_wff=0.0)), 4.0)["distance_x_m"]
    assert a == b
