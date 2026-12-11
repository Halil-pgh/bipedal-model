"""The MuJoCo simulation against the derivation's closed-form models (sim/validate.py),
plus real-time capability and smoke tests of every controller mode."""
import math

import pytest

mujoco = pytest.importorskip("mujoco")

from sim import validate  # noqa: E402
from sim.model import SimParams, load  # noqa: E402
from sim.run import Sim, run_headless  # noqa: E402


@pytest.fixture(scope="module")
def checks():
    return validate.main("A", write=False, verbose=False)["checks"]


def test_mass_matches_cad():
    rb, m = load("A")
    assert math.isclose(sum(m.body_mass), rb.results["mass_total_kg"], rel_tol=1e-4)


@pytest.mark.parametrize("name", [
    "total mass", "rocking period, 1st cycle", "gap-crossing velocity ratio",
    "static roll, a = 8 deg", "static roll, a = 12 deg", "standing pitch"])
def test_against_derivation(checks, name):
    # "standing pitch": the divergence rate (r_s < h) or the no-divergence check (r_s > h)
    c = next(c for c in checks if c["name"].startswith(name))
    assert c["ok"], c


def test_faster_than_real_time():
    s = Sim("A", "walk")
    r = run_headless(s, 2.0, stop_on_fall=False)
    assert r["real_time_factor"] > 2.0, r


@pytest.mark.parametrize("mode,rig", [
    ("passive", "frontal"), ("stand", "free"), ("shift", "frontal"), ("shift-static", "frontal"),
    ("walk", "free"), ("walk-from-rest", "free"), ("walk-from-tilt", "free")])
def test_modes_run(mode, rig):
    s = Sim("A", mode, SimParams(rig=rig))
    r = run_headless(s, 0.5, stop_on_fall=False)
    assert r["sim_time_s"] > 0.45


def test_frontal_pump_builds_roll_without_tipping():
    """Resonant pumping with the gait's own +-alpha asymmetry does not tip the robot (frontal
    plane only), and with the original sole it builds the operating roll Phi from rest. The
    pump's lever is L - r_s: with the v2 sole (r_s near the leg length, docs/REAL_WORLD_PLAN.md
    finding 4) it no longer does, so the walk is started by hand (walk-from-tilt)."""
    s = Sim("A", "shift", SimParams(rig="frontal"))
    r = run_headless(s, 15.0)
    assert r["fell_at_s"] is None
    rk = s.rb.results["rocker"]
    if rk["r_s_mm"] < 300.0:
        assert r["roll_amp_last3s_deg"] >= rk["phi_max_deg"]
    # else (v2 sole, lever L - r_s ~ 34 mm): the pump from rest reaches only a few hundredths
    # of a degree (sim.study pump), so only "does not tip" is checked


# ---- regression tests for docs/SIM_ISSUES.md ----

@pytest.mark.parametrize("rig", ["frontal", "sagittal"])
def test_B1_walk_starts_in_test_rigs(rig):
    s = Sim("A", "walk", SimParams(rig=rig))
    r = run_headless(s, 0.5, stop_on_fall=False)
    assert r["sim_time_s"] > 0.45


def test_B3_fall_latch_stops_stepping():
    """A shove that knocks the robot over: the controller latches the fall from the IMU
    and takes no further steps."""
    s = Sim("A", "walk", SimParams(torsion=0.03))
    while s.d.time < 1.0:
        s.step()
    s.push(0.0, 40.0)
    n_at_fall = None
    while s.d.time < 4.0:
        s.step()
        if s.ctl.fallen and n_at_fall is None:
            n_at_fall = s.ctl.steps
    assert s.ctl.fallen and s.ctl.steps == n_at_fall
    assert s.q_cmd == {"L": 0.0, "R": 0.0}


def test_B4_summary_stops_at_the_fall():
    s = Sim("A", "walk", SimParams(torsion=0.03))
    while s.d.time < 1.0:
        s.step()
    s.push(0.0, 40.0)
    r = run_headless(s, 3.0)
    assert r["fell_at_s"] is not None
    A = [row for row in s.log.rows if row[0] <= r["fell_at_s"]]
    assert r["max_abs_roll_deg"] == pytest.approx(max(abs(row[1]) for row in A))


def test_B6_viewer_keys_avoid_mujoco_shortcuts():
    from sim import run
    mujoco_keys = {259, 91, 93, ord("-"), ord("=")}   # Backspace, [ ], - =  (samples.rst "Shortcuts")
    ours = {run.KEY_DELETE, run.KEY_SLOWER, run.KEY_FASTER}
    assert not ours & mujoco_keys


def test_B7_push_leaves_mouse_perturbation_alone():
    s = Sim("A", "walk", SimParams(torsion=0.03))
    s.d.xfrc_applied[s.hw.torso, 2] = 1.234
    s.push(0.0, 6.0, dur=0.05)
    for _ in range(200):
        s.step()
    assert s.d.xfrc_applied[s.hw.torso, 2] == 1.234
    assert not s.d.qfrc_applied.any()          # our push removed itself


def test_custom_params_get_their_own_mjcf():
    from sim.model import load
    _, m1 = load("A", SimParams(mu=0.3))
    _, m2 = load("A", SimParams(mu=0.4))
    assert m1.geom_friction[0][0] == pytest.approx(0.3) and m2.geom_friction[0][0] == pytest.approx(0.4)


# ---- the tuned walk (docs/SIM_ISSUES.md W1-W6, B2) ----

def _walk(mode="walk", T=12.0, **kw):
    s = Sim("A", mode, **kw)
    x0 = float(s.d.xpos[s.hw.torso][0])
    while s.d.time < T and not s.ctl.fallen:
        s.step()
    return s, float(s.d.xpos[s.hw.torso][0]) - x0


def test_default_walk_sustains():
    """GaitParams defaults at the default twist friction: no fall, no scuffs, forward."""
    s, dx = _walk()
    assert not s.ctl.fallen and s.fell_at is None
    assert s.ctl.steps > 20 and dx > 0.3
    assert sum(r["scuffs"] for r in s.ctl.log_steps) == 0


def test_design_speed_preset_with_yaw_grip():
    from sim.controller import PRESETS
    s, dx = _walk(sp=SimParams(torsion=0.03), gait_kw=PRESETS["design-speed"])
    assert not s.ctl.fallen and dx / s.d.time > 0.15


@pytest.mark.parametrize("tilt", [5.7, -5.7])
def test_B2_hand_start(tilt):
    """Hand start with the gains tuned for the CAD in out/A (docs/REAL_WORLD_PLAN.md)."""
    from sim.robustness import gains
    s, dx = _walk("walk-from-tilt", init_roll_deg=tilt,
                  gait_kw=gains(None, "out/A/sim/tune_real_ballast.json"))
    assert not s.ctl.fallen and s.ctl.steps > 15 and dx > 0.2


def test_tuned_defaults_are_the_recorded_tune_run():
    """GaitParams walk defaults = out/A/sim/tune_default.json (4 significant digits)."""
    import json

    from sim.controller import GaitParams
    from sim.model import ROOT
    rec = json.loads((ROOT / "out" / "A" / "sim" / "tune_default.json").read_text())["gait"]
    rec["a_walk"] = rec.pop("alpha", rec.get("a_walk"))
    for k, v in rec.items():
        assert getattr(GaitParams, k) == pytest.approx(v, rel=1e-3, abs=1e-6), k
