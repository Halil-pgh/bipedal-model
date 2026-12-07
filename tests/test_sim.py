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
    "static roll, a = 12 deg", "static roll, a = 20 deg", "standing pitch divergence rate"])
def test_against_derivation(checks, name):
    c = next(c for c in checks if c["name"] == name)
    assert c["ok"], c


def test_faster_than_real_time():
    s = Sim("A", "walk")
    r = run_headless(s, 2.0, stop_on_fall=False)
    assert r["real_time_factor"] > 2.0, r


@pytest.mark.parametrize("mode,rig", [
    ("passive", "frontal"), ("stand", "free"), ("shift", "frontal"), ("shift-static", "frontal"),
    ("walk", "free"), ("walk-from-rest", "free")])
def test_modes_run(mode, rig):
    s = Sim("A", mode, SimParams(rig=rig))
    r = run_headless(s, 0.5, stop_on_fall=False)
    assert r["sim_time_s"] > 0.45


def test_frontal_pump_builds_roll_without_tipping():
    """Resonant pumping with the gait's own +-alpha asymmetry reaches the operating
    roll Phi from rest and does not tip the robot (frontal plane only)."""
    s = Sim("A", "shift", SimParams(rig="frontal"))
    r = run_headless(s, 15.0)
    assert r["fell_at_s"] is None
    assert r["roll_amp_last3s_deg"] >= s.rb.results["rocker"]["phi_max_deg"]
