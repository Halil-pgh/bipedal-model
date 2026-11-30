"""DESIGN_REPORT.md must quote the numbers the scripts produced (task brief 7)."""
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "DESIGN_REPORT.md"


@pytest.mark.skipif(not REPORT.exists(), reason="run build.py first")
@pytest.mark.parametrize("key", ["A", "B", "C"])
def test_key_numbers_in_report(key):
    r = json.loads((ROOT / "out" / key / "results.json").read_text())
    txt = REPORT.read_text()
    expected = [
        f"{r['mass_total_kg']:.3f}",
        f"{r['com_height_m'] * 1e3:.0f}",
        f"{r['peak_torque_Nm']:.2f}",
        f"{r['safety_factor']:.2f}",
        f"{r['rocker']['R_mm']:.1f}",
        f"{r['rocker']['T_lat_exact_s']:.3f}",
        f"{r['clearance']['net_model_mm']:.2f}",
        f"{r['clearance_cad'][0]['swing_foot_ground_mm']:.2f}",
        f"{r['printed_mass_g']:.0f}",
    ]
    missing = [e for e in expected if e not in txt]
    assert not missing, f"{key}: numbers not found in report: {missing}"


@pytest.mark.skipif(not REPORT.exists(), reason="run build.py first")
@pytest.mark.parametrize("key", ["A", "B", "C"])
def test_variant_passes_checks(key):
    r = json.loads((ROOT / "out" / key / "results.json").read_text())
    assert all(v["valid"] for v in r["validity"])
    assert all(b["ok"] for b in r["bed"])
    assert r["sf_ok"]
    assert r["rocker"]["R_gt_h"]
    assert r.get("interferences", []) == []
