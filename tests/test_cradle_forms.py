"""The concept builder shares joint coordinates and wood profiles across all outputs."""

from __future__ import annotations

import math

import numpy as np
import pytest
from shapely import Point

from spiderpig import cradle_forms as forms


@pytest.fixture(scope="module")
def designs():
    return {key: forms.build(key) for key in forms.OPTIONS}


@pytest.mark.parametrize("key", forms.OPTIONS)
def test_profiles_poses_and_wood(designs, key):
    m = designs[key]
    assert len(m.rows) == 81
    assert all(p.poly.is_valid and p.litres > 0 for p in m.panels)
    for p in m.parts:
        vs = np.array(p["vertices"]).reshape(-1, 3)
        assert np.isfinite(vs).all()
        assert 0 <= min(p["faces"]) <= max(p["faces"]) < len(vs)
        if "poses" in p:
            assert np.array(p["poses"]).shape == (81, 4)
    if key == "panel":
        return
    baseline = designs["panel"].totals()
    assert sum(m.totals().values()) < 0.60 * sum(baseline.values())
    # Savings must survive taking the solid cover out of the reference.
    assert sum(m.totals().values()) < sum(baseline.values()) - baseline["guard"]
    assert forms.stability(m)["min_edge_mm"] > 150


def test_relay_is_a_parallelogram(designs):
    relay = designs["relay"]
    for row in relay.rows:
        p = row["points"]
        np.testing.assert_allclose(np.subtract(p["X"], forms.LIP), np.subtract(p["K"], p["O2"]),
                                   atol=1e-6)
        assert math.dist(p["X"], p["K"]) == pytest.approx(307)
        assert math.dist(p["X"], forms.LIP) == pytest.approx(174)


def test_pin_on_correct_side_of_output(designs):
    for key, m in designs.items():
        rib = next(p for p in m.panels if p.name == "Tray rib" and p.lo > 0)
        for index in range(81):
            for v in ([(0, 0)] if key != "pantograph"
                      else [forms.polar(-110, 8), forms.polar(174, 8)]):
                assert rib.poly.distance(Point(v)) > 6
                assert rib.path
                p = forms.world([*v, 0], rib.path[index])
                if key == "pantograph":
                    joint = "X" if v[0] > 0 else "Y"
                    assert p[:2] == pytest.approx(m.rows[index]["points"][joint])
                else:
                    assert p[:2] == pytest.approx(forms.LIP)


def test_cad_volume_comes_from_profile(designs):
    panel = next(p for p in designs["orbit"].panels if p.role == "drive")
    s = forms.solid(panel, 64)
    assert s.is_valid
    assert s.volume / 1e6 == pytest.approx(panel.litres)


def test_cost_boundaries():
    assert forms.cost("panel") == 28413
    assert forms.cost("crescent") == 27975
    assert forms.cost("relay") == 29713
    for key in ("relay", "crescent"):
        price = forms.cost(key, 9500)
        assert price is not None
        assert price > 30000
    assert forms.cost("orbit") is None
    assert forms.cost("pantograph") is None


def test_shield_does_not_cross_relay_pivot(designs):
    m = designs["relay"]
    returns = [p for p in m.parts if p["name"] == "Clear return"]
    k = next(p for p in m.parts if p["name"] == "K socket")
    assert min(min(p["vertices"][2::3]) for p in returns) - max(k["vertices"][2::3]) >= 7


@pytest.mark.parametrize("key", ["relay", "crescent"])
def test_bearing_modules_use_whole_plies(designs, key):
    from spiderpig.cradle_forms_stock import pieces

    parts = pieces(designs[key])
    for item in parts:
        assert item.built == pytest.approx(item.nominal, abs=0.01), item.name
    stubs = [p["name"] for p in designs[key].parts if p["name"].endswith("inner stub")]
    assert sorted(stubs) == ["Nut inner stub", "Thrust inner stub"]
