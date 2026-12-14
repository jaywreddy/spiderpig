"""Geometry at each setting, including the return after the last drop."""

from __future__ import annotations

import math

import numpy as np
import pytest
from shapely import Point, Polygon

from spiderpig import cradle_fittings as cf
from spiderpig import cradle_forms as forms
from spiderpig import cradle_forms_drip as dr


@pytest.mark.parametrize("style", ["body", "neck"])
@pytest.mark.parametrize("size", cf.SIZES)
def test_reuse_seats(style, size):
    f = cf.fittings(style, size)
    reference = cf.fittings(style, "standard")
    b = cf.BOTTLE[size]
    for end in ("front", "rear"):
        shape = np.array(f[end+"_profile"])
        shape[:, 1] -= f[end+"_peg_v"]
        ref = np.array(reference[end+"_profile"])
        ref[:, 1] -= reference[end+"_peg_v"]
        np.testing.assert_allclose(shape, ref, atol=1e-7)
        u = f[end+"_u"]
        _, r = cf.radii(size, u-18, u+18)
        assert -f[end+"_v"]*math.sin(math.radians(60)) == pytest.approx(r + cf.LINER)
        assert max(v for _, v in shape) >= 13
        assert min(v for _, v in shape) <= -13
    assert f["front_u"] + 36 < f["rear_u"]
    assert f["rear_u"] + 18 < b.length
    assert f["heel_u"] == pytest.approx(b.length + cf.HEEL_PAD)
    for u in f["straps"]:
        assert u-12.5 > b.shoulder
        assert u+12.5 < b.length
    assert min(v["mm"] for v in cf.clearance(style, size).values()) > 20


@pytest.mark.parametrize("key", forms.OPEN)
def test_indexed_ribs_and_contact(key):
    m = forms.build(key)
    ribs = [p for p in m.panels if p.name == "Tray rib"]
    assert len(ribs) == 2
    for b in forms.SIZES:
        for u, v in forms._mounts(forms.setting(key, b)):
            for rib in ribs:
                assert rib.poly.distance(Point(u, v)) >= 5.9
                # A mounting hole has a closed perimeter inside the rail.
                assert any(Polygon(r).covers(Point(u, v)) for r in rib.poly.interiors)
    assert forms.nose_litres(m) < 0.8
    assert forms.nose_litres(forms.build("relay")) > 2.4


def test_small_loop_bearing_stays_outside_front_v():
    m = forms.build("loop", "standard")
    e = next(p for p in m.panels if p.name == "Bearing land" and p.poly.centroid.x > 120)
    assert e.lo == 149
    assert max(v for _, v in forms.setting("loop", "standard")["front_profile"]) < -10


def test_point_drop_and_jet():
    p, uv = dr.trace(0, .5, 0, 12, dr.HEIGHT)
    assert p[-1, 1] == pytest.approx(dr.HEIGHT)
    t = math.sqrt(2*(550-12-dr.HEIGHT)/9810)
    assert p[-1, 0] == pytest.approx(-500*t)
    assert uv[0, 1] == pytest.approx(-12)
    assert dr.assess()[1]["wood_hits_deg"] == list(range(-50, 31))
    for b in cf.BOTTLE.values():
        a = dr.assess(forms.setting("reed", b.key), b)
        assert not a[1]["wood_hits_deg"]
        assert a[1]["rim_margin_mm"] > 8
        assert a[3]["rim_margin_mm"] > 10
        assert a[-1]["rim_margin_mm"] < 0
        fork = dr.assess(forms.setting("fork", b.key), b)
        assert -50 in fork[1]["wood_hits_deg"]


def test_handling_old_shapes_and_cost():
    with pytest.raises(ValueError, match="Reference"):
        forms.build("relay", "magnum")
    assert forms.cost("reed") == 28805
    assert forms.cost("fork") == forms.cost("reed")
    assert forms.cost("loop") is None


def test_wider_funnel_keeps_back_edge_and_improves_fast_jet_margin():
    assert dr.WIDE_RIM[0] + dr.WIDE_RIM[2] == dr.NEW_RIM[0] + dr.NEW_RIM[2]
    for style in ("body", "neck"):
        for size in cf.SIZES:
            assert cf.clearance(style, size, wide=True)["funnel"]["mm"] > 20
    f = forms.setting("reed", "methuselah")
    assert dr.assess(f)[-1]["rim_margin_mm"] < 0
    assert dr.assess(f, wide=True)[-1]["rim_margin_mm"] > 15
