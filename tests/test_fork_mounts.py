"""Fork's mounting screen: statics, wine model, restraint geometry and the report."""

from __future__ import annotations

import json
import math
from itertools import pairwise

import pytest

from spiderpig import cradle_fittings as cf
from spiderpig import fork_mounts as fm


@pytest.mark.parametrize("size", cf.SIZES)
def test_wine_volume_and_spill(size):
    kept = [fm._wine(size, t)[0] for t in range(-50, 31, 5)]
    # Pouring only ever loses wine; neck up the bottle holds its nominal volume.
    assert all(a >= b - 1e-9 for a, b in pairwise(kept))
    # The parametric magnum outline is small: at rest it holds ~93 % before the lip.
    assert kept[0] >= 0.9*fm.WINE_L[size]
    assert fm.loads(size)["wine_kept_at_rest_l"] == pytest.approx(min(kept[0], 99), abs=0.01)
    for tilt in (-50, 0, 20):
        cap, fills = fm._wine(size, tilt)
        for f, (litres, _, _) in zip(fm.FILLS, fills, strict=True):
            assert litres == pytest.approx(min(f*fm.WINE_L[size], cap), abs=0.02)


@pytest.mark.parametrize("size", cf.SIZES)
def test_reactions_balance(size):
    f = cf.fittings("neck", size)
    for tilt in (-50, -20, 0, 15, 30):
        _, fills = fm._wine(size, tilt)
        for litres, wu, wv in fills[::5]:
            r = fm.split(size, tilt, litres, wu, wv)
            t = math.radians(tilt)
            w = r["weight_n"]
            assert r["front_n"] + r["rear_n"] == pytest.approx(w*math.cos(t))
            assert r["axial_n"] == pytest.approx(-w*math.sin(t))
            # Moments about the rear V, independently of the solve.
            m = ((61.0-f["rear_u"])*r["front_n"]
                 + (r["com_u"]-f["rear_u"])*-w*math.cos(t) + r["com_v"]*w*math.sin(t))
            assert m == pytest.approx(0, abs=1e-6*w*600)


def test_empty_bottle_split_matches_lever_rule():
    size = "standard"
    f = cf.fittings("neck", size)
    g = fm._glass(size)
    r = fm.split(size, 0, 0.0, 0.0, 0.0)
    share = (g["com_u"]-61.0)/(f["rear_u"]-61.0)
    assert r["rear_n"] == pytest.approx(share*fm.GLASS_KG[size]*fm.G)
    assert 2 < fm._glass("methuselah")["wall_mm"] < 8


@pytest.mark.parametrize("size", cf.SIZES)
def test_loads_envelope(size):
    ld = fm.loads(size)
    full = ld["full_weight_n"]
    # Full and neck up: the heel takes W sin 50.
    assert ld["heel_max_n"] == pytest.approx(full*math.sin(math.radians(50)), abs=0.2)
    # Pouring, the forward pull never exceeds half the empty-plus-kept weight.
    assert 0 < ld["forward_max_n"] <= 0.5*full + 0.1
    assert ld["forward_max_at"][0] > 0


@pytest.mark.parametrize("size", cf.SIZES)
def test_seats_and_heel(size):
    for end in ("front", "rear"):
        s = fm._v_seat(size, end)
        assert s["flank_left_mm"] > 0          # contact stays on the flank
        assert s["glass_over_apex_mm"] > 0
        assert s["lift_to_unseat_mm"] > 5
    h = fm._heel(size)
    assert 0 < h["ring_covered"] <= 1
    if size == "standard":
        assert h["ring_covered"] == pytest.approx(1)


@pytest.mark.parametrize("size", cf.SIZES)
def test_restraint_geometry(size):
    b = cf.BOTTLE[size]
    f = cf.fittings("neck", size)
    rs = fm.restraint(size)
    c = rs["collar"]
    assert c["front_face_u"] >= 61.0 + 18/2 + fm.COLLAR_GAP
    assert c["aft_face_u"] < f["straps"][0] - cf.STRAP_W/2
    assert c["liner_bears_r"][1] - c["liner_bears_r"][0] >= fm.COLLAR_LAND - 0.5
    assert c["aft_face_u"] <= b.shoulder + fm.COLLAR_MIN_L
    path = rs["legs"]["path_u_rho"]
    assert path[0][0] == c["aft_face_u"]
    assert path[-1][0] == pytest.approx(f["heel_u"], abs=0.1)
    for (u0, r0), (u1, r1) in pairwise(path):
        for k in range(11):
            u = u0 + (u1-u0)*k/10
            assert r0 + (r1-r0)*k/10 >= b.radius_at(min(u, b.length)) - 0.1
    for v in rs["gaps"].values():
        assert v > 0
    lo = rs["loads"]
    assert lo["collar_axial_n"] + lo["wrap_axial_n"] == pytest.approx(lo["target_n"], abs=0.2)
    assert lo["target_n"] == pytest.approx(fm.HANDLING*lo["forward_static_n"], abs=0.2)


def test_mouth_errors():
    m = fm.mouth("methuselah")
    assert m["no_liners_mm"] == pytest.approx(-cf.LINER/fm.SIN60, abs=0.01)
    assert abs(m["front_liner_missing_mm"]) > abs(m["no_liners_mm"])
    assert m["neck_index_wrong_mm"]["standard"] > 0      # a smaller index lifts the mouth


def test_report_is_json():
    rep = fm.report()
    assert set(rep["sizes"]) == set(cf.SIZES)
    json.dumps(rep)
    for s in rep["sizes"].values():
        assert "_rows" not in s["loads"]
        assert "_side" not in s["restraint"]
        assert s["sweep"]["restraint_receiver"]["mm"] > 0
        assert s["tip_feet_only"]["support_x"][0] < s["tip_feet_only"]["com_x"]
