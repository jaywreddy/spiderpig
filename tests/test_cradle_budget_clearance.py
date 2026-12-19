"""The budget pourer's swing clearance screen (spiderpig/cradle_budget_clearance.py): pure
Python, each test well under a second but the copy check (it imports the cradle)."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from spiderpig import cradle_budget_clearance as bc


def test_place_turns_about_the_pivot():
    pts = bc.place([(0.0, 0.0), (100.0, 0.0), (0.0, 50.0)], 30.0, (0.0, 550.0))
    assert pts[0] == pytest.approx((0.0, 550.0))
    assert pts[1] == pytest.approx((100 * math.cos(math.radians(30)), 550 + 50.0))
    assert pts[2] == pytest.approx((-25.0, 550 + 50 * math.cos(math.radians(30))))


def test_vertical_gap_exact_for_rectangles_and_a_tilted_edge():
    rec = [(-120.0, 18.0), (120.0, 18.0), (120.0, 243.0), (-120.0, 243.0)]
    assert bc.vertical_gap(bc._rect(-10, 10, 263, 300), rec)[0] == pytest.approx(20.0)
    assert bc.vertical_gap(bc._rect(130, 150, 0, 300), rec) == (None, None)
    tri = [(100.0, 250.0), (140.0, 300.0), (100.0, 300.0)]      # lowest at its vertex
    gap, x = bc.vertical_gap(tri, rec)
    assert (gap, x) == (pytest.approx(7.0), 100.0)


def test_neck_and_rear_apex_follow_a_120_degree_v():
    b = bc.BOTTLES[-1]
    lay = bc.Layout()
    assert bc.rear_apex(b, lay) == pytest.approx(-(87.0 + 2.0) / math.sin(math.radians(60)))
    assert bc.neck_apex(b, lay) == pytest.approx(-26.0 / math.sin(math.radians(60)))


def test_default_outline_fails_only_on_the_6l_rear_pegs():
    rep = bc.sweep()
    assert not rep["pass"]
    assert rep["failures"]
    assert all("rear pegs" in f for f in rep["failures"])
    failed = {k for k, e in rep["bottles"].items() if not e["pass"]}
    assert failed == {"imperial", "methuselah"}
    for e in rep["bottles"].values():           # clearance itself holds everywhere
        c = e["cylinder"]
        assert c["rim_gap_mm"] >= 20.0
        assert all(p["base_gap_mm"] >= 10.0 for p in c["pieces"].values())


def test_recommended_outline_passes_with_the_cylinder():
    rep = bc.sweep(bc.RECOMMENDED)
    assert rep["pass"], rep["failures"]
    assert rep["cylinder_pass"]
    assert all(e["receiver"] == "cylinder" for e in rep["bottles"].values())
    assert rep["cheeks"]["lateral_gap_mm"] == pytest.approx(11.0)
    json.dumps(rep, allow_nan=False)             # strict JSON


def test_a_much_taller_receiver_fails_the_rim_gap():
    rep = bc.sweep(replace(bc.RECOMMENDED, receiver_h=330.0))     # even tapered
    assert not rep["pass"]
    assert any("tapered receiver" in f for f in rep["failures"])
    assert rep["bottles"]["methuselah"]["cylinder"]["rim_gap_mm"] < 20.0


def test_a_low_pivot_fails_the_base():
    rep = bc.sweep(replace(bc.RECOMMENDED, pivot=(0.0, 480.0), receiver_h=150.0))
    assert any("over the base" in f for f in rep["failures"])


def test_tapered_receiver_is_tried_when_the_cylinder_fails():
    # 45 mm taller: the methuselah hits the cylinder's top edge, the tapered neck clears
    rep = bc.sweep(replace(bc.RECOMMENDED, receiver_h=270.0))
    m = rep["bottles"]["methuselah"]
    assert not m["cylinder"]["pass"]
    assert m["receiver"] == "tapered"
    assert rep["pass"]
    assert not rep["cylinder_pass"]


def test_seat_flags_a_rear_block_on_the_shoulder():
    lay = replace(bc.RECOMMENDED, rear_u={**bc.RECOMMENDED.rear_u, "methuselah": 240.0})
    s = bc.seat(bc.BOTTLES[-1], lay)
    assert any("shoulder" in f for f in s["failures"])


@pytest.mark.slow
def test_bottles_match_the_cradle_sizes():
    from spiderpig.construction import cradle as cr

    assert len(bc.BOTTLES) == len(cr.SIZES)
    for b, z in zip(bc.BOTTLES, cr.SIZES, strict=True):
        assert (b.key, b.length, b.r, b.r_neck, b.neck, b.shoulder) == (
            z.key, z.length, z.r, z.r_neck, z.neck, z.shoulder)
        assert b.profile() == z.profile()
    assert bc.TAPERED == cr.DECANTER_PROFILE
