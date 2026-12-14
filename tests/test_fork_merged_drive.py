"""Fork merged drive: the hold wheel, the frame-fixed pawl, the fuse washers, no LEVEL pins."""
from __future__ import annotations

import copy
import math
from itertools import pairwise

import pytest
from shapely import Point

from spiderpig import fork_merged_drive as drive
from spiderpig import fork_onetool as ot
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction
# Building A's list takes a few seconds: the tests on it are slow; the part ones quick.
slow = pytest.mark.slow


@pytest.fixture(scope="module")
def base() -> ot.OnetoolVariant:
    return ot.variant()


@pytest.fixture(scope="module")
def v(base) -> ot.OnetoolVariant:
    return drive.apply(copy.deepcopy(base))


def test_parts_obey_router_rules():
    assert drive.fabrication_faults() == {}
    assert drive.fit_faults() == []


def test_checks_and_faults_without_variant():
    """Every drive check passes 1.4 on its own, and the screen does not trip the fuse."""
    assert drive.faults() == []
    lo, hi = drive.fuse_band()
    assert 1.4 * th.F_CASE["work"] < lo < hi <= th.F_CASE["jam"]
    assert {c.case for c in drive.checks()} == set(th.F_CASE)


def test_why_no_torque_fuse():
    """2 kN at low friction needs about the torque the 496 N screen needs at high
    friction: no torque element can sit between them with wood's or nylon's scatter."""
    low = 2000 * drive.torque_per_n(*drive.FRICTION["low"])
    high = 496 * drive.torque_per_n(*drive.FRICTION["high"])
    assert low < 2.2
    assert high > 1.2
    assert low / high < 1.8


def test_stack_and_pawl():
    st = drive.stack()
    order = [name for name, _ in drive.OUTER]
    for a, b in pairwise(order):
        assert st[a][1] == pytest.approx(st[b][0])
    assert st["fender"][0] == drive.CASE_HALF
    assert st["inner_fuse"] == pytest.approx((-st["fuse"][1], -st["fuse"][0]))
    # The keyed nut sits inside the wheel; the wheel rests on the spacer washers.
    assert st["wheel"][0] <= st["keyed_nut"][0]
    assert st["keyed_nut"][1] <= st["wheel"][1]
    pw = drive.pawl()
    assert pw["head_base_z"] - pw["tip_z"] == pytest.approx(2 * 25.4)
    assert 1.88 <= drive.PAWL["shim"] / drive.PAWL["washers"] <= 3.07
    assert pw["head_base_z"] - drive.SHIELD_Z[1] == pytest.approx(drive.PAWL["shim"])
    assert 4.5 < pw["engage"] < drive.NOTCH["depth"]
    assert pw["spring_lifted"] > drive.SPRING["solid_max"]
    assert pw["nut_z"][1] < pw["thread_top_z"] < drive.SHIELD_Z[0]   # plain shank in the ear
    assert pw["tip_z"] + pw["lift"] > pw["rim_z"]
    assert drive.notch_width_needed() < drive.NOTCH["w"]
    # After a fuse trip the screw moves by the stroke: the pawl still bears on the wheel.
    assert drive.trip_overlap() >= drive.CLEAR_MIN["pawl_overlap_after_trip"]


def test_clearances():
    c = drive.clearances()
    for k, x in c.items():
        if k not in drive.INFO_ONLY:
            assert x >= drive.CLEAR_MIN.get(k, 2.0), k


def test_wheel_shape():
    w = drive.wheel()
    assert w.bounds[2] == pytest.approx(drive.WHEEL_R, abs=0.1)
    # Ten notches and the spinner square, plus the hex pocket.
    assert len(w.interiors) == 2
    r = drive.WHEEL_R - 2
    solid = [w.contains(Point(r * math.cos(math.radians(k)), r * math.sin(math.radians(k))))
             for k in range(360)]
    notches = sum(1 for k in range(360) if solid[k - 1] and not solid[k])
    assert notches == drive.NOTCH["n"]
    top = th.f.disc((0.0, drive.WHEEL_R - 2), 1.0)
    assert not w.intersects(top)          # a notch at +z for the pawl


@slow
def test_apply_edits_in_place(base, v):
    keys = [p.key for p in v.profiles]
    assert len(set(keys)) == len(keys)
    assert set(drive.ADDED) <= set(keys)
    assert not set(drive.DROP_PROFILES) & set(keys)
    assert sum(p.qty for p in v.profiles) == sum(p.qty for p in base.profiles) + 2
    shield = next(p for p in v.profiles if p.key == "shield").poly
    px, py = drive.pawl_point()
    assert shield.bounds[2] > px
    assert not shield.contains(th.f.disc((px, py), 1.0))
    assert "fuse-washer" in v.pockets
    for p in v.profiles:
        if p.key in drive.LIPS:
            assert not any(drive._is_pin_hole(r, drive.LIPS[p.key]) for r in p.poly.interiors)
    assert drive.faults(v) == []


@slow
def test_apply_is_idempotent_and_keeps_a(base, v):
    w = drive.apply(copy.deepcopy(v))
    assert [p.key for p in w.profiles] == [p.key for p in v.profiles]
    assert len(w.extra) == len(v.extra)
    # Removing the pin holes changes no structural check of A's.
    a, b = ot.min_sf(base), ot.min_sf(v)
    assert set(a) == set(b)
    assert all(math.isclose(a[k], b[k]) for k in a)


@slow
def test_apply_before_profiles(base):
    w = copy.deepcopy(base)
    saved, w.profiles = w.profiles, []
    drive.apply(w)
    assert "profiles" not in w.drive_state
    assert [p.key for p in w.drive_profiles] == list(drive.ADDED)
    w.profiles = saved
    drive.apply(w)
    assert drive.faults(w) == []


def test_places_and_hardware():
    pl = drive.places()
    assert {"drive-wheel", "spinner-knob", "fuse-washer", "hw:pawl"} <= set(pl)
    assert len(pl["fuse-washer"]) == 2
    hw = drive.hardware()
    assert sum(h["qty"] for h in hw if "4-1/2" in h["item"]) == -2


@slow
def test_merged_variant():
    """`fork_merged.variant()` calls `apply`: its geometry and the drive both pass and every
    drive piece is placed."""
    m = pytest.importorskip("spiderpig.fork_merged")
    w = m.variant()
    assert drive.faults(w) == []
    assert m.faults(w) == []
    assert m.unplaced(w) == []
    knob = drive._knob_place(w)
    assert knob[0][3] == "shaft"


def test_flat_pawl_tip_clears_notch_floor_at_an_angle():
    from shapely import box
    from shapely.affinity import rotate

    r = drive.WHEEL_R
    tip = box(-6.35, r - drive.pawl()["engage"], 6.35, r + 12)
    wood = drive.wheel()
    for angle in range(-9, 10):
        assert wood.distance(rotate(tip, angle, origin=(0, r))) > 0.5
