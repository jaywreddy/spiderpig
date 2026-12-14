"""The merged Fork's wood trim (`spiderpig.fork_merged_trim`): what it saves and holds."""
from __future__ import annotations

import copy

import pytest

from spiderpig import fork_merged as m
from spiderpig import fork_merged_trim as t

pytestmark = pytest.mark.construction


@pytest.fixture(scope="module")
def pair():
    """(untrimmed, trimmed) merged variants, the strict preset."""
    t.use("strict")
    v0 = m.variant()
    v1 = copy.deepcopy(v0)
    t.apply(v1)
    return v0, v1


def test_pad_keeps_a_rim_round_the_receiver():
    assert t.pad().area < 3.2 * 48.5**2
    assert t.PAD["r"] - t.PAD["receiver_r"] >= 12


def test_runner_sf_falls_with_span_and_rises_with_width():
    from shapely import box
    rail = box(0, 0, 600, 100)
    assert t.runner_sf(rail, 100) > t.runner_sf(rail, 300)
    assert t.runner_sf(rail, 300, sf_w=50) < t.runner_sf(rail, 300)


@pytest.mark.slow
def test_trim_saves_wood_and_breaks_nothing(pair):
    v0, v1 = pair
    tr = v1.dims["trim"]
    assert tr["saved_m2"] > 0.02
    assert m.area_m2(v1) < m.area_m2(v0)
    assert t.faults(v1) == []
    keys = {p.key for p in v0.profiles}
    assert {p.key for p in v1.profiles} == keys        # nothing added, nothing dropped
    assert {p.key: p.qty for p in v1.profiles} == {p.key: p.qty for p in v0.profiles}


@pytest.mark.slow
def test_tipping_and_halves_hold(pair):
    _, v1 = pair
    tip = v1.dims["trim"]["tipping"]
    for side in ("plain", "drive"):
        assert tip["after"]["sf"][side] >= tip["before"]["sf"][side] - 1e-9
        assert tip["after"]["sf"][side] >= m.LATERAL_SF
    assert v1.dims["tipping"] is tip["after"]


@pytest.mark.slow
def test_untouched_parts_are_untouched(pair):
    v0, v1 = pair
    mine = {"receiver-pad", "shield", "frame-a", "frame-a-dbl", "runner-a", "runner-b",
            "bridge"}
    for p0, p1 in zip(v0.profiles, v1.profiles, strict=True):
        if p0.key not in mine:
            assert p0.poly.equals(p1.poly), p0.key
