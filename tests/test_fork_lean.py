"""The lean Fork Travel wood list: its count, its price law and its nest on stock."""
from __future__ import annotations

import pytest

from spiderpig import cradle_forms_stock as stock
from spiderpig import fork_lean as fl

pytestmark = pytest.mark.construction


@pytest.fixture(scope="module")
def lean():
    return fl.lean()


def test_lean_list_counts(lean):
    pieces = fl.pieces(lean)
    assert sum(p.layers for p in pieces) == 35            # was 49
    assert len({fl._key(p.poly) for p in lean.parts}) == 20  # distinct profiles, was 34
    rows, local = fl.scs_files(lean)
    assert local == 0                                     # every ply routable
    assert len(rows) == 21
    assert lean.bought == ["dowel", "angle", "standoff"]


def test_law_prices_the_quoted_parts():
    # A tiny part pays the floor; the quantity factor follows the quoted tiers.
    assert fl.one_off(stock.box(0, 0, 20, 20)) == fl.FLOOR
    assert fl.factor(1) == 1.0
    assert fl.factor(2) == 0.75
    assert 0.6 < fl.factor(4) < 0.7


def test_lean_layout_validates(lean):
    parts, lay = fl.pack(lean, fl.HALF, "net", res=4.0)
    assert lay.ok
    assert lay.sheets_used == 2
    assert stock.validate(lay, parts) == []


def test_board_variant_fits_one_panel(lean):
    boarded = fl.with_board(lean)
    parts, lay = fl.pack(boarded, fl.SINGLE, "net", res=2.0)
    assert lay.ok
    assert lay.sheets_used == 1
    assert stock.validate(lay, parts) == []
