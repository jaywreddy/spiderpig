"""The pourer studies' wood cut from 18 mm sheet: orientation, packing, validation."""

from __future__ import annotations

import pytest
from shapely import Polygon, box
from shapely.affinity import translate

from spiderpig import cradle_forms as forms
from spiderpig import cradle_forms_stock as stock

HALF = stock.STOCKS[0]


def _panel(poly, t, axis="z", mat="birch"):
    return forms.Panel("p", "r", poly, 0, t, axis, None, mat)


def test_thin_prism_turns_to_one_board():
    # A 262 mm deep cross box skin, 18 mm thin in its drawn profile.
    p = stock.piece_of("skin", _panel(box(0, 0, 108, 18), 262))
    assert p.layers == 1
    assert sorted(p.poly.bounds[2:]) == pytest.approx([108, 262])
    assert "turned" in p.note


def test_profile_stacks_layers():
    vee = Polygon([(-131, 0), (131, 0), (131, 90), (0, 20), (-131, 90)])
    assert stock.piece_of("V", _panel(vee, 36)).layers == 2
    assert stock.piece_of("V", _panel(vee, 18)).layers == 1
    assert stock.piece_of("V", _panel(vee, 18.5)).layers == 1


def test_blank_keeps_cutouts_open():
    ring = box(0, 0, 300, 300).difference(box(50, 50, 250, 250))
    assert isinstance(ring, Polygon)
    p = stock.piece_of("ring", _panel(ring, 18))
    assert stock.outline(p, "blank").area == pytest.approx(ring.area)
    notch = box(0, 0, 300, 300).difference(box(100, 200, 200, 300))
    assert stock.outline(stock.piece_of("n", _panel(notch, 18)), "blank").area == 90000


def test_pack_nests_in_a_cutout_and_validates():
    frame = box(0, 0, 500, 500).difference(box(60, 60, 440, 440))
    assert isinstance(frame, Polygon)
    ring = stock.Piece("ring", "birch", frame, 1, 18)
    small = stock.Piece("small", "birch", box(0, 0, 300, 300), 1, 18)
    one = stock.Stock("t", "t", 520, 520, 1, 1.0)
    lay = stock.pack("t", [ring, small], one, "net")
    assert lay.ok, lay.unplaced
    assert stock.validate(lay, [ring, small]) == []


def test_validate_catches_overlap_kerf_and_trim():
    lay = stock.Layout("t", HALF, "net", 4.0, 6.0)
    a = box(10, 10, 110, 110)
    lay.placed = [stock.Placed("a", 0, "birch", 0, a),
                  stock.Placed("b", 0, "birch", 0, translate(a, 102, 0)),
                  stock.Placed("c", 0, "birch", 0, translate(a, -8, 300))]
    errors = stock.validate(lay)
    assert any("a and b" in e for e in errors)
    assert any("c: outside" in e for e in errors)


def test_kerf_raster_is_conservative():
    parts = [stock.Piece(f"b{i}", "birch", box(0, 0, 97.3, 51.1), 1, 18) for i in range(40)]
    lay = stock.pack("t", parts, HALF, "net", kerf=4, trim=6, res=3)
    assert lay.placed
    assert stock.validate(lay, parts) == []


@pytest.mark.parametrize("key", ["crescent", "relay"])
def test_design_fits_two_half_sheets(key):
    parts, lay, tried = stock.plan(key)
    for t in tried:
        assert stock.validate(t, parts) == []
    assert lay is not None, [t.unplaced for t in tried]
    assert lay.stock is HALF
    names = {p.name for p in parts}
    assert {"Cross box skin 1", "Heel rest"} <= names
    for p in parts:
        assert p.layers * stock.LAYER < 120, p  # no 262/18 stacks
