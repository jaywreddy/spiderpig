"""The merged Fork's nest: every piece once, inside the trim, the gap between parts, the
grain kept, and a nest.csv that rebuilds the panels from the profiles."""

import csv
import math
from types import SimpleNamespace

import pytest
from shapely import Polygon, box
from shapely.affinity import rotate, translate

from spiderpig import fork_merged_nest as nm
from spiderpig import fork_thin as th
from spiderpig.fork_merged_identity import sheet_errors

pytestmark = pytest.mark.construction


@pytest.fixture(autouse=True, scope="module")
def _fresh():
    nm._MEMO.clear()


@pytest.fixture(autouse=True)
def _quick(monkeypatch, tmp_path):
    monkeypatch.setenv("SPIDERPIG_NEST_CACHE", str(tmp_path / "cache"))
    monkeypatch.setitem(nm.ALGO, "rounds", 1)
    monkeypatch.setitem(nm.ALGO, "batch", 2)
    monkeypatch.setitem(nm.ALGO, "fit_rounds", 1)
    monkeypatch.setattr(nm, "LADDER", (nm.LADDER[0], nm.FLOOR))
    monkeypatch.setattr(nm, "MODES", ("x", "by"))
    monkeypatch.setattr(nm, "RES", 4.0)          # a coarse raster; the rules stay exact


def frame(w, h, wall):
    return Polygon(box(0, 0, w, h).exterior.coords,
                   [box(wall, wall, w - wall, h - wall).exterior.coords[::-1]])


def variant(*profiles):
    return SimpleNamespace(profiles=[th.Profile(*p) for p in profiles], pockets={})


def small_set():
    return variant(("rail", "Long rail, grain", box(0, 0, 900, 60), 2),
                   ("frame", "Window frame", frame(400, 300, 40), 1),
                   ("disc", "Disc", box(0, 0, 1, 1).centroid.buffer(55, quad_segs=16), 3),
                   ("plate", "Plate (turned)", rotate(box(0, 0, 200, 120), 30), 2))


def test_small_set_nests_with_exact_rules():
    v = small_set()
    n = nm.nest(v, workers=0)
    assert not n.unplaced
    assert nm.faults(v, None) == []
    assert (n.trim, n.gap) == nm.LADDER[0]
    trim, gap = nm.margins(n)
    assert trim >= n.trim - 1e-6
    assert gap >= n.gap - 1e-6
    # the slides close the raster's slack: some neighbour sits within a mm of the gap
    assert gap < n.gap + 1.0
    rails = [p for p in n.places if p.piece.key == "rail"]
    for p in rails:
        x0, y0, x1, y1 = p.poly.bounds
        assert x1 - x0 > y1 - y0                 # grain-locked along the 48 in
    assert sorted((p.piece.key, p.piece.copy) for p in n.places) == sorted(
        (pc.key, pc.copy) for pc in nm.pieces(v))


def test_small_pieces_use_the_big_cutouts():
    """A panel-filling frame still takes the discs inside its window."""
    w, h = nm.PANEL
    t, _ = nm.LADDER[0]
    big = frame(w - 2 * t - 30, h - 2 * t - 30, 60)
    v = variant(("frame", "Panel frame", big, 1),
                ("disc", "Disc", box(0, 0, 1, 1).centroid.buffer(50), 4))
    n = nm.nest(v, workers=0)
    assert not n.unplaced
    assert nm.faults(v, None) == []
    window = Polygon(big.interiors[0])
    f = next(p for p in n.places if p.piece.key == "frame")
    hole = translate(rotate(window, f.angle, origin=(0, 0)), f.dx, f.dy)
    assert all(hole.contains(p.poly) for p in n.places if p.piece.key == "disc")


def test_faults_catch_overlap_trim_and_missing():
    v = small_set()
    n = nm.nest(v, workers=0)
    items = nm.pieces(v)
    a = n.places[0]
    bad = nm.Nest(n.trim, n.gap, [*n.places[1:], nm.Place(
        a.piece, a.panel, a.angle, a.dx - a.poly.bounds[0] + 2, a.dy, translate(
            a.poly, -a.poly.bounds[0] + 2, 0), a.seq)], [], n.mode)
    assert any("trim" in f for f in nm.nest_faults(bad, items))
    on = [p for p in n.places if p.panel == 1]
    p, q = on[0], on[1]
    moved = translate(p.poly, *(c1 - c0 for c0, c1 in zip(p.poly.centroid.coords[0],
                                                           q.poly.centroid.coords[0],
                                                           strict=True)))
    clash = nm.Nest(n.trim, n.gap, [nm.Place(p.piece, 1, p.angle, 0, 0, moved, 0), *[
        x for x in n.places if x is not p]], [], n.mode)
    assert any("apart" in f for f in nm.nest_faults(clash, items))
    short = nm.Nest(n.trim, n.gap, n.places[:-1], [n.places[-1].piece], n.mode)
    assert any("not placed" in f for f in nm.nest_faults(short, items))


def test_oversize_part_is_a_fault_and_written_as_left_over(tmp_path):
    v = variant(("huge", "Too long", box(0, 0, 1300, 100), 1),
                ("tab", "Tab", box(0, 0, 80, 60), 2))
    assert any("not placed" in f for f in nm.faults(v, None))
    st = nm.write(v, tmp_path, image=False)
    assert st["unplaced"] == 1
    assert st["faults"]
    assert "Does not fit: 1 pieces left over (1 huge)" in (
        tmp_path / "panel_24x48_1.svg").read_text()
    with (tmp_path / "nest.csv").open() as fh:
        rows = list(csv.DictReader(fh))
    assert [r["key"] for r in rows if not r["panel"]] == ["huge"]
    assert nm._where(nm.nest(v, workers=0), 1) == "×1, 1 not placed"
    warm = nm._warm_order(nm.pieces(v), tmp_path)
    assert warm is not None
    order, _ = warm
    assert sorted(order) == [0, 1, 2]
    assert st["overflow"] is None
    polys = {p.key: p.poly for p in v.profiles}
    restored = nm._from_csv(nm.pieces(v), polys, tmp_path / "nest.csv")
    assert restored is not None
    assert restored.cached
    assert nm.nest_faults(restored, nm.pieces(v)) == st["faults"]


def test_extra_stock_keeps_its_original_part_numbers_and_fails_two_panel_gate(tmp_path):
    v = variant(("half", "Full width", box(0, 0, 920, 480), 2),
                ("extra", "Third blank", box(0, 0, 340, 360), 1))
    st = nm.write(v, tmp_path, image=False)
    assert st["unplaced"] == 1
    assert st["faults"]
    assert st["overflow"]["pieces"] == 1
    with (tmp_path / "overflow.csv").open() as fh:
        (entry,) = list(csv.DictReader(fh))
    assert entry["number"] == "2"
    assert entry["key"] == "extra"
    assert "Additional stock" in (tmp_path / "overflow.svg").read_text()
    # Verify all three SVGs at generation time. Offload filters *.svg during sync.
    assert not sheet_errors(tmp_path, nm.geometry(v))
    assert len(sheet_errors(tmp_path, "stale")) == 3


def test_csv_rebuilds_the_panels_and_seeds_the_next_search(tmp_path):
    v = small_set()
    st = nm.write(v, tmp_path, image=False)
    assert st["unplaced"] == 0
    assert st["placements"].endswith("nest.csv")
    for k in (1, 2):
        svg = (tmp_path / f"panel_24x48_{k}.svg").read_text()
        assert 'width="1255.2mm"' in svg
        assert 'id="labels"' in svg
    polys = {p.key: p.poly for p in v.profiles}
    with (tmp_path / "nest.csv").open() as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == sum(p.qty for p in v.profiles)
    for r in rows:
        g = translate(rotate(polys[r["key"]], float(r["turn_deg"]), origin=(0, 0)),
                      float(r["dx_mm"]), float(r["dy_mm"]))
        assert math.isclose(g.bounds[0], float(r["x0_mm"]), abs_tol=0.01)
        assert math.isclose(g.bounds[3], float(r["y1_mm"]), abs_tol=0.01)
    # an edited part re-nests from the stored order, new pieces slotted in by area
    edited = variant(*[(p.key, p.part, p.poly, p.qty) for p in v.profiles],
                     ("tab", "New tab", box(0, 0, 80, 60), 1))
    warm = nm._warm_order(nm.pieces(edited), tmp_path)
    assert warm is not None
    order, mode = warm
    keys = [nm.pieces(edited)[i].key for i in order]
    assert sorted(keys) == sorted(pc.key for pc in nm.pieces(edited))
    assert keys.index("tab") > keys.index("frame")
    assert mode in nm.MODES


def test_cache_round_trip(tmp_path):
    v = small_set()
    saved = dict(nm._MEMO)
    nm._MEMO.clear()
    n = nm.nest(v, workers=0)                     # searched, written to this test's cache
    nm._MEMO.clear()
    again = nm.nest(v, workers=0)
    nm._MEMO.update(saved)
    assert again.cached
    assert [(p.piece.key, p.piece.copy, p.panel) for p in again.places] == [
        (p.piece.key, p.piece.copy, p.panel) for p in n.places]


def test_key_names_and_counts():
    assert nm.short("Plain-side runner, tab slots 22 mm out") == "Plain-side runner"
    assert nm.short("Rear saddle (V), plain ply") == "Rear saddle"
    two = [th.Profile("a", "Tray rib, drive side (X bore)", box(0, 0, 1, 1), 1),
           th.Profile("b", "Tray rib, plain side", box(0, 0, 1, 1), 1),
           th.Profile("c", "Heel rest, tenons", box(0, 0, 1, 1), 1)]
    assert nm.key_names(two) == ["Tray rib, drive side (X bore)", "Tray rib, plain side",
                                 "Heel rest"]
    v = small_set()
    n = nm.nest(v, workers=0)
    assert nm._where(n, 3).startswith("×3")


@pytest.mark.slow
def test_the_plate_renders(tmp_path):
    from PIL import Image

    v = small_set()
    n = nm.nest(v, workers=0)
    path = nm.render(v, n, nm.stats(v, n), tmp_path / "panels.webp", dpi=60)
    with Image.open(path) as im:
        assert im.size[0] == 960
        assert im.format == "WEBP"


@pytest.mark.slow
def test_committed_nest_matches_the_merged_profiles():
    """Validate the exact two panels and any separately declared extra stock."""
    from pathlib import Path

    from spiderpig import fork_merged

    path = Path(nm.OUT) / "nest.csv"
    if not path.exists():
        pytest.skip("no committed nest yet")
    v = fork_merged.variant()
    items = nm.pieces(v)
    polys = {p.key: p.poly for p in v.profiles}
    n = nm._from_csv(items, polys, path)
    assert n is not None, "profiles or clearances changed, re-nest"
    errors = nm.nest_faults(n, items)
    if not n.unplaced:
        assert errors == []
        return
    assert len(errors) == len(n.unplaced)
    assert all("not placed" in e for e in errors)
    assert nm.faults(v) == errors
    extra = nm._from_csv(n.unplaced, polys, path.with_name("overflow.csv"))
    assert extra is not None
    assert not nm.nest_faults(extra, n.unplaced)
    assert all(p.panel == 1 for p in extra.places)


def test_area_lower_bound_accounts_for_cutter_clearance_and_internal_material():
    v = variant(("sheet", "Flat rectangle", box(0, 0, 1200, 590), 2))
    assert math.prod(nm.PANEL) > 1200 * 590
    assert nm.area_bound(v, *nm.FLOOR)["deficit_mm2"] > 0
    assert nm.area_bound(small_set(), *nm.FLOOR)["deficit_mm2"] == 0
