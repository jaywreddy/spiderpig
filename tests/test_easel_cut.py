"""Fabrication regressions for the Easel."""

from __future__ import annotations

import csv
from collections import Counter
from itertools import combinations
from pathlib import Path

import pytest
import shapely as sh

from spiderpig import fork_ponoko as shop
from spiderpig.easel import cut, design

pytestmark = pytest.mark.hardware


def test_nest_and_price() -> None:
    sheets = cut.nest()
    assert len(sheets) <= 4
    counts = Counter(p.key for s in sheets for p in s.pieces)
    assert counts == {p["key"]: p["qty"] for p in design.PARTS}
    lines = []
    for sheet in sheets:
        pieces = [p.outline for p in sheet.pieces]
        assert all(sh.box(0, 0, *shop.BED).covers(g) for g in pieces)
        assert all(a.distance(b) >= shop.GAP for a, b in combinations(pieces, 2))
        x, y, w, h = sh.total_bounds(pieces)
        assert (x, y) == pytest.approx((0, 0))
        lines.append(("birch62", w, h, sum(shop.cut_length(g) for g in pieces)))
    for n in range(1, 4):
        assert cut.price(sheets, n) == shop.cart_price(lines * n)
    assert cut.price(sheets)["usd"] == pytest.approx(301.27)
    assert max(cut.grain_errors(sheets, design).values()) <= 15


def test_grain_follows_the_mirrored_arm_and_both_plies() -> None:
    import math

    sheets = cut.nest()
    grain = cut.Grain(sheets)
    chord = math.degrees(math.atan2(*design.CR[::-1]))
    assert grain.angle(chord, "wheel", "sickle") == pytest.approx(3.806, abs=0.001)
    assert grain.angle(0, "crank", "sixv", "doubler") == 0
    assert grain.angle(0, "rib", "rib2") == 15
    assert grain.angle(0, "plate", "plate2") == 75


def test_invalid_nest(tmp_path: Path) -> None:
    path = tmp_path / "nest.csv"
    with (cut.DOCS / "nest.csv").open() as f:
        rows = list(csv.reader(f))

    def save(table: list[list[str]]) -> None:
        with path.open("w", newline="") as f:
            csv.writer(f).writerows(table)

    save(rows[:-1])
    with pytest.raises(ValueError, match="missing"):
        cut.nest(path=path)
    a, b = [r for r in rows if r[1] == "plate"]
    a[2] = b[2]
    save(rows)
    with pytest.raises(ValueError, match="handed"):
        cut.nest(path=path)
    a[2] = str(-int(b[2]))
    a, b = [r for r in rows if r[1] == "flange" and r[2] == "1"]
    a[0] = b[0]
    a[3:] = b[3:]
    save(rows)
    with pytest.raises(ValueError, match="spacing"):
        cut.nest(path=path)


def test_order_csv(tmp_path: Path) -> None:
    cut.bom(tmp_path)
    for file in ("hardware.csv", "parts.csv"):
        assert (tmp_path / file).read_bytes() == (cut.DOCS / file).read_bytes()
    with (tmp_path / "hardware.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert sum(float(h["price"]) * int(h["qty"]) for h in rows) == pytest.approx(
        sum(h["price"] * h["qty"] for h in design.HARDWARE)
    )
    assert sum(int(h["qty"]) for h in rows) == sum(h["qty"] for h in design.HARDWARE)
    assert all(h["source"].startswith("http") for h in rows)
    assert [h["key"] for h in rows if h["estimated"] == "True"] == ["disc_A"]
    assert sum(float(h["shipping"]) for h in rows) == pytest.approx(74.99)
    for supply, total in ((False, 251.04), (True, 294.67)):
        paid = sum(
            int(h["packs"]) * float(h["pack_price"])
            for h in rows
            if supply or h["supply"] == "False"
        )
        assert round(paid, 2) == cut.basket(design, supply) == total
    with (tmp_path / "parts.csv").open() as f:
        assert {p["key"]: int(p["qty"]) for p in csv.DictReader(f)} == {
            p["key"]: p["qty"] for p in design.PARTS
        }


def test_coupon_and_kerf(tmp_path: Path) -> None:
    sheet = cut.coupon()
    assert len(sheet.pieces[0].outline.interiors) == 15
    middle = sorted(
        g.bounds[3] - g.bounds[1]
        for g in sheet.pieces[0].outline.interiors
        if abs(sh.Polygon(g).centroid.x - 27) < 0.01
    )
    assert middle == pytest.approx([design.PIND, 6.4, 9.7, 10.9, 12.9])
    assert shop.line_price(*sheet.line) < 20
    compensated = cut.coupon(kerf=0.18)
    assert compensated.size == pytest.approx(tuple(x + 0.18 for x in sheet.size))
    assert compensated.pieces[0].outline.area > sheet.pieces[0].outline.area
    assert cut.nest(kerf=0.18)
    svg = tmp_path / "coupon.svg"
    cut.write(compensated, svg, tmp_path / "coupon.dxf")
    svg.write_text(svg.read_text().replace("mm", "in", 1))
    with pytest.raises(ValueError, match="scale"):
        cut.verify(compensated, svg)


def test_pack_cuts(tmp_path: Path) -> None:
    from ezdxf.entities.lwpolyline import LWPolyline
    from ezdxf.filemanagement import readfile

    keep = {"sheet-1.dxf", "sheet-4.dxf", "sheet-coupon.dxf", "sheet-1.svg"}
    for old in keep | {"sheet-5.dxf", "brake-face-4130.dxf", "bush.dxf"}:
        (tmp_path / old).touch()
    blanks = {
        "disc_A-304-stainless-steel-0.125in.dxf": 44.8,
        "disc_BC-304-stainless-steel-0.125in.dxf": 44.0,
        "bush-mild-steel-0.250in.dxf": 24.75,
    }
    cut.pack_cuts(tmp_path)
    assert {p.name for p in tmp_path.iterdir()} == keep | blanks.keys()
    for name, od in blanks.items():
        doc = readfile(tmp_path / name)
        assert doc.units == 4
        outer, bore = list(doc.modelspace())
        assert outer.dxf.radius * 2 == pytest.approx(od)
        if name.startswith("disc_A-"):
            assert bore.dxf.radius * 2 == pytest.approx(9.7)
        else:
            assert isinstance(bore, LWPolyline)
            points = bore.get_points("xy")
            assert len(points) == 6
            assert bore.closed
            assert 2 * max(y for x, y in points) == pytest.approx(14.45)


def test_upload_files(tmp_path: Path) -> None:
    for i, sheet in enumerate([*cut.nest(), cut.coupon()], 1):
        name = f"sheet-{i}" if sheet.pieces[0].key != "fit" else "sheet-coupon"
        svg = tmp_path / f"{name}.svg"
        # write reads both files back and compares the actual outlines.
        cut.write(sheet, svg, tmp_path / f"{name}.dxf")
        assert svg.read_bytes() == (cut.DOCS / svg.name).read_bytes()
        assert "<text" not in svg.read_text()
