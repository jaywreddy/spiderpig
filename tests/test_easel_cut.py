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
    assert cut.price(sheets)["usd"] < 264.66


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
    assert all((h["estimated"] == "True") == (not h["source"].startswith("http")) for h in rows)
    with (tmp_path / "parts.csv").open() as f:
        assert {p["key"]: int(p["qty"]) for p in csv.DictReader(f)} == {
            p["key"]: p["qty"] for p in design.PARTS
        }


def test_coupon_and_kerf(tmp_path: Path) -> None:
    sheet = cut.coupon()
    assert len(sheet.pieces[0].outline.interiors) == 12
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


def test_upload_files(tmp_path: Path) -> None:
    for i, sheet in enumerate([*cut.nest(), cut.coupon()], 1):
        name = f"sheet-{i}" if sheet.pieces[0].key != "fit" else "sheet-coupon"
        svg = tmp_path / f"{name}.svg"
        # write reads both files back and compares the actual outlines.
        cut.write(sheet, svg, tmp_path / f"{name}.dxf")
        assert svg.read_bytes() == (cut.DOCS / svg.name).read_bytes()
        assert "<text" not in svg.read_text()
