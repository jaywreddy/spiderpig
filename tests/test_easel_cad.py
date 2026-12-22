"""The Easel STEP has a solid per ply and per hardware envelope."""

from __future__ import annotations

from collections import Counter
from pathlib import Path

import build123d as bd
import numpy as np
import pytest

from spiderpig.easel import cad, design

pytestmark = pytest.mark.construction


def test_pinion_solids(tmp_path: Path) -> None:
    parts = cad.components(keys={"flange", "dowel"})
    bodies = cad.place(parts, design.pose(0))
    assert {b.key for b in bodies} == {"flange", "dowel"}
    assert all(b.solid.is_valid and b.kg > 0 for b in bodies)
    assert len({b.name for b in bodies}) == len(bodies)
    assert cad.mass(bodies)[1][2] == pytest.approx(0, abs=1e-6)
    path = tmp_path / "pinion.step"
    assert bd.export_step(cad.assembly(bodies), path)
    imported = bd.import_step(path)
    assert len(imported.solids()) == len(bodies)
    assert {c.label for c in imported.children} == {b.name for b in bodies}
    assert all(c.color is not None for c in imported.children)


def test_common_and_gap() -> None:
    def cube(k: str, x: float) -> cad.Body:
        solid = bd.Solid.make_box(2, 2, 2).moved(bd.Location((x, 0, 0)))
        solid.label = k
        return cad.Body(k, "tray", solid, 1.0)

    rows = cad.neighbours([cube("a", 0), cube("b", 1), cube("c", 3.5)])
    assert len(rows) == 2
    assert rows[0]["common_mm3"] == pytest.approx(4.0)
    assert rows[0]["gap_mm"] == 0
    assert rows[1]["gap_mm"] == pytest.approx(0.5)
    assert rows[1]["common_mm3"] == 0


@pytest.mark.slow
def test_level() -> None:
    pose = design.pose(0)
    bodies = cad.place(cad.components(), pose)
    expected = Counter(p["part"] for p in design.PLACED)
    for h in design.HARDWARE:
        expected[h["key"]] += len(h["sides"]) * len(h["position"]) * len(h["solids"])
    assert Counter(b.key for b in bodies) == expected
    assert all(b.solid.is_valid for b in bodies)
    kg, c = cad.mass(bodies)
    ref, xy = cad.design_mass(pose)
    assert kg == pytest.approx(ref, rel=0.05)
    # Keep the complete-machine mass check and compare centres on the
    # same parts: the removable straps alone weigh 181 g above the drive.
    bare, xy = cad.design_mass(pose, bare=True)
    assert kg == pytest.approx(bare, rel=0.05)
    assert np.linalg.norm(c[:2] - xy) < 15
    rows = cad.neighbours(bodies)
    contacts = {r["intended"] for r in rows if r["gap_mm"] < 1e-6}
    assert {
        "brake",
        "slip clutch",
        "bonded race lining",
        "bonded crank lining",
        "glued seat",
    } <= contacts
    assert any(r["intended"] == "epoxy bond gap" and abs(r["gap_mm"] - 0.15) < 0.01 for r in rows)
    assert all(r["common_mm3"] <= 1e-6 for r in rows)
