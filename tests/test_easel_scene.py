"""Compare what the offline viewer actually reads to the engineering placements."""

import json
from collections import Counter
from pathlib import Path

import pytest
from shapely import Polygon

from spiderpig.easel import design
from spiderpig.easel.scene import write

pytestmark = pytest.mark.construction


@pytest.fixture
def data(tmp_path: Path) -> dict:
    path = tmp_path / "easel.json"
    write(path, design)
    assert path.stat().st_size < 2_000_000
    return json.loads(path.read_text())


def test_every_ply_and_placement(data: dict) -> None:
    parts = {p["key"]: p for p in design.PARTS if not p.get("tool")}
    assert data["parts"].keys() == parts.keys()
    counts = Counter(p["part"] for p in data["placed"])
    assert counts == {k: p["qty"] for k, p in parts.items()}
    for key, part in data["parts"].items():
        assert part["qty"] == counts[key]
        rings = part["rings"]
        outline = Polygon(rings[0], rings[1:])
        assert outline.is_valid
        assert outline.hausdorff_distance(parts[key]["outline"]) < 0.04
    assert data["placed"] == json.loads(json.dumps(design.PLACED, default=float))
    for row, actual in zip(design.HARDWARE, data["hardware"], strict=True):
        for k in ("key", "frame", "position", "sides", "turn", "axis", "solids"):
            assert actual[k] == json.loads(json.dumps(row[k], default=float))
        assert actual["qty"] == row["qty"]
        purchase = next(h for h in design.HARDWARE if h["key"] == actual["item"])
        assert purchase["qty"] > 0


def test_samples(data: dict) -> None:
    assert len(data["poses"]) == len(design.TILTS)
    for tilt in (-50, -30, -10, 0, 30):
        actual = data["poses"][tilt - data["rest"]]
        for key, expected in design.pose(tilt).items():
            assert actual[key] == pytest.approx(expected)
    for i, pose in enumerate(data["fold"]):
        for key, expected in design.fold_pose(i / (len(data["fold"]) - 1)).items():
            assert pose[key] == pytest.approx(expected)


def test_bottle_seats(data: dict) -> None:
    assert {b["key"] for b in data["bottles"]} == set(design.BOTTLES)
    for bottle in data["bottles"]:
        key = bottle["key"]
        seat = bottle["seat"]
        assert bottle["axis"] == design.AXIS[key]
        assert bottle["profile"] == [list(p) for p in design.BOTTLES[key].profile()]
        assert seat["heel"][0] == design.heel_u(key)
        assert seat["flip"] == (key == "magnum")
        heel = design.PART["heel"]["outline"]
        ys = [seat["heel"][1] + (-y if seat["flip"] else y) for _, y in heel.exterior.coords]
        assert [min(ys), max(ys)] == pytest.approx(design.heel(key).bounds[1::2])
        if key in design.SIX:
            assert seat["lift"] is None
        else:
            assert seat["lift"] == pytest.approx(
                [design.RV_U[key] - design.T / 2, design.APEX[key], 0]
            )
