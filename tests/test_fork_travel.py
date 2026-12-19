"""Fork's two carry assemblies, service access and revised manufacturing blanks."""

import csv
from collections import Counter
from decimal import Decimal
from pathlib import Path

import numpy as np
import pytest
from shapely import Point

from spiderpig import cradle_forms as forms
from spiderpig import fork_mounts as mounts
from spiderpig import fork_travel as kit


@pytest.fixture(scope="module")
def models():
    return {key: kit.build(key) for key in kit.SIZES}


def test_service_access_and_locks(models):
    for key, m in models.items():
        seats = forms._mounts(forms.setting("fork", key))
        for u, v in seats:
            for panel in m.panels:
                if panel.name in ("Tray rib", "Rib backing", "Rib face"):
                    # Inner mortise, shank clearance, recessed head.
                    r = {"Tray rib": 5.85, "Rib backing": 3.2, "Rib face": 4.8}[panel.name]
                    assert Point(u, v).distance(panel.poly) > r
                elif panel.axis == "z" and min(abs(panel.lo), abs(panel.hi)) >= 150:
                    # Clear a straight driver and the head at level on both sides.
                    t = panel.path[50] if panel.path else (0, 0, 0, 0)
                    x, y, _, a = t
                    local = forms.world((u-x, 550+v-y, 0), (0, 0, 0, -a))
                    assert Point(local[:2]).distance(panel.poly) > 5, (panel.name, key)
        for p in m.panels:
            if p.name.endswith(" key"):
                assert p.hi-p.lo == 8
            if p.name == "Heel rest":
                assert p.axis == "x"
                assert len(p.poly.interiors) == 2
            if p.name in ("Bow frame", "Hinge tower", "Lip bearing"):
                for a in (kit.PARK, 0):
                    x, y, _ = forms.world((0, -24, 0), (0, 550, 0, a))
                    assert Point(x, y).distance(p.poly) > 3.17


def test_both_bridge_slots_actually_release_the_bars(models):
    m = models["standard"]
    for name, x, _ in kit.TIES:
        bridge = next(p.poly for p in m.panels if p.name == name.title()+" bridge")
        for sign, z in [(-1, -130), (1, 151)]:
            for dz in range(11):
                assert Point(x, z+dz*sign).distance(bridge) >= 3
                assert Point(x+18, z+dz*sign).distance(bridge) >= 4


def test_packing_keeps_linkage_and_separates_the_carry_halves(models):
    for size, model in models.items():
        count = len(model.parts)
        data, report = kit.scene(model, size)
        assert len(model.parts) == count
        assert report["module_count"] == 2
        assert report["crosspieces"] == 5
        assert data["box"] == [750, 320, 850]
        assert ["Drive rail pad", "Drive runner"] in report["pad_contacts"]
        assert ["Runner riser", "Idle runner"] in report["pad_contacts"]
        assert report["bundle_gap_mm"] >= 16
        assert min(report["wall_gaps_mm"]) >= 13.9
        assert report["closest"][0][0] >= 9.99
        assert {p["bundle"] for p in data["parts"] if p["frames"][-1][-1]} == {
            "drive", "idle", "box"}
        for p in data["parts"]:
            assert len(p["frames"]) == len(kit.STEPS)
            if p["name"].endswith(" shaft"):
                assert all(frame[-1] for frame in p["frames"])
            if p["role"] in ("bottle", "receiver") or p["name"].endswith(" lock"):
                assert not p["frames"][2][-1]
            if p["name"] in ("Neck blade", "Rear V", "Heel rest"):
                assert p["bundle"] == "idle"
                assert p["frames"][-1][-1]
        assert len(mounts.loads(size)["_rows"]) == 81*21
        drops = mounts.pour_paths(size)
        assert drops[1]["release"] == "runback"
        assert drops[1]["from_deg"] == -50
        assert all(not p["wood_hits_deg"] and p["rim_margin_mm"] > 0 for p in drops)


def test_all_sizes_draw_the_same_travel_geometry(models):
    data = kit.size_data(models["methuselah"])["variants"][0]
    assert [p["key"] for p in data["fittings"]] == list(kit.SIZES)
    for fit in data["fittings"]:
        combined = data["parts"] + fit["parts"]
        assert fit["front_u"] == 61
        model = models[fit["key"]]
        assert Counter(p["name"] for p in combined) == Counter(p["name"] for p in model.parts)
        assert [p for p in model.parts if not p.get("fitted")] == data["parts"]
        assert all(len(p["poses"]) == 81 for p in combined if "poses" in p)
        assert sum(p["name"] == "Bridle" for p in combined) == 2
        blade = next(p for p in combined if p["name"] == "Neck blade")
        assert np.min(blade["vertices"][::3]) == 52


def test_cut_profiles(tmp_path):
    result = kit.profiles(kit.build(finished=False), tmp_path, kit.build())
    assert len(result) == 39
    assert len(list(tmp_path.glob("*.dxf"))) == 39
    assert result[32][1:] == ("Small-part blanks", 2, 200.0, 150.0)
    assert [line[2] for line in result[33:37]] == [1]*4
    assert [result[i-1][2] for i in (16, 17, 38, 39)] == [1]*4
    assert result[30][2:] == (4, 42, 37)
    assert result[31][2:] == (6, 14, 12)

    # Re-quoting the two outside skins changed the part quantities and price.
    root = Path(__file__).parents[1]/"docs/agentlib/pourer/forms"
    with (root/"fork-cutting.csv").open() as handle:
        cuts = list(csv.DictReader(handle))
    for line, (key, _, qty, w, h) in zip(cuts, result, strict=True):
        assert line["profile_id"] == key
        assert int(line["qty quoted"]) == qty
        assert [float(line["mm_w"]), float(line["mm_h"])] == pytest.approx([w, h], abs=.002)
    assert sum(Decimal(p["subtotal_USD"] or "0") for p in cuts) == Decimal("1142.39")
    with (root/"fork-hardware.csv").open() as handle:
        priced = [p for p in csv.DictReader(handle) if p["subtotal_USD"]]
    for p in priced:
        assert p["McMaster-Carr"] in p["link"]
        assert int(p["used"]) <= int(p["packs"])*int(p["pack_size"])
        assert int(p["packs"])*Decimal(p["pack_USD"]) == Decimal(p["subtotal_USD"])
    assert sum(Decimal(p["subtotal_USD"]) for p in priced) == Decimal("297.80")
