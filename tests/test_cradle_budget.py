"""Integration and regression checks for the nonproduction sub-$300 candidate."""

import json
import math
from collections import Counter
from itertools import combinations

import pytest

from spiderpig import cradle_budget as design
from spiderpig import cradle_budget_drive as bd


def test_nest_accounts_for_rotations_and_kerf():
    cut = design.stock()
    wanted = Counter({(k, *sorted([w, h])): q for k, q, w, h in design.BLANKS})
    assert Counter((r["name"], *sorted([r["width"], r["height"]])) for r in cut) == wanted
    for r in cut:
        assert min(r["x"], r["y"]) >= design.TRIM
        assert max(r["x"] + r["width"], r["y"] + r["height"]) <= design.SHEET - design.TRIM
    for a, b in combinations(cut, 2):
        assert any(p[s] + p[length] + design.GAP <= q[s]
                   for p, q in ((a, b), (b, a)) for s, length in (("x", "width"), ("y", "height")))
    with pytest.raises(ValueError, match="one sheet"):
        design.stock(1200)


def test_all_in_cart():
    cart = design.budget()
    assert sum(cart["basis_before_tax"].values()) == 26620
    assert cart["groups"]["Tax"] == 1793
    assert cart["total_cents"] == sum(cart["groups"].values()) == 28413
    assert cart["total_cents"] + cart["remaining_cents"] == 30000
    assert design.budget(tax_rate="0.14")["remaining_cents"] < 0


def test_jam_force_sensitivity():
    jam = design.limiter(1.0)
    assert jam["0"] == round(2000 * math.pi / 2.54)
    assert jam["0"] > jam["0.05"] > jam["0.1"] > jam["0.2"]


def test_tower_load_path():
    # The paired pin and trunnion forces cancel most of the near tower shear.
    report = design.check_frame()
    assert report["near_foot_shear_n"] == report["far_foot_shear_n"]
    assert report["near_foot_shear_n"] < 0.32 * report["tension_n"]
    assert report["near_bolt_uplift_n"] < 360
    assert design.check_frame(1000)["near_bolt_uplift_n"] > 1000


def test_full_bottle_and_const_torque():
    study = design.report()
    loaded, conservative = study["drive_6l"], study["drive_60nm"]
    assert loaded["ok"]
    assert conservative["ok"]
    assert study["clearance"]["cylinder_pass"]
    assert study["jam_push_1400n"]["compression_n"] == 1400
    assert 3 < study["jam_push_2000n"]["euler_factor"] < 3.1
    assert "stiffness" in study["short_arm_60nm"]["failed"]
    assert loaded["worst_tension_n"] == pytest.approx(study["working"]["tension_n"], abs=0.1)
    assert conservative["turns"] == pytest.approx(81.4)
    assert conservative["worst_tension_n"] > loaded["worst_tension_n"]
    assert conservative["lock_required"]
    assert min(study["side_gaps"].values()) >= 5
    assert design.side_gaps(bd.PULL_GEOMETRY)["fork_to_header_mm"] < 0
    assert study["tipping"]["horizontal_tip_n_at_530mm"] > 60
    json.dumps(study, allow_nan=False)


def test_export(tmp_path, monkeypatch):
    monkeypatch.setattr(design, "OUT", tmp_path)
    design.main()
    report = json.loads((tmp_path / "study.json").read_text())
    assert report["count"] == len((tmp_path / "stock.csv").read_text().splitlines()) - 1


def test_tray_load_allowance():
    mass = design.tray_estimate()
    assert 7 < mass["kg"] <= design.TRAY_KG
    assert mass["centre_mm"] == pytest.approx(
        [design.TRAY_U, design.TRAY_V, design.TRAY_Z], abs=3)
    assert design.tray_estimate(650)["kg"] < mass["kg"]
    assert 58.9 < design.check_frame()["torque_nm"] < 60


def test_drawing_uses_checked_layout_and_prices():
    page = (design.DOCS / "panel.html").read_text()
    raw = page.split("const stock=", 1)[1].split(";", 1)[0]
    assert json.loads(raw) == [[r[k] for k in ("name", "x", "y", "width", "height")]
                               for r in design.stock()]
    for img in ("birch-cover.webp", "birch-drive.webp"):
        assert (design.DOCS / img).is_file()
    total = design.budget()["total_cents"]
    assert f"${total / 100:.2f}" in (design.DOCS / "budget.md").read_text()


def test_landing_and_offset_receiver():
    assert design.flight(0.5, 243, 0, 37)["margin_mm"] < 0
    assert design.flight(0)["margin_mm"] > 0
    assert design.flight(0.7)["margin_mm"] > 0
    assert design.flight(0.8)["margin_mm"] < 0
    study = design.report()
    assert study["funnel_clearance"]["cylinder_pass"]
    assert study["side_gaps"]["wheel_to_tray_mm"] == 50
    assert study["side_gaps"]["hand_to_tray_mm"] == 25
    assert study["jam_push_2000n"]["tower_bare_mpa"] > 10
    assert study["jam_push_2000n"]["tower_doubled_mpa"] < 10
    scrap = study["tower_doubler"]
    for cut, available in zip(scrap["doubler_mm"], scrap["usable_mm"], strict=True):
        assert cut + 2 * design.GAP <= available
    assert study["jam_push_2000n"]["fork_bending_mpa"] < 10
    assert study["jam_pull_2000n"]["half_drive_box_shear_mpa"] < 0.8
