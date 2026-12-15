"""Packing arm B (`spiderpig.fork_fold_base`): lift-off head, toppling plain wing, one base."""
import math

import numpy as np
import pytest
from shapely import Point, box

from spiderpig import fork_fold_base as fb
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction


def test_rack_is_a_parallelogram_that_clears_the_drive_rib():
    assert fb.tie_shift(0.0) == pytest.approx((0.0, 0.0), abs=1e-9)
    dx, dz = fb.tie_shift(90.0)
    d0x, d0z = fb.RACK["d0"]
    assert (dx, dz) == pytest.approx((-d0z - d0x, d0x - d0z))
    gap = fb.DRIVE_RIB_Z[0] - fb.RACK["tie"][1]
    worst = max(fb.tie_shift(a)[1] for a in np.linspace(0, 90, 901))
    assert 0.0 < worst < gap                      # over the toggle, but short of the rib
    # folded, the seats lie on the plain rib and the tie bar on the seats: one layer each
    assert fb.RACK["hinge_face"] + fb.T == pytest.approx(fb.RACK["tie"][0] + dz)


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_every_seat_hinges_with_the_same_vector():
    xs = fb.seat_x()
    assert set(xs) == set(fb.SEATS)
    for key in fb.SEAT_OF:
        poly = fb.seat_poly(key)
        a0, _, a1, _ = poly.bounds
        assert a0 == pytest.approx(fb.RACK["hinge_face"])
        assert a1 == pytest.approx(fb.RACK["tie"][0])


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_keyhole_holds_the_head_outboard_at_the_toggle():
    for x, y in fb.keyhole_points():
        slot = fb.keyhole(x, y)
        assert slot.contains(Point(x, y).buffer(fb.KEY["shank_r"]))
        assert not slot.contains(Point(x, y).buffer(fb.KEY["head_r"]))   # captured
        rib = fb._no_stations(fb._profile("rib-b"))
        assert rib.boundary.distance(slot) >= fb.RIB_WALL - 0.6
        assert fb.tie_bar().contains(Point(x, y).buffer(fb.KEY["shank_r"] + 5.0).difference(
            Point(x, y).buffer(fb.KEY["shank_r"] + 0.01)))


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_toppled_wing_lands_its_lip_where_designed():
    lip = fb.topple() @ np.r_[fb.LIP, 1.0]
    hx, hy = fb.HINGE["x"], fb.HINGE["y"]
    assert lip[:2] == pytest.approx((hx + fb.LIP[1] - hy, hy + hx - fb.LIP[0]))
    assert fb.wing_poly("frame-a").bounds[2] <= fb.WING_X_MAX + 1e-6
    for key in ("frame-a", "frame-a-dbl"):     # nothing behind the bolt dips as it topples
        behind = box(fb.HEEL_CUT[0] + 0.5, 0.0, 1000.0, fb.HEEL_CUT[1] - 6.0)
        assert fb.wing_poly(key).intersection(behind).area == pytest.approx(0.0, abs=1e-6)


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_router_rules_hold_on_every_new_outline():
    assert fb.router() == {}


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_tipping_and_new_members_hold():
    tip = fb.tipping()
    assert min(tip["sf"].values()) >= 1.4
    rows = fb.loads()
    assert all(math.isfinite(r.demand) and r.demand > 0 for r in rows)
    worst = min(rows, key=lambda r: r.sf)
    assert worst.sf >= 1.4, (worst.part, worst.check, worst.case)
    parts = {r.part for r in rows}
    assert {"Machine", "Rack hinge", "Keyhole bolt", "Rack catch", "Topple bolt", "Cheek",
            "Plain foot", "Drive toe"} <= parts


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_actions_counts_and_basket():
    ac = fb.actions()
    assert ac["setup"] <= 4
    assert ac["pack"] <= 4
    assert (ac["people"], ac["loose_parts"], ac["user_tools"]) == (1, 0, 0)
    hw = fb.hardware()
    assert hw["pieces"] == hw["merged_pieces"] + sum(n for _i, n, *_ in fb.HW_DELTA)
    assert "1/4-20 zinc wing nut" in hw["gone_skus"]
    wd = fb.wood()
    assert wd["pieces"] == wd["merged_pieces"] - 1     # base 9 -> 8 pieces, rear ply gone


@pytest.mark.slow  # builds the merged variant (~7 s)
def test_modules_cover_every_piece():
    mods = {p.module for p in fb.use_pieces(fb.LEVEL_I)}
    assert {"head", "wing", "base", "tie", "seat:neck", "seat:rear", "seat:heel"} <= mods
    assert not {p.key for p in fb.use_pieces(fb.LEVEL_I)} & (fb.MERGED_BASE - {
        "receiver-pad"})


@pytest.mark.slow
def test_rack_and_wing_sweep_clear():
    assert fb.rack_sweep() == []
    assert fb.wing_sweep() == []


@pytest.mark.slow
def test_assembled_machine_clear():
    assert fb.use_clashes() == []


@pytest.mark.slow
def test_pack_fits_150_litres_without_clashes():
    pk = fb.pack()
    assert pk["litres"] <= 150.0
    assert pk["clash"] == []
    assert pk["dims"][1] <= fb.WING_H_MAX + 2.0          # the head sets the height
    pts = np.vstack([fb.vox(p, 4.0) for p in pk["pieces"] if p.module != "accessory"])
    assert pts[:, 1].min() >= 0                            # nothing under the table


@pytest.mark.slow
def test_faults_empty_and_page_written(tmp_path):
    rep = fb.write(tmp_path / "base")
    assert fb.faults(rep) == []
    page = (tmp_path / "base.md").read_text()
    assert f"{rep['pack']['litres']} L" in page
    assert "Bottle stations" in page
    assert th.LIP_XY[1] == 550.0
