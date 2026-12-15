"""The integrated machine, including the orientation of its breakaway wheel."""
from __future__ import annotations

import csv

import numpy as np
import pytest

from spiderpig import fork_fold as fold

pytestmark = [pytest.mark.construction, pytest.mark.slow]


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    with fold.drive.geometry(fold.FINAL):
        v = fold.variant()
        yield v, fold.assemble(v, tmp_path_factory.mktemp("fold"))


def test_whole_machine(built):
    v, model = built
    assert not fold.merged.fabrication_faults(v)
    assert not fold.landing.feet.swing_faults(v)
    assert min(r.sf for r in fold.seats.checks(v, fold.FINAL.cap)) >= 1.4
    assert fold.seats.service(v)["nominal_keeper_play"] < 8
    assert not model.issues
    poses = fold.landing.poses(model)
    assert list(poses) == fold.STEPS[-5:]
    for s in model.wood:
        if s.key != "collar":
            assert all(pose[s.id] is not None for pose in poses.values()), s.key
    assert not np.allclose(poses["step2"]["latch:drop"], poses["step3"]["latch:drop"])
    assert np.allclose(poses["packed"]["latch:drop"], poses["step3"]["latch:drop"])


def test_cap_and_catch(built):
    v, model = built
    rel = fold.release
    assert min(rel.clearance().values()) > 1.4
    assert rel.GAP >= 2
    lips = sorted(s.place[0, 3] for s in model.hardware if s.where.endswith("inner liner"))
    assert len(lips) == 4
    assert lips[-1] - lips[0] - 9.525 == pytest.approx(.55)
    assert rel.EMBED > 8.7
    assert rel.pin_envelope()["supported_mpa"] < 20 < rel.pin_envelope()["flush_mpa"]
    with fold.drive.evaluating(fold.FINAL):
        assert min(r.sf for r in rel.checks()) >= 1.4
    pins = [s for s in model.hardware if s.where == "hub, shear pin"]
    assert len(pins) == 2
    assert sorted(s.place[2, 3] for s in pins) == pytest.approx([-rel.R, rel.R])
    with v.basket_path.open() as f:
        line = next(r for r in csv.DictReader(f) if r["item"] == rel.hub.ITEMS["pin"])
    assert (line["pieces_used"], line["buy_units"]) == ("2", "1")
    drive = fold.torque.report()["lubricated"]
    assert drive["min_force_n"] > 1.15 * fold.torque.SCREEN
    assert drive["max_force_n"] * 1.045 < fold.FINAL.cap


def test_link_column_uses_the_pin_centres_and_all_three_blanks(built):
    v, _ = built
    col = fold.gauge.link_column(v, 3.2, False, fold.FINAL.cap)
    assert col["pin_spacing_mm"] == pytest.approx(307)
    assert col["compression_N"] == pytest.approx(1467.95, abs=.02)
    assert col["sf"] < 1.4
    assert fold.gauge.link_column(v, 6., False, fold.FINAL.cap)["sf"] > 1.4


def test_latch_is_needed_for_stability(built):
    _, model = built
    data, _ = fold.display(model, check=False)
    b = fold.balance
    open_foot = b.balance.measure(data, ("step1", "step2"), unsupported={"outrigger"})
    assert all(m["stands"] for m in open_foot.values())
    assert all(m["sf"]["nearest"] < 1.4 for m in open_foot.values())
    closed = b.sweep(data)
    assert set(closed) == set(b.mounts.WINE_L)
    assert min(m["tipping_sf"] for m in closed.values()) >= 1.4
    assert min(m["loaded_sf"] for m in closed.values()) >= 1.4
