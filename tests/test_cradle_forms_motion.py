"""The cradles' real motion for the plywood forms (spiderpig/cradle_forms_motion.py): the
solver inverted tilt by tilt, and the three drive concepts' checks. A few seconds in all."""

from __future__ import annotations

import math
from itertools import pairwise

import numpy as np
import pytest

from spiderpig import cradle_budget_drive as bd
from spiderpig import cradle_forms_motion as fm
from spiderpig.linkage import get

JOINTS = {"hinge": {"G", "E", "M", "O"},
          "rcm": {"O1", "O2", "X", "Y", "J", "J2", "K", "P", "O", "M", "Lc"}}


@pytest.mark.parametrize("key", ["hinge", "rcm"])
def test_rows_shape_and_tilts(key):
    rows = fm.motion(key)
    assert len(rows) == 81
    for want, row in zip(range(-50, 31), rows, strict=True):
        assert set(row) == {"tilt", "crank", "points"}
        assert set(row["points"]) == JOINTS[key]
        assert row["tilt"] == pytest.approx(want, abs=fm.END_TOL_DEG)
        assert 0.0 <= row["crank"] < 360.0
        assert all(len(v) == 2 for v in row["points"].values())
    # inside the range the inversion is exact; only an end may stop short at a toggle
    assert all(r["tilt"] == pytest.approx(d, abs=1e-8)
               for d, r in zip(range(-49, 30), rows[1:-1], strict=True))
    tilts = [r["tilt"] for r in rows]
    assert all(b > a for a, b in pairwise(tilts))


@pytest.mark.parametrize("key", ["hinge", "rcm"])
def test_rows_are_the_solvers(key):
    """Each row's points are the real linkage's at its crank angle, shifted onto the lip."""
    linkage, mouth, axis, _ = fm.LINKAGES[key]
    sol = get(linkage).solve()
    for row in fm.motion(key)[::20]:
        pts = sol.evaluate(np.array([math.radians(row["crank"])]))
        shift = np.asarray(fm.LIP) - pts[mouth][0]
        for j, xy in row["points"].items():
            assert xy == pytest.approx(list(pts[j][0] + shift), abs=1e-9)
        d = pts[axis][0] - pts[mouth][0]
        assert math.degrees(math.atan2(d[1], d[0])) == pytest.approx(row["tilt"], abs=1e-9)


@pytest.mark.parametrize("key", ["hinge", "rcm"])
def test_mouth_still_and_branch_monotone(key):
    assert fm.mouth_wander(key) < fm.WANDER_TOL_MM
    chk = fm.branch_check(key)
    assert chk["monotone"]
    assert chk["tilt_lo"] <= -50 + fm.END_TOL_DEG
    assert chk["tilt_hi"] >= 30 - fm.END_TOL_DEG
    # the rising branch is about half a turn (a crank-rocker's forward stroke)
    assert 150 < chk["crank_sweep_deg"] < 200


def test_heel_is_plus_x_and_rest_is_neck_up():
    rest = fm.motion("hinge")[0]["points"]
    assert rest["G"] == pytest.approx(list(fm.LIP))
    assert rest["E"][0] > rest["G"][0]      # the base behind the mouth
    assert rest["E"][1] < rest["G"][1]      # and below it: neck up


def test_out_of_range_raises():
    with pytest.raises(ValueError, match="reaches"):
        fm.crank_for("hinge", -60.0)
    with pytest.raises(KeyError):
        fm.motion("slider")


def test_rows_are_copies():
    rows = fm.motion("hinge")
    rows[0]["points"]["G"][0] = 1e9
    assert fm.motion("hinge")[0]["points"]["G"][0] == pytest.approx(0.0)


def test_screw_hinge_matches_budget_drive():
    """On the real hinge the tray turns about the lip: the budget screen's kinematics."""
    rep = fm.screw_hinge()
    g = bd.Geometry(*fm.ANCHOR, *fm.NUT)
    rows = fm.motion("hinge")
    for row, length in zip(rows, rep["length_mm"], strict=True):
        assert length == pytest.approx(bd.kinematics(g, row["tilt"])[0], abs=1e-9)
    assert rep["monotone"]
    assert rep["under_gravity"] == "pull"
    assert not rep["lengthens"]
    assert rep["arm_min_mm"] > 100
    assert rep["nut_wander_mm"] < 1e-9
    assert set(rep["clearance_mm"]) == {"E"}       # the rod and crank are gone


def test_screw_rcm_same_tray_motion():
    hinge, rcm = fm.screw_hinge(), fm.screw_rcm()
    assert rcm["mouth_pin"] is False
    assert rcm["monotone"]
    assert rcm["under_gravity"] == "pull"
    # the RCM tray rotates purely about the empty lip: same screw lengths, same arm
    assert rcm["instant_centre_from_lip_mm"] < 1e-4
    assert rcm["constraint_error_mm"] < 1e-9
    assert rcm["length_mm"] == pytest.approx(hinge["length_mm"], abs=0.05)
    assert rcm["stroke_mm"] == pytest.approx(hinge["stroke_mm"], abs=0.05)
    assert min(rcm["fold_margin_deg"].values()) > 45     # B's 48° margins, unchanged
    assert set(rcm["clearance_mm"]) == {"O1", "O2", "X", "Y", "J", "J2", "K", "P"}


def test_fourbar_reference():
    rep = fm.fourbar_hinge()
    assert rep["rod_error_mm"] < 1e-9
    assert rep["rocker_error_mm"] < 1e-9
    assert rep["transmission_min_deg"] == pytest.approx(38.4, abs=0.5)   # the docstring's 38°
    assert rep["mouth_wander_mm"] < fm.WANDER_TOL_MM
    lo, hi = rep["tilt_per_crank_deg"]
    assert 0 < lo < hi


def test_cli_runs(capsys):
    assert fm.main(["rcm"]) == 0
    assert '"screw_rcm"' in capsys.readouterr().out
