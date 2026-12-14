"""Fork merged: what mechanically holds the column, the sockets and the glued seats
(fork_merged_sockets).

Quick tests pin the column LP on hand-solvable loads; the slow ones build the merged
variant and pin the contact areas, the verdicts and the loud holds as regressions.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_sockets as ms

pytestmark = pytest.mark.construction
slow = pytest.mark.slow


# ---- the column LP on a toy column (quick) -----------------------------------------------

def _toy(cap_bolt=1000.0, cap_pad=1000.0):
    """Two bolts at x +-50, two pads at x +-100 (y 0), O2 far away, a frame hull square."""
    a = np.zeros(2)
    return {"a": a, "o2": np.array([0.0, 1e4]),
            "bolts": [{"at": np.array([x, 0.0]), "cap": cap_bolt, "caps": {}}
                      for x in (-50.0, 50.0)],
            "pads": [{"rel": np.array([x, 0.0]), "cap": cap_pad} for x in (-100.0, 100.0)],
            "hull": np.array([[-120.0, -20.0], [120.0, -20.0], [120.0, 20.0],
                              [-120.0, 20.0]]),
            "o2_cap": 1e-6, "frame_cap": 1e6}


def test_outer_pull_goes_to_the_bolts():
    """A pure outward pull F on the outer stack (force on it +z, i.e. b0 = -F) needs F
    in the bolts: t = F / (2 cap)."""
    sup = _toy()
    a, sizes = ms._lp_matrix(sup)
    b = np.array([-800.0, 0, 0, 0, 0, 0])
    t, x = ms._solve_lp(a, sizes, sup, b)
    assert t == pytest.approx(0.4, rel=1e-6)
    assert x[0] + x[1] == pytest.approx(800.0, rel=1e-6)


def test_inward_push_goes_to_the_pads():
    """A push toward the frame is carried by the pads (bolts idle)."""
    sup = _toy()
    a, sizes = ms._lp_matrix(sup)
    t, x = ms._solve_lp(a, sizes, sup, np.array([600.0, 0, 0, 0, 0, 0]))
    assert t == pytest.approx(0.3, rel=1e-6)
    assert x[0] + x[1] == pytest.approx(0.0, abs=1e-6)


def test_mount_overturning_needs_pads_and_bolts():
    """A moment on the mount stack is a frame-face / pad couple; the pads push the outer
    stack out, which only the bolts hold: the bolts carry the pads' force."""
    sup = _toy()
    a, sizes = ms._lp_matrix(sup)
    # C form couple about the y axis on the mount: C = (Cx, 0) -> moment ez x C = (0, Cx)
    b = np.array([0, 0, 0, 0, -20000.0, 0])
    t, x = ms._solve_lp(a, sizes, sup, b)
    assert np.isfinite(t)
    assert t > 0
    nb, npd, _ = sizes
    assert sum(x[:nb]) == pytest.approx(sum(x[nb:nb + npd]), rel=1e-6)


def test_no_support_is_infeasible():
    sup = _toy()
    sup["bolts"] = []
    a, sizes = ms._lp_matrix(sup)
    t, x = ms._solve_lp(a, sizes, sup, np.array([-100.0, 0, 0, 0, 0, 0]))
    assert t == math.inf
    assert x is None


# ---- the merged variant (slow) -----------------------------------------------------------

@pytest.fixture(scope="module")
def merged():
    from spiderpig import fork_merged as m
    v = m.variant()
    return v, mc.dims(v)[0]


@slow
def test_contact_areas(merged):
    """Use only the shoulder area that lands on actual material."""
    v, d = merged
    pads = ms.shoulder_pads(v, d)
    assert len(pads) == 4
    assert all(133.0 < p["area"] < 138.0 for p in pads)
    for j in range(len(d["column_bolts"])):
        assert 210 < ms.head_face(v, d, j) < 240
        assert ms.fender_face(v, d, j) == pytest.approx(457.2, abs=2.0)


@slow
def test_unspread_column_heads_cannot_retain_the_socket(merged):
    v, d = merged
    table = ms.op_table(v, "jam", d)
    assert 1 / ms.column_state(v, "jam", d, table)["t"] >= 1.4
    bare = dict(d, column_bolts=[dict(b, head_washer=None) for b in d["column_bolts"]])
    assert ms.head_face(v, bare, 0) == pytest.approx(70.6, abs=1.0)
    assert 1 / ms.column_state(v, "jam", bare, table)["t"] < 1.4
    bolts = [dict(b, min_length_mm=177.8) for b in d["column_bolts"]]
    rules = mc.rules(v, dict(d, column_bolts=bolts))
    assert sum(not ok for name, _, _, ok in rules if "projection beyond" in name) == 2


@slow
def test_replacements_and_holds(merged):
    v, d = merged
    rs = [r for case in mc.CASES for r in
          ms.rows(v, case, d, ms.op_table(v, case, d))]
    reps = {(r["old"] or ("boss", ""))[0] + "|" + (r["old"] or ("", ""))[1]: r
            for r in ms.replacements(v, rs)}
    assert reps["Tie (lower)|tenon withdrawal in tension, no keeper"]["backed"]
    assert reps["Bond: Mount stack|rigid-block peel"]["backed"]
    assert reps["Bond: Nut cheek|rigid-block peel"]["backed"]
    assert reps["boss|"]["backed"]
    assert not any(r["backed"] for r in ms.replacements(v, [r for r in rs if r.case != "jam"]))
    hs = ms.holds(v, rs)
    assert not any("tenon withdrawal" in h for h in hs)
    assert any("boss" in h for h in hs)
    assert all(r.source == "merged:sockets" for r in rs)
    tenon = [r for r in rs if r.part == "Fork block" and r.case == "jam"]
    assert min(r.sf for r in tenon) >= 1.4


@slow
def test_fork_cap_collides_with_the_drive_plate(merged):
    v, _ = merged
    res = ms.fork_cap(v)
    assert not res["fits"]
    assert res["clearance_mm"]["drive-plate"] < 3.0
