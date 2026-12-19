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

def _toy(cap_bolt=1000.0, cap_pad=1000.0, cap_patch=2.5e5, o2_cap=1e-6):
    """Two bolts at x +-50, two pads at x +-100 (y 0), O2 far away, four frame patches."""
    a = np.zeros(2)
    return {"a": a, "o2": np.array([0.0, 1e4]),
            "bolts": [{"at": np.array([x, 0.0]), "cap": cap_bolt, "caps": {}}
                      for x in (-50.0, 50.0)],
            "pads": [{"rel": np.array([x, 0.0]), "cap": cap_pad} for x in (-100.0, 100.0)],
            "hull": np.array([[-120.0, -20.0], [120.0, -20.0], [120.0, 20.0],
                              [-120.0, 20.0]]),
            "patch_caps": np.full(4, cap_patch), "o2_cap": o2_cap}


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


def test_o2_bolt_is_tension_only():
    """A pull on the outer stack at O2 is the O2 bolt's; a push there is not (the O2 stack
    in compression would run through the rotating bells): the push goes to the pads."""
    sup = _toy(o2_cap=1000.0)
    sup["o2"] = np.array([0.0, 0.0])
    a, sizes = ms._lp_matrix(sup)
    nb, npd, _ = sizes
    _, x = ms._solve_lp(a, sizes, sup, np.array([600.0, 0, 0, 0, 0, 0]))
    assert x[nb + npd] == pytest.approx(0.0, abs=1e-6)
    _, x = ms._solve_lp(a, sizes, sup, np.array([-600.0, 0, 0, 0, 0, 0]))
    assert x[nb + npd] > 0


def test_frame_patches_are_capped_one_by_one():
    """Each frame patch carries no more than its own area: a couple on the mount that
    needs more than one patch's capacity at the hull's edge raises t."""
    a_ = ms._lp_matrix(_toy())
    b = np.array([0, 0, 0, 0, -20000.0, 0])
    t_big, _ = ms._solve_lp(*a_, _toy(), b)
    small = _toy(cap_patch=150.0)
    t_small, x = ms._solve_lp(*ms._lp_matrix(small), small, b)
    assert t_small > t_big
    nb, npd, _ = a_[1]
    assert np.all(x[nb + npd + 1:] <= t_small * 150.0 * (1 + 1e-6))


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
def test_backed_faces(merged):
    """The frame patches cover only the mount on the frame (no mortise, no bolt hole); the
    O2 nut end's first piece bears on the post's inner ply around its clearance hole."""
    from spiderpig import fork_merged as m

    v, d = merged
    _, areas = ms.frame_patches(v, d)
    region = ms.frame_contact(v, d)
    assert areas.sum() == pytest.approx(region.area, rel=1e-6)
    assert not any(t_.intersection(region).area > 1e-6 for t_ in m.tie_mortises())
    assert not any(h.intersection(region).area > 1e-6 for h in m.column_bolt_holes())
    of = ms.o2_faces(v)
    assert ms.o2_nut_stack() == ["wash", "spacer"]
    assert of["nut_piece"] == "wash"
    assert of["nut"] == pytest.approx(363.0, abs=3.0)
    assert ms.o2_faces(v, "spacer")["nut"] < 90.0       # 3/4 OD on a 16 mm hole


@slow
def test_column_at_every_sheet_and_the_o2_bolt_carries_it(merged):
    """The column holds at nominal, minimum and selected sheet at jam; with no O2 bolt it
    does not (the link's side thrust enters the plate at O2)."""
    v, d = merged
    table = ms.op_table(v, "jam", d)
    rows = ms.column_rows(v, "jam", d, table)
    bal = [r for r in rows if r.part == "Column" and r.check.startswith("out-of-plane")]
    assert [("@tol" in r.check, "@selected" in r.check) for r in bal] == [
        (False, False), (True, False), (False, True)]
    assert all(r.sf >= 1.4 for r in bal)
    assert bal[1].sf <= bal[2].sf <= bal[0].sf
    assert any(r.part == "O2 bolt" and "under the nut" in r.check for r in rows)
    sup = ms._column_supports(v, d, "jam")
    sup["o2_cap"] = 1e-9
    a, sizes = ms._lp_matrix(sup)
    st = ms.column_state(v, "jam", d, table)
    t, _ = ms._solve_lp(a, sizes, sup, st["b"], definite=False)
    assert 1 / t < 1.0


@slow
def test_cheek_tenons_run_through_bell_and_cheek(merged):
    """The fork tenons are read as through the bell and the cheek (v.t + the cheek), not
    the bell's journal range: the cheek has a mechanical path."""
    v, d = merged
    tenons = ms._tenon_spec(v, d)[0]
    tc = d["z"]["cheek"][1] - d["z"]["cheek"][0]
    assert sum(t_[3] >= v.t + tc - 1e-6 for t_ in tenons) >= 2
    rows = ms.seat_rows(v, "jam", d)
    assert not any("no two fork tenons" in r.check for r in rows)
    assert all("governing" in r.note for r in rows if r.part == "Nut cheek")


@slow
def test_unspread_column_heads_cannot_retain_the_socket(merged):
    v, d = merged
    table = ms.op_table(v, "jam", d)
    assert 1 / ms.column_state(v, "jam", d, table)["t"] >= 1.4
    bare = dict(d, column_bolts=[dict(b, head_washer=None) for b in d["column_bolts"]])
    assert ms.head_face(v, bare, 0) == pytest.approx(70.6, abs=1.0)
    assert 1 / ms.column_state(v, "jam", bare, table)["t"] < 1.4
    bolts = [dict(b, min_length_mm=176.6) for b in d["column_bolts"]]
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
    # a declared preload backs nothing; every backing pair is found in every case
    assert not any(c.startswith("declared") for r in reps.values() for _, c in r["by"])
    renamed = [r for r in rs if r.part != "O2 bolt"]
    assert not any(r["backed"] for r in ms.replacements(v, renamed) if r["old"]
                   and r["old"][0].startswith("Tie"))
    assert not any(r["backed"] for r in ms.replacements(v, [r for r in rs if r.case != "jam"]))
    hs = ms.holds(v, rs)
    assert not any("tenon withdrawal" in h for h in hs)
    assert not hs
    assert all(r.source == "merged:sockets" for r in rs)
    tenon = [r for r in rs if r.part == "Fork block" and r.case == "jam"]
    assert min(r.sf for r in tenon) >= 1.4
