"""Fork merged: the independent load-path model and its checks (fork_merged_checks).

Quick tests pin the section mechanics and the bearing formulas; the slow ones rebuild arm
A and the merged variant and pin the council's numbers (structure.md) as regressions, the
classification of every inherited row and the loud failure surface.
"""
from __future__ import annotations

import math

import numpy as np
import pytest
from shapely import Point, box

from spiderpig import fork_merged_checks as mc
from spiderpig import fork_onetool as ot
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction
slow = pytest.mark.slow


# ---- section mechanics (quick) -----------------------------------------------------------

def test_square_torsion_matches_the_handbook():
    """Saint-Venant square: J = 0.1406 b^4, peak 4.81 T / b^3 on every face."""
    j, face, edge = mc._rect_iso(10.0, 10.0)
    assert j / 1e4 == pytest.approx(0.1406, abs=2e-4)
    assert face * 1e3 == pytest.approx(4.808, abs=0.01)
    assert edge == pytest.approx(face, rel=2e-5)


def test_thin_strip_torsion_tends_to_a_third():
    """b >> t: J -> b t^3 / 3, face stress -> 3 T / (b t^2), short edge -> about 0.74 of it."""
    j, face, edge = mc._rect_iso(400.0, 10.0)
    assert j / (400 * 1000 / 3) == pytest.approx(1 - 0.63 * 10 / 400, rel=0.01)
    assert face * 400 * 100 / 3 == pytest.approx(1.0, rel=0.02)
    assert 0.70 < edge / face < 0.78


def test_orthotropic_torsion_reduces_to_isotropic():
    j0, f0, e0 = mc._rect_iso(48.0, 36.0)
    j1, f1, e1 = mc.torsion(48.0, 36.0, 1.0)
    assert (j1, f1, e1) == pytest.approx((j0, f0, e0))


def test_rolling_governs_a_narrow_thick_arm():
    """A 36 mm three-ply strip 48 wide twisted: the edge (rolling) stress is a large part of
    the face (panel) stress, against a rolling rating a third of the panel's."""
    _, panel, rolling = mc.torsion(48.0, 36.0, 620 / 170)
    assert rolling / mc.RATING["rolling"] > panel / mc.RATING["shear"]


def test_bearing_formulas():
    f = np.array([1000.0, 0.0])
    assert mc.edge_bearing(f, np.zeros(2), 12.3, 36.0) == pytest.approx(1000 / (12.3 * 36))
    assert mc.plastic_bearing(f, np.zeros(2), 12.3, 36.0) == pytest.approx(1000 / (12.3 * 36))
    c = np.array([1000.0 * 20, 0.0])
    elastic = mc.edge_bearing(f, c, 12.3, 36.0)
    plastic = mc.plastic_bearing(f, c, 12.3, 36.0)
    assert elastic == pytest.approx(1000 / (12.3 * 36) * (1 + 6 * 20 / 36))
    assert plastic < elastic
    # the plastic block: force and moment both carried at that pressure
    p = float(plastic)
    w1 = (36 + 1000 / (p * 12.3)) / 2
    assert p * 12.3 * w1 * (36 - w1) == pytest.approx(1000 * 20, rel=1e-6)


def test_seat_pair_redistributes():
    """No couple: each seat carries the force; a couple shared plastically needs less than
    the shorter seat alone would."""
    assert mc.seat_pair_plastic(1000.0, 0.0, 12.7, 12.0, 24.0) == pytest.approx(
        1000 / (12.7 * 12), rel=1e-3)
    pair = mc.seat_pair_plastic(1000.0, 30.0, 12.7, 12.0, 24.0)
    alone = float(mc.plastic_bearing(np.array([1000.0, 0]), np.array([30000.0, 0]), 12.7,
                                     12.0))
    assert pair < alone


def test_peel_of_a_disc():
    """A disc bond under a pure couple: sigma = M r / I."""
    disc = Point(0, 0).buffer(30, quad_segs=64)
    c = np.array([[[10000.0, 0.0]]])
    i = math.pi * 30**4 / 4
    assert float(mc.peel(disc, c)[0, 0]) == pytest.approx(10000 * 30 / i, rel=0.03)


def test_ratings_and_cases():
    """Ratings as fork_thin's, the two caps flagged provisional, no bond tension rated,
    steel at 0.66 proof; the three cases."""
    assert mc.CASES == {"work": 415.0, "screen": 496.0, "jam": 2000.0}
    assert mc.allow("jam", "bend") == th.ALLOW["jam"]["bend"]
    assert mc.allow("screen", "bear") == pytest.approx(th.ALLOW["work"]["bear"])
    assert mc.allow("jam", "rolling") == 2.22
    assert mc.allow("jam", "bond_tension") == 0.0
    assert mc.STEEL["G8"] == pytest.approx(0.66 * 827.4)
    row = mc._row("x", "y", "jam", 1.0, "rolling")
    assert row.provisional
    assert isinstance(row, th.Check)
    assert mc._row("x", "y", "jam", 0.1, "bond_tension").sf == 0.0


def test_statics_scale_linearly():
    jam, screen = mc.statics("jam"), mc.statics("screen")
    work = mc.statics("work")
    assert np.abs(jam["Q"]).max() == pytest.approx(np.abs(th.statics("jam")["Q"]).max())
    assert np.abs(screen["Q"]).max() == pytest.approx(np.abs(th.statics("work")["Q"]).max())
    assert np.abs(work["fN"]).max() / np.abs(screen["fN"]).max() == pytest.approx(415 / 496)


# ---- arm A: the council's numbers as regressions (slow) ----------------------------------

@pytest.fixture(scope="module")
def a() -> ot.OnetoolVariant:
    return ot.variant()


@slow
def test_pivot_model_reproduces_the_council_on_a(a):
    """structure.md: side thrust 252 / 353 / 504 N at equal, 30/70 and link-takes-all; O2
    reactions 2,681 and 1,184 N; O2 axle 328 MPa (SF 1.66 on Grade 8 at 0.66 proof)."""
    z = {lbl: float(np.abs(mc.solve(a, "jam", h)["Z"]).max()) for lbl, h in mc.SPLITS.items()}
    assert z["eq"] == pytest.approx(252, abs=1)
    assert z["30/70"] == pytest.approx(353, abs=1)
    assert z["link"] == pytest.approx(504, abs=1)
    s = mc.solve(a, "jam", 0.5)
    assert float(np.linalg.norm(s["R_i"], axis=-1).max()) == pytest.approx(2681, abs=3)
    assert float(np.linalg.norm(s["R_o"], axis=-1).max()) == pytest.approx(1184, abs=3)
    rows = {(r.part, r.check): r for r in mc.checks(a) if r.case == "jam"}
    o2 = rows[("O2 pin", "beam on frame and plate, both bell reactions, split eq (MPa)")]
    assert o2.sf == pytest.approx(1.66, abs=0.02)


@slow
def test_council_findings_on_a_fail_loudly(a):
    """A's single butt-bonded thrust bridge fails in twist (council 0.16, here about 0.14),
    the outer thrust pin's stiffness split is 1.37 (council), the rib band's rolling shear
    1.0-1.25 (council) and the unshimmed lip sends the side thrust to the plain tower."""
    rows = [r for r in mc.checks(a) if r.case == "jam"]
    by = {(r.part, r.check): r.sf for r in rows}
    tie = by[("Tie (thrust bridge)", "shear along its width plus twist, panel (MPa)")]
    assert 0.1 < tie < 0.2
    out = by[("Trunnion seats", "thrust-out block seat 18.8 mm, elastic edge bearing, "
              "stiffness split (MPa)")]
    assert out == pytest.approx(1.37, abs=0.01)
    rib = by[("Rib arm", "lip-X twist, rolling shear on the edges, plus side thrust, "
              "split eq (MPa)")]
    assert 1.0 <= rib <= 1.25
    f = mc.faults(a)
    assert any("Tie (thrust bridge)" in x and x.startswith("jam SF") for x in f)
    assert any("Plain tower: link side thrust" in x for x in f)
    assert "rule: outer drive plane ties (count): 1 (limit 2)" in f
    assert any(x.startswith("dimension 'ties'") for x in f)


@slow
def test_every_inherited_row_is_kept_or_superseded(a):
    """Nothing inherited disappears: every row is counted or superseded with a reason and a
    replacement that exists; no supersede rule is stale; the invalid modes named by the
    council are not counted."""
    res = mc.evaluate(a)
    n_inh = len(mc.inherited(a))
    assert len(res["kept"]) + len(res["superseded"]) == n_inh
    assert not res["stale"]
    assert not [x for x in mc.faults(a) if "replacement" in x or "stale" in x]
    kept = {(r.part, r.check) for r in res["kept"]}
    gone = {(x["row"].part, x["row"].check) for x in res["superseded"]}
    for part, check in [("Thrust bridge", "normal stress on end bonds (MPa)"),
                        ("O2 pin", "bending and shear from both bell reactions (MPa)"),
                        ("Fork bridge", "bond bending plus direct and torsional shear (MPa)"),
                        ("K arm", "twist plus pin thrust shear (MPa)")]:
        assert (part, check) in gone
        assert (part, check) not in kept
    assert any(r.part == "Handwheel" for r in res["kept"])     # the drive worker's, kept
    assert all(r.case in mc.CASES for r in res["rows"])


@slow
def test_faults_list_every_failing_row(a):
    rows = mc.checks(a)
    f = mc.faults(a)
    for r in rows:
        if r.sf < mc.SF_MIN[r.case]:
            assert any(x.startswith(f"{r.case} SF {r.sf:.3f}") and r.check in x for x in f)
    assert all(np.isfinite(r.demand) for r in rows)
    sf = mc.min_sf(a, "jam")
    assert min(sf.values()) == min(r.sf for r in rows if r.case == "jam")


@slow
def test_glue_tension_is_never_rated(a):
    """A ring loaded off its glue line peels: allow 0, so it fails however small."""
    rows = [r for r in mc.checks(a) if r.part.startswith("Bond:") and "peel" in r.check]
    assert rows
    assert all(r.allow == 0.0 for r in rows)
    assert all(r.sf == 0.0 for r in rows if r.demand > 0)
    assert not [r for r in mc.checks(a) if r.rating == "bond_tension" and r.allow > 0]


# ---- the merged variant (slow) -----------------------------------------------------------

@pytest.fixture(scope="module")
def merged():
    m = pytest.importorskip("spiderpig.fork_merged")
    return m.variant()


@slow
def test_merged_evaluates_on_its_own_dimensions(merged):
    res = mc.evaluate(merged)
    assert "ties" not in res["defaulted"]
    assert "trunnions" not in res["defaulted"]
    rules = {name: ok for name, _, _, ok in res["rules"]}
    assert rules["outer drive plane ties (count)"]
    assert rules["ties tenoned and shouldered both ends"]
    assert not res["stale"]
    rep = mc.report(merged)
    assert rep["min_jam_sf"] == pytest.approx(min(mc.min_sf(merged, "jam").values()), abs=1e-3)
    assert rep["counted_rows"] == len(rep["rows"])


def test_a_defaults_without_geometry_are_reported():
    """A variant with no checks dims takes arm A's numbers and says so."""
    class Bare:
        def __init__(self):
            self.dims: dict = {}
            self.profiles: list = []
    d, defaulted = mc.dims(Bare())
    assert "ties" in defaulted
    assert d["ties"][0]["name"] == "thrust bridge"
    assert d["fork_block"]["tenons"] == []
    assert box(0, 0, 1, 1).area == 1.0


@slow
def test_o2_screen_requires_the_measured_body_limit(merged):
    import copy

    dims = copy.deepcopy(mc.dims(merged)[0])

    def limit():
        return min(r.sf for r in mc.pin_rows(merged, "jam", dims) if r.part == "O2 pin")

    qualified = limit()
    dims["pivots"]["O2"].pop("gauge_min")
    assert limit() < 1.4 <= qualified
    assert len(mc._frame_layers(merged, dims)) == 4
    assert len(dims["frame_tabs"]) == 3


@slow
def test_drive_insert_wall_and_wood_are_separate_checks(merged):
    from spiderpig import fork_merged_lip as insert

    assert not insert.faults(merged)
    d = mc.dims(merged)[0]
    rows = mc.journal_rows(merged, "jam", d)
    assert min(r.sf for r in rows if r.part == "Driven lip sleeve") > 1.4
    assert min(r.sf for r in rows if r.part == "Driven lip journal") > 1.4
    d.pop("lip_sleeve")
    assert min(r.sf for r in mc.journal_rows(merged, "jam", d)
               if r.part == "Driven lip journal") < 1.4
