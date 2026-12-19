"""Fork fold: the merged drive re-sized for a capped jam (fork_fold_structure,
fork_fold_strength).

Quick tests pin the load override, the geometry patch and the end-float seats; the slow ones
build the merged and the fold variants and check that the fold passes every row at the cap
(and not without it), keeps the merged design's planes, journals, ties and post plies, sheds
material and Grade 8, and that the merged spec reproduces the merged design.
"""
from __future__ import annotations

import pytest
from shapely import LineString, Point, box

from spiderpig import fork_fold_strength as fs
from spiderpig import fork_fold_structure as F
from spiderpig import fork_merged as M
from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_sockets as sockets

pytestmark = pytest.mark.construction
slow = pytest.mark.slow


# ---- quick ---------------------------------------------------------------------------------

def test_loading_overrides_only_inside_the_block():
    jam = mc.statics("jam")["Q"]
    assert mc.force("jam") == mc.CASES["jam"]
    assert mc.rating("rolling") == 2.22
    with mc.loading({"jam": 1000.0}, {"rolling": 1.64}):
        assert mc.force("jam") == 1000.0
        assert mc.force("work") == mc.CASES["work"]
        assert mc.allow("jam", "rolling") == 1.64
        assert mc.statics("jam")["Q"] == pytest.approx(jam / 2)
    assert mc.force("jam") == 2000.0
    assert mc.allow("jam", "rolling") == 2.22
    assert mc.statics("jam")["Q"] == pytest.approx(jam)
    with pytest.raises(KeyError), mc.loading({"crash": 1.0}):
        pass


def test_geometry_patch_restores_every_dict():
    before = (dict(M.BANDS), dict(M.COLUMN), dict(M.TIE), dict(M.FORK), dict(M.POST),
              dict(sockets.O2_BOLT))
    seen = {}

    def inside():
        with F.geometry(F.FOLD):
            seen.update(bell=M.BANDS["bell_half"], plies=M.FORK["tenon_plies"],
                        grade=sockets.O2_BOLT["grade"])
            raise RuntimeError

    with pytest.raises(RuntimeError):
        inside()
    assert seen == {"bell": F.FOLD.bell_half, "plies": F.FOLD.fork_tenon_plies, "grade": "G5"}
    assert before == (M.BANDS, M.COLUMN, M.TIE, M.FORK, M.POST, sockets.O2_BOLT)


def test_merged_spec_is_the_merged_design():
    s = F.MERGED
    assert (s.cap, s.rolling) == (mc.CASES["jam"], mc.RATING["rolling"])
    assert (s.bell_half, s.rib_top) == (M.BANDS["bell_half"], M.BANDS["rib_top"])
    assert (s.column_x, s.tie_body) == (M.COLUMN["x"], M.TIE["body"])
    assert (s.fork_tenon_plies, s.fork_broad) == (M.FORK["tenon_plies"], M.FORK["broad"])
    assert s.post_inner_from == M.POST["inner_from"] == 27.0
    assert {g for _, g in s.grades} == {"G8"}
    assert s.guard_margin is None
    assert not s.drop_pawl


def test_fold_spec_keeps_the_binding_constraints():
    s = F.FOLD
    assert s.cap == F.CAP == 1000.0
    assert s.rolling == pytest.approx(2.22 * 7 / 9.5, abs=0.01)
    assert "G8" not in dict(s.grades).values()
    assert len(s.fork_tenon_plies) < len(M.FORK["tenon_plies"])
    x0, x1 = s.column_x
    tx0, tx1 = M.TIE["tenon"]
    assert x0 <= tx0 - 10
    assert x1 >= tx1 + 10
    assert all(x1 - 5 >= cx + M.COLUMN_BOLT_HOLE / 2 for cx, _ in M.COLUMN_BOLTS)
    assert s.tie_body[0] <= x0
    assert s.tie_body[1] >= x1


@pytest.mark.parametrize("name", list(fs.FLOAT))
def test_end_float_shortens_the_tip_seat(name):
    spec = {"lever": (10.0, 30.0), "block": (40.0, 60.0)}
    lv = fs._floated(spec, name, 1.0)["lever"]
    assert lv == ((11.0, 30.0) if name.endswith("-in") else (10.0, 29.0))
    assert fs._floated(spec, name, 1.0)["block"] == spec["block"]


# ---- slow: the variants and their ledgers ----------------------------------------------------

@pytest.fixture(scope="module")
def fold_rows():
    return F.checks()


@pytest.fixture(scope="module")
def fold():
    return F.variant(F.FOLD)


@pytest.fixture(scope="module")
def merged():
    return F.variant(F.MERGED)


@slow
def test_fold_passes_every_row_at_the_cap(fold_rows):
    assert F.faults() == []
    assert {r.case for r in fold_rows} == set(mc.CASES)
    worst = min(r.sf for r in fold_rows if r.case == "jam")
    assert 1.4 <= worst < 2.0          # sized, not left at the uncapped margins
    assert all(r.sf >= mc.SF_MIN[r.case] for r in fold_rows)
    rolling = [r for r in fold_rows if r.rating == "rolling" and r.case == "jam"]
    assert rolling
    assert all(r.allow == pytest.approx(1.64) for r in rolling)


@slow
def test_fold_needs_its_cap():
    """At the uncapped 2 kN the re-sized drive fails: the cap carries load."""
    assert F.faults(2000.0)


@slow
def test_open_rows_are_counted(fold_rows):
    for case in mc.CASES:
        local = [r for r in fold_rows if r.part == "Local O2" and r.case == case]
        assert {r.rating for r in local} == {"bend", "rolling"}
        floated = [r for r in fold_rows if "end float" in r.check and r.case == case]
        assert {r.check.split()[0] for r in floated} == set(fs.FLOAT)
    sockets_rows = [r for r in fold_rows if r.source == "merged:sockets" and r.case == "jam"]
    assert any(r.part == "Column" for r in sockets_rows)
    assert any(r.part == "Drive frame" and r.check.startswith("horizontal cuts")
               for r in fold_rows)


@slow
def test_no_grade_8_and_the_grades_are_the_lowest(fold_rows):
    steel = [r for r in fold_rows if r.rating.startswith("steel")]
    assert steel
    assert not any("G8" in r.rating for r in steel)
    assert F.size() == F.FOLD


@slow
def test_planes_journals_ties_and_posts_are_kept(fold, merged):
    for sides in M.JOURNALS.values():
        assert all(hi - lo == 36.0 for lo, hi in sides.values())
    assert all(span <= M.SPAN_MAX and gap <= M.GAP_MAX for span, gap in M.spans().values())
    planes = []
    for spec, v in ((F.MERGED, merged), (F.FOLD, fold)):
        with F.geometry(spec):     # the block's plies: which carry tenons may change
            planes.append(sorted((k.removesuffix("-tenon"), lo, hi)
                                 for k, _, _, lo, hi, _, _ in M.pieces(v, 50)))
    assert planes[0] == planes[1]
    prof = {p.key: p for p in fold.profiles}
    assert prof["tie"].qty == 2
    ys = [sum(y) / 2 for y in M.TIE["y"]]
    assert ys[1] - ys[0] >= M.TIE_SPACING_MIN
    o2 = M.th.mech()["O2"]
    for y in range(20, int(M.th.LIP_XY[1]) - 20, 10):         # two plies, foot to lip
        cut = LineString([(-200, y), (100, y)])
        assert cut.intersection(prof["frame-b-dbl"].poly).length > 30, y
        assert cut.intersection(prof["frame-b"].poly).length > 30, y
    inner = prof["post-inner"].poly
    ring = Point(*o2).buffer(fs.WASHER_OD / 2).difference(Point(*o2).buffer(M.O2_CLEAR / 2))
    assert inner.bounds[1] >= F.FOLD.post_inner_from - 1
    assert ring.difference(inner).area < 1.0       # the O2 nut washer's whole face


@slow
def test_material_and_hardware_are_shed(fold, merged):
    a = {p.key: p for p in merged.profiles}
    b = {p.key: p for p in fold.profiles}
    assert F.area_m2(F.FOLD) < F.area_m2(F.MERGED) - 0.05
    assert F.cut_m(F.FOLD) < F.cut_m(F.MERGED)
    for key in ("bell-band", "rib-band", "post-inner", "thrust-mount", "shield",
                "fork-block-tenon"):
        assert b[key].poly.area * b[key].qty < a[key].poly.area * a[key].qty, key
    margin = F.FOLD.guard_margin
    assert margin is not None
    assert b["shield"].poly.bounds[3] <= F.guard_top(margin) + 0.5
    assert b["shield"].poly.bounds[2] <= F.SHIELD_FACE[2] + 0.5     # no pawl ear
    assert not b["shield"].poly.interiors
    assert not any("pawl" in str(line) or "spring" in str(line).lower()
                   for line, _ in fold.extra)
    with F.geometry(F.FOLD):
        assert M.neck_width(M.rib_band()) < 60.0
        reach = F.swing_envelope().intersection(box(F.SHIELD_FACE[0], -1e4,
                                                    F.SHIELD_FACE[2], 1e4))
    assert reach.bounds[3] + margin <= b["shield"].poly.bounds[3] + 1.0


@slow
def test_merged_spec_reproduces_the_merged_ledger(merged):
    mine = F.min_sf([r for r in F.checks(None, F.MERGED) if r.source != "fold:strength"])
    ref = mc.min_sf(M.variant())
    assert mine == pytest.approx(ref)
