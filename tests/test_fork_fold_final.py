"""Fork fold, final (fork_fold_final): the folded drive at the 1,500 N cap (council P5).

The spec keeps FOLD's rolling shear, guard and dropped pawl; it passes every row at its cap
(and not at 1.25 times it); its grades are the lowest `size` finds; and it stays within the
merged design's envelope while carrying the oiled spec's 1,351.6 N with margin.
"""
from __future__ import annotations

import pytest

from spiderpig import fork_fold_final as F
from spiderpig import fork_fold_oiled as O
from spiderpig import fork_fold_structure as drive
from spiderpig import fork_merged_checks as mc

pytestmark = [pytest.mark.construction, pytest.mark.slow]


def test_spec_is_oiled_with_the_cap_grades_and_dimensions():
    s = F.FINAL
    assert s.cap == 1500.0 > 1.10 * 1351.6      # the oiled trip's own formula, 10 % over
    assert s.rolling == drive.FOLD.rolling == 1.64
    assert s.guard_margin == drive.FOLD.guard_margin == 12.0
    assert s.drop_pawl is drive.FOLD.drop_pawl is True
    assert s.fork_tenon_plies == O.OILED.fork_tenon_plies
    m = drive.MERGED
    assert s.bell_half <= m.bell_half
    assert s.rib_top <= m.rib_top
    assert s.column_x[1] - s.column_x[0] <= m.column_x[1] - m.column_x[0]
    assert s.tie_body[1] - s.tie_body[0] <= m.tie_body[1] - m.tie_body[0]
    assert s.fork_broad <= m.fork_broad
    assert len(s.fork_tenon_plies) < len(m.fork_tenon_plies)


def test_final_passes_every_row_at_its_cap():
    assert drive.faults(spec=F.FINAL) == []
    rows = drive.checks(spec=F.FINAL)
    assert min(r.sf for r in rows if r.case == "jam") >= mc.SF_MIN["jam"]
    assert all(r.sf >= mc.SF_MIN[r.case] - 1e-9 for r in rows)


def test_the_cap_carries_load():
    assert drive.faults(cap=1.25 * F.CAP, spec=F.FINAL)


def test_grades_are_the_lowest_that_pass():
    assert drive.size(F.FINAL).grades == F.FINAL.grades


def test_smaller_than_merged_and_only_the_spec_differs_from_fold():
    assert drive.area_m2(F.FINAL) < drive.area_m2(drive.MERGED)
    same = ("rolling", "guard_margin", "drop_pawl")
    assert all(getattr(F.FINAL, k) == getattr(drive.FOLD, k) for k in same)
