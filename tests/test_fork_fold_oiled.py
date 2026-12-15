"""Fork fold, oiled (fork_fold_oiled): the folded drive at the 1,350 N oiled cap.

The spec keeps FOLD's rolling shear, guard and dropped pawl; it passes every row at its cap
(and not at a higher cap); its grades are the lowest `size` finds; and it stays within the
merged design's envelope.
"""
from __future__ import annotations

import pytest

from spiderpig import fork_fold_oiled as O
from spiderpig import fork_fold_structure as drive
from spiderpig import fork_merged_checks as mc

pytestmark = [pytest.mark.construction, pytest.mark.slow]


def test_spec_is_fold_with_the_cap_grades_and_dimensions():
    s = O.OILED
    assert s.cap == 1350.0
    assert s.rolling == drive.FOLD.rolling == 1.64
    assert s.guard_margin == 12.0
    assert s.drop_pawl is True
    assert "G8" not in dict(s.grades).values()
    m = drive.MERGED
    assert s.bell_half <= m.bell_half
    assert s.rib_top <= m.rib_top
    assert s.column_x[1] - s.column_x[0] <= m.column_x[1] - m.column_x[0]
    assert s.fork_broad <= m.fork_broad
    assert len(s.fork_tenon_plies) <= len(m.fork_tenon_plies)


def test_oiled_passes_every_row_at_its_cap():
    assert drive.faults(spec=O.OILED) == []
    rows = drive.checks(spec=O.OILED)
    assert min(r.sf for r in rows if r.case == "jam") >= mc.SF_MIN["jam"]
    assert all(r.sf >= mc.SF_MIN[r.case] - 1e-9 for r in rows)


def test_the_cap_carries_load():
    assert drive.faults(cap=1.25 * O.CAP, spec=O.OILED)


def test_grades_are_the_lowest_that_pass():
    assert drive.size(O.OILED).grades == O.OILED.grades


def test_smaller_than_merged_and_only_the_spec_differs_from_fold():
    assert drive.area_m2(O.OILED) < drive.area_m2(drive.MERGED)
    same = ("rolling", "guard_margin", "drop_pawl")
    assert all(getattr(O.OILED, k) == getattr(drive.FOLD, k) for k in same)
