"""Seat service and the separate 5-position bending and shear checks."""

from __future__ import annotations

import pytest

from spiderpig import fork_fold_seats as seats
from spiderpig import fork_merged as merged
from spiderpig import fork_merged_fit as fit

pytestmark = [pytest.mark.construction, pytest.mark.slow]


@pytest.fixture(scope="module")
def tray():
    v = merged.variant()
    seats.apply(v)
    return v


def test_seat_service(tray):
    assert not merged.fabrication_faults(tray)
    dimensions = seats.service(tray)
    assert dimensions["tip_clearance_each_end"] > 0
    assert dimensions["lip_clearance"] > 0
    assert dimensions["plain_grip_margin"] > 0
    assert dimensions["beyond_insert"] >= 25.4 / 13
    assert not {"tower-inner", "saddle-rear-b"} & {p.key for p in tray.profiles}


def test_every_setting(tray):
    placements = fit.fit(tray)
    assert len(placements) == 5
    assert not fit.faults(placements)
    rows = seats.checks(tray, 1000)
    assert len(rows) == 20
    assert min(row.sf for row in rows) >= 1.4
    assert min(row.sf for row in seats.checks(tray, 2000)) < 1.4
