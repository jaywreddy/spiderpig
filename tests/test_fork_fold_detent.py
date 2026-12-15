"""The radial detent limiter study: the wedge, the tuned band and the honest verdicts."""
import math

import pytest

from spiderpig import fork_fold_detent as dt

pytestmark = pytest.mark.no_fabricate


@pytest.fixture(scope="module")
def rep():
    return dt.report()


def test_wedge_limits():
    assert dt.wedge(0.0, 0.0, 0.0) == 0.0
    assert dt.wedge(45.0, 0.0, 0.0) == pytest.approx(1.0)
    assert math.isinf(dt.wedge(60.0, 0.5, 0.5))          # locks: no trip


def test_geometry_buildable(rep):
    assert rep["faults"] == []
    assert rep["spring_space"]["tripped_len"] >= 5.0


def test_tuned_to_mid_band_greased():
    d = dt.tune(dt.Detent())
    assert dt.trip(d, (0.15, 0.15)) == pytest.approx(sum(dt.TRIP_BAND) / 2, rel=1e-6)


def test_target_band_screen_and_jam(rep):
    assert rep["target_force"]["min_N"] == pytest.approx(1.10 / 1.84e-3)
    assert rep["target_force"]["max_N"] == pytest.approx(1.34 / 1.40e-3)
    assert rep["target_screen_ok"]
    assert rep["target_jam_sf"] >= dt.JAM_SF


def test_merged_corners_trip_below_screen(rep):
    c = rep["merged_corners_mm"]
    assert c["low"]["raise_mm"] < 1.40
    assert c["high"]["raise_mm"] > 1.84
    assert not rep["merged_screen_ok"]          # 1.10 N m at 2.51 mm is under 496 N
    lo, hi = rep["merged_needed_band_Nm"]
    assert lo > dt.TRIP_BAND[0]
    assert hi > lo


def test_friction_dominates(rep):
    # Dry or humid wood leaves the band entirely; even greased with stock springs is wider.
    assert rep["states"]["dry"]["trip_min"] > dt.TRIP_BAND[1]
    assert math.isinf(rep["states"]["humid_fuzzed"]["trip_max"])
    assert not rep["greased_in_band"]


def test_hold_after_trip(rep):
    assert rep["hold"]["under_trip"]
    assert rep["hold"]["self_locking_low"]
