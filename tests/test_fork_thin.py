"""Fork Travel in thin birch: piece counts and each part's least jam safety factor."""
from __future__ import annotations

import pytest

from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction

# Least safety factor at the 2 kN jam (momentary ratings), as reported; the drawn 18 mm
# design fails its screw-offset couple at the bell's O2 bore (0.24), the variants box it.
JAM = {
    "T12": {"Tray rib": 1.83, "X-K link": 2.02, "Lower bell": 1.67, "Drive frame": 2.78,
            "Nut cheek": 5.37, "Nut fork bridge": 2.04, "Swivel nut": 2.45,
            "Thrust case": 1.48, "Thrust cap": 6.1, "Thrust mount": 18.29,
            "Thrust bridge": 1.86, "Plain tower": 9.84, "Rear saddle": 3.13,
            "Heel rest": 32.61, "Neck blade": 1.88, "Seat key": 14.45,
            "Landing bridge": 23.88, "Stretcher bridge": 23.88, "Haunches": 27.49,
            "Outer bell plate": 3.73, "Drive plate": 2.85},
    "T6": {"Tray rib": 1.89, "X-K link": 2.33, "Lower bell": 1.72, "Drive frame": 2.15,
           "Nut cheek": 5.52, "Nut fork bridge": 3.62, "Swivel nut": 2.45,
           "Thrust case": 1.48, "Thrust cap": 6.3, "Thrust mount": 18.9,
           "Thrust bridge": 2.89, "Plain tower": 7.62, "Rear saddle": 3.23,
           "Heel rest": 33.7, "Neck blade": 1.94, "Seat key": 8.15,
           "Landing bridge": 14.34, "Stretcher bridge": 14.34, "Haunches": 28.41,
           "Outer bell plate": 3.86, "Drive plate": 2.96},
}
COUNTS = {"T12": (56, 34), "T6": (113, 45)}     # pieces, distinct profiles


@pytest.fixture(scope="module", params=["T12", "T6"])
def variant(request):
    return th.variant(request.param)


def test_counts(variant):
    pieces = sum(p.qty for p in variant.profiles)
    assert (pieces, len(variant.profiles)) == COUNTS[variant.name]
    assert len({p.key for p in variant.profiles}) == len(variant.profiles)
    if variant.name == "T6":            # Ponoko's 795 x 395 mm bed
        assert all(th.fits_bed(p.poly) for p in variant.profiles)


def test_jam_safety_factors(variant):
    sf = th.min_sf(variant, "jam")
    assert set(sf) == set(JAM[variant.name])
    for part, least in JAM[variant.name].items():
        assert sf[part] >= least - 0.005, (part, sf[part])
    assert min(sf.values()) >= 1.45
