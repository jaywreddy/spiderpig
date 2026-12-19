"""``cradle_mounts``: positive-location joints for the pourer's acrylic pivot seats."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from spiderpig import cradle_mounts as cm

pytestmark = pytest.mark.no_fabricate

JAM = cm.DEMANDS[1]
POUR = cm.DEMANDS[0]
PLATE = cm.Plate()


def test_inputs_trace_to_the_sweep():
    """The low clamp's friction is the study's ~0.63 kN against ~1.11 kN of jam shear."""
    assert JAM.shear == pytest.approx(1113, abs=5)
    assert cm.Face().friction(JAM.axial) == pytest.approx(0.2 * (4000 * 0.85 * 0.95 - 77))
    assert 600 < cm.Face().friction(JAM.axial) < 650 < JAM.shear
    assert cm.Face(state="lost").friction(0.0) == 0.0
    assert cm.Face(state="nominal").friction(5000.0) == 0.0          # never negative


def test_cycle_springs_in_parallel_without_gap():
    """No gap and a face that sticks: two springs, travel 2F/(k1+k2), no slip or take-up."""
    r = cm.cycle(1000.0, 5000.0, 20000.0, 0.0, 30000.0)
    assert r["travel"] == pytest.approx(2 * 1000 / 50000, rel=1e-6)
    assert r["slip"] == pytest.approx(0.0, abs=1e-9)
    assert r["takeup"] == 0.0
    assert r["share"] == pytest.approx(0.6, rel=1e-6)


def test_cycle_without_friction_crosses_the_whole_gap():
    """Zero friction: every reversal crosses the clearance, then the bearing compresses."""
    r = cm.cycle(1000.0, 0.0, 20000.0, 0.2, 25000.0)
    assert r["takeup"] == pytest.approx(0.2, abs=1e-6)
    assert r["elastic"] == pytest.approx(2 * 1000 / 25000, rel=1e-5)
    assert r["slip"] == pytest.approx(r["travel"], rel=1e-6)
    assert r["share"] == pytest.approx(1.0, rel=1e-6)


def test_cycle_partial_friction_hands_the_rest_to_the_shoulder():
    """The face slides at its friction, the shoulder carries F minus it; travel adds up."""
    f, fr, kf, gap, kb = 1100.0, 600.0, 20000.0, 0.2, 24000.0
    r = cm.cycle(f, fr, kf, gap, kb)
    assert r["share"] == pytest.approx((f - fr) / f, rel=1e-5)
    assert r["peak"] == pytest.approx(gap / 2 + (f - fr) / kb, rel=1e-5)
    assert r["travel"] == pytest.approx(r["takeup"] + r["elastic"])
    # the gap less the face's stretch inside it (the rest of it while the bearing unloads)
    assert r["takeup"] == pytest.approx(gap - (2 * fr / kf - (f - fr) / kb), rel=1e-5)
    assert r["slip"] >= r["takeup"]


def test_normal_use_holds_on_friction():
    """The pour at the low clamp never slides any face nor reaches a shoulder's clearance."""
    for m in cm.MOUNTS.values():
        r = cm.assess(m, POUR)
        assert r["slip"] == pytest.approx(0.0, abs=1e-9)
        assert r["takeup"] == 0.0
        if m.fit(PLATE) / 2 > POUR.shear / cm.Face().k:
            assert r["share"] == 0.0


def test_jam_ranks_the_joints():
    """Forward jam, low clamp: the clearance shoulder rattles, the integral doesn't, the
    bedded bushing sits close to the integral."""
    r = {k: cm.assess(m, JAM) for k, m in cm.MOUNTS.items()}
    assert r["clearance"]["takeup"] > 0.1
    assert r["integral"]["takeup"] == 0.0
    assert r["integral"]["slip"] == 0.0
    assert r["bushing"]["takeup"] < 0.01
    travel = [r[k]["total"] for k in ("clearance", "dry", "close", "bushing", "integral")]
    assert travel == sorted(travel, reverse=True)
    assert r["bushing"]["travel"] == pytest.approx(r["integral"]["travel"])
    assert r["bushing"]["total"] - r["integral"]["total"] == pytest.approx(.02)


@pytest.mark.parametrize("key", list(cm.MOUNTS))
def test_full_load_without_friction(key):
    """With the clamp lost the shoulder carries everything; pressure is the projected area's."""
    m = cm.MOUNTS[key]
    r = cm.assess(m, JAM, face=cm.Face(state="lost"))
    assert r["share"] == pytest.approx(1.0, rel=1e-6)
    diameter = m.hole if m.bushing else m.shaft
    assert r["full_nominal"] == pytest.approx(JAM.shear / (diameter * m.depth(PLATE)))
    lo, hi = r["full_peak"]
    assert lo == pytest.approx(4 / math.pi * r["full_nominal"])
    assert hi >= lo


def test_bearing_pressures():
    """The bushing spreads the jam over 18 mm (about 4.3 MPa nominal); the clearance pin's
    Hertz estimate roughly doubles its cosine peak and stays under the transient screen."""
    bush = cm.MOUNTS["bushing"].bearing(PLATE, JAM.shear)
    assert bush["nominal"] == pytest.approx(1113 / (18 * 14.5))
    assert bush["filler"] == pytest.approx(1113 / (16 * 14.5))
    assert bush["peak_hi"] == bush["peak_lo"]                         # bedded: conforming
    pin = cm.MOUNTS["clearance"].bearing(PLATE, JAM.shear)
    assert 1.8 < pin["peak_hi"] / pin["peak_lo"] < 2.2
    assert pin["peak_hi"] < cm.TRANSIENT_MPA
    assert cm.assess(cm.MOUNTS["clearance"], POUR)["ratio"] < 1.0
    assert cm.assess(cm.MOUNTS["bushing"], POUR)["ratio"] < 0.5


def test_fit_sweep_is_monotonic():
    """More clearance, more travel; past a close fit, a higher Hertz peak (below it the
    larger hole's nominal pressure falls a little)."""
    rows = [cm.assess(cm.fit(c), JAM) for c in cm.FITS]
    travel = [r["travel"] for r in rows]
    peak = [r["full_peak"][1] for r in rows if r["gap"] >= 0.05]
    assert travel == sorted(travel)
    assert peak == sorted(peak)
    assert rows[0]["takeup"] == 0.0


def test_temperature():
    """Thermal movement of the bedding remains even with an integral post."""
    clear, bush, integral = (cm.MOUNTS[k] for k in ("clearance", "bushing", "integral"))
    d = clear.hole * (PLATE.alpha - cm.AL_ALPHA) * 15.0
    assert clear.fit(PLATE, 35.0) - clear.fit(PLATE, 20.0) == pytest.approx(
        d + (clear.hole - clear.shaft) * cm.AL_ALPHA * 15.0)
    assert bush.gap(PLATE, 45.0) > bush.gap(PLATE, 20.0) > bush.gap(PLATE, 0.0) == bush.metal_fit
    assert integral.gap(PLATE, 45.) > integral.gap(PLATE, 20.) > integral.gap(PLATE, 0.)
    assert all(integral.gap(PLATE, t) + .02 == pytest.approx(bush.gap(PLATE, t))
               for t in cm.TEMPS)
    assert cm.hoop_mpa(bush, PLATE, 20.0) == 0.0
    assert 1.0 < cm.hoop_mpa(bush, PLATE, 0.0) < cm.SUSTAINED_MPA


def test_stiffness_sensitivity():
    """A softer bearing (larger C) or plate moves every joint more; bedding adds little."""
    for c_lo, c_hi in ((1.0, 2.0), (2.0, 4.0)):
        for m in cm.MOUNTS.values():
            assert (cm.assess(m, JAM, replace(PLATE, c=c_hi))["travel"]
                    > cm.assess(m, JAM, replace(PLATE, c=c_lo))["travel"])
    bush = cm.MOUNTS["bushing"]
    assert bush.stiffness(PLATE) > 0.95 * PLATE.e * bush.depth(PLATE) / PLATE.c
    soft = replace(PLATE, e=PLATE.e / 2)
    assert cm.assess(bush, JAM, soft)["travel"] > cm.assess(bush, JAM)["travel"]


def test_report_runs(capsys):
    cm.main()
    out = capsys.readouterr().out
    assert all(m.name in out for m in cm.MOUNTS.values())
    assert "bedding" in out


def test_at_breakaway_threshold():
    mount = cm.MOUNTS["integral"]
    limit = cm.assess(mount, JAM)["breakaway"]
    assert limit > JAM.shear
    assert cm.assess(mount, replace(JAM, shear=limit - 1))["slip"] == pytest.approx(0.)
    assert cm.assess(mount, replace(JAM, shear=limit + 1))["slip"] > 0.
    assert cm.assess(mount, JAM, temp=45)["breakaway"] < JAM.shear
    assert cm.assess(mount, JAM, temp=45)["slip"] > 0.


def test_cad_fit_stack_and_reversal():
    for key, gap in (("dry", .06), ("bushing", .025), ("integral", .005)):
        assert cm.MOUNTS[key].gap(PLATE) == pytest.approx(gap)
    assert cm.assess(cm.MOUNTS["integral"], JAM)["total"] == pytest.approx(.055, abs=.002)
    with pytest.raises(ValueError, match="bearing depth"):
        cm.assess(cm.MOUNTS["dry"], JAM, cm.Plate(t=.5))
    with pytest.raises(ValueError, match="invalid force"):
        cm.cycle(1000., 500., 0., .1, 10000.)


@pytest.mark.slow
def test_mount_coupon_solids_and_moving_clearance():
    from spiderpig import cradle_mount_cad as cad

    for parts in (cad.foot_coupon(), cad.coupon("cone"), cad.coupon("dry"), cad.coupon("bedded")):
        cad.inspect_parts(parts)
    for bushed in (False, True):
        parts = cad.paired_pivot(bushed=bushed)
        cad.inspect_parts(parts)
        bounds = {k: part.bounding_box() for k, _, part in parts}
        contact = "Flanged moving bearing" if bushed else "Moving eye envelope"
        gap = bounds["Far Cast acrylic coupon"].min.X - bounds["Cast acrylic coupon"].max.X
        left = bounds[contact].min.X - bounds["Short ring"].max.X
        right = bounds["Long ring"].min.X - bounds["Moving eye envelope"].max.X
        assert (gap, left, right) == pytest.approx((71.45, .15, .15), abs=.001)
