"""Fork fold feet: the merged Fork packed as one rigid core with a swing outrigger."""
import math

import numpy as np
import pytest
from shapely import Point, Polygon

from spiderpig import fork_fold_feet as ff
from spiderpig import fork_merged as m
from spiderpig import fork_thin as th

# tests/_modules.py lists each file's tier; this file carries its own marker instead.
pytestmark = pytest.mark.construction


@pytest.fixture(scope="module")
def v():
    return ff.variant()


def prof(v, key):
    return next(p for p in v.profiles if p.key == key)


def test_base_profiles_follow_router_rules(v):
    for key in ("runner-a", "runner-b", "bridge", "outrigger"):
        p = prof(v, key)
        assert th.router_faults(p.poly) == [], key
        assert m.pocket_faults(p.poly, v.pockets.get(key, [])) == [], key
    assert all(p.key != "bridge-foot" for p in v.profiles)
    assert prof(v, "outrigger").qty == len(ff.ARMS) == 1


def test_runners_keep_every_hole(v):
    """Bolt holes and frame-tab slots survive the trim (the rear bolt moves, not lost)."""
    merged = m.variant()
    for key in ("runner-a", "runner-b"):
        assert len(prof(v, key).poly.interiors) == len(prof(merged, key).poly.interiors)


def test_runners_lose_flares_and_stay_inside_the_pack(v):
    for key, side in (("runner-a", "plain"), ("runner-b", "drive")):
        x0, z0, x1, z1 = prof(v, key).poly.bounds
        assert ff.RUNNER_X[0] - 0.5 <= x0
        assert x1 <= ff.RUNNER_X[1] + 0.5
        lo, hi = ff.RUNNER_Z[side]
        assert z0 >= lo - 0.5
        assert z1 <= (ff.LOBE["z"] if side == "drive" else hi) + 0.5
    rb = prof(v, "runner-b").poly
    # The lock notch is cut at the front bridge, and the rear bolt moved to x 380.
    assert not rb.contains(Point(ff.BRIDGE["x"][0], ff.runner_flank() - 5))

def test_base_bolts_line_up(v):
    """Each bridge's two bolt holes sit over a runner hole and its head pocket (the bridge
    sketch is drawn at x 0)."""
    bridge_holes = [Polygon(r) for r in prof(v, "bridge").poly.interiors]
    for key, side in (("runner-a", "plain"), ("runner-b", "drive")):
        assert any(h.contains(Point(0.0, ff.BOLT_Z[side])) for h in bridge_holes)
        for x in ff.BRIDGE["x"]:
            at = Point(x, ff.BOLT_Z[side])
            assert any(at.within(Polygon(r)) for r in prof(v, key).poly.interiors)
            assert any(q.poly.contains(at) for q in v.pockets[key])


def test_arm_pose_transforms():
    """The arm's tip lands at ARM['reach'] deployed; stowed it points +x along the runner."""
    tip_u = ff.tip_centre() + ff.ARM["w"] / 2
    for state, want in (("deployed", (ff.BRIDGE["x"][0], ff.ARM["reach"])),
                        ("stowed", (ff.BRIDGE["x"][0] + ff.ARM["slide"] + tip_u,
                                    ff.PIVOT_Z))):
        mm = ff.arm_matrix("front", state) @ m.mat4(m.AXES["y"])
        w = mm[:3, :3] @ np.array([tip_u, 0.0, 0.0]) + mm[:3, 3]
        assert math.isclose(w[0], want[0], abs_tol=1e-6)
        assert math.isclose(w[2], want[1], abs_tol=1e-6)
        assert math.isclose(w[1], 0.0, abs_tol=1e-9)


def test_swing_locks_and_clears(v):
    assert ff.swing_faults(v) == []


@pytest.mark.slow
def test_base_clears_the_machine_in_both_states(v):
    for state in ff.STATES:
        assert ff.clearance_faults(v, state) == [], state
    ff.set_state(v, "deployed")


def test_interface_places_every_piece(v):
    assert m.unplaced(v) == []
    keys = [k for k, *_ in m.pieces(v)]
    assert keys.count("bridge") == 2
    assert keys.count("outrigger") == 1
    stowed = ff.contacts(v, "stowed")[-1]
    deployed = ff.contacts(v, "deployed")[-1]
    assert deployed.bounds[3] == pytest.approx(ff.ARM["reach"], abs=0.5)
    assert stowed.bounds[3] < ff.LOBE["z"]


def test_empty_machine_resists_50_n_sideways(v):
    for i in (0, 50, 80):
        tip = ff.tipping(v, i)
        assert min(tip["sf"]["plain"], tip["sf"]["drive"]) >= m.LATERAL_SF, tip
        assert 10.0 < tip["kg"] < 15.0


def test_every_base_check_holds(v):
    bad = [(c.part, c.check, round(c.sf, 2)) for c in ff.checks(v) if c.sf < m.LATERAL_SF]
    assert bad == []


def test_setup_is_four_hand_actions_at_most():
    assert len(ff.SETUP) <= 4
    assert all("strap" not in s and "pin" not in s for s in ff.SETUP)


def test_counts_and_cost(v):
    c = ff.counts(v)
    assert c["setup_actions"] == len(ff.SETUP)
    assert c["people"] == 1
    assert c["skus"] == ff.MERGED["skus"] - 1
    assert c["pieces"] == ff.MERGED["pieces"] - 4 + len(ff.ARMS)
    assert c["taxed_at_145"] == pytest.approx((145.0 + c["basket"]) * 1.07, abs=0.01)


@pytest.mark.slow
def test_pack_is_measured_and_misses_150_l(v):
    """The bundle is the rigid core at rest; the base stows inside its box. No rigid core
    of this frame reaches 150 L in any orientation: its wood alone exceeds it."""
    p = ff.pack(v)
    assert p["base_inside_core_box"]
    assert 200.0 < p["upright_L"] < 240.0
    assert p["wood_only_best_L"] > ff.TARGET_L
    assert not p["meets_150"]
    scan = ff.pack_scan(tilts=(-50, -20, 0, 30))
    assert min(scan, key=lambda t: scan[t]["upright_L"]) == ff.PACK_TILT


def test_hardware_matches_the_basket_delta():
    """fork_merged's base was 4 elevator bolts, 4 fender washers and 4 wing nuts."""
    from collections import Counter
    have = Counter(item for item, *_ in ff.hardware())
    merged = Counter({"1/4-20 x 1-1/2 in zinc elevator bolt": 4, "1/4 x 1 in fender washer": 4,
                      "1/4-20 zinc wing nut": 4})
    for item, q, _usd, _why in ff.HARDWARE_DELTA:
        merged[item] += q
    assert +merged == have
