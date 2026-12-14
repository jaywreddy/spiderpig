"""The guard shoe is a temporary shop fixture before it becomes part of the machine."""

import pytest
from shapely.affinity import rotate, translate

from spiderpig import fork_onetool_layout as layout
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction


def test_shoe_fits_both_heads_and_stops_rotation():
    face, shoe = layout.shield()
    for profile in face, shoe:
        assert not th.router_faults(profile.poly)
    fixed = layout.shoe_position(shoe.poly)
    assert th.drive_plate(pilots=False).covers(fixed)
    assert face.poly.covers(fixed)
    for x, nominal, angle in [(-48, 19.05, 0), (56, 11.125, 30)]:
        large = translate(rotate(th.hexagon(nominal), angle), x)
        small = translate(rotate(th.hexagon(nominal - 0.45), angle + 30), x)
        assert shoe.poly.disjoint(large)
        assert shoe.poly.intersection(small).area > 0


def test_strength_of_catalog_pivot_bodies():
    jam = [c for c in layout.pin_checks() if c.case == "jam"]
    assert len(jam) == 5
    assert min(c.sf for c in jam) >= 1.4


def test_five_settings_clear_the_new_hand_locks():
    """At level the washer goes straight in. In motion the heads run inside the posts."""
    import math

    from shapely import Point, Polygon

    from spiderpig import fork_onetool as one

    v = one.variant()
    parts = {p.key: p.poly for p in v.profiles}
    g = th.mech()
    direction = g["K"][50] - g["X"][50]
    link = translate(rotate(parts["link"], math.degrees(math.atan2(*direction[::-1])),
                            origin=(0, 0)), *g["X"][50])
    for group in th.lean_stations():
        assert len(group) == 5
        for u, height in group:
            at = Point(u, 550 + height)
            for member in ("frame-a", "frame-b", "frame-a-dbl", "frame-b-dbl"):
                assert parts[member].distance(at) >= 12.7, (member, at)
            assert link.distance(at) >= 12.7
            for rib in ("rib-a", "rib-b"):
                assert parts[rib].distance(Point(u, height)) > 3.175
    for part, count in (("frame-b", 2), ("frame-a", 2), ("rib-a", 1), ("rib-b", 1)):
        assert sum(abs(Polygon(r).area - math.pi * 3.4**2) < 0.5
                   for r in parts[part].interiors) == count


def test_wood_order_is_complete(tmp_path):
    from spiderpig import fork_onetool as one

    v = one.variant()
    stats = layout.previews(v, tmp_path)
    assert len(stats) == 2
    assert sum(p["count"] for p in stats) == sum(p.qty for p in v.profiles)
    assert all(p["margin_mm"] >= 15 and p["gap_mm"] >= 10 for p in stats)
