"""The guard shoe is a temporary shop fixture before it becomes part of the machine."""

from shapely.affinity import rotate, translate

from spiderpig import fork_onetool_layout as layout
from spiderpig import fork_thin as th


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
