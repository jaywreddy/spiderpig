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
    for x, nominal, angle in [(-52, 19.05, 30), (56, 11.125, 30)]:
        large = translate(rotate(th.hexagon(nominal), angle), x)
        small = translate(rotate(th.hexagon(nominal - 0.45), angle + 30), x)
        assert shoe.poly.disjoint(large)
        assert shoe.poly.intersection(small).area > 0


def test_strength_of_catalog_pivot_bodies():
    jam = [c for c in layout.pin_checks() if c.case == "jam"]
    assert len(jam) == 4  # O2 is checked with its two plate reactions below
    assert min(c.sf for c in jam) >= 1.4


@pytest.mark.slow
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
            assert parts["rib-band"].distance(Point(u, height)) >= 12.7
            for rib in ("rib-a", "rib-b"):
                assert parts[rib].distance(Point(u, height)) > 3.175
    for part, count in (("frame-b", 2), ("frame-a", 2), ("rib-a", 1), ("rib-b", 1)):
        assert sum(abs(Polygon(r).area - math.pi * 3.4**2) < 0.5
                   for r in parts[part].interiors) == count


@pytest.mark.slow
def test_wood_order_is_complete(tmp_path):
    from spiderpig import fork_onetool as one

    v = one.variant()
    stats = layout.previews(v, tmp_path)
    assert len(stats) == 2
    assert sum(p["count"] for p in stats) == sum(p.qty for p in v.profiles)
    assert all(p["margin_mm"] >= 13 and p["gap_mm"] >= 8 for p in stats)


@pytest.mark.slow
def test_journal_bonds_and_bridge_have_matching_lands():
    from shapely import box

    from spiderpig import fork_onetool as one

    v = one.variant()
    parts = {p.key: p.poly for p in v.profiles}
    assert parts["rib-band"].difference(parts["rib-b"]).area < 1.0
    assert parts["bell-band"].difference(parts["bell"]).area < 1.0
    assert translate(parts["lip-ring"], *th.LIP_XY).difference(parts["frame-b"]).area < 0.1
    assert next(p.qty for p in v.profiles if p.key == "fork-block") * v.t == layout.PAD_T
    land = layout.pad(box(-layout.PAD_W / 2, -layout.PAD_T / 2,
                          layout.PAD_W / 2, layout.PAD_T / 2))
    for name in ("cheek", "bell-outer", "bell"):
        assert parts[name].covers(land)
    assert layout.shoe_position(parts["shoe"]).difference(parts["drive-plate"]).is_empty


def test_basket_includes_all_pins_and_reserve():
    import csv
    from decimal import Decimal
    from pathlib import Path

    from spiderpig import fork_onetool as one

    root = Path(__file__).resolve().parents[1]
    with (root / "docs/agentlib/pourer/forms/onetool/hardware.csv").open() as f:
        rows = list(csv.DictReader(f))
    items = [r for r in rows if r["evidence"] != "allowance"]
    assert len({(r["vendor"], r["product"]) for r in items}) == len(items) == 32
    assert all(r["source"].startswith("https://") for r in items)
    assert sum(int(r["pieces_used"]) for r in items) == 145
    pins = [r for r in items if r["vendor"] == "WDS"]
    assert sum(int(r["pieces_used"]) for r in pins) == len(one.PINS)
    total = sum(Decimal(r["usd_extended"]) for r in rows)
    assert total == Decimal("122.21")
    assert (total + 145) * Decimal("1.07") <= 300


def test_link_and_bell_balance_in_the_third_dimension():
    import numpy as np

    st = th.statics("jam")
    axial, _, _, outer, inner, plate, frame = layout.cross_plane("jam")
    assert 250 < float(np.max(np.abs(axial))) < 253
    assert np.allclose(axial * 307 + st["Q"] * (208.6 - 169.1), 0)
    assert np.allclose(inner + outer, st["fO2"])
    assert np.allclose(plate + frame, st["fO2"])
    assert np.allclose(plate * 344 + frame * 200, inner * 228 + outer * 328)
    arm = th.mech()["K"] - th.mech()["O2"]
    assert np.allclose(outer * 328 + inner * 228 + st["fN"] * 293
                       + st["fK"] * 208.6 - axial[..., None] * arm, 0)


@pytest.mark.slow
def test_host_sections_and_clearance_of_all_three_link_plies():
    import math

    import numpy as np
    from shapely import LineString

    from spiderpig import fork_onetool as one

    v = one.variant()
    p = {q.key: q.poly for q in v.profiles}
    qty = {q.key: q.qty for q in v.profiles}
    assert qty["rib-band"] == qty["bell-band"] == 2
    assert qty["link"] == 3
    for name in ("rib-band", "bell-band"):
        arm = rotate(p[name], -8, origin=(0, 0))
        for x in np.arange(0, 174.1, 0.5):
            assert arm.intersection(LineString([(x, -100), (x, 100)])).length >= 42
    g = th.mech()
    for x, k in zip(g["X"], g["K"], strict=True):
        angle = math.degrees(math.atan2(*(k - x)[::-1]))
        link = translate(rotate(p["link"], angle, origin=(0, 0)), *x)
        assert link.distance(p["frame-b"]) > 17
        assert link.distance(p["frame-b-dbl"]) > 17
        assert link.distance(p["thrust-mount"]) > 2
    assert np.allclose(g["X"] - g["LIP"], g["K"] - g["O2"])
    force, torque = layout.bridge_load(v, "jam")
    outer = th.to_local(layout.cross_plane("jam")[3], g["tilt"])
    swivel = th.to_local(th.statics("jam")["fN"], g["tilt"]) * (1 - v.share("swivel"))
    assert np.allclose(force + outer + swivel, 0)
    assert np.allclose(torque + th.cross(g["N_loc"], swivel)
                       + th.cross(np.array(layout.PAD_CENTRE), force), 0)
    assert 165000 < np.max(np.abs(torque)) < 175000
    assert min(c.sf for c in layout.host_checks(v, th.checks(v))) >= 1.4
