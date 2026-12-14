"""Fork One tool: routed drive blocks, captive pins, seats, base and the plain tower."""
from __future__ import annotations

import pytest
from ezdxf.filemanagement import readfile
from shapely import Point

from spiderpig import fork_onetool as ot
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction
# Building the list takes ~6 s: the tests on it are slow; the block and pin ones quick.
slow = pytest.mark.slow


@pytest.fixture(scope="module")
def v() -> ot.OnetoolVariant:
    return ot.variant()


@slow
def test_list(v: ot.OnetoolVariant):
    """Named T12L for fork_thin's lean paths; every profile unique; the pockets sit on
    profiles that exist; T12L itself is untouched."""
    assert v.name == "T12L"
    assert v.arm == "onetool"
    assert isinstance(v, th.Variant)
    keys = [p.key for p in v.profiles]
    assert len(set(keys)) == len(keys)
    assert set(v.pockets) <= set(keys)
    qty = {p.key: p.qty for p in v.profiles}
    assert qty["swivel-plate"] == qty["thrust-plate"] == 2
    assert qty["thrust-mount"] == 5                  # four mounts and the cap
    assert {"shield", "shoe", "rib-a", "rib-b", "frame-a", "frame-b",
            "wheel-large"} <= set(keys)
    assert (sum(p.qty for p in v.profiles), len(v.profiles)) == (47, 31)
    t12l = th.variant("T12L")
    assert (sum(p.qty for p in t12l.profiles), len(t12l.profiles)) == (35, 30)


@slow
def test_fabrication_rules(v: ot.OnetoolVariant):
    """Router rules on every through cut, pocket rules (5 mm floors, 6.5 mm widths, the
    bit's corners, 5 mm walls) on every pocket."""
    assert ot.fabrication_faults(v) == {}
    for p in ot.block_plate("swivel")[1] + ot.block_plate("thrust")[1]:
        assert p.depth == ot.POCKET
        assert 12.0 - p.depth >= 5.0


def test_blocks_mirror_identical():
    """Each pair is one profile turned over end for end: symmetric in s."""
    from shapely.affinity import scale
    for kind in ot.BLOCKS:
        poly, pockets = ot.block_plate(kind)
        assert scale(poly, -1, 1, origin=(0, 0)).symmetric_difference(poly).area < 1.0
        for p in pockets:
            flip = scale(p.poly, -1, 1, origin=(0, 0))
            assert flip.symmetric_difference(p.poly).area < 1.0


def test_pins_fit():
    """Stock 1, 1.25 and 2.5 in pins, captive between a stop on the lever side and a wall or the
    nut, about 1 mm end play, at least 10 mm in the block, clear of the rod."""
    for name in ot.PINS:
        fit = ot.pin_fit(name)
        assert fit["length_mm"] in (25.4, 31.75, 63.5)
        assert fit["wall_ok"], (name, fit)
        assert 0.45 <= fit["end_play_mm"] <= 1.2, (name, fit)
        assert fit["engage_block_mm"] >= 10.0, (name, fit)
        assert fit["engage_lever_mm"] >= ot.POCKET, (name, fit)
        st = ot.pin_stack(name)
        block, side, *_ = ot.PINS[name]
        edge = ot.SCREW + ot.BLOCKS[block]["z"][0 if side == "in" else 1]
        assert (st["lo"] < edge < st["hi"]), name          # crosses the gap into the block
        assert st["stop"] > ot.CHANNEL["rod"] / 2 + 1.0    # never on the turning rod
    # The swivel's outer pin stops on the nut's flat, inside the window.
    out = ot.pin_stack("swivel-out")
    assert ot.NUT["af"] / 2 < out["lo"] - ot.SCREW < ot.WINDOW[1] / 2 + 1.2


@slow
def test_jam_and_screens(v: ot.OnetoolVariant):
    """Every part at or above 1.4 at the jam; the turned plates are why: across the screw
    (T12L's stacking) the pins would press a ply face at SF about 1."""
    sf = ot.min_sf(v, "jam")
    assert min(sf.values()) >= 1.4, min(sf.items(), key=lambda kv: kv[1])
    assert min(ot.min_sf(v, "work").values()) >= 1.4
    for part in ("Swivel nut", "Thrust case", "Trunnion pins", "Seat tenon", "Runner",
                 "Outer bell plate", "Thrust mount", "Thrust cap", "Thrust bridge",
                 "Fork bridge", "K journal", "X journal", "Plain lip journal",
                 "Driven lip journal"):
        assert part in sf
    assert min(ot.face_stack_sf().values()) < 1.4
    names = [c.check for c in ot.checks(v)]
    assert not [n for n in names if "16 mm engagement" in n or "U-slotted" in n]
    assert sum(abs(x) for x in ot.shares().values()) >= 2.0     # each side's worse share


@slow
def test_seats_and_base(v: ot.OnetoolVariant):
    """The square nut can't pull through the 7 mm slot; the bolt heads sit in their
    pockets under the runners; the tower window passes a seat screw's washer."""
    nv, nz = ot.DIMS["nut"]
    assert ot.DIMS["slot"] + 2 * 2.0 <= 11.13 < nv
    assert nz > 6.43
    assert ot.DIMS["nut_z"] + nz == pytest.approx(th.LEAN_DIMS["nut_z"]
                                                  + th.LEAN_DIMS["nut"][1])
    for key in ("runner-a", "runner-b"):
        (a, b) = v.pockets[key]
        assert a.face == b.face == "underside"
        assert a.depth < 12.0 - 5.0
    from shapely import box
    from shapely.affinity import rotate, translate

    for p in v.profiles:
        if p.key not in ("runner-a", "runner-b"):
            continue
        for q in v.pockets[p.key]:
            x, z = q.poly.centroid.coords[0]
            assert q.poly.covers(Point(x, z).buffer(1.008 * 25.4 / 2))
            assert q.depth > 0.098 * 25.4
            large = 0.280 * 25.4 / 2
            small = 0.245 * 25.4 / 2
            assert p.poly.disjoint(translate(box(-large, -large, large, large), x, z))
            turned = rotate(box(-small, -small, small, small), 45)
            assert p.poly.intersects(translate(turned, x, z))
    c = ot.clearances(v)
    assert c["seat_washer_in_tower_window"] > 0
    assert c["rib_to_plain_tower_gap"] == pytest.approx(31.0)
    tower = next(p.poly for p in v.profiles if p.key == "frame-a")
    assert not any(tower.contains(Point(p)) for p in ot.screw_points(v))


@slow
def test_clearances(v: ot.OnetoolVariant):
    c = ot.clearances(v)
    assert min(c.values()) > 0, c
    for k in ("swivel_to_fork_bridge", "screw_and_stops_to_fork_bridge",
              "thrust_case_and_collars_to_thrust_bridge",
              "bell_to_thrust_mount", "hub_wheel_to_thrust_mount"):
        assert c[k] >= 3.0, (k, c[k])


@slow
def test_write(v: ot.OnetoolVariant, tmp_path):
    """DXFs keep through cuts on CUT and each pocket on its own labelled layer."""
    rows = ot.write(v, tmp_path)
    assert len(rows) == len(v.profiles)
    layers = {e.dxf.layer for e in readfile(tmp_path / "swivel-plate.dxf")
              .modelspace()}
    assert layers == {"CUT", "POCKET_7_0MM_MATING"}
    runner = {e.dxf.layer for e in readfile(tmp_path / "runner-a.dxf").modelspace()}
    assert "POCKET_3_0MM_UNDERSIDE" in runner
    assert (tmp_path / "parts.csv").exists()
    assert (tmp_path / "checks.json").exists()


@slow
def test_all_six_slots_pass_the_whole_screw_and_square_nut(v: ot.OnetoolVariant):
    """Use a square-ended screw, without counting any washer or chamfer as clearance."""
    from shapely import box
    from shapely.affinity import translate

    parts = {p.key: p.poly for p in v.profiles}
    for key, group in zip(("saddle-neck", "saddle-rear-a", "heel-rest"),
                          th.lean_stations(), strict=True):
        y = group[-1][1]
        for sign in (-1, 1):
            nut = translate(box(-6.43 / 2, -11.13 / 2, 6.43 / 2, 11.13 / 2), sign * 106.5, y)
            end = sign * (143 - ot.SEAT_SCREW["length"])
            x0, x1 = sorted((end, 143 * sign))
            screw = box(x0, y - 3.175, x1, y + 3.175)
            assert parts[key].disjoint(nut)
            assert parts[key].disjoint(screw)
