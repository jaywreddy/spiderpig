"""The merged Fork's geometry: arm A with the council's structural fixes."""
import math

import numpy as np
import pytest
from shapely import Point, Polygon

from spiderpig import fork_merged as m
from spiderpig import fork_onetool as A
from spiderpig import fork_thin as th


@pytest.fixture(scope="module")
def v():
    """The structural variant (this module's edits, the collar's, not the drive's)."""
    return m.variant(drive=False)


@pytest.fixture(scope="module")
def full():
    return m.variant()


def prof(v, key):
    return next(p for p in v.profiles if p.key == key)


def holes_at(poly, xy):
    return [Polygon(r) for r in poly.interiors if Polygon(r).contains(Point(xy))]


@pytest.mark.slow
def test_geometry_passes(v):
    assert m.faults(v) == []
    assert m.unplaced(v) == []
    assert m.fabrication_faults(v) == {}


def test_spans_and_lip_stack():
    for name, (span, gap) in m.spans().items():
        assert span <= m.SPAN_MAX, name
        assert gap <= m.GAP_MAX, name
    lip = m.lip_stack(12.0)
    assert lip["gap"] == pytest.approx(3.0)
    assert lip["stocked"]
    assert lip["gap"] - lip["washer_mm"][1] >= 0.1 - 1e-9
    assert lip["gap"] - lip["washer_mm"][0] <= m.LIP["play_max"] + 1e-9
    assert not m.lip_stack(12.7)["stocked"]          # a thick sheet closes the gap


def test_two_ties_through_tenoned_into_frame_mounts_cap_and_plate(v):
    tie = prof(v, "tie")
    assert tie.qty == 2
    (a0, a1), (b0, b1) = m.TIE["y"]
    assert (b0 + b1) / 2 - (a0 + a1) / 2 >= 160.0
    _, z0, _, z1 = tie.poly.bounds
    assert (z0, z1) == pytest.approx((m.Z["frame"][0], m.Z["shoe"][1]))
    # Shoulders: the body is wider than the tenon beside the mount top and the cap (just
    # clear of the dog-bone reliefs that let each shoulder seat on its face).
    for z in (m.Z["mount"][1] + 6, m.Z["cap"][0] - 6):
        cut = tie.poly.intersection(Polygon([(0, z - .1), (400, z - .1), (400, z + .1),
                                             (0, z + .1)]))
        assert cut.bounds[2] - cut.bounds[0] == pytest.approx(87.0, abs=0.5)
    for z in (m.Z["frame"][0] + 3, m.Z["shoe"][1] - 3):
        cut = tie.poly.intersection(Polygon([(0, z - .1), (400, z - .1), (400, z + .1),
                                             (0, z + .1)]))
        assert cut.bounds[2] - cut.bounds[0] == pytest.approx(48.0, abs=0.5)
    for key in ("frame-b", "thrust-mount", "drive-plate", "shoe"):
        for c in m.tie_centres():
            (h,) = holes_at(prof(v, key).poly, c)
            hx0, hy0, hx1, hy1 = h.bounds
            assert hx1 - hx0 >= 48.0 + m.TIE["fit"] - 1e-6, key
            assert 12.7 < hy1 - hy0 < 16.0, key
    assert all(p.key != "thrust-bridge" for p in v.profiles)


def test_ties_meet_the_checks_contract(v):
    ties = v.dims["checks"]["ties"]
    assert len(ties) == 2
    assert all(t["tenon"]["shoulder"] for t in ties)
    assert all(t["w"] >= 75 for t in ties)


def test_fork_block_tenons_through_both_bell_plates(v):
    plain, tenon = prof(v, "fork-block"), prof(v, "fork-block-tenon")
    assert plain.qty + tenon.qty == 6
    assert tenon.qty == len(m.FORK["tenon_plies"]) == 5
    assert len(m.fork_mortises()) == 2                 # one double and one triple
    z0, _, z1, _ = tenon.poly.bounds
    assert z1 - z0 == pytest.approx(m.Z["outer_bell"][1] - m.Z["bell"][0])
    for member in ("bell", "cheek", "bell_outer"):
        for mort in m.fork_mortises():
            c = mort.centroid
            assert holes_at(v.shapes[member], (c.x, c.y)), member


def test_bands_widened_and_hosts_grown(v):
    assert m.neck_width(m.rib_band()) >= 60.0
    band = m.bell_band()
    k = np.asarray(th.mech()["K_loc"])
    mid = k / 2
    n = np.array([-k[1], k[0]]) / np.linalg.norm(k)
    from shapely import LineString
    width = band.intersection(LineString([mid - 100 * n, mid + 100 * n])).length
    assert width >= 64.0
    assert Polygon(v.shapes["bell"].exterior).contains(Polygon(band.exterior).buffer(-0.5))
    assert Polygon(v.shapes["rib"].exterior).contains(Polygon(m.rib_band().exterior)
                                                      .buffer(-0.5))


def test_post_two_plies_foot_to_lip_bored_at_o2(v):
    dbl = v.ply2["frame"]
    o2 = tuple(th.mech()["O2"])
    assert dbl.bounds[1] <= 14.5
    assert dbl.bounds[3] >= th.LIP_XY[1]
    (h,) = holes_at(dbl, o2)
    assert math.sqrt(4 * h.area / math.pi) == pytest.approx(13.0, abs=0.2)
    for y in np.arange(20.0, 540.0, 10.0):
        assert v.section("frame", v.shapes["frame"], float(y))[1] == pytest.approx(12.0), y


def test_outer_thrust_journal_and_keeper(v):
    g = th.mech()
    a = tuple(g["A"])
    for key in ("thrust-mount", "drive-plate"):
        (h,) = holes_at(prof(v, key).poly, a)
        assert math.sqrt(4 * h.area / math.pi) == pytest.approx(13.0, abs=0.2)
    assert v.dims["checks"]["outer_thrust_seat"] == pytest.approx(24.0)
    st = m.pin_stack("thrust-out")
    assert st["hi"] == pytest.approx(m.Z["shoe"][0])
    assert st["lo"] <= m.Z["cap"][0] - 10.0                  # well into the block
    shoe = next(pc for pc in m.pieces(v) if pc[0] == "shoe")
    mat = shoe[2]
    poly = Polygon(np.asarray(prof(v, "shoe").poly.exterior.coords) @ mat[:2, :2].T
                   + mat[:2, 3])
    assert poly.contains(Point(a).buffer(12.0))


def test_block_plates_take_carriage_bolts(v):
    for kind in A.BLOCKS:
        pockets = v.pockets[f"{kind}-plate"]
        necks = [p for p in pockets if "square neck" in p.label]
        assert len(necks) == 4
        assert all(p.face == "outer" and p.depth == m.NECK["depth"] for p in necks)
        assert all(p.poly.buffer(-m.NECK["flat"] / 2 + 0.01).area > 0 for p in necks)


def test_kinematics_and_sweep_clearances(v):
    assert m.pivot_faults(v) == []
    assert min(m.collisions(v).values()) >= m.MIN_GAP
    cl = m.clearances(v)
    assert cl["bell_and_band_to_mount_column"] >= m.MIN_GAP
    assert cl["handwheel_to_mount_column"] >= m.MIN_GAP
    assert cl["thrust_case_to_ties"] >= m.MIN_GAP
    assert cl["rib_to_plain_tower_gap"] == pytest.approx(7.0)     # plain lip pair: band to ply


def test_tipping_empty_at_50_newtons(v):
    tip = v.dims["tipping"]
    assert min(tip["sf"].values()) >= m.LATERAL_SF
    assert v.dims["checks"]["mass"]["empty_N"] == tip["empty_N"]


def test_scene_places_cover_every_piece(v):
    counts = {}
    for key, *_ in m.pieces(v):
        counts[key] = counts.get(key, 0) + 1
    assert counts == {p.key: p.qty for p in v.profiles}


def test_arm_a_is_untouched_by_the_merge(v):
    a = A.variant()
    keys = {p.key for p in a.profiles}
    assert "thrust-bridge" in keys
    assert "tie" not in keys
    assert A.PINS["thrust-out"][2] == 1.25


def test_each_half_stands_alone_for_setup(v):
    for i in m.STAND["poses"]:
        for half, st in m.stand(v, i).items():
            assert min(st["tip_deg"].values()) >= m.STAND["deg"], (half, i)
    # The drive half's CoG is outboard of A's runner: only the flare holds it up.
    assert m.stand(v, 50)["drive"]["cg"][2] > 230.0
    assert v.shapes["Drive runner"].bounds[3] == pytest.approx(m.FLARE["z"], abs=0.5)


def test_fork_tenon_mortises_clear_the_bell_arm(v):
    band = Polygon(m.bell_band().exterior)
    for mort in m.fork_mortises():
        assert band.intersection(mort).area < 1.0


@pytest.mark.slow
def test_with_the_drive_only_its_own_placements_are_open(full):
    """Everything geometric passes with the drive owner's parts in; what is left is the
    drive pieces it has not yet placed (`v.place`), listed, not hidden."""
    from spiderpig import fork_merged_drive as drive
    open_ = [f for f in m.faults(full) if not f.startswith("unplaced pieces:")]
    assert open_ == []
    assert set(m.unplaced(full)) <= set(drive.ADDED)
    assert min(m.collisions(full).values()) >= m.MIN_GAP


def test_post_inner_ply_bears_at_the_lip_and_clears_o2(v):
    g = th.mech()
    ply = prof(v, "post-inner").poly
    for c, d in ((th.LIP_XY, 19.25), (tuple(g["O2"]), m.O2_CLEAR)):
        (h,) = holes_at(ply, c)
        assert math.sqrt(4 * h.area / math.pi) == pytest.approx(d, abs=0.2)
    assert all(p.key != "lip-ring" for p in v.profiles)
    assert v.dims["checks"]["z"]["frame_o2"] == (182.0, 206.0)


def test_column_bolts_through_frame_mounts_cap_and_plate(v):
    for key in ("frame-b", "thrust-mount", "drive-plate", "shoe"):
        for c in m.COLUMN_BOLTS:
            (h,) = holes_at(prof(v, key).poly, c)
            assert math.sqrt(4 * h.area / math.pi) == pytest.approx(7.0, abs=0.2)
    necks = [p for p in v.pockets["shoe"] if "square neck" in p.label]
    assert len(necks) == len(m.COLUMN_BOLTS)
    shield = prof(v, "shield").poly
    for c in m.COLUMN_BOLTS:                       # carriage heads stay clear of the shield
        assert shield.distance(Point(c)) >= 7.2 + 2.0


def test_inner_swivel_pin_seats_in_the_lower_bell(v):
    (pocket,) = v.pockets["bell"]
    n = th.mech()["N_loc"]
    assert pocket.poly.contains(Point(n))
    assert pocket.depth == A.POCKET
    st = m.pin_stack("swivel-in")
    assert st["lo"] == pytest.approx(m.Z["bell"][1] - A.POCKET)
    assert st["engage"] >= 10.0


def test_outer_swivel_pin_captive_in_the_outer_bell(v):
    n = th.mech()["N_loc"]
    assert not holes_at(v.shapes["bell_outer"], n)
    (pocket,) = v.pockets["bell-outer"]
    assert pocket.poly.contains(Point(n))
    st = m.pin_stack("swivel-out")
    assert st["hi"] == pytest.approx(m.Z["outer_bell"][0] + A.POCKET)
    assert st["lo"] >= m.SCREW + A.NUT["af"] / 2              # ends on the nut flat
    assert st["engage"] >= 15.0


def test_four_stock_dowel_lengths_with_deeper_seats(v):
    assert sorted({spec[2] for spec in m.PINS.values()}) == [1.0, 1.25, 1.5, 3.0]
    st = m.pin_stack("thrust-in")
    assert st["engage"] >= 18.0
    assert st["lo"] == pytest.approx(m.Z["frame"][1] - m.FRAME_POCKET)
    (pocket,) = v.pockets["frame-b"]
    assert pocket.poly.contains(Point(th.mech()["A"]))
    assert v.t - pocket.depth >= th.ROUTER["min_wall"]


def test_plain_lip_is_a_journal_pair(v):
    for key in ("tower-inner", "rib-band-a", "frame-a", "rib-a"):
        p = prof(v, key)
        assert p.qty == 1, key
    tray, post = m.PLAIN_JOURNALS["tray"], m.PLAIN_JOURNALS["post"]
    assert tray[1] - tray[0] == pytest.approx(24.0)
    assert post[1] - post[0] == pytest.approx(24.0)
    assert (tray[0] + tray[1]) / 2 - (post[0] + post[1]) / 2 == pytest.approx(31.0)
    assert v.dims["checks"]["z"]["plain_rib"] == tray


def test_three_frame_tabs_in_three_runner_slots(v):
    frame = prof(v, "frame-b").poly
    runner = v.shapes["Drive runner"]
    bottom = v.shapes["frame"].bounds[1]
    for x0, x1 in m.FRAME_TABS:
        mid = ((x0 + x1) / 2, bottom - 6.0)
        assert frame.contains(Point(mid))                          # the tab
        assert holes_at(runner, ((x0 + x1) / 2, sum(m.Z["frame"]) / 2))   # its slot


def test_mortises_take_the_thickest_sheet():
    """Require clearance on the selected 12 mm material including the triple tenon."""
    for mort, group in zip(m.fork_mortises(), m.tenon_groups(), strict=True):
        r = mort.minimum_rotated_rectangle
        xy = np.asarray(r.exterior.coords)
        sides = sorted(np.hypot(*np.diff(xy[:3], axis=0).T))
        assert sides[0] >= len(group) * 12.0 + 0.3, sides
    assert m.TIE["mortise"] >= 12.7 + 0.3
