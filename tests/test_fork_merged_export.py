"""The merged Fork release gate and its purchasing assumptions."""
from decimal import Decimal

import pytest

from spiderpig import fork_merged_export as export
from spiderpig.fork_thin import Check

pytestmark = pytest.mark.construction


def test_gate_rejects_absent_load_cases_and_bad_values(monkeypatch):
    work = Check("tenon", "bearing", "work", 5, 15)
    screen = Check("tenon", "bearing", "screen", 6, 15)
    jam = Check("tenon", "bearing", "jam", 10, 14)
    assert not export.screen([work, screen, jam])
    assert export.screen([work, jam])
    assert export.screen([work, screen])
    assert export.screen([screen, jam])
    for demand in (10.00001, float("nan"), -1):
        bad = Check("pin", "bending", "jam", demand, 14)
        assert export.screen([work, screen, jam, bad])
    monkeypatch.setattr(export, "write", lambda _: {"faults": ["jam failure"]})
    assert export.main([]) != 0
    from types import SimpleNamespace
    holds = export.release_holds([SimpleNamespace(provisional=True)], [])
    assert len(holds) == 1
    monkeypatch.setattr(export, "write", lambda _: {"faults": [], "holds": holds})
    assert export.main([]) != 0


def test_cost_counts_all_packs_and_prices_the_longer_path():
    skus, pieces, total = export.basket(export.DOCS / "hardware.csv")
    assert skus > 0
    assert pieces >= skus
    base = export.prices(30.5, total)
    assert base["scaled_wood_usd"] == [100, 145]
    assert base["scaled_total_usd"][-1] == base["fixed_145_total_usd"]
    assert export.prices(61, total)["scaled_wood_usd"] == [166.67, 241.67]
    ceiling = Decimal(str(base["wood_ceiling_usd"]))
    assert (ceiling + total) * export.TAX <= 300 < (ceiling + total + export.CENT) * export.TAX


def test_closed_ring_slides_over_every_mouth_and_intercepts_every_shoulder():
    from shapely import Polygon

    from spiderpig import fork_merged_collar as collar
    from spiderpig import fork_mounts as mounts

    ring = collar.profile()
    assert not collar.faults(ring)
    stats = collar.settings(ring)
    assert set(stats) == set(mounts.WINE_L)
    for key, row in stats.items():
        assert row["mouth_clearance_mm"] > 4
        assert row["capture_without_pad_mm"] > 5
        assert row["leg_inclination_deg"] < 27
        assert mounts._bottle(key).radius_at(row["ring_end_mm"]) == pytest.approx(
            collar.BORE - collar.PAD)
    assert isinstance(ring, Polygon)
    closed = ring.union(min(map(Polygon, ring.interiors), key=lambda p: p.area))
    assert any("webbing" in e for e in collar.faults(closed))


@pytest.mark.slow
def test_every_mount_and_web_gauge_fits_both_ribs():
    from shapely import box

    from spiderpig import fork_merged as design
    from spiderpig import fork_merged_fit as mount
    from spiderpig import fork_mounts

    v = design.variant()
    fits = mount.fit(v)
    assert set(fits) == set(fork_mounts.WINE_L)
    assert not mount.faults(fits)
    # Close one mortise. A point-only check of its centre would miss a blocked corner.
    rib = next(p for p in v.profiles if p.key == "rib-a")
    u, depth = fits["magnum"]["tenon_centres_uv_mm"][1]
    rib.poly = rib.poly.union(box(u + 4, depth + 5, u + 9, depth + 8))
    assert any("magnum / both_ribs" in s for s in mount.faults(mount.fit(v)))


def test_readback_distinguishes_pocket_floor_from_through_cut(tmp_path):
    from shapely import box

    from spiderpig import cradle_forms, fork_onetool
    from spiderpig import fork_merged_audit as audit

    path = tmp_path / "slot.dxf"
    shape = box(0, 0, 100, 50).difference(box(10, 10, 20, 20))
    slot = box(50, 10, 60, 20)
    pocket = fork_onetool.Pocket(slot, 7, "mating", "test slot")
    fork_onetool.dxf(shape, [pocket], path)
    assert audit.dxf_volume(path) == pytest.approx(4900 * 12 - 100 * 7)
    exact = tmp_path / "quarter_inch.dxf"
    fork_onetool.dxf(shape, [fork_onetool.Pocket(slot, 6.35, "mating", "pin")], exact)
    assert audit.dxf_volume(exact) == pytest.approx(4900 * 12 - 100 * 6.35)
    model = cradle_forms.Model("test", [])
    model.panel("floor", "drive", shape, 0, 5)
    model.panel("top", "drive", shape.difference(slot), 5, 12)
    assert sum(map(audit.mesh_volume, model.parts)) == pytest.approx(audit.dxf_volume(path))


def test_stability_uses_the_actual_contact_polygon_and_excludes_loose_items():
    from shapely import box

    from spiderpig import cradle_forms
    from spiderpig import fork_merged_balance as balance

    model = cradle_forms.Model("test", [])
    model.panel("pad", "drive", box(-100, -100, 100, 100), 0, 12)
    pad = model.parts[0]
    props = balance.properties(dict(pad, kind="wood"))
    assert props is not None
    kg, centre, _ = props
    assert kg == pytest.approx(0.3264)
    steps = [{"name": name} for name in ("step4", "step11", "rest", "pour")]

    def part(group, z, y):
        pose = [0, y, z, 0, 0, 0, 1, 1]
        return {**pad, "kind": "wood", "group": group, "frames": [pose] * len(steps)}

    # The plate is vertical with a 12 mm wide footprint. Two equal masses
    # on the same side of that edge put the centre beyond it.
    scene = {"steps": steps, "parts": [part("plain", -400, 100), part("drive", 400, 100),
                                      part("drive", 440, 300), part("loose", 500, 100)]}
    result = balance.measure(scene)
    assert result["plain"]["stands"]
    assert not result["drive"]["stands"]
    assert result["step11"]["kg"] == pytest.approx(3 * kg)
    assert result["step11"]["cg_xyz_mm"][2] == pytest.approx(440 / 3 + centre[2])
    assert any("drive centre" in e for e in balance.faults(result))
    result["rest"]["sf"].update(plain=1.5, drive=1.5, nearest=1.39)
    assert any("rest empty toward nearest" in e for e in balance.faults(result))


def test_bridge_slide_clearance_is_checked_through_the_full_closing_travel():
    from shapely import box

    from spiderpig import fork_merged as design
    from spiderpig import fork_merged_base as bridge

    v = design.variant(drive=False)
    assert not bridge.faults(v)
    assert min(row.sf for row in bridge.checks(v)) >= 1.4
    part = next(p for p in v.profiles if p.key == "bridge")
    part.poly = part.poly.union(box(bridge.X + 10, bridge.OPEN - 6,
                                    bridge.X + 16, bridge.OPEN + 6))
    assert any("blocks insertion" in e for e in bridge.faults(v))


def test_revision_covers_nested_depths_and_quantity():
    from types import SimpleNamespace

    from shapely import box

    from spiderpig.fork_merged_identity import geometry

    p = SimpleNamespace(key="shoe", qty=1, poly=box(0, 0, 80, 60))
    q = SimpleNamespace(face="outer", depth=3, poly=box(20, 20, 50, 50))
    v = SimpleNamespace(profiles=[p], pockets={"shoe": [q]})
    original = geometry(v)
    q.depth = 6
    recut = geometry(v)
    p.qty = 2
    assert len({original, recut, geometry(v)}) == 3


def test_published_stills_and_offline_viewer_match_the_cut_list():
    import csv

    from spiderpig.fork_merged_identity import plate_errors

    with (export.DOCS / "parts.csv").open() as f:
        tag = next(csv.DictReader(f))["geometry"]
    assert not plate_errors(export.DOCS, tag)
    assert len(plate_errors(export.DOCS, "stale")) == 23
