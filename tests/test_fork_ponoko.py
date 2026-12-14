"""The Ponoko build of Fork Travel: piece count, every part within the bed, jam SF >= 1.4."""
import pytest

from spiderpig import fork_ponoko as fp

pytestmark = pytest.mark.construction


def test_pieces_and_bed():
    ps = fp.parts()
    assert sum(p.qty for p in ps) == 61
    assert len(ps) == 33
    assert {p.sheet for p in ps} == {"birch32", "birch62", "acrylic3"}
    assert all(fp.fits(p.poly) for p in ps), [p.key for p in ps if not fp.fits(p.poly)]
    assert all(p.poly.is_valid and p.poly.geom_type == "Polygon" for p in ps)


def test_jam_safety_factor():
    sf = fp.min_sf(fp.checks(), "jam")
    assert min(sf.values()) >= 1.4, sorted((round(x, 2), k) for k, x in sf.items())[:3]


def test_law_matches_live_lines():
    # bed-06: 6.2 mm, 778.0 x 390.9 mm, 8.05 m of cut, live $93.59 alone
    assert abs(fp.line_price("birch62", 778.0, 390.9, 8050.0) - 93.59) < 0.2
