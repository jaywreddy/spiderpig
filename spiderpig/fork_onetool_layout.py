"""One-tool stock layout and the guard shoe used as the shop's counterhold."""

from __future__ import annotations

import math
from itertools import combinations

from shapely import Point, box
from shapely.affinity import rotate, translate
from shapely.ops import unary_union

from spiderpig import fork_thin as th

PANEL = (1219.2, 609.6)
EDGE, GAP = 15.0, 10.0


def shield():
    """The broad side of the screw gets a partial shield, as on the Ponoko study.

    The shoe doubles as the assembly fixture before gluing. Flats on the open end bear
    on the 7/16 in heads. The other end fits both the pivot heads and drive nuts.
    """
    face = box(-190, 25, 280, 232).buffer(-12).buffer(12)
    shoe = box(-68, -21, 68, 21).buffer(-8).buffer(8)
    af = 19.45
    rv = af / math.sqrt(3)
    reliefs = [Point((rv - 3.1) * math.cos(a), (rv - 3.1) * math.sin(a)).buffer(3.3)
               for a in (math.radians(30 + 60 * k) for k in range(6))]
    big = translate(unary_union([th.hexagon(af), *reliefs]), -48)
    small = th.rrect(64, 0, 36, 11.45, 3.3)
    shoe = th.finish_corners(shoe.difference(big).difference(small))
    return [th.Profile("shield", "Stationary screw shield, outer face", face, 1),
            th.Profile("shoe", "Guard shoe and shop counterhold", shoe, 1)]


def shoe_position(shoe):
    """Stationary outer plate, z = 350–362, shield at z = 362–374 mm."""
    return translate(rotate(shoe, -math.degrees(math.atan(0.5)), origin=(0, 0)), 140, 171)


def margins(polys):
    """Minimum stock margin and pairwise gap in mm. Include all cut contours."""
    sheet = box(0, 0, *PANEL)
    if not all(sheet.covers(p) for p in polys):
        raise ValueError("Outside stock")
    edge = min(sheet.boundary.distance(p) for p in polys)
    gap = min(a.distance(b) for a, b in combinations(polys, 2))
    if edge < EDGE or gap < GAP:
        raise ValueError(f"Layout needs {EDGE} mm trim and {GAP} mm gap, got {edge} and {gap}")
    return edge, gap


def panels(v):
    """Place the complete list by rigid quarter turns. Long parts follow the grain."""
    from collections import Counter

    parts = {p.key: th.rot_min(p.poly) for p in v.profiles}
    if Counter(key for panel in PLAN for key, *_ in panel) != {p.key: p.qty for p in v.profiles}:
        raise ValueError("Layout and cutting list differ")
    result = []
    for panel in PLAN:
        placed = []
        for key, deg, x, y in panel:
            poly = rotate(parts[key], deg, origin=(0, 0))
            w, h = th.bbox_wh(poly)
            if h >= 3 * w:
                raise ValueError(f"Grain across {key}")
            placed.append(translate(poly, x - poly.bounds[0], y - poly.bounds[1]))
        margins(placed)
        result.append(placed)
    return result


def previews(v, folder):
    """Reference diagrams. Individual DXFs carry the depth instructions."""
    w, h = PANEL
    ids = {p.key: i for i, p in enumerate(v.profiles, 1)}
    stats = []
    for i, pieces in enumerate(panels(v), 1):
        edge, gap = margins(pieces)
        stats.append({"count": len(pieces), "margin_mm": round(edge, 2), "gap_mm": round(gap, 2)})
        svg = [
            '<svg xmlns="http://www.w3.org/2000/svg" viewBox="-12 -66 1244 688" '
            'width="1244" height="688" font-family="sans-serif">',
            '<rect x="-12" y="-66" width="1244" height="688" fill="#fffcf6"/>',
            f'<text x="0" y="-39" font-size="23" fill="#283c42">Fork / One tool · Panel {i}'
            f' of 2 · {len(pieces)} parts · 48 × 24 in birch</text>',
            f'<text x="0" y="-12" font-size="16" fill="#54676a">Grain →   ·   '
            f'{edge:.1f} mm trim   ·   {gap:.1f} mm minimum gap   ·   '
            'Numbers follow parts.csv. Through cuts shown. See part DXFs for pockets.</text>',
            f'<rect width="{w}" height="{h}" fill="#f3eee3" stroke="#758a8b"/>',
            f'<rect x="{EDGE}" y="{EDGE}" width="{w - 2 * EDGE}" height="{h - 2 * EDGE}" '
            'fill="none" stroke="#829492" stroke-dasharray="6 6"/>',
        ]
        for (key, *_), poly in zip(PLAN[i - 1], pieces, strict=True):
            for k, ring in enumerate([poly.exterior, *poly.interiors]):
                fill, stroke = (("#f3eee3", "#217480") if k else ("#e3bd8c", "#965137"))
                d = "M" + " ".join(f"{x:.2f},{h - y:.2f}" for x, y in ring.coords) + "Z"
                svg.append(f'<path d="{d}" fill="{fill}" stroke="{stroke}"/>')
            c = poly.buffer(-7).representative_point()
            svg.append(f'<text x="{c.x:.1f}" y="{h - c.y + 5:.1f}" text-anchor="middle" '
                       f'font-size="14" fill="#362e23">{ids[key]:02}</text>')
        svg.append("</svg>")
        (folder / f"panel_24x48_{i}.svg").write_text("\n".join(svg))
    return stats


# (part key, turn in degrees from the DXF, lower left in mm), by panel.
PLAN = ()

def pin_checks():
    """Grade 8 pins in the stock 13 mm bores, proof 120 ksi (827 MPa).

    Use a 12.3 mm smooth body, accept by gauge only. On the long journals
    assume the ends share the bending moment (fixed at the two bearing centres).
    O2 instead has both fixed supports. Its peak is at one of the two bell
    centres. These are strength screens, not a model of ply edge compliance.
    """
    import numpy as np

    area = math.pi * 12.3**2 / 4
    modulus = math.pi * 12.3**3 / 32
    out = []
    for case in th.F_CASE:
        st = th.statics(case)
        for name, force, arm in [
            ("Driven lip", "lip_drive", (224 - 137) / 2),
            ("Plain lip", "lip_idle", (180 - 137) / 2),
            ("X", "fX", (177.2 - 137) / 2),
            ("K", "fK", (240 - 177.2) / 2),
            ("O2", "fO2", max((344 - 293) * 28, (293 - 212) * 16) / (344 - 212)),
        ]:
            peak = float(np.linalg.norm(st[force], axis=-1).max())
            bend = peak * arm / modulus
            shear = 4 * peak / (3 * area)
            out.append(th.Check(name + " pin", "combined bending and shear (MPa)", case,
                                math.sqrt(bend**2 + 3 * shear**2), 827.0))
    return out


def index_holes(v):
    """Use the same wing nut for transport, bridges and collar.

    Reduce the two 8.2 mm park/level holes on each post and the matching single hole
    on each rib. Leave the doubler's 16 mm clearances alone. Pins only park an empty rib.
    """
    from shapely import Polygon

    def narrow(poly):
        holes = []
        for ring in poly.interiors:
            hole = Polygon(ring)
            if abs(hole.area - math.pi * 4.1**2) < 0.5:
                ring = hole.centroid.buffer(3.4).exterior
            holes.append(ring)
        return th.f.orient_polygons(Polygon(poly.exterior, holes))

    for part in v.profiles:
        if part.key in ("rib-a", "rib-b", "frame-a", "frame-b"):
            part.poly = narrow(part.poly)
    for name in ("tower", "frame", "rib"):
        v.shapes[name] = narrow(v.shapes[name])


def wheel(v):
    """Give the stock spinner its face hole. A solid wheel still needs a positive hold."""
    disk = next(p for p in v.profiles if p.key == "wheel-large")
    disk.poly = th.f.orient_polygons(disk.poly.difference(Point(34, 0).buffer(3.4)))
    disk.part = "92 mm handwheel with spinner clearance"


def wheel_check():
    """Two N m at the handwheel, tangential at the spinner pin, using the shortest web."""
    force = 2000 / 34
    return th.Check("Handwheel", "spinner shear-out at 2 N m (MPa)", "jam",
                    force / (2 * 12 * (46 - 34 - 3.4)), th.ALLOW["jam"]["shear"])
