"""One-tool stock layout and the guard shoe used as the shop's counterhold."""

from __future__ import annotations

import math
from itertools import combinations

from shapely import Point, Polygon, box
from shapely.affinity import rotate, translate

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
    big = th.rrect(-60, 0, 45, 19.45, 3.3)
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


# (part key, turn in degrees from rot_min, lower left in mm), by panel.
PLAN = (
    (
        ("runner-b", 0, 16.0, 16.0),
        ("runner-a", 0, 16.0, 186.0),
        ("shield", 0, 16.0, 328.0),
        ("frame-a", 0, 498.0, 328.0),
        ("drive-plate", 0, 708.0, 290.0),
        ("bridge", 90, 494.0, 526.0),
        ("bridge", 90, 730.0, 148.0),
        ("link", 0, 736.0, 16.0),
        ("saddle-rear-b", 0, 830.0, 520.0),
        ("saddle-rear-a", 0, 876.0, 224.0),
        ("saddle-neck", 0, 768.0, 84.0),
        ("shoe", 0, 16.0, 548.0),
        ("bell-outer", 90, 1094.0, 300.0),
        ("cheek", 270, 1062.0, 88.0),
        ("thrust-plate", 90, 736.0, 224.0),
        ("thrust-plate", 90, 1116.0, 16.0),
        ("journal", 0, 1134.0, 540.0),
        ("journal", 0, 1144.0, 118.0),
    ),
    (
        ("rib-b", 0, 16.0, 16.0),
        ("rib-a", 180, 16.0, 150.0),
        ("frame-b", 90, 500.0, 234.0),
        ("frame-b-dbl", 90, 16.0, 366.0),
        ("receiver-pad", 0, 604.0, 346.0),
        ("frame-a-dbl", 270, 122.0, 472.0),
        ("bell", 180, 596.0, 16.0),
        ("heel-rest", 180, 828.0, 100.0),
        ("thrust-mount", 0, 16.0, 248.0),
        ("thrust-mount", 90, 420.0, 486.0),
        ("thrust-mount", 180, 820.0, 362.0),
        ("thrust-mount", 0, 908.0, 374.0),
        ("wheel-large", 0, 16.0, 488.0),
        ("thrust-bridge", 0, 118.0, 302.0),
        ("wheel-small", 0, 810.0, 502.0),
        ("fork-block", 0, 842.0, 16.0),
        ("fork-block", 0, 918.0, 16.0),
        ("swivel-plate", 0, 220.0, 310.0),
        ("swivel-plate", 90, 546.0, 514.0),
        ("lip-ring", 0, 994.0, 16.0),
        ("lip-ring", 0, 1078.0, 16.0),
        ("lip-ring", 0, 1090.0, 300.0),
        ("lip-ring", 0, 1090.0, 384.0),
        ("lip-ring", 0, 1094.0, 468.0),
        ("journal", 0, 304.0, 310.0),
        ("journal", 0, 368.0, 306.0),
        ("journal", 0, 432.0, 294.0),
        ("journal", 0, 662.0, 164.0),
        ("journal", 0, 1094.0, 204.0),
        ("journal", 0, 1112.0, 98.0),
    ),
)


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
            ("Driven lip", "lip_drive", 51 / 2),
            ("Plain lip", "lip_idle", (180 - 137) / 2),
            ("X", "fX", 40.2 / 2),
            ("K", "fK", 38.8 / 2),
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


# A continuous pad carries the transverse share of N. Its broad axis is
# perpendicular to O2–N, across the force, and the long edges run along z.
PAD_ANGLE = math.degrees(math.atan2(25, 159))
PAD_CENTRE = (14.0, -88.0)
PAD_W = 72.0


def pad(poly):
    return translate(rotate(poly, PAD_ANGLE, origin=(0, 0)), *PAD_CENTRE)


def joints(v):
    """Replace the fork tie and extend each bearing into the unused axial gap."""
    profiles = {p.key: p for p in v.profiles}
    for key, member in [("bell", "bell"), ("bell-outer", "bell_outer"), ("cheek", "cheek")]:
        part = profiles[key]
        poly = part.poly
        if key != "bell":
            land = pad(box(-PAD_W / 2 - 2, -14, PAD_W / 2 + 2, 14).buffer(2))
            poly = poly.union(land)
        part.poly = v.shapes[member] = th.finish_corners(poly)
        part.part = {"bell": "Lower bell", "bell-outer": "Outer bell, fork bridge land",
                     "cheek": "Inner cheek, fork bridge land"}[key]
    v.profiles.append(th.Profile("fork-block", "Bonded fork bridge, two plies",
                                 box(0, 0, 64, PAD_W), 2))
    # Keep the rings within the original lobes. Both indexing holes pass through
    # all five lip rings, and only the selected one continues through the rib.
    boss = Point(0, 0).buffer(25.8).difference(Point(0, 0).buffer(6.5))
    assert isinstance(boss, Polygon)
    v.profiles.append(th.Profile("journal", "X and K pin bearing rings", boss, 8))
    lip = Point(0, 0).buffer(36).difference(Point(0, 0).buffer(6.5))
    for angle in (0, -50):
        lip = lip.difference(rotate(Point(0, -27).buffer(3.4), angle, origin=(0, 0)))
    assert isinstance(lip, Polygon)
    v.profiles.append(th.Profile("lip-ring", "Driven lip rings, level and park bores", lip, 5))
    dbl = profiles["frame-b-dbl"]
    x, y = th.mech()["O2"]
    slot = th.f.capsule((x, y), (x - 150, y), 14.0)
    dbl.poly = v.ply2["frame"] = th.finish_corners(dbl.poly.difference(slot))


def bearing_checks(v):
    """Include direct bearing plus end moment on the same loaded edge.

    The two bonded journal lands at each pivot have equal thickness. Assume equal
    rotational restraint. Each sees half the offset couple. O2 is double supported.
    """
    import numpy as np

    out = []
    for case in th.F_CASE:
        st = th.statics(case)
        for name, force, offset, width in [
            ("Driven lip", "lip_drive", 51, 48), ("Plain lip", "lip_idle", 43, 12),
            ("X", "fX", 40.2, 36), ("K", "fK", 38.8, 36),
        ]:
            peak = float(np.linalg.norm(st[force], axis=-1).max())
            stress = peak / (12.3 * width) * (1 + 3 * offset / width)
            out.append(th.Check(name + " journal", "edge bearing with eccentric couple (MPa)",
                                case, stress, th.ALLOW[case]["bear"]))
            if width == 12:
                continue
            # Integrate the linear journal pressure from the free edge to each
            # glue line. Take the larger stress sense. Use an inscribed circle
            # for the bond, discount the two lip bores at the outside radius.
            r = 35.9 if width == 48 else 25.7
            holes = 2 * math.pi * 3.4**2 if width == 48 else 0.0
            area = math.pi * (r**2 - 6.5**2) - holes
            # Bound the centroid shift and apply the parallel axis theorem.
            shift = holes * r / area
            inertia = math.pi / 4 * (r**4 - 6.5**4) - holes * r**2 - area * shift**2
            slope = 6 * peak * offset / width**3
            edge = peak / width + slope * width / 2
            bonds = np.arange(12, width, 12)
            moments = edge * bonds**2 / 2 - slope * bonds**3 / 6
            forces = edge * bonds - slope * bonds**2 / 2
            out.append(th.Check(name + " journal", "bond normal stress (MPa)", case,
                                float(max(moments)) * (r + shift) / inertia, 5.0))
            out.append(th.Check(name + " journal", "bond shear (MPa)", case,
                                1.5 * float(max(forces)) / area, th.ALLOW[case]["shear"]))
        g = th.mech()
        force = th.to_local(st["fN"], g["tilt"])
        u = th.unit(g["N_loc"])
        load = float(np.max(np.abs(force @ np.array([-u[1], u[0]])))) * (1 - v.share("swivel"))
        # The pad is closer to O2 than N. Its shear must balance the outer
        # plate's entire transverse moment about O2.
        load *= np.linalg.norm(g["N_loc"]) / np.dot(u, PAD_CENTRE)
        moment = load * 32
        out.append(th.Check("Fork bridge", "normal stress on end bonds (MPa)", case,
                            moment * 6 / (24 * PAD_W**2), 5))
        out.append(th.Check("Fork bridge", "rectangular shear (MPa)", case,
                            1.5 * load / (24 * PAD_W), th.ALLOW[case]["shear"]))
    return out
