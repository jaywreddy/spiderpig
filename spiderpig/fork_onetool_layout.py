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
    face = box(-128, 76, 250, 220).buffer(-12).buffer(12)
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
        ("frame-b", 90, 16.15, 16.15),
        ("runner-a", 0, 16.15, 386.15),
        ("shield", 0, 16.15, 148.15),
        ("frame-a", 180, 606.15, 76.15),
        ("frame-b-dbl", 90, 436.15, 482.15),
        ("bell", 180, 606.15, 208.15),
        ("heel-rest", 180, 840.15, 302.15),
        ("drive-plate", 0, 16.15, 504.15),
        ("bridge", 90, 16.15, 304.15),
        ("receiver-pad", 0, 1024.15, 414.15),
        ("bell-band", 0, 852.15, 234.15),
        ("saddle-neck", 180, 644.15, 16.15),
        ("wheel-small", 0, 406.15, 150.15),
        ("thrust-mount", 180, 1114.15, 268.15),
        ("swivel-plate", 0, 352.15, 304.15),
        ("shoe", 0, 834.15, 428.15),
        ("lip-ring", 0, 692.15, 410.15),
        ("thrust-plate", 0, 366.15, 504.15),
        ("thrust-plate", 90, 934.15, 16.15),
    ),
    (
        ("rib-b", 0, 16.15, 16.15),
        ("runner-b", 0, 16.15, 176.15),
        ("rib-a", 0, 16.15, 298.15),
        ("frame-a-dbl", 270, 16.15, 456.15),
        ("bridge", 90, 314.15, 458.15),
        ("saddle-rear-b", 0, 626.15, 16.15),
        ("link", 0, 596.15, 298.15),
        ("link", 0, 606.15, 532.15),
        ("saddle-rear-a", 0, 650.15, 448.15),
        ("link", 0, 662.15, 364.15),
        ("rib-band", 180, 664.15, 92.15),
        ("rib-band", 0, 692.15, 174.15),
        ("bell-outer", 90, 930.15, 62.15),
        ("bell-band", 0, 314.15, 534.15),
        ("wheel-large", 0, 940.15, 436.15),
        ("cheek", 90, 1008.15, 192.15),
        ("thrust-mount", 180, 1000.15, 38.15),
        ("thrust-mount", 180, 1020.15, 340.15),
        ("thrust-mount", 270, 1008.15, 504.15),
        ("fork-block", 0, 1092.15, 138.15),
        ("thrust-mount", 180, 1096.15, 222.15),
        ("thrust-bridge", 90, 1100.15, 16.15),
        ("swivel-plate", 90, 1118.15, 360.15),
        ("fork-block", 0, 1134.15, 444.15),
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
            ("Driven lip", "lip_drive", 39 / 2),
            ("Plain lip", "lip_idle", (180 - 137) / 2),
            ("X", "fX", 40.2 / 2),
            ("K", "fK", 38.8 / 2),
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


def bands():
    """Continuous 36 mm load paths from X to the lip and K to O2.

    The rib band stays above the highest neck screw and over the key mortise.
    Its lowest boundary at x = 58 mm is y = 7 mm.
    """
    k = th.mech()["K_loc"]
    mid = Polygon([(0, 36), (50, 59), (170, 54), (170, -5),
                   (80, 7), (42, 7), (22, -23)])
    arm = th.f.join(Point(0, 0).buffer(36), mid, Point(k).buffer(30), fillet=10)
    arm = th.f.holes(arm, (0, 0), k)
    for angle in (0, -50):
        arm = arm.difference(rotate(Point(0, -27).buffer(3.4), angle, origin=(0, 0)))
    crank = th.f.holes(th.f.capsule((0, 0), k, 28), k, (0, 0))
    return th.finish_corners(arm), th.finish_corners(crank)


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
    rib, bell = bands()
    v.profiles.extend([th.Profile("rib-band", "Driven lip to X", rib, 2),
                       th.Profile("bell-band", "O2 to K, inside lower bell", bell, 2)])
    lip = Point(0, 0).buffer(36).difference(Point(0, 0).buffer(6.5))
    for angle in (0, -50):
        lip = lip.difference(rotate(Point(0, -27).buffer(3.4), angle, origin=(0, 0)))
    assert isinstance(lip, Polygon)
    v.profiles.append(th.Profile("lip-ring", "Drive post lip ring, level and park bores", lip, 1))
    dbl = profiles["frame-b-dbl"]
    x, y = th.mech()["O2"]
    # The doubler is now inboard. Close its old U slot and leave just
    # the washer relief, so both webs return side thrust to the post.
    edge, _ = th.LEAN_DIMS["doubler_x"]["frame"]
    patch = Polygon(profiles["frame-b"].poly.exterior).intersection(
        box(edge, y - 18, x + 18, y + 18))
    hole = Point(x, y).buffer(15)
    dbl.poly = v.ply2["frame"] = th.finish_corners(dbl.poly.union(patch).difference(hole))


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
            ("Driven lip", "lip_drive", 39, 36), ("Plain lip", "lip_idle", 43, 12),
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
            r = 35.9 if name == "Driven lip" else 27.9
            holes = 2 * math.pi * 3.4**2 if name == "Driven lip" else 0.0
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


def cross_plane(case):
    """Resolve the offset link into pin shear, end couples and axial force.

    The three bonded 36 mm bearings are centred on z 149, 189.2 and 228.
    With equal end restraint the line of action crosses each pair halfway.
    Its change in z over the link length requires an axial washer reaction.
    Resolve the whole bell at the two O2 bores and again at the ground supports.
    """
    import numpy as np

    g, st = th.mech(), th.statics(case)
    x, k = (149 + 189.2) / 2, (189.2 + 228) / 2
    axial = -st["Q"] * (k - x) / np.linalg.norm(g["X"][0] - g["K"][0])
    arm = g["K"] - g["O2"]
    crank = st["fK"] * (k - 228) - arm * axial[..., None]
    rib = st["fX"] * (x - 149) + arm * axial[..., None]
    outer = -(crank + st["fN"] * (293 - 228)) / (328 - 228)
    inner = st["fO2"] - outer
    plate = (inner * (228 - 200) + outer * (328 - 200)) / (344 - 200)
    return axial, crank, rib, outer, inner, plate, st["fO2"] - plate


def host_checks(v):
    """Nominal strip checks between the eyes, separate from local bore and bond checks."""
    import numpy as np

    g = th.mech()
    out = []
    u = th.unit(g["K_loc"])
    normal = np.array([-u[1], u[0]])
    t = 36.0
    for case in th.F_CASE:
        st = th.statics(case)
        axial, crank, rib, outer, inner, plate, frame = cross_plane(case)
        side = th._peak(np.abs(axial))
        q = th._peak(np.abs(st["Q"]))

        def add(part, what, stress, limit, case=case):
            out.append(th.Check(part, what, case, float(stress), float(limit)))

        def peak(force):
            return float(np.linalg.norm(force, axis=-1).max())

        def check_arm(name, moment, width, case=case, axial=axial, st=st):
            # The moment vector above is rotated 90 degrees from the physical couple.
            # Axis component gives weak-axis bending, normal component gives twist.
            m = th.to_local(moment, g["tilt"])
            # Rectangular torsion modulus, coefficient rounded down from 0.208
            # for a square. Use the same strip for the axial washer reaction.
            shear = np.abs(m @ normal) / (0.20 * width * t**2)
            add(name, "twist plus pin thrust shear (MPa)",
                np.max(shear + 1.5 * np.abs(axial) / (width * t)), th.ALLOW[case]["shear"])
            bend = np.abs(m @ u) * 6 / (width * t**2)
            add(name, "out-of-plane bending plus direct load (MPa)",
                np.max(bend + np.abs(st["Q"]) / (width * t)), th.ALLOW[case]["bend"])

        # 56 wide less the 13 bore at K. The O-X band clears the neck mortise.
        check_arm("K arm", crank, 42)
        check_arm("X arm", rib, 42)
        width = min(v.xk[0], 2 * v.xk[1] - 13)
        length = float(np.linalg.norm(g["K"][0] - g["X"][0]))
        euler = math.pi**2 * th.E * width * t**3 / (12 * length**2)
        maximum = q * max(169.1 - 149, 228 - 208.6)
        add("X-K link", "eccentric compression including Euler magnification (MPa)",
            q / (width * t) + maximum * 6 / (width * t**2) / (1 - q / euler),
            th.ALLOW[case]["bend"])
        area = math.pi * ((1.055 * 25.4)**2 - (0.546 * 25.4)**2) / 4
        add("X-K link", "axial load on washer (MPa)", side / area, 5)
        # The drive upright returns the side force from O2 to the lip.
        upright = v.shapes["frame"]
        worst = 0.0
        for y in np.arange(g["O2"][1], th.LIP_XY[1], 0.5):
            inertia, c = v.section("frame", upright, y)
            worst = max(worst, side * (th.LIP_XY[1] - y) * c / inertia)
        add("Drive frame", "side thrust bending over the 307 mm post (MPa)",
            worst, th.ALLOW[case]["bend"])
        for name, force, w in [("Lower bell", inner, 36), ("Outer bell plate", outer, 12),
                               ("Drive frame", frame, 12), ("Drive plate", plate, 12)]:
            add(name, "O2 bore with cross-plane reactions (MPa)", peak(force) / (12.3 * w),
                th.ALLOW[case]["bear"])
        shear = max(peak(frame), peak(plate), peak(frame - inner))
        bend = max(peak(frame) * 28, peak(plate) * 16)
        add("O2 pin", "bending and shear from both bell reactions (MPa)",
            math.hypot(bend * 32 / (math.pi * 12.3**3),
                       math.sqrt(3) * 16 * shear / (3 * math.pi * 12.3**2)), 827)
        # Also check both components transmitted by the full-depth fork pad.
        bridge = th.to_local(outer + st["fN"] * (1 - v.share("swivel")), g["tilt"])
        stress = 6 * 32 * (np.abs(bridge @ u) / (PAD_W * 24**2)
                           + np.abs(bridge @ normal) / (24 * PAD_W**2))
        add("Fork bridge", "biaxial end bond stress (MPa)", np.max(stress), 5)
    return out
