"""Lower-pivot joint coupons for design review. Independent of production fabrication.

Local X is the post axis. The sheet's outer face is X=0, the link side X=15.
The post ends at a cut plane beyond the joint. Threads are major-diameter
envelopes, the spring stack depicts occupied space only. Dimensions in mm.
"""

from __future__ import annotations

import argparse
import json
import math
from itertools import combinations
from pathlib import Path

from build123d import Axis, Color, Compound, Face, Pos, Rot, Shape, Solid, Wire, export_step

KINDS = ("dry", "bedded", "cone")
COLORS = {
    "clear": "#95cfe5", "metal": "#a8b6c4", "socket": "#dc9c42",
    "liner": "#10877b", "dark": "#415871", "bed": "#d95739", "post": "#657e98",
    "arm": "#bf6039", "wood": "#d3aa76", "bearing": "#5d9981",
}
PartList = list[tuple[str, str, Solid]]


def _solid(value: object) -> Solid:
    """Each coupon component must be a single solid after each CAD operation."""
    if isinstance(value, Solid):
        return value
    if isinstance(value, Shape):
        bodies = value.solids()
        if len(bodies) == 1:
            return bodies[0]
    raise ValueError("CAD operation did not produce one solid")


def turned(profile: list[tuple[float, float]]) -> Solid:
    """Revolve the ordered (axial position, radius) section about the post axis."""
    loop = Wire.make_polygon([(x, r, 0) for x, r in profile], close=True)
    return Solid.revolve(Face(loop), 360, Axis.X)


def ring(start: float, end: float, outer: float, inner: float) -> Solid:
    return turned([(start, inner), (end, inner), (end, outer), (start, outer)])


def _blend(part: Solid, x: float, radius: float, fillet: float) -> Solid:
    edges = [edge for edge in part.edges() if
             abs(edge.bounding_box().min.X - x) < 1e-4 and
             abs(edge.bounding_box().max.X - x) < 1e-4 and
             abs(edge.bounding_box().max.Y - radius) < 1e-4]
    if len(edges) != 1:
        raise ValueError("Expected one circular shoulder")
    return part.fillet(fillet, edges)


def coupon(kind: str, *, paired: bool = False, far: bool = False) -> PartList:
    """One end of the lower post. Component order follows the exploded view."""
    if kind not in KINDS:
        raise ValueError(f"Unknown joint {kind!r}")
    tapered = kind == "cone"
    radius = 34. if far else 25.
    boss = 10. if far else 8.
    hole = 8.02 if kind == "dry" else boss + 1
    parts: PartList = []

    # The initial socket comparisons use a 30 mm screw. The paired revision
    # reserves 3 mm more spring space and uses a 35 mm screw with 11 mm engagement.
    shift = 3. if paired else 0.
    reach = 21.5 if paired else 19.5
    screw = turned([(-13.8-shift, 0), (reach, 0), (reach, 2.7), (reach-.3, 3),
                    (-10.5-shift, 3), (-10.5-shift, 5.25), (-11.4-shift, 5.25),
                    (-12.6-shift, 4.7), (-13.8-shift, 3.4)])
    keyway = Wire.make_polygon([(-14-shift, 4/math.sqrt(3)*math.cos(j*math.pi/3),
                                4/math.sqrt(3)*math.sin(j*math.pi/3)) for j in range(6)])
    screw = _solid(screw - Solid.extrude(Face(keyway), (2.4, 0, 0)))
    parts.append(("M6 screw envelope", "dark", screw))
    parts.append(("Disc spring envelope", "metal", ring(-10.5-shift, -8, 8, 3.25)))
    parts.append(("Recessed reaction disc", "metal", turned([
        (-12.5, 9.25), (-8, 9.25), (-8, 3.3), (-3, 3.3), (-3, radius-.5),
        (-3.5, radius), (-12, radius), (-12.5, radius-.5)])))
    parts.append(("Outer pressure pad", "liner", ring(-3, 0, radius, hole+.25)))
    sheet = _solid(Pos(0, -35, -37) * Solid.make_box(15, 70, 74))
    sheet = sheet.fillet(8, sheet.edges().filter_by(Axis.X))
    sheet = sheet.chamfer(0.55, None, sheet.edges().filter_by(Axis.X, reverse=True))
    through = turned([(-1, 0), (16, 0), (16, hole), (-1, hole)])
    parts.append(("Cast acrylic coupon", "clear", _solid(sheet - through)))
    if kind != "dry":
        parts.append(("Cast bedding annulus", "bed", ring(0.5, 15, hole, boss)))
    relief = boss + (1.5 if paired else .25)
    parts.append(("Inner pressure pad", "liner", ring(15, 18, radius, relief)))

    # The nose of the socket stops 0.5 mm shy of the outer sheet face.
    # In the dry and bedded versions the bottom of the socket takes the draw load.
    outer = [(0.5, 3.3), (0.5, boss), (18, boss), (18, radius-.5), (18.5, radius),
             (27, radius), (27.5, radius-.5)]
    axle = [(10.5, 3), (22.5, 3), (22.5, 0), (54, 0), (54, 6.35)]
    if tapered:
        # All conical contact lies inside the thick flange. Relieve both ends
        # of the seat so the draw screw seats the cone before the tip bottoms.
        slope = math.tan(math.radians(30))
        x0 = 22.5
        x1 = x0 + 1.35 / slope
        outer.extend([(27.5, 6.45), (x1, 6.45), (x1, 6.35), (x0, 5),
                      (x0, 5.1), (10, 5.1), (10, 3.3)])
        axle.extend([(x1, 6.35), (x0, 5), (10.5, 5)])
    else:
        outer.extend([(27.5, 6.36), (10.5, 6.36), (10.5, 3.3)])
        axle.append((10.5, 6.35))
    socket = turned(outer)
    if paired:
        socket = _blend(socket, 18, boss, 1.25)
    parts.append(("Flanged locating socket", "socket", socket))
    parts.append(("Post stub", "post", turned(axle)))
    return parts


def paired_pivot(*, bushed: bool = False) -> PartList:
    """Both O2 seats. One turned post has a flange and pilot on the inner end.

    X increases from the bottle bay toward the outer plate. The spacer rings leave
    0.30 mm total axial play at a surrogate for the original 4.75 mm moving eye.
    The gap is 71.45 between PMMA faces. Removing the outer plate frees the eye.
    """
    parts = coupon("bedded", paired=True)[:-2]
    end = 15 + 71.45 + 15
    shaft = turned([
        (.5, 3.3), (.5, 8), (18, 8), (18, 24.5), (18.5, 25), (27, 25),
        (27.5, 24.5), (27.5, 6.35), (end-10.5, 6.35),
        (end-10.5, 3), (end-27, 3), (end-27, 0),
        (27, 0), (27, 3), (10.5, 3), (10.5, 3.3)])
    shaft = _blend(_blend(shaft, 27.5, 6.35, 1.25), 18, 8, 1.25)
    parts.append(("Integral flanged journal", "socket", shaft))
    stop = 31.825 if bushed else 33.825
    parts.append(("Short ring", "post", turned([
        (27.5, 7.8), (29, 6.525), (stop, 6.525), (stop, 9.5), (27.5, 9.5)])))
    if bushed:
        # The flange rotates with the arm. Model the installed ID and bonded
        # outer boundary as a nominal line fit. Retention still needs a test.
        parts.append(("Flanged moving bearing", "bearing", turned([
            (31.975, 6.38), (31.975, 10), (33.975, 10), (33.975, 8),
            (38.725, 8), (38.725, 6.38)])))
    eye = ring(33.975, 38.725, 17, 8 if bushed else 6.525)
    tab = Pos(33.975, -12, 9) * Solid.make_box(4.75, 24, 47)
    parts.append(("Moving eye envelope", "arm", _solid(eye + tab)))
    parts.append(("Long ring", "post", ring(38.875, end-27.5, 9.5, 6.525)))
    flip = Pos(end, 0, 0) * Rot(0, 180, 0)
    parts.extend(("Far " + name, mat, _solid(flip * item))
                 for name, mat, item in reversed(coupon("bedded", paired=True, far=True)[:-1]))
    return parts


def foot_coupon() -> PartList:
    """Local X along the rail, Y through the panel, Z up. The board top is zero.

    Two keys at the front share the along-rail reaction. The back pair has clearance.
    The small end fasteners are represented by smooth shank and head envelopes.
    """
    def plate(width, depth, height, z, y=0., r=0.) -> Solid:
        block = _solid(Pos(-width/2, y-depth/2, z) * Solid.make_box(width, depth, height))
        return block.fillet(r, block.edges().filter_by(Axis.Z)) if r else block

    def upright(x, y, z0, z1, r) -> Solid:
        return _solid(Pos(x, y, z0) * Solid.make_cylinder(r, z1-z0))

    def cross(x, y0, y1, r) -> Solid:
        return _solid(Pos(x, y0, 30.5) * Rot(-90, 0, 0) * Solid.make_cylinder(r, y1-y0))

    base = plate(120, 84, 6, -15, r=3)
    board = plate(150, 106, 9, -9, r=4)
    web = plate(114, 15, 60, .5)
    web = web.fillet(6, web.edges().filter_by(Axis.Y))
    inserts: PartList = []
    shoes: PartList = []
    for x in (-30, 30):
        web = _solid(web - cross(x, -8, 8, 6.37))
        sleeve = _solid(cross(x, -12.05, 12.05, 6.35) - cross(x, -13, 13, 3.3))
        inserts.append((f"Seat sleeve {x}", "socket", sleeve))
        bolt = _solid(cross(x, -17.7, 17.7, 3) + cross(x, -21.2, -17.7, 5.25))
        bolt = _solid(bolt + cross(x, 17.7, 21.2, 5.25))
        inserts.append((f"Cross bolt envelope {x}", "dark", bolt))
    for side in (-1, 1):
        cheek = plate(120, 10, 52, 0, side*12.5)
        cheek = cheek.fillet(5, cheek.edges().filter_by(Axis.Y).sort_by(Axis.Z)[-2:])
        flange = plate(120, 18, 8, 0, side*26.5)
        top = plate(120, 18, 3, 8, side*26.5)
        for x in (-30, 30):
            cheek = _solid(cheek - cross(x, -18, 18, 7.1))
            a, b = sorted([side*7.5, side*12.3])
            disc = _solid(cross(x, a, b, 18) - cross(x, a-.1, b+.1, 6.36))
            # Boss carries screw preload to the metal disc past the printed cheek.
            start, stop = sorted([side*12.3, side*17.7])
            boss = _solid(cross(x, start, stop, 7) - cross(x, start-1, stop+1, 3.3))
            disc = _solid(disc + boss)
            cheek = _solid(cheek - cross(x, a, b, 18))
            inserts.append((f"Cheek disc {side} {x}", "metal", disc))
        for x in (-52, 52):
            y = side*26.5
            base = _solid(base - upright(x, y, -16, -8, 3.2))
            board = _solid(board - upright(x, y, -10, 1, 6.02 if x < 0 else 4))
            countersink = Pos(x, y, -15) * Solid.make_cone(6.2, 3.2, 3)
            base = _solid(base - countersink)
            if x < 0:
                base = _solid(base - upright(x, y, -11, -8, 6.01))
                cut = upright(x, y, -1, 9, 6.025)
                if side > 0:
                    for offset in (.5, -.5):
                        cut = _solid(cut + upright(x, y+offset, -1, 9, 6.025))
                    cut = _solid(cut + Pos(x-6.025, y-.5, -1) * Solid.make_box(12.05, 1, 10))
                flange = _solid(flange - cut)
                key = _solid(upright(x, y, -11, 7.5, 6) - upright(x, y, -12, 8, 3.3))
                inserts.append((f"Shear key {side}", "socket", key))
            else:
                flange = _solid(flange - upright(x, y, -1, 9, 4))
            top = _solid(top - upright(x, y, 7, 12, 4))
            head = Pos(x, y, -15) * Solid.make_cone(6, 3, 3)
            stud = _solid(upright(x, y, -12, 19, 3) + head)
            inserts.append((f"Base stud envelope {x} {side}", "dark", stud))
            knob = _solid(upright(x, y, 11, 19, 8) - upright(x, y, 10, 20, 3))
            inserts.append((f"Retainer envelope {x} {side}", "post", knob))
        shoes.append((f"Printed cheek {side}", "liner", _solid(cheek + flange)))
        shoes.append((f"Top load bar {side}", "metal", top))
    return [("Backing plate", "metal", base), ("Board sample", "wood", board),
            ("Rail sample", "clear", web), *shoes, *inserts]


def inspect_parts(parts: PartList) -> dict:
    """Check the nominal solids only. Contact faces can coincide."""
    rows = []
    for name, material, shape in parts:
        if not shape.is_valid or len(shape.solids()) != 1 or shape.volume <= 0:
            raise ValueError(f"Invalid solid for {name}")
        rows.append({"part": name, "material": material, "volume_mm3": round(shape.volume, 4)})
    for (a, _, s), (b, _, t) in combinations(parts, 2):
        a_box, b_box = s.bounding_box(), t.bounding_box()
        if any(min(u, v) <= max(w, x) + 1.e-7 for u, v, w, x in
               zip(a_box.max, b_box.max, a_box.min, b_box.min, strict=True)):
            continue
        common = s & t
        if common and sum(c.volume for c in common.solids()) > 1.e-5:
            raise ValueError(f"Overlap of {a} with {b}")
    return {"solids": rows, "pairs_checked": len(parts)*(len(parts)-1)//2}


def assembly(parts: PartList, name: str, spread: float = 0.) -> Compound:
    """Opening the stack is for inspection only. A cured socket stays with its panel."""
    solids = []
    for i, (label, material, shape) in enumerate(parts):
        part = Pos((i-4)*spread, 0, 0) * shape
        part.color = Color(COLORS[material])
        part.label = label
        solids.append(part)
    return Compound(label=name, children=solids)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("build/acrylic/mounts/cad"))
    folder = parser.parse_args().out
    folder.mkdir(exist_ok=True, parents=True)
    report = {}
    for kind in (*KINDS, "paired", "bushed", "foot"):
        if kind == "foot":
            parts = foot_coupon()
        elif kind in ("paired", "bushed"):
            parts = paired_pivot(bushed=kind == "bushed")
        else:
            parts = coupon(kind)
        report[kind] = inspect_parts(parts)
        for title, spread in ((kind, 0.), (kind + "_exploded", 24.)):
            if kind == "foot" and spread:
                continue
            if not export_step(assembly(parts, title, spread), folder / (title + ".step")):
                raise RuntimeError(f"STEP export failed for {title}")
        print(kind, "nominal coupon solid pairs checked", report[kind]["pairs_checked"])
    (folder / "geometry.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
