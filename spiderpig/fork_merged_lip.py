"""The drive-post insert. Stock 6061-T6 tube AS75-22-88, used as a fixed sleeve.

The post remains three full plies. The sleeve's two ends sit just inside the
faces, so the shims and lock still bear against wood. Select matched sheet,
bolt and insert. Neither interference nor adhesive contributes to resistance.
"""

from shapely import Point, Polygon

from spiderpig import fork_thin as th

ITEM = "1/2 ID x 3/4 OD x 1-3/8 in 6061 sleeve"
ID, OD, LENGTH = 12.93, 19.05, 34.925
TOL = 0.125  # catalogue tolerance on OD and length
BORE = 19.25
PARTS = ("frame-b", "frame-b-dbl", "post-inner")


def bore(poly):
    centre = Point(th.LIP_XY)
    holes = [r for r in poly.interiors if not Polygon(r).contains(centre)]
    if len(holes) != len(poly.interiors) - 1:
        raise ValueError("Missing or ambiguous driven lip bore")
    return Polygon(poly.exterior, holes).difference(centre.buffer(BORE / 2, quad_segs=48))


def apply(v):
    v.shapes["frame"] = bore(v.shapes["frame"])
    v.ply2["frame"] = bore(v.ply2["frame"])
    for p in v.profiles:
        if p.key in PARTS:
            p.poly = bore(p.poly)
    if "checks" in v.dims:
        v.dims["checks"]["lip_sleeve"] = {"od": OD - TOL, "width": LENGTH - TOL}


def faults(v):
    errors = []
    for key in PARTS:
        poly = next((p.poly for p in v.profiles if p.key == key), None)
        if poly is None or abs(Point(th.LIP_XY).distance(poly) - BORE / 2) > 0.02:
            errors.append(f"{key} requires a {BORE} mm through bore for the drive lip insert")
    if 3 * v.t < LENGTH + TOL:
        errors.append("Drive lip insert protrudes past the bearing faces")
    return errors
