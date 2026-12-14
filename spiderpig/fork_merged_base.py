"""Side-entry base bridges. Both copies slide in the same direction under captive nuts."""

from __future__ import annotations

import math

from shapely import LineString, Point, Polygon, box
from shapely.affinity import translate

from spiderpig import fork_thin as thin

# Bridge sketch is at the rear landing station, +x facing the slot openings.
X = 440.0
FRONT = -72.0
OPEN = -140.0
CLOSED = -130.0
DRIVE = 151.0
START = 55.0
GAUGE = 3.175
SLOT_R = 4.0
WASHER_R = 12.7


def shape(blank):
    """Round the drive-side bend around the foot of the post, then open two channels.

    The plain half closes by 10 mm after the bridges go in. Its L slot captures
    the bolt at the final position. The other side slides straight on.
    """
    blank = translate(Polygon(blank.exterior), xoff=-X)
    elbow = Polygon([(-32, 90), (-62, 161), (-62, 213), (-22, 269),
                     (18, 242), (18, 101)])
    clearance = Polygon([(32, 160), (-13, 178), (-13, 212), (42, 240),
                         (90, 240), (90, 160)])
    bent = blank.union(elbow).difference(clearance)
    # The 8 mm rolling radius leaves ample tool clearance on the inside bend.
    bent = bent.buffer(8).buffer(-8).buffer(-6).buffer(6)
    slots = ([(START, OPEN), (0, OPEN), (0, CLOSED)],
             [(START, DRIVE), (0, DRIVE)])
    for path in slots:
        bent = bent.difference(LineString(path).buffer(SLOT_R))
    return thin.f.orient_polygons(translate(bent, xoff=X))


def apply(v):
    part = next(p for p in v.profiles if p.key == "bridge")
    part.poly = shape(part.poly)
    part.part = "Base bridge, side-entry slots and drive post relief"


def profile(v):
    return next(p.poly for p in v.profiles if p.key == "bridge")


def checks(v):
    poly = profile(v)
    out = []
    for side, z in (("plain", CLOSED), ("drive", DRIVE)):
        area = poly.intersection(Point(X, z).buffer(WASHER_R)).area
        out.append(thin.Check("Base bridge", f"{side} washer, net face below wing nut", "work",
                              400 / max(1e-6, area), 5))
        levels = (z, OPEN) if side == "plain" else (z,)
        net = min(poly.intersection(LineString([(X - 100, a), (X, a)])).length for a in levels)
        for case, allow in thin.ALLOW.items():
            moment = thin.LATERAL * thin.LIP_XY[1] / 4
            out.append(thin.Check("Base bridge", f"{side} root bending beside open channel",
                                  case, moment * 6 / (max(net, 1e-6) * v.t**2), allow["bend"]))
    width = poly.intersection(LineString([(X - 100, 0), (X + 100, 0)])).length
    out.append(thin.Check("Base bridge", "80 N receiver between runner screws", "work",
                          80 * (DRIVE - CLOSED) / 4 * 6 / (width * v.t**2),
                          thin.ALLOW["work"]["bend"]))
    return out


def faults(v):
    """Sweep the bolt shanks, post feet and runners through setup and closing."""
    from spiderpig import fork_merged as design

    poly = profile(v)
    errors = []
    for z in (OPEN, DRIVE):
        path = [(X + START, z), (X, z)]
        if z == OPEN:
            path.append((X, CLOSED))
        if poly.intersects(LineString(path).buffer(GAUGE)):
            errors.append(f"Bridge slot at z {z:g} blocks insertion or closing")
    # Every post layer, clipped at bridge height, must clear along the insertion slide.
    sketches = {p.key: p.poly for p in v.profiles}
    for name, _, m, lo, hi, axis, _ in design.pieces(v):
        if axis != "z" or not name.startswith(("frame-", "post-inner", "tower-inner")):
            continue
        slab = sketches[name].intersection(box(-500, 12.01, 500, 23.99))
        if slab.is_empty:
            continue
        assert math.isclose(m[0, 0], 1)
        x0, _, x1, _ = slab.bounds
        front = translate(poly, xoff=FRONT - X)
        swept = box(x0, lo - (10 if lo < 0 else 0), x1 + START, hi)
        if min(front.distance(swept), poly.distance(swept)) < 2:
            errors.append(f"Bridge cannot slide past {name}")
    feet = design.scene_places(v)["bridge-foot"]
    for _, _, _, _, _, pose in feet:
        pad = translate(sketches["bridge-foot"], xoff=pose[0, 3], yoff=pose[2, 3])
        for key in ("runner-a", "runner-b"):
            rail = sketches[key]
            dz = -10 if key == "runner-a" else 0
            if pad.distance(rail.union(translate(rail, yoff=dz)).convex_hull) < 2:
                errors.append(f"Bridge foot overlaps {key} during closing")
    return errors
