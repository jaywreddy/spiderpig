"""A removable, closed shoulder stop cut from the same 12 mm sheet as the seats.

Slip the lined opening over the mouth before loading the bottle. Both webbing
tails return to the heel. The hard opening is smaller than the smallest body
even if the lining comes out. The contact stress on real glass is unqualified.
"""

from __future__ import annotations

import math
from functools import cache
from itertools import pairwise
from typing import cast

from scipy.optimize import brentq
from shapely import LineString, Point, Polygon, box
from shapely.affinity import rotate, translate

from spiderpig import fork_mounts as mounts
from spiderpig import fork_thin as thin

BORE = 33.2
PAD = 3.2
RADIUS = 51.0
THICK = 12.0
WIDTH = 25.4
SLOT = 8.0


@cache
def end(key: str) -> float:
    """Aft contact station of the lined bore on the bottle's rising shoulder, mm."""
    b = mounts._bottle(key)
    return cast(float, brentq(lambda u: b.radius_at(u) - (BORE - PAD), 64, b.shoulder))


def profile():
    """Sketch in z,v. Webbing slots follow the same meridians as the heel slots."""
    shape = Point(0, 0).buffer(42, quad_segs=40)
    cut = Point(0, 0).buffer(BORE, quad_segs=64)
    for sign in (-1, 1):
        angle = sign * mounts._phi()[0]
        slot = LineString([(sign * RADIUS, -11), (sign * RADIUS, 11)]).buffer(SLOT / 2)
        slot = rotate(slot, angle, origin=(0, 0))
        shape = shape.union(slot.buffer(7.5))
        cut = cut.union(slot)
    return thin.f.orient_polygons(shape.convex_hull.difference(cut))


def _location(v):
    station = end("methuselah")
    return [("x", station - THICK, station, "tray", "loose", None)]


def apply(v):
    ring = profile()
    assert isinstance(ring, Polygon)
    v.profiles.append(thin.Profile("collar", "Lined shoulder ring, two bridle slots",
                                   ring, 1))
    v.place["collar"] = _location


@cache
def leg(key):
    """Largest tangent angle along the taut bridle, including the heel end."""
    path, _ = mounts._leg_path(key, {"ub": end(key), "outer": RADIUS})
    slope = max(abs((r1 - r0) / (u1 - u0)) for (u0, r0), (u1, r1) in pairwise(path))
    return path, math.atan(slope)


def settings(poly):
    """Fit and positive capture without friction, from the five measured profiles."""
    gaps = {}
    for key in mounts.WINE_L:
        b = mounts._bottle(key)
        aft = end(key)
        inner_r = BORE - PAD
        u0 = aft - THICK
        nose = max(r for u, r in b.profile() if u <= u0)
        radial = max(nose, b.radius_at(u0))
        wood = box(u0, poly.bounds[1], aft, poly.bounds[3])
        funnel = mounts.sweep_gaps(key, {"ring": list(wood.exterior.coords)})
        path, incline = leg(key)
        f = mounts.cf.fittings("neck", key)
        phi = math.radians(mounts._phi()[0])
        over = min(mounts._interp(path, u) * math.sin(phi) for u in f["straps"])
        # Do not assign the hard ring a safety factor for contact with glass.
        gaps[key] = {"ring_end_mm": aft, "mouth_clearance_mm": inner_r - radial,
                     "capture_without_pad_mm": max(r for _, r in b.profile()) - BORE,
                     "neck_blade_gap_mm": u0 - 64,
                     "strap_tail_clearance_mm": over - WIDTH / 2 * math.cos(phi) - mounts.TAIL_TOP,
                     "heel_clearance_mm": path[-1][1] - b.radius_at(b.length)
                     - WIDTH / 2 * math.sin(phi),
                     "leg_inclination_deg": math.degrees(incline),
                     "funnel_clearance_mm": funnel["restraint_funnel"]["mm"]}
    return gaps


def checks(v):
    """Either web leg can take the handling target. Include the high one-leg load.

    Use the weakest straight ligament at a lug and two load paths around the
    annulus. Ignore any help from glass friction. A glass contact test and a
    wet hook retention test are separate release conditions.
    """
    poly = next(p.poly for p in v.profiles if p.key == "collar")
    holes = sorted([Polygon(r) for r in poly.interiors], key=lambda h: h.area)
    lug = min(h.distance(poly.exterior) for h in holes[:2])
    rim = holes[-1].distance(poly.exterior)
    load = max(mounts.loads(k)["forward_max_n"] / math.cos(leg(k)[1])
               for k in mounts.WINE_L) * mounts.HANDLING
    results = []
    for case, allow in thin.ALLOW.items():
        results.extend([
            thin.Check("Shoulder ring", "slot edge shear-out, one leg", case,
                       load / (2 * lug * v.t), allow["shear"]),
            thin.Check("Shoulder ring", "webbing bearing, one leg", case,
                       load / (v.t * WIDTH), allow["bear"]),
            thin.Check("Shoulder ring", "lug root bending, two rim ligaments", case,
                       load * (RADIUS - BORE) * 3 / (rim * v.t**2), allow["bend"]),
        ])
    return results


def faults(poly):
    web = box(-1, -WIDTH / 2, 1, WIDTH / 2)
    errors = []
    for sign in (-1, 1):
        gauge = rotate(translate(web, sign * RADIUS, 0), sign * mounts._phi()[0],
                       origin=(0, 0))
        if not poly.disjoint(gauge):
            errors.append("Shoulder ring blocks a 25.4 mm webbing tail")
    for key, stats in settings(poly).items():
        for label, value in stats.items():
            if label.endswith("_mm") and value is not None and not value > 0:
                errors.append(f"{key} / shoulder ring / {label} {value:g}")
    return errors
