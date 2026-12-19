"""Fit the five bottle settings to the routed tray, including both faces of each lock."""

from __future__ import annotations

import math

from shapely import Point, box
from shapely.affinity import rotate, translate

from spiderpig import fork_mounts as mounts
from spiderpig import fork_onetool as base
from spiderpig import fork_thin as thin


def fit(v) -> dict[str, dict]:
    """Minimum signed gaps at LEVEL, with the actual 1 inch web and thumb screw.

    The tray stations belong to the tenon ply. At other settings each seat
    translates relative to its cutting datum, the 6 L Champagne setting.
    The rigid seat does not change shape. No strap friction is credited here.
    """
    parts = {p.key: p.poly for p in v.profiles}
    stations = thin.lean_stations()
    angle = mounts._phi()[0]
    r = mounts.ANCHOR_RADIUS
    x, y = r * math.cos(math.radians(angle)), r * math.sin(math.radians(angle))
    # A flat 1-inch strap with a 2 mm gauge for the straight webbing.
    # Buckles and end hooks stay outside the slot.
    web = box(-1, -12.7, 1, 12.7)
    web_gap = min(parts["heel-rest"].distance(
        translate(rotate(web, sign * angle), sign * x, y)) for sign in (-1, 1))
    washer = base.SEAT_SCREW["washer_od"] / 2
    positions = zip(*stations, strict=True)
    result = {}
    for key, seats in zip(mounts.WINE_L, positions, strict=True):
        mortise, access, screws = [], [], []
        for name, bank, (u, depth) in zip(
            ("saddle-neck", "saddle-rear-a", "heel-rest"), stations, seats, strict=True
        ):
            h = v.dims["tenon_h"] / 2
            if name == "saddle-rear-a":
                h = v.dims.get("rear_tab", h*2) / 2
            tab = box(u - v.t / 2, depth - h, u + v.t / 2, depth + h)
            mortise.extend(parts[side].distance(tab) for side in ("rib-a", "rib-b"))
            # Against the entry side of the ribs check not just the screw
            # shank but the whole fender washer, held normal to the post.
            access.extend(parts[face].distance(Point(u, 550 + depth)) - washer
                          for face in ("frame-a", "frame-a-dbl", "frame-b", "frame-b-dbl"))
            access.append(parts["rib-band"].distance(Point(u, depth)) - washer)
            local = bank[-1][1]
            for sign in (-1, 1):
                tip = sign * (143 - base.SEAT_SCREW["length"])
                shank = box(tip, local - 3.175, sign * 143, local + 3.175)
                nut = translate(box(-3.215, -5.565, 3.215, 5.565), sign * 106.5, local)
                screws.extend(parts[name].distance(gauge) for gauge in (shank, nut))
        result[key] = {
            "tenon_centres_uv_mm": seats,
            "neck_lift_from_lowest_mm": seats[0][1] - stations[0][-1][1],
            "min_clearance_mm": {
                "both_ribs": min(mortise), "washer_insertion": min(access),
                "screw_and_nut": min(screws), "heel_webbing": web_gap,
            },
        }
    return result


def faults(report: dict) -> list[str]:
    return [f"{key} / {feature} / insufficient clearance ({gap:.3f} mm)"
            for key, entry in report.items()
            for feature, gap in entry["min_clearance_mm"].items() if not gap > 0]
