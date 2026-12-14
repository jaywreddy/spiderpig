"""Compare a slow drop and a point jet with the moving centre wood and funnel.

These are sensitivity calculations. Surface wetting, meniscus, exit speed,
splash and how well a removable band strips liquid off a neck need water tests.
"""

from __future__ import annotations

import math

import numpy as np
from shapely import LineString, box, union_all

from spiderpig import cradle_budget_clearance as bc

CENTRE, HEIGHT, CLEAR_RADIUS = -52, 336, 98
BAND = 28   # nominal rear edge of a removable cloth band, measured from the mouth
RIM = (-75, 318, CLEAR_RADIUS)
NEW_RIM = (CENTRE, HEIGHT, CLEAR_RADIUS)
WIDE_RIM = (CENTRE-20, HEIGHT, CLEAR_RADIUS+20)


def trace(tilt, speed, u, radius, height, n=80):
    """Sample a filament falling from the low side of the neck to rim height.

    A positive speed launches along the bottle axis, out through the lip.
    A zero speed simulates a detached drop. Return points in world and tray axes.
    """
    a = math.radians(tilt)
    c, s = math.cos(a), math.sin(a)
    x0, y0 = u*c + radius*s, 550 + u*s - radius*c
    vx, vy = -1000 * speed*c, -1000 * speed*s
    t = np.linspace(0, (vy+math.sqrt(vy**2 + 2*9810*(y0-height)))/9810, n)
    x, y = x0 + vx*t, y0 + vy*t - 4905*t*t
    return np.c_[x, y], np.c_[x*c+(y-550)*s, -x*s+(y-550)*c]


def centre_wood(settings=None):
    """Longitudinal slice at z = 0. Count all the front box walls on old Relay."""
    if settings is None:
        return union_all([box(0, -175, 108, -157), box(0, -76, 108, -58),
                          box(0, -157, 18, -76), box(90, -157, 108, -76),
                          box(42, -58, 60, -30), box(422, -121, 458, -103),
                          box(573, -58, 591, 42)])
    blocks = []
    for name in ("front", "rear"):
        u, v = settings[name + "_u"], settings[name + "_v"]
        half = 18
        bottom = min(y for _, y in settings[name + "_profile"])
        blocks.append(box(u-half, bottom, u+half, v))
    blocks.append(box(settings["heel_u"], -58, settings["heel_u"]+18, 42))
    return union_all(blocks)


def assess(settings=None, bottle=bc.BOTTLES[-1], *, wide=False, wood=None):
    """Screen the same release conditions on both old and new forms.

    The 28 mm band is optional. On old Relay this is also a control for
    what happens if liquid runs along the underside before detaching.
    """
    if wood is None:
        wood = centre_wood(settings)
    x, height, radius = RIM if settings is None else (WIDE_RIM if wide else NEW_RIM)
    tests = []
    cases = [("lip", 0, 0.0, bottle.profile()[0][1]),
             ("runback", BAND, 0.0, bottle.radius_at(BAND) + 2)]
    cases += [("jet", 0, speed, min(12.0, bottle.r_neck-3)) for speed in (0.5, 0.65, 0.7, 0.8)]
    for kind, offset, speed, r in cases:
        values = []
        # A drop can fall at any time on the return. A jet is only postulated
        # near level and into the pour. The two sets have different domains.
        start = -10 if kind == "jet" else -50
        for deg in range(start, 31):
            p, uv = trace(deg, speed, offset, r, height)
            d = float(wood.distance(LineString(uv)))
            land = float(p[-1, 0])
            values.append((d, radius-abs(land-x), land, deg))
        tests.append({"from_deg": start, "release": kind, "speed": speed, "u": offset,
                      "wood_mm": round(min(v[0] for v in values), 2),
                      "wood_hits_deg": [v[3] for v in values if v[0] < 0.001],
                      "rim_margin_mm": round(min(v[1] for v in values), 2),
                      "landing_x_mm": [round(f(v[2] for v in values), 1) for f in (min, max)]})
    return tests
