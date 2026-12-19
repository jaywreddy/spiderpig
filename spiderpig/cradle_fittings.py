"""Reusable 120 degree V seats for the open-tip plywood studies.

u runs from the lip toward the heel, v up from the centreline, z across
the tray. Both ends locate in a keyed recess and take a flush M6 lock.
The peg moves with the apex so the same wood seats work for all sizes.
The neck setting instead needs a short slot and indexed shim.
"""

from __future__ import annotations

import math
from functools import cache

from spiderpig import cradle_budget as budget
from spiderpig import cradle_budget_clearance as bc
from spiderpig import cradle_forms_drip as drip

SIZES = tuple(b.key for b in bc.BOTTLES)
BOTTLE = {b.key: b for b in bc.BOTTLES}
HALF = 131.0
LINER = 2.0
LIGAMENT = 18.0
HALF_ANGLE = 60.0
BODY_W = 36.0
NECK_U = 52.0
FRONT_U = dict(zip(SIZES, (143, 180, 260, 285, 310), strict=True))
REAR_U = budget.LAYOUT.rear_u
BOLT_D = 6.0
HEEL_T, HEEL_PAD = 18.0, 2.0
HEEL_V = (-58.0, 42.0)
STRAP_W, STRAP_GAP = 25.0, 3.0


def radii(key: str, u0: float, u1: float) -> tuple[float, float]:
    """Envelope over the full contact length, including the traced taper."""
    b = BOTTLE[key]
    us = [u0, u1] + [u for u, _ in b.profile() if u0 < u < u1]
    rs = [b.radius_at(u) for u in us]
    return min(rs), max(rs)


def apex(r: float) -> float:
    return -(r + LINER) / math.sin(math.radians(HALF_ANGLE))


def profile(a: float, rise: float) -> list[tuple[float, float]]:
    """Only translated between settings, never recut."""
    z = rise*math.tan(math.radians(HALF_ANGLE))
    return [(-HALF, a-LIGAMENT), (HALF, a-LIGAMENT), (HALF, a+rise),
            (z, a+rise), (0, a), (-z, a+rise), (-HALF, a+rise)]


@cache
def fittings(style: str, size: str) -> dict:
    if style not in ("neck", "body") or size not in BOTTLE:
        raise ValueError(f"unknown fitting style or size {style}/{size}")
    b = BOTTLE[size]
    front = NECK_U if style == "neck" else FRONT_U[size]
    rear = REAR_U[size]
    offset = (BODY_W + STRAP_W)/2 + STRAP_GAP
    info = {"style": style, "size": size, "front_u": front, "rear_u": rear,
            "heel_u": b.length + HEEL_PAD, "straps": [FRONT_U[size]+offset, rear+offset]}
    for kind, u in (("front", front), ("rear", rear)):
        r0, r1 = radii(size, u-BODY_W/2, u+BODY_W/2)
        v = apex(r1)
        short = kind == "front" and style == "neck"
        info[kind+"_v"] = v
        info[kind+"_peg_v"] = v+(8 if short else 14)
        info[kind+"_profile"] = profile(v, 24 if short else 34)
        info[kind+"_taper"] = r1-r0
    return info


@cache
def clearance(style: str, size: str, *, wide=False) -> dict:
    """Conservative side projections against receiver and funnel envelopes."""
    b = BOTTLE[size]
    f = fittings(style, size)
    moving = {"bottle": bc.pieces(b, budget.LAYOUT)["bottle"],
              "heel": bc._rect(f["heel_u"], f["heel_u"] + HEEL_T, *HEEL_V)}
    for k in ("front", "rear"):
        low = min(y for _, y in f[k+"_profile"])
        high = max(y for _, y in f[k+"_profile"])
        moving[k] = bc._rect(f[k+"_u"]-BODY_W/2, f[k+"_u"]+BODY_W/2, low, high)
    # Keep the 2 mm liner and 3 mm strap envelope outside the glass.
    for i, u in enumerate(f["straps"]):
        a, z = u-STRAP_W/2, u+STRAP_W/2
        r = radii(size, a, z)[1]+3
        moving[f"strap{i+1}"] = bc._rect(a, z, -r, r)
    result = {}
    pivot = budget.LAYOUT.pivot
    cx, lip, inside = drip.WIDE_RIM if wide else drip.NEW_RIM
    for name, diameter, height in (("receiver", 240, lip-75),
                                    ("funnel", 2*inside+6, lip)):
        rec = bc._rect(cx-diameter/2, cx+diameter/2, 18, height)
        gaps = []
        for key, shape in moving.items():
            gap, angle = bc._worst(
                lambda t, p=shape, g=rec: bc.vertical_gap(bc.place(p, t, pivot), g)[0],
                budget.LAYOUT)
            if gap is not None:
                gaps.append((gap, key, angle))
        gap, item, angle = min(gaps)
        result[name] = {"mm": round(gap, 2), "part": item, "tilt": angle}
    return result
