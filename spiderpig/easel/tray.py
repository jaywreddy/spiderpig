"""Ribs, bottle seats and lift-out boards. u runs from the lip toward the heel."""

from __future__ import annotations

import itertools
import math
from functools import lru_cache
from typing import Any

from shapely import LineString, Polygon, box, unary_union
from shapely.geometry.base import BaseGeometry

from .drive import KT
from .frames import BOTTLES, T, Z, big, cap, disc, fillet, holes, round_, slab, square
from .stand import PAN

# glued on the V's flanks and the heel board
CORK = 2.0
# neck radius where it lies in the neck V
NECK_R = {"standard": 15.1, "magnum": 15.5, "jeroboam": 19.0, "imperial": 23.3, "methuselah": 24.0}
# neck V: its point, its flanks' slope
NECK_APEX, NECK_F = -28.7, math.radians(24.9)
# the bottle's axis runs at this v: 0 for the biggest neck, 10 low for the smallest
AXIS = {k: NECK_APEX + (r + CORK) / math.cos(NECK_F) for k, r in NECK_R.items()}
# fixed V 120 deg, lift-out V 140 deg
SIX = ("imperial", "methuselah")
F6 = math.radians(30)
FL = math.radians(20)
RV_U = {
    "standard": 194.0,
    "magnum": 262.0,
    "jeroboam": 432.0,
    "imperial": 400.0,
    "methuselah": 400.0,
}
APEX = {
    k: AXIS["methuselah" if k in SIX else k]
    - (BOTTLES["methuselah" if k in SIX else k].r + CORK) / math.cos(F6 if k in SIX else FL)
    for k in BOTTLES
}
# the imperial lies this much lower in the shared V
SINK = (BOTTLES["methuselah"].r - BOTTLES["imperial"].r) / math.cos(F6)
# the lift-out V's point stands this far over the foot of its ears
EAR = 7.0
# bottle strap slots in both ribs; the front one shows through the side plate at rest
STRAP = [(158, -50.5, 185, -45.5), (440, -86, 467, -81)]
# the notched inner ply starts here
RIB_IN0 = 150.0


@lru_cache(None)
def rib_poly(drill: bool = True) -> BaseGeometry:
    low = [
        ((0, 0), 17),
        ((62, -33), 16),
        ((205, -53.5), 22.5),
        ((300, -77.5), 23.5),
        ((420, -83), 18),
        ((590, -86), 13),
    ]
    g = unary_union(
        [cap(a, ra, b, rb) for (a, ra), (b, rb) in itertools.pairwise(low)]
        + [cap(KT, 15, (284, -80), 16), cap(KT, 14, (392, -82), 13), disc(KT, 16)]
    )
    # tabs: 6 L V, neck V
    g = fillet(g, 9).difference(
        unary_union([box(396.8, -89, 403.2, -71), box(57.8, -39, 64.2, -27)])
    )
    return (
        holes(g, [((0, 0), 12.9), (KT, 9.6)]).difference(unary_union([box(*q) for q in STRAP]))
        if drill
        else g
    )


def rib_top(u: float) -> float:
    return LineString([(u, -200), (u, 90)]).intersection(rib_poly(False)).bounds[3]


def heel_u(k: str) -> float:
    return BOTTLES[k].length + 3


# heel board's seat, and its bottom and top from it
HEEL_SEAT = {k: min(rib_top(heel_u(k) - 1), rib_top(heel_u(k) + 3.1)) - 8 for k in BOTTLES}
HB = (-22, 54)


def notches() -> BaseGeometry:
    return unary_union(
        [box(RV_U[k] - 3.2, APEX[k] - EAR, RV_U[k] + 3.2, 60) for k in BOTTLES if k not in SIX]
        + [box(heel_u(k) - 0.1, HEEL_SEAT[k], heel_u(k) + 6.4, 60) for k in BOTTLES]
    )


@lru_cache(None)
def rib_inner(drill: bool = True) -> BaseGeometry:
    g = big(rib_poly(drill).intersection(box(RIB_IN0, -200, 700, 90)).difference(notches()))
    return g.difference(square(KT, 9.7)) if drill else g


def mir(h: Any) -> BaseGeometry:
    return Polygon(h + [(-x, y) for x, y in h[::-1]])


# inside of the ribs, tab end
_nz = (-8 - NECK_APEX) / math.tan(NECK_F)
RI, RO = Z["rib2"][0] - 0.5, Z["rib"][1]


def neckv_plan() -> BaseGeometry:
    return mir(
        [
            (0.01, NECK_APEX),
            (_nz, -8),
            (RI, -8),
            (RI, -27),
            (RO, -27),
            (RO, -39),
            (RI, -39),
            (RI, -44),
        ]
    )


def liftv_plan() -> BaseGeometry:
    return mir(
        [
            (0.01, 0),
            (50, 50 * math.tan(FL)),
            (60, 18),
            (106.7, 8),
            (106.7, -EAR),
            (RI, -EAR),
            (RI, -20),
        ]
    )


def sixv_plan() -> BaseGeometry:
    a = -APEX["methuselah"]
    return round_(
        fillet(
            mir(
                [
                    (0.01, 0),
                    (56, 56 * math.tan(F6)),
                    (RI, 56 * math.tan(F6)),
                    (RI, a - 71.1),
                    (RO, a - 71.1),
                    (RO, a - 88.9),
                    (RI, a - 88.9),
                    (RI, a - 97),
                    (84, a - 97),
                    (58, -25),
                    (0.02, -25),
                ]
            ),
            1,
        ),
        0.5,
    )


def heel_plan() -> BaseGeometry:
    return unary_union([box(-RI, HB[0], RI, HB[1]), box(-106.7, 0, 106.7, 14)])


NECKV = box(57.9, -44, 64.1, -8)


def rearv(k: str) -> BaseGeometry:
    a = APEX[k]
    return (
        box(396.9, a - 25, 403.1, a + 56 * math.tan(F6))
        if k in SIX
        else box(RV_U[k] - 3.1, a - 20, RV_U[k] + 3.1, a + 18)
    )


def heel(k: str) -> BaseGeometry:
    s_ = HEEL_SEAT[k]
    f = k == "magnum"
    return box(
        heel_u(k),
        s_ + (14 - HB[1] if f else HB[0]),
        heel_u(k) + T,
        s_ + (14 - HB[0] if f else HB[1]),
    )


# 200 mm light bar tied to the back of the neck V
LED = box(64.6, -44, 78.6, -36)
LED_Z = 100.0

# a usual 1.5-3 L decanter: half width, height
DECANT = [
    (0, 0),
    (112, 2),
    (119, 18),
    (112, 60),
    (84, 120),
    (46, 170),
    (30, 205),
    (30, 228),
    (40, 240),
]


def decanter(x: float, g: Any = None) -> BaseGeometry:
    q = g or DECANT
    return Polygon([(x + a, y) for a, y in q] + [(x - a, y) for a, y in q[::-1]])


# the lift-out V when a 6 L bottle is on, or stored
PARKED = slab(box(264, PAN[0] - T - 0.1, 304, PAN[0] - 0.1))
