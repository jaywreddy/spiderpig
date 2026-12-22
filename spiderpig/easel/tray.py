"""Ribs, bottle seats and lift-out boards. u runs from the lip toward the heel."""

from __future__ import annotations

import itertools
import math
from functools import lru_cache
from typing import Any

from shapely import LineString, Polygon, box, unary_union
from shapely.geometry.base import BaseGeometry

from .drive import KT
from .frames import BOTTLES, SLEEVE_BORE, T, Z, big, cap, disc, fillet, holes, round_, slab, square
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
# Heel-facing cleats. Each tuple gives the closed end of the throat,
# underside of the horn, start of the retaining lip and top bearing face.
# The neck horn ends before the first lift-out seat.
STRAP = [(157.5, -31.0, 188.4, -9.0), (437.0, -60.0, 468.5, -49.0)]
THROAT = 5.0


def horn(x: float, bottom: float, end: float, top: float) -> BaseGeometry:
    """A short rounded return, with the stem flared into the rib."""
    nose = cap((end + 0.3, top + 1.2), 1.9, (end, bottom + 2.5), 2.3)
    stem = Polygon(
        [
            (x - 20, bottom - 14),
            (x - 20, bottom - 4),
            (x - 6, top),
            (end, top),
            (end, bottom),
            (x, bottom),
            (x, bottom - 14),
        ]
    )
    return round_(fillet(stem.union(nose), 1.2), 1.5)


# the notched inner ply starts here
RIB_IN0 = 134.0
SIX_EAR = 19.4
SIX_SLOT = box(396.8, -89, 403.2, -89 + SIX_EAR + 0.2)
DOUBLER_HALF = 58.0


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
        # Broaden only the rear leg down to the 6 L tab.
        + [round_(Polygon([KT, (398, -37), (405, -77), (386, -80)]), 6)]
    )
    # tabs: 6 L V, neck V
    g = fillet(g, 9).difference(unary_union([SIX_SLOT, box(57.8, -39, 64.2, -27)]))
    for x, bottom, end, top in STRAP:
        g = g.union(horn(x, bottom, end, top))
        throat = box(x, bottom - THROAT, end + 10, bottom)
        # Flare up and out beyond the lip. Keep the relief in the undrilled
        # section too, so the global beam calculation sees the open edge.
        mouth = Polygon(
            [
                (end + 2.5, bottom),
                (end + 10, bottom - THROAT),
                (end + 16, bottom + 12),
                (end + 2.5, bottom + 12),
            ]
        )
        g = g.difference(round_(throat.union(mouth), 2.4))
    return holes(g, [((0, 0), SLEEVE_BORE), (KT, 9.6)]) if drill else g


def rib_top(u: float) -> float:
    return LineString([(u, -200), (u, 90)]).intersection(rib_poly(False)).bounds[3]


def heel_u(k: str) -> float:
    return BOTTLES[k].length + 3


# Heel notch floors sit 8 mm below the lower lip of each seat.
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
            (65, -67),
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


@lru_cache(None)
def sixv_plan() -> BaseGeometry:
    a = -APEX["methuselah"]
    bottom = a + SIX_SLOT.bounds[1] + 0.1
    seat = round_(
        fillet(
            mir(
                [
                    (0.01, 0),
                    (56, 56 * math.tan(F6)),
                    (RI, 56 * math.tan(F6)),
                    (RI, bottom + SIX_EAR),
                    (RO, bottom + SIX_EAR),
                    (RO, bottom),
                    (RI, bottom),
                    (RI, a - 97),
                    (84, a - 97),
                    (DOUBLER_HALF, -25),
                    (0.02, -25),
                ]
            ),
            0.4,
        ),
        0.5,
    )
    return holes(seat, [((z, -6), 2) for z in (-24, 24)])


def doubler_plan() -> BaseGeometry:
    """Keep the full seat depth out to the start of the lower taper."""
    seat = sixv_plan()
    return seat.intersection(box(-DOUBLER_HALF, seat.bounds[1], DOUBLER_HALF, seat.bounds[3]))


def heel_plan() -> BaseGeometry:
    return unary_union([box(-RI, HB[0], RI, HB[1]), box(-106.7, 0, 106.7, 14)])


NECKV = box(57.9, -67, 64.1, -8)


def rearv(k: str) -> BaseGeometry:
    a = APEX[k]
    if k in SIX:
        _, low, _, high = sixv_plan().bounds
        return box(RV_U[k] - 1.5 * T, a + low, RV_U[k] + T / 2, a + high)
    return box(RV_U[k] - 3.1, a - 20, RV_U[k] + 3.1, a + 18)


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
LED = box(64.6, -46, 78.6, -38)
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
