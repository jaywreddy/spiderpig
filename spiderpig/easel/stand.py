"""Slab and crossboards in the rest frame. The arc slot is the prop stop."""

from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from shapely import Polygon, box, unary_union
from shapely.affinity import affine_transform
from shapely.geometry.base import BaseGeometry

from .drive import A_S, B_S, POST_S
from .frames import (
    SLAB,
    SLEEVE_BORE,
    ZIN,
    ZOUT,
    S,
    Sinv,
    Z,
    big,
    cap,
    disc,
    fillet,
    holes,
    pol,
    square,
)

# prop hinge; its tail bolt and lock pin, from the hinge
H = (402.0, -88.0)
TAIL = 46.0
QUAD = 61.0
PLG = 23.0
# belly panel's v; the tray rests on 5 mm pads on it
FOOT = Sinv((495.0, 10.0))
BOT = -118.5
PAN = (-112.2, -106.0)
N = {
    "P": (0, 0),
    "A": A_S,
    "B": B_S,
    "T1": (296, -30),
    "T2": (436, -29),
    "H": H,
    "L0": (300, -106),
    "L1": (405, -106),
    "L2": (552, -106),
    "T3": (560, -26),
    "R": FOOT,
}
MEMB = [
    ("P", "A", 14, 21),
    ("P", "B", 14, 27),
    ("A", "B", 19, 22),
    ("A", "T1", 17, 16),
    ("B", "T1", 12, 12),
    ("B", "L0", 18, 13),
    ("L0", "L1", 13, 13),
    ("T1", "T2", 16, 14),
    ("H", "T2", 11, 10),
    ("L1", "L2", 13, 13),
    ("T2", "T3", 14, 12),
    ("L2", "T3", 9, 9),
    ("L2", "R", 13, 10),
    ("T3", "R", 12, 10),
]
# bridge lies along the neck member
_b = np.array(B_S) / math.hypot(*B_S)
BRIDGE_AT = 150.0
BRIDGE_C = BRIDGE_AT * _b + 2 * np.array([_b[1], -_b[0]])
BRIDGE_M = [_b[0], -_b[1], _b[1], _b[0], *BRIDGE_C]
BRIDGE = affine_transform(box(-20, -3.1, 20, 3.1), BRIDGE_M)
PANEL_U = (266.0, 552.0)
BELLY = box(PANEL_U[0], PAN[0], PANEL_U[1], PAN[1])
INNER_U = 314.0
# belly panel tabs along u, both ends of each, even about the hinge
OPEN = (306.0, 470.0)
PTABS = [(268, 308), (317, 343), (438, 464), (496, 536)]
APRON = box(212, -133.4, 272, -121)
CARRY = (506.0, 538.0, 60.0)  # hand slot in the panel: u from, to, half length


def tab_slots() -> BaseGeometry:
    q = affine_transform(unary_union([box(-17, -3.2, -3, 3.2), box(3, -3.2, 17, 3.2)]), BRIDGE_M)
    return unary_union(
        [q, APRON.buffer(0.1, join_style="mitre")]
        + [box(a - 0.1, PAN[0] - 0.1, b + 0.1, PAN[1] + 0.1) for a, b in PTABS]
    )


# prop hinge in the world, the prop's front edge, its toe
HW = S(*H)
NP = 32.0
TOE_R = 9.0
TOE = np.array([-60.0, TOE_R])
_t = TOE - HW
_L = np.hypot(*_t)
TOE_N = NP - TOE_R
ANG_OPEN = math.atan2(_t[1], _t[0]) + math.asin(TOE_N / _L)
TOE_S = math.sqrt(_L * _L - TOE_N**2)
ANG_FOLD = SLAB
OPENING = math.degrees((ANG_FOLD - ANG_OPEN) % (2 * math.pi))
# stand-frame angles of the tail
TAIL_OPEN = ANG_OPEN - SLAB + math.pi
TAIL_FOLD = math.pi
if math.pi < TAIL_OPEN:
    TAIL_OPEN -= 2 * math.pi
# folded, the machine lies on these two lobes
CHIN = ((B_S[0], -144.0), 20.0)


LOCK_BORE = 6.9
NECK_MIN = 9.35
ARC_WIDTH = 10.9
NECK_MAX = 10.29  # gauge the actual neck, reject larger squares


def tail_slot() -> Polygon:
    """Circular walls with flat ends parallel to the neck faces at both locks."""
    half = NECK_MAX / 2 + 0.10
    edges = []
    for r in (TAIL - ARC_WIDTH / 2, TAIL + ARC_WIDTH / 2):
        a = math.asin(half / r)
        edges.append([H + pol(r, t) for t in np.linspace(TAIL_OPEN - a, TAIL_FOLD + a, 121)])
    return Polygon(edges[0] + edges[1][::-1])


@lru_cache(None)
def beam_poly(drill: bool = True) -> BaseGeometry:
    """Side plate, outer ply."""
    g = unary_union(
        [cap(N[a], ra, N[b], rb) for a, b, ra, rb in MEMB]
        + [disc(A_S, 23), cap(B_S, 27, *CHIN), disc(H, 22), disc((0, 0), 15), disc(POST_S, 16)]
        # Full-depth web from the shaft through the reaction post to the first glued tab.
        + [cap(B_S, 32, POST_S, 24), box(200, -143, 276, -83), box(268, BOT, 310, -83)]
    )
    g = fillet(g, 7).intersection(box(-100, -165, 900, 200)).difference(box(276, -160, 900, BOT))
    # solid quadrant for the prop's tail slot
    sect = Polygon(
        [H]
        + [
            (H[0] + 90 * math.cos(a), H[1] + 90 * math.sin(a))
            for a in np.linspace(TAIL_OPEN - 0.35, TAIL_FOLD + 0.25, 30)
        ]
    )
    g = fillet(
        unary_union([g, disc(H, QUAD).intersection(sect).intersection(box(0, BOT, 900, -16))]), 6
    )
    g = big(g.difference(tail_slot())).difference(tab_slots())
    if not drill:
        return g
    g = holes(
        g,
        [((0, 0), 9.6), (A_S, 9.6), (B_S, SLEEVE_BORE), (POST_S, 9.6)]
        + [(np.array(H) + pol(PLG, a), LOCK_BORE) for a in (TAIL_OPEN, TAIL_FOLD)],
    )
    return g.difference(square(H, 9.7))


@lru_cache(None)
def beam_inner() -> BaseGeometry:
    """Side plate, inner ply: only over the drive end, back to the belly panel's first tab; a
    square hole holds the A bolt.
    """
    return big(beam_poly().intersection(box(-100, -200, INNER_U, 200))).difference(square(A_S, 9.7))


def panel_plan() -> BaseGeometry:
    """Belly panel flat (u, z): shoulders against the inner ply in front and the outer ply
    behind, tabs through both.
    """
    a, w1, w2 = INNER_U + 0.4, ZIN, Z["plate"][0]
    g = unary_union([box(PANEL_U[0], -w1, a, w1), box(a, -w2, PANEL_U[1], w2)])
    g = g.difference(box(OPEN[0] + 16, -80 + 16, OPEN[1] - 16, 80 - 16).buffer(16, 16)).difference(
        box(CARRY[0] + 15.9, -CARRY[2] + 15.9, CARRY[1] - 15.9, CARRY[2] - 15.9).buffer(15.9, 16)
    )
    # room for the hinge and folded tail bolt heads
    g = g.difference(
        unary_union(
            [
                box(u - r, c, u + r, d)
                for u, r in ((H[0], 20), (H[0] - TAIL, 11))
                for c, d in ((-w2 - 1, -w2 + 4.6), (w2 - 4.6, w2 + 1))
            ]
        )
    )
    g = unary_union(
        [g] + [box(p, c, q, d) for p, q in PTABS for c, d in ((-ZOUT, -ZIN + 3), (ZIN - 3, ZOUT))]
    )
    # elastic loops that park the lift-out V
    return holes(g, [((x, z), 4) for x in (274, 298) for z in (-60, 60)])


def bridge_plan() -> BaseGeometry:
    return unary_union(
        [box(-20, -ZIN, 20, ZIN), box(-17, -ZOUT, -3, ZOUT), box(3, -ZOUT, 17, ZOUT)]
    )
