"""Four-bar closure, lantern pinion and sector tooth envelopes, brake and hand crank."""

from __future__ import annotations

import math
from functools import lru_cache
from typing import Any

import numpy as np
from shapely import LineString, Polygon, box, unary_union
from shapely.affinity import rotate

from .frames import SLAB, S, big, cap, cc, disc, fillet, holes, pol, round_, square, strand, world

A_S = (92.0, 21.0)
A = S(*A_S)  # arm axle on the side plate
KT = (340.0, 26.0)  # link pin on the tray
RARM, LC = 178.0, 192.0  # arm A-C, link C-K
Z1, Z2 = 7, 56  # lantern pins; sector teeth on a full circle
RP, RW = 16.0, 128.0
RED = RW / RP  # pitch radii, 8:1
PIND, PINL = 4.7625, 28.575  # 3/16 x 1-1/8 hardened dowels
B_S = (170.84, -99.5)
B = S(*B_S)  # drive shaft, 144.0 from A
assert abs(np.hypot(*(B - A)) - (RP + RW)) < 0.02
BETA = math.atan2(*(B - A)[::-1])
FLANGE_R = 22.4
GAUGE, SHIM = 18.6, 0.5
HEAD_OD = 38.1
CRANK, ELB, KNOB = 180.0, 45.0, 31.75  # crank to the knob; its slip joint; ball knob diameter
N_RATCHET, R_RATCHET, D_RATCHET, TOOTH_D = 15, 45.0, 34.4, 5.0
POST_S = (254.0, -106.5)
POST = S(*POST_S)  # pawl post
# the crank can back off this far on the rod before the dog turns both
HUB_AF = 15.9  # 3/8-16 square nut across flats


def solve(tilt: float) -> tuple[np.ndarray, np.ndarray]:
    K = world(*KT, tilt)
    return K, cc(A, RARM, K, LC, -1)


_k0, _c0 = solve(-50)
TH0 = math.atan2(*(_c0 - A)[::-1])


# turned since rest, rad
def arm_angle(tilt: float) -> float:
    a = math.atan2(*(solve(tilt)[1] - A)[::-1])
    return (a - TH0 + math.pi / 2) % (2 * math.pi) - math.pi / 2


STROKE = arm_angle(30)
# tooth spaces: the rim is left whole past both ends, and that is the end stop
PITCH = 2 * math.pi / Z2
N_GAPS = 20
# first and last space stand this far past the stroke's ends
SHIFT = ((N_GAPS - 1) * PITCH - STROKE) / 2


@lru_cache(None)
def link_poly(drill: bool = True) -> Polygon:
    g = fillet(unary_union([disc((0, 0), 14), disc((LC, 0), 16), box(0, -10, LC, 10)]), 16)
    return holes(g, [((0, 0), 8.1), ((LC, 0), 12.9)]) if drill else g


RTIP, RROOT = RW + 4.8, RW - PIND / 2 - 0.15


def pin_gap(clear: float = 0.15) -> Polygon:
    """One tooth space: the pin's sweep in the wheel frame about the line of centres (angle 0)."""
    best = None
    for sg in (1, -1):
        pts = []
        for ph in np.radians(np.arange(-75, 75.1, 1.5)):
            q = np.array([RW + RP - RP * math.cos(ph), RP * math.sin(ph)])
            a = sg * ph * RP / RW
            pts.append(
                (q[0] * math.cos(a) - q[1] * math.sin(a), q[0] * math.sin(a) + q[1] * math.cos(a))
            )
        g = LineString(pts).buffer(PIND / 2 + clear, 16)
        if best is None or g.area < best.area:
            best = g
    assert best is not None
    return best


# arm direction at rest, and the side away from the pinion
CR = _c0 - A
_e = CR / RARM
_n = np.array([-_e[1], _e[0]])
SPINE = [
    (0, 0, 21),
    (38, 9.6, 16.5),
    (78, 17.8, 13.5),
    (112, 21.2, 11.8),
    (140, 18.6, 10.8),
    (161, 10.5, 11),
    (178, 0, 13.5),
]


@lru_cache(None)
def blade(grow: float = 0.0) -> Polygon:
    from scipy.interpolate import CubicSpline

    q = np.array(SPINE)
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(q[:, :2], axis=0).T))]
    f = CubicSpline(s, q)
    w = f(np.linspace(0, s[-1], 60))
    return strand([tuple(a * _e + b * _n) for a, b, _ in w], list(w[:, 2] + grow))


# the rim's two ends: past the stop pin's contact
A0, A1 = BETA - STROKE - SHIFT - 0.135, BETA + SHIFT + 0.135


def rim(teeth: bool = True) -> Polygon:
    """Toothed crescent: 21 mm deep where it meets the arm, 14 at its far end."""
    aa = np.linspace(A0, A1, 120)

    def ri(a):
        return RROOT - 10.5 - 7.5 * ((a - A0) / (A1 - A0)) ** 1.3

    g = round_(Polygon([pol(RTIP, a) for a in aa] + [pol(ri(a), a) for a in aa[::-1]]), 2.5)
    if teeth:
        q = pin_gap()
        g = g.difference(
            unary_union(
                [
                    rotate(q, BETA - STROKE - SHIFT + k * PITCH, origin=(0, 0), use_radians=True)
                    for k in range(N_GAPS)
                ]
            )
        )
    return big(g)


def _drill(g: Any) -> Polygon:
    return holes(g, [((0, 0), 12.9), (CR, 7.95)])


# nothing but teeth outside the root circle, clear of the blade
def _free() -> Polygon:
    return (
        Polygon([(0, 0)] + [pol(300, a) for a in np.linspace(A0 - 0.02, A1 + 0.02, 90)])
        .difference(disc((0, 0), RROOT - 3.5))
        .difference(blade(5))
    )


@lru_cache(None)
def sickle_poly(drill: bool = True, teeth: bool = True) -> Polygon:
    """The dark front ply: arm and toothed crescent in one piece, at rest, world axes about A."""
    core = fillet(
        unary_union([blade(), rim(False).intersection(disc((0, 0), RROOT - 3))]), 9
    ).difference(_free())
    g = big(unary_union([core, rim(teeth)]))
    return _drill(g) if drill else g


@lru_cache(None)
def wheel_poly(drill: bool = True, teeth: bool = True) -> Polygon:
    """The pale back ply: the same teeth and arm, plus a hub and spokes."""
    sp = [
        cap((0, 0), 11, pol(RROOT - 6, a), 7)
        for a in (A0 + 0.10, A0 + 0.10 + (A1 - A0) * 0.33, A0 + 0.10 + (A1 - A0) * 0.64)
    ]
    core = fillet(
        unary_union(
            [disc((0, 0), 21), blade(), rim(False).intersection(disc((0, 0), RROOT - 3)), *sp]
        ),
        9,
    ).difference(_free())
    g = big(unary_union([core, rim(teeth)]))
    return _drill(g) if drill else g


# world angle of pinion pin 0 at rest
PIN_A0 = BETA + math.pi + (STROKE + SHIFT) * RED


def flange_poly() -> Polygon:
    return holes(
        disc((0, 0), FLANGE_R),
        [((0, 0), 12.75)] + [(pol(RP, 2 * math.pi * i / Z1), PIND) for i in range(Z1)],
    )


def ratchet_poly(drill: bool = True) -> Polygon:
    """Faces cut back 5 deg, so the load pulls the pawl in."""
    pts = []
    for i in range(N_RATCHET):
        a = 2 * math.pi * i / N_RATCHET
        pts += [pol(R_RATCHET, a - 0.012), pol(R_RATCHET, a), pol(R_RATCHET - TOOTH_D, a - 0.0105)]
    g = Polygon(pts).buffer(0)
    return holes(g, [((0, 0), D_RATCHET)]) if drill else g


def hub_poly() -> Polygon:
    """Crank hub: captive square nut on the rod, elbow bolt at ELB."""
    return cap((0, 0), 30, (ELB, 0), 26).difference(
        unary_union([square((0, 0), HUB_AF), square((ELB, 0), 9.7)])
    )


# origin at the elbow
def crank_poly() -> Polygon:
    return holes(cap((0, 0), 26, (CRANK - ELB, 0), 12), [((0, 0), 9.7), ((CRANK - ELB, 0), 6.7)])


# finger half width at its tip; its angle from the elbow when they touch
FING_W = 8.0
# The clocking angle was laid out with a 40 degree allowance at the tip.
# In service the spacer first meets the tangent joining the two end circles.
DOG_CLOCK = math.radians(40) + math.asin((8.0 + 6.35) / ELB)
FING_TOUCH = math.asin((17 + 6.35) / ELB) - math.asin((17 - 8.0) / (ELB + 3))
DOG_FREE = DOG_CLOCK - FING_TOUCH


def finger_poly() -> Polygon:
    return cap((0, 0), 17, (ELB + 3, 0), FING_W).difference(square((0, 0), HUB_AF))


_pd = POST - B
PAWL_R = R_RATCHET - TOOTH_D / 2
PAWL_A = math.atan2(_pd[1], _pd[0]) - math.acos(PAWL_R / np.hypot(*_pd))
# where the tooth pushes; the push runs at the post
PAWL_TIP = B + pol(PAWL_R, PAWL_A)
# along the pawl; toward the ratchet's middle
PE = (POST - PAWL_TIP) / np.hypot(*(POST - PAWL_TIP))
_q = np.array([-PE[1], PE[0]])
PQ = _q if _q @ (B - PAWL_TIP) > 0 else -_q
# the pawl's tail weight, a 3/8 bolt: gravity keeps the pawl in
WEIGHT = POST + 45 * PE - 6 * PQ


@lru_cache(None)
def pawl_poly(drill: bool = True) -> Polygon:
    """Strut pawl under the ratchet, pushed end-on, with a weighted tail beyond its post;
    world axes about the post.
    """

    # its top edge follows the next tooth's back, 1.5 clear
    def pt(a, b):
        return tuple(PAWL_TIP + a * PE + b * PQ - POST)

    L = np.hypot(*(POST - PAWL_TIP))
    g = unary_union(
        [
            disc((0, 0), 13),
            Polygon(
                [
                    pt(*q)
                    for q in (
                        (0, 2.3),
                        (0, -7),
                        (4, -15.5),
                        (12, -17),
                        (30, -14.5),
                        (L, -12),
                        (L, 12),
                        (30, 7),
                        (22, 2),
                        (17, -0.6),
                        (4.5, -0.6),
                    )
                ]
            ),
            cap((0, 0), 9, WEIGHT - POST, 11),
        ]
    )
    g = fillet(g, 5)
    return holes(g, [((0, 0), 12.9)]).difference(square(WEIGHT - POST, 9.7)) if drill else g


# the crank lies along the side plate at rest, clamped (chosen at assembly by the pinion's
# tooth)
CR0 = SLAB
