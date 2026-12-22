"""Four-bar closure, lantern pinion and sector tooth envelopes, brake and hand crank."""

from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from shapely import LineString, Polygon, box, unary_union
from shapely.affinity import rotate

from .frames import (
    SLAB,
    SLEEVE_BORE,
    S,
    cap,
    cc,
    disc,
    fillet,
    holes,
    pol,
    round_,
    strand,
    world,
)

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
GAUGE, SHIM = 18.6, 0.0  # the hub sleeve now includes the 0.5 mm extension
HEAD_OD = 38.1
CRANK, KNOB = 180.0, 31.75
POST_S = (254.0, -106.5)
POST = S(*POST_S)
CR0 = SLAB  # wind the crank along the slab through the clutch before folding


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
    return holes(g, [((0, 0), 8.1), ((LC, 0), SLEEVE_BORE)]) if drill else g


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
# Cubic through A and C in chord coordinates. The last control point
# lifts the hollow edge just clear of the dowels at the rest stop.
SPINE = np.array([(0, 0), (85, 27), (142, 44), (RARM, 0)])


@lru_cache(None)
def blade(grow: float = 0.0) -> Polygon:
    """Envelope of circles along the spine, easing from a 39 mm hub to 35 mm."""
    t = np.linspace(0, 1, 121)
    u = 1 - t
    centres = np.column_stack((u**3, 3 * u * u * t, 3 * u * t * t, t**3)) @ SPINE
    velocity = 3 * np.column_stack((u * u, 2 * u * t, t * t)) @ np.diff(SPINE, axis=0)
    radius = 17.5 + 2 * u**2 + grow
    # At tangency the radial unit vector projects to -dr/ds on the tangent.
    # This also fixes the two arcs' endpoints without clipping either round.
    tangent = np.arctan2(velocity[:, 1], velocity[:, 0])
    angle = np.arccos(4 * u / np.linalg.norm(velocity, axis=1))
    top, bottom = tangent + angle, tangent - angle

    def edge(a):
        return centres + radius[:, None] * np.column_stack((np.cos(a), np.sin(a)))

    def end(i, start, stop):
        a = np.linspace(start, stop, 97)[1:-1]
        return centres[i] + radius[i] * np.column_stack((np.cos(a), np.sin(a)))

    points = np.vstack(
        (
            edge(bottom),
            end(-1, bottom[-1], top[-1]),
            edge(top)[::-1],
            end(0, top[0], bottom[0] + math.tau),
        )
    )
    return Polygon(points @ np.stack((_e, _n)))


# the rim's two ends: past the stop pin's contact
A0, A1 = BETA - STROKE - SHIFT - 0.135, BETA + SHIFT + 0.135


@lru_cache(None)
def _sector(spokes: bool, drill: bool, teeth: bool) -> Polygon:
    """Blend the uncut land into the hollow edge before cutting the tooth spaces."""
    # Continue past the last stop land into the blade, keeping the pitch
    # arc and tooth locations identical on both plies.
    aa = np.r_[np.linspace(A0, A1, 120), np.linspace(A1, A1 + 0.10, 6)[1:]]
    inner = RROOT - 10.5 - 7.5 * np.minimum((aa - A0) / (A1 - A0), 1) ** 1.3
    rim = round_(
        Polygon(
            [pol(RTIP, a) for a in aa]
            + [pol(r, a) for r, a in zip(inner[::-1], aa[::-1], strict=True)]
        ),
        2.5,
    )
    pieces = [blade(), rim]
    if spokes:
        pieces.extend(
            cap((0, 0), 11, pol(RROOT - 6, A0 + 0.10 + f * (A1 - A0)), 7) for f in (0, 0.33, 0.64)
        )
    g = fillet(unary_union(pieces), 5)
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
    return holes(g, [((0, 0), SLEEVE_BORE), (CR, 7.95)]) if drill else g


def sickle_poly(drill: bool = True, teeth: bool = True) -> Polygon:
    """The dark front ply: arm and toothed crescent in one piece, at rest, world axes about A."""
    return _sector(False, drill, teeth)


def wheel_poly(drill: bool = True, teeth: bool = True) -> Polygon:
    """The pale back ply: the same teeth and arm, plus spokes."""
    return _sector(True, drill, teeth)


# world angle of pinion pin 0 at rest
PIN_A0 = BETA + math.pi + (STROKE + SHIFT) * RED


def flange_poly() -> Polygon:
    return holes(
        disc((0, 0), FLANGE_R),
        [((0, 0), 12.75)] + [(pol(RP, 2 * math.pi * i / Z1), PIND) for i in range(Z1)],
    )


def spine(length: float, bow: float, end: tuple, radii: np.ndarray) -> Polygon:
    t = np.linspace(0, 1, len(radii))
    u = 1 - t
    control = np.array([(0, 0), (0.3, bow), end, (1, 0)]) * length
    points = np.column_stack((u**3, 3 * u * u * t, 3 * u * t * t, t**3)) @ control
    return strand(list(points), list(radii))


def crank_poly() -> Polygon:
    arm = spine(CRANK, 0.06, (0.7, 0.06), np.linspace(20, 18.5, 41))
    g = fillet(disc((0, 0), 28).union(arm), 10)
    return holes(g, [((0, 0), 25.10), ((CRANK, 0), 6.7)])


def reaction_poly() -> Polygon:
    length = math.dist(B, POST)
    arm = spine(length, 0.09, (0.72, 0.072), 11.5 - 4.5 * np.linspace(0, 1, 41) ** 0.8)
    a, b = (length - 1.5, 0), (length + 1.5, 0)
    eye = cap(a, 12.55, b, 12.55)
    g = fillet(unary_union([disc((0, 0), 34.85), arm, eye]), 8)
    return holes(g, [((0, 0), 52.3)]).difference(cap(a, 6.55, b, 6.55))
