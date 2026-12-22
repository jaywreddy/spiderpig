"""The arch is comb-jointed to the two folding ribs. The local normal points forward."""

from __future__ import annotations

import math
from functools import lru_cache
from typing import Any

from shapely import Polygon, box, unary_union
from shapely.affinity import affine_transform
from shapely.geometry.base import BaseGeometry

from .frames import T, Z, cap, disc, fillet, holes
from .stand import HW, LOCK_BORE, NP, PLG, TAIL, TOE_N, TOE_R, TOE_S

HEAD = (36.0, 104.0)
ARCH_END = TOE_S - 4
LEGW = Z["arch"][1] - Z["arch"][0]
# tabs on the rib's front edge, through the arch
COMB = [(48, 78), (142, 172), (203, 233), (262, 292)]


def prop_sn(g: Any, ang: float) -> BaseGeometry:
    c, s = math.cos(ang), math.sin(ang)
    return affine_transform(g, [c, s, s, -c, HW[0], HW[1]])


@lru_cache(None)
def prop_rib(drill: bool = True, comb: bool = True) -> BaseGeometry:
    g = fillet(
        unary_union(
            [
                disc((0, 0), 20),
                Polygon(
                    [(-2, -20), (-2, 20), (30, NP), (TOE_S, NP), (TOE_S, 12), (60, -8), (20, -17)]
                ),
                disc((TOE_S, TOE_N), TOE_R),
                cap((0, 0), 16, (-TAIL, 0), 13.5),
            ]
        ),
        10,
    )
    if comb:
        g = unary_union([g] + [box(a, NP - 3, b, NP + T) for a, b in COMB])
    return holes(g, [((0, 0), 9.7), ((-TAIL, 0), 9.6), ((-PLG, 0), LOCK_BORE)]) if drill else g


def arch_plan() -> BaseGeometry:
    """The arch plate flat (s, z)."""
    w = Z["arch"][1]
    zi = Z["arch"][0]
    g = box(HEAD[0], -w, ARCH_END, w)
    g = g.difference(
        unary_union(
            [
                box(HEAD[1], -zi, ARCH_END + 50, zi).buffer(-30).buffer(30, 32),
                box(HEAD[1] + 60, -zi, ARCH_END + 50, zi),
            ]
        )
    )
    a0, a1 = Z["prop"][0] - 0.1, Z["prop"][1] + 0.1
    n = []
    for i, (a, b) in enumerate(COMB):
        lo = a0 if i == 0 else zi - 5
        n += [box(a - 0.1, lo, b + 0.1, a1), box(a - 0.1, -a1, b + 0.1, -lo)]
    return g.difference(unary_union(n))


def arch_side(ang: float) -> BaseGeometry:
    return prop_sn(box(HEAD[0], NP, ARCH_END, NP + T), ang)


def header_side(ang: float) -> BaseGeometry:
    return prop_sn(box(HEAD[0], NP, HEAD[1], NP + T), ang)
