"""Sickle Easel geometry and bill of materials.

Tray and slab share the lip origin. The slab stays at -50 degrees while the
tray rises. Each flat part has local x, y and thickness directions in a moving
frame. The assembly gauge has no placement. All coordinates are in mm.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

import numpy as np
from shapely import LineString, Point, Polygon, box, unary_union
from shapely.affinity import affine_transform, rotate, translate

from .drive import (
    A0,
    A_S,
    B_S,
    BETA,
    CR,
    CR0,
    CRANK,
    D_RATCHET,
    DOG_FREE,
    ELB,
    FING_TOUCH,
    FLANGE_R,
    GAUGE,
    HEAD_OD,
    KNOB,
    KT,
    LC,
    N_RATCHET,
    PAWL_A,
    PAWL_R,
    PAWL_TIP,
    PE,
    PIN_A0,
    PIND,
    POST,
    POST_S,
    PQ,
    R_RATCHET,
    RARM,
    RED,
    RP,
    RROOT,
    RTIP,
    RW,
    SHIM,
    STROKE,
    TOOTH_D,
    Z1,
    A,
    B,
    arm_angle,
    blade,
    crank_poly,
    finger_poly,
    flange_poly,
    hub_poly,
    link_poly,
    pawl_poly,
    ratchet_poly,
    sickle_poly,
    solve,
    wheel_poly,
)
from .frames import (
    BOTTLES,
    SLAB,
    TILTS,
    ZIN,
    ZOUT,
    G,
    P,
    S,
    Sinv,
    T,
    Z,
    bottle_load,
    disc,
    place,
    pol,
    receiver,
    slab,
    statics,
    tray,
    world,
)
from .hardware import (
    C_GRIP_MM,
    C_HOLE_MM,
    CLIP_RADIUS_MM,
    CLIP_SHIFT_MM,
    D38,
    HARDWARE,
    S12,
    SHIPPING,
    ZE,
    W,
)
from .prop import ARCH_END, HEAD, LEGW, arch_plan, header_side, prop_rib, prop_sn
from .stand import (
    ANG_OPEN,
    BELLY,
    BRIDGE,
    BRIDGE_C,
    CARRY,
    CHIN,
    FOOT,
    HW,
    INNER_U,
    NP,
    OPEN,
    OPENING,
    PAN,
    PANEL_U,
    PLG,
    TAIL,
    TAIL_OPEN,
    TOE,
    TOE_S,
    H,
    N,
    _b,
    beam_inner,
    beam_poly,
    bridge_plan,
    panel_plan,
)
from .tray import (
    APEX,
    AXIS,
    DECANT,
    F6,
    FL,
    HB,
    HEEL_SEAT,
    LED,
    NECK_R,
    NECKV,
    PARKED,
    RV_U,
    SINK,
    SIX,
    STRAP,
    decanter,
    heel,
    heel_plan,
    heel_u,
    liftv_plan,
    neckv_plan,
    rearv,
    rib_inner,
    rib_poly,
    sixv_plan,
)

Pose = dict[str, tuple[float, float, float]]


def pose(tilt: float, crank_turn: float | None = None) -> Pose:
    """{frame: (x, y, angle rad)} at a tray tilt. The crank follows the shaft with its brake
    closed; `crank_turn` (turns, + raising) sets it apart, up to DOG_FREE back.
    """
    a = arm_angle(tilt)
    K, C = solve(tilt)
    return {
        "stand": (*P, SLAB),
        "prop": (*HW, ANG_OPEN),
        "tray": (*P, math.radians(tilt)),
        "arm": (*A, a),
        "link": (*C, math.atan2(*(K - C)[::-1])),
        "pinion": (*B, -a * RED),
        "crank": (*B, CR0 - (a * RED if crank_turn is None else 2 * math.pi * crank_turn)),
    }


def fold_pose(fraction: float) -> Pose:
    """0 standing at rest, 1 folded: the prop swings back; nothing else moves. To see it as it
    lies, turn everything +50 deg about P.
    """
    q = pose(-50)
    q["prop"] = (*HW, ANG_OPEN + math.radians(OPENING) * fraction)
    return q


PARTS: list[dict[str, Any]] = []
PLACED: list[dict[str, Any]] = []


def _part(
    key: str, name: str, outline: Any, group: str, stain: str = "none", at: Sequence = ()
) -> None:
    """at: rows of (sides, frame, origin (x, y, z), x axis, y axis, thickness direction), the
    outline's 0,0 being `origin`; the sheet fills [0, T] along the thickness direction.
    """
    n = 0
    for sides, frame, o, ex, ey, ez in at:
        for sd in sides:
            m = np.array([1, 1, sd or 1.0])
            n += 1
            PLACED.append(
                {
                    "part": key,
                    "side": sd,
                    "frame": frame,
                    "origin": tuple(np.array(o, float) * m),
                    "x": tuple(np.array(ex, float) * m),
                    "y": tuple(np.array(ey, float) * m),
                    "t": tuple(np.array(ez, float) * m),
                }
            )
    PARTS.append(
        {
            "key": key,
            "name": name,
            "sheet_mm": T,
            "qty": n,
            "outline": outline,
            "glue_group": group,
            "stain": stain,
        }
    )


X_, Y_, Z_ = (1, 0, 0), (0, 1, 0), (0, 0, 1)


def _flat(
    k: str, sides: tuple = (1, -1), frame: str = "stand", o: tuple = (0, 0), ang: float = 0.0
) -> list[tuple]:
    c, s = math.cos(ang), math.sin(ang)
    return [(sides, frame, (*o, Z[k][0]), (c, s, 0), (-s, c, 0), Z_)]


def _cross(
    frame: str,
    u0: float,
    v0: float,
    ex: tuple = (0, 0, 1),
    ey: tuple = (0, 1, 0),
    t: tuple = (1, 0, 0),
) -> list[tuple]:
    return [((0,), frame, (u0, v0, 0), ex, ey, t)]


_bx, _by = (_b[0], _b[1], 0), (-_b[1], _b[0], 0)
_part("plate", "side plate, outer ply", beam_poly(), "stand", at=_flat("plate"))
_part("plate2", "side plate, inner ply", beam_inner(), "stand", at=_flat("plate2"))
_part(
    "panel", "belly panel", panel_plan(), "stand", at=[((0,), "stand", (0, PAN[0], 0), X_, Z_, Y_)]
)
_part(
    "bridge",
    "bridge",
    bridge_plan(),
    "stand",
    at=[((0,), "stand", (*(BRIDGE_C - 3.1 * np.array(_by[:2])), 0), _bx, Z_, _by)],
)
_part(
    "prop",
    "prop rib",
    prop_rib(),
    "prop",
    at=[((1, -1), "prop", (0, 0, Z["prop"][0]), X_, (0, -1, 0), Z_)],
)
_part(
    "arch", "prop arch", arch_plan(), "prop", at=[((0,), "prop", (0, -NP, 0), X_, Z_, (0, -1, 0))]
)
_part("rib", "tray rib, outer ply", rib_poly(), "tray", at=_flat("rib", frame="tray"))
_part("rib2", "tray rib, inner ply", rib_inner(), "tray", at=_flat("rib2", frame="tray"))
_part("neckv", "neck V", neckv_plan(), "tray", at=_cross("tray", 57.9, 0))
_part("sixv", "6 L V, fixed", sixv_plan(), "tray", at=_cross("tray", 396.9, APEX["methuselah"]))
# parked under the panel; in use at RV_U, APEX
_part(
    "liftv",
    "lift-out V, 750 mL to 3 L",
    liftv_plan(),
    "loose",
    at=[((0,), "stand", (284, PAN[0] - T - 0.1, 0), Z_, X_, Y_)],
)
_part(
    "heel",
    "heel board",
    heel_plan(),
    "loose",
    at=_cross("tray", heel_u("methuselah"), HEEL_SEAT["methuselah"]),
)
_part("wheel", "sector wheel (back ply)", wheel_poly(), "wheel", at=_flat("wheel", frame="arm"))
_part(
    "sickle",
    "sickle: arm and toothed rim (front ply)",
    sickle_poly(),
    "wheel",
    "walnut",
    at=_flat("sickle", frame="arm"),
)
_part("link", "link", link_poly(), "loose", "walnut", at=_flat("link", frame="link"))
_part(
    "flange",
    "pinion flange",
    flange_poly(),
    "pinion",
    at=_flat("flange_in", frame="pinion", ang=PIN_A0)
    + _flat("flange_out", frame="pinion", ang=PIN_A0),
)
_part(
    "ratchet", "ratchet", ratchet_poly(), "loose", at=_flat("ratchet", (1,), "pinion", ang=PAWL_A)
)
_part(
    "pawl",
    "pawl",
    pawl_poly(),
    "loose",
    at=[
        (
            (1,),
            "stand",
            (*POST_S, Z["pawl"][0]),
            (math.cos(-SLAB), math.sin(-SLAB), 0),
            (-math.sin(-SLAB), math.cos(-SLAB), 0),
            Z_,
        )
    ],
)
_part("hub", "crank hub", hub_poly(), "crank", at=_flat("hub", (1,), "crank"))
_part("crank", "crank arm", crank_poly(), "loose", at=_flat("crank", (1,), "crank", (ELB, 0)))
_part(
    "finger",
    "dog finger",
    finger_poly(),
    "loose",
    at=_flat("finger", (1,), "pinion", ang=CR0 + FING_TOUCH + DOG_FREE),
)
PARTS.append(
    {
        "key": "gauge",
        "name": "pinion gap gauge, 18.6 mm",
        "sheet_mm": T,
        "qty": 1,
        "outline": box(0, 0, 30, GAUGE),
        "glue_group": "tool",
        "stain": "none",
        "tool": True,
    }
)
PART = {p["key"]: p for p in PARTS}


def solids(q: Pose, skip: tuple[str, ...] = ()) -> list[tuple]:
    """[(key, side, kind, footprint in the world, z0, z1)] for the pose `q`; crossboards come
    as ('board', placed row).
    """
    out = []

    def to(g, f):
        return place(g, *q[f])

    for r in PLACED:
        if r["part"] in skip:
            continue
        g = PART[r["part"]]["outline"]
        if abs(r["t"][2]) > 0.5:
            z = sorted((r["origin"][2], r["origin"][2] + T * r["t"][2]))
            out.append(
                (
                    r["part"],
                    r["side"],
                    "wood",
                    to(
                        affine_transform(
                            g, [r["x"][0], r["y"][0], r["x"][1], r["y"][1], *r["origin"][:2]]
                        ),
                        r["frame"],
                    ),
                    *z,
                )
            )
        else:
            out.append((r["part"], 0, "board", r, None, None))
    for h in HARDWARE:
        if h["key"] in skip or not h["solids"]:
            continue
        for sd in h["sides"]:
            for p in h["position"]:
                for s in h["solids"]:
                    if "w" in s:
                        g = box(-s["w"] / 2, -s["h"] / 2, s["w"] / 2, s["h"] / 2)
                    elif s["shape"] == "hex":
                        g = Polygon(
                            [
                                pol(s["af"] / 2 / math.cos(math.pi / 6), k * math.pi / 3)
                                for k in range(6)
                            ]
                        )
                    elif "af" in s:
                        g = box(-s["af"] / 2, -s["af"] / 2, s["af"] / 2, s["af"] / 2)
                    else:
                        g = Point(0, 0).buffer(s["od"] / 2, 24)
                    if s.get("id"):
                        g = g.difference(Point(0, 0).buffer(s["id"] / 2, 24))
                    z = sorted((s["z0"] * (sd or 1), s["z1"] * (sd or 1)))
                    out.append(
                        (
                            h["key"],
                            sd,
                            "metal",
                            to(
                                translate(
                                    rotate(g, h["turn"], origin=(0, 0), use_radians=True), *p
                                ),
                                h["frame"],
                            ),
                            *z,
                        )
                    )
    return out


def board_at(r: dict[str, Any], z: float, q: Pose) -> Any:
    """A crossboard's cut at height z, in the world side view."""
    # which flat axis runs along z
    g = PART[r["part"]]["outline"]
    o, x, y, t = (np.array(r[k]) for k in ("origin", "x", "y", "t"))
    zx = abs(x[2]) > 0.5
    ln = LineString([(z, -900), (z, 900)]) if zx else LineString([(-900, z), (900, z)])
    c = ln.intersection(g)
    a = y if zx else x
    out = []
    for s in getattr(c, "geoms", [c]):
        if s.geom_type != "LineString" or s.is_empty:
            continue
        i = 1 if zx else 0
        lo, hi = sorted((s.coords[0][i], s.coords[-1][i]))
        pts = [o + a * lo, o + a * hi, o + a * hi + t * T, o + a * lo + t * T]
        out.append(Polygon([tuple(p[:2]) for p in pts]))
    return place(unary_union(out), *q[r["frame"]]) if out else Polygon()


__all__ = [
    "A0",
    "ANG_OPEN",
    "APEX",
    "ARCH_END",
    "AXIS",
    "A_S",
    "BELLY",
    "BETA",
    "BOTTLES",
    "BRIDGE",
    "BRIDGE_C",
    "B_S",
    "CARRY",
    "CHIN",
    "CLIP_RADIUS_MM",
    "CLIP_SHIFT_MM",
    "CR",
    "CR0",
    "CRANK",
    "C_GRIP_MM",
    "C_HOLE_MM",
    "D38",
    "DECANT",
    "DOG_FREE",
    "D_RATCHET",
    "ELB",
    "F6",
    "FL",
    "FLANGE_R",
    "FOOT",
    "GAUGE",
    "HARDWARE",
    "HB",
    "HEAD",
    "HEAD_OD",
    "HEEL_SEAT",
    "HW",
    "INNER_U",
    "KNOB",
    "KT",
    "LC",
    "LED",
    "LEGW",
    "NECKV",
    "NECK_R",
    "NP",
    "N_RATCHET",
    "OPEN",
    "PAN",
    "PANEL_U",
    "PARKED",
    "PART",
    "PARTS",
    "PAWL_R",
    "PAWL_TIP",
    "PE",
    "PIND",
    "PIN_A0",
    "PLACED",
    "PLG",
    "POST",
    "POST_S",
    "PQ",
    "RARM",
    "RED",
    "RP",
    "RROOT",
    "RTIP",
    "RV_U",
    "RW",
    "R_RATCHET",
    "S12",
    "SHIM",
    "SHIPPING",
    "SINK",
    "SIX",
    "STRAP",
    "STROKE",
    "TAIL",
    "TAIL_OPEN",
    "TILTS",
    "TOE",
    "TOE_S",
    "TOOTH_D",
    "Z1",
    "ZE",
    "ZIN",
    "ZOUT",
    "A",
    "B",
    "G",
    "H",
    "N",
    "P",
    "S",
    "Sinv",
    "T",
    "W",
    "Z",
    "arm_angle",
    "beam_poly",
    "blade",
    "board_at",
    "bottle_load",
    "decanter",
    "disc",
    "fold_pose",
    "header_side",
    "heel",
    "heel_u",
    "link_poly",
    "pawl_poly",
    "place",
    "pol",
    "pose",
    "prop_rib",
    "prop_sn",
    "rearv",
    "receiver",
    "rib_inner",
    "rib_poly",
    "sickle_poly",
    "slab",
    "solids",
    "solve",
    "statics",
    "tray",
    "wheel_poly",
    "world",
]
