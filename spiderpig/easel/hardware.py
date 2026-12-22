"""Purchased components. Dimensions are nominal, prices are per item used.

Each row describes one set of placements. A repeat with quantity zero shares
the purchase of a previous row. Axial coordinates are absolute on the right
and reflected on the left. The head envelopes include installation clearance.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

from .drive import (
    A_S,
    B_S,
    CRANK,
    HEAD_OD,
    KNOB,
    KT,
    PIN_A0,
    PIND,
    PINL,
    POST_S,
    RP,
    Z1,
)
from .frames import (
    CARBON,
    CRANK_FACE,
    CSK,
    DISC,
    DISC_A,
    DISC_B,
    DISC_C,
    RACE,
    RACE_FACE,
    ZIN,
    T,
    Z,
    pol,
)
from .stand import PAN, PLG, TAIL, H

Solid = tuple[str, float, float, dict[str, float]]
HARDWARE: list[dict[str, Any]] = []
# CLP-0312-1125 has a 9/64 cross-hole. Seat the 0.080 wire 0.4 mm
# outboard of its centre. Model the loop, check the leg sweep separately.
C_GRIP_MM = 0.906 * 25.4
C_HOLE_MM = 9 / 64 * 25.4
CLIP_SHIFT_MM = 0.4
CLIP_RADIUS_MM = 16.0
BD = "Bolt Depot"
SHIPPING = {
    "Ponoko": 18.0,
    BD: 11.0,
    "Grainger": 12.0,
    "Olander": 12.0,
    "Ziegler Bolt": 12.0,
    "Smooth Drag": 7.0,
    "Bearings Direct": 9.0,
    "SendCutSend": 0.0,
    "Walmart": 2.99,
    "PowerTye": 9.0,  # estimated ground, below their $99 free shipping threshold
}


def _u(n: str) -> str:
    return "https://boltdepot.com/Product-Details?product=" + n


def _hw(
    key: str,
    name: str,
    qty: int,
    price: float,
    kg: float,
    vendor: str,
    part: str = "",
    url: str = "estimate",
    frame: str | None = None,
    sides: tuple = (0,),
    at: Sequence = ((0, 0),),
    solids: Sequence[Solid] = (),
    material: str = "zinc plated steel",
    axis: tuple = (0, 0, 1),
    turn: float = 0.0,
    pack: int = 1,
    buy: int | None = None,
    pack_price: float | None = None,
    supply: bool = False,
    estimated: bool = False,
) -> None:
    """solids: rows (shape, z0, z1, dims) on `axis` through each xy of `at`, |z| on each of
    `sides`, squares turned by `turn`; qty and price are per machine and per piece.
    """
    s: list[dict[str, Any]] = [dict(shape=a, z0=b, z1=c, **d) for a, b, c, d in solids]
    m = max(s, key=lambda q: q["z1"] - q["z0"], default={})
    HARDWARE.append(
        {
            "key": key,
            "name": name,
            "qty": qty,
            "frame": frame,
            "sides": sides,
            "shape": m.get("shape"),
            "dimensions": {k: v for k, v in m.items() if k != "shape"},
            "position": [tuple(map(float, p)) for p in at],
            "axis": axis,
            "turn": turn,
            "solids": s,
            "material": material,
            "price": price,
            "pack_size": pack,
            "packs": qty if buy is None else buy,
            "pack_price": price if pack_price is None else pack_price,
            "supply": supply,
            "estimated": estimated,
            "shipping": SHIPPING.get(vendor, 0)
            if not any(h["vendor"] == vendor and h["qty"] for h in HARDWARE)
            else 0,
            "kg": kg,
            "vendor": vendor,
            "part_number": part,
            "source": url or "as its first entry",
        }
    )


def cyl(z0: float, z1: float, od: float) -> Solid:
    return ("cylinder", z0, z1, {"od": od})


def tube(z0: float, z1: float, od: float, id_: float) -> Solid:
    return ("tube", z0, z1, {"od": od, "id": id_})


def hexa(z0: float, z1: float, af: float, id_: float = 0.0) -> Solid:
    return ("hex", z0, z1, {"af": af, "id": id_})


def sq(z0: float, z1: float, af: float, id_: float = 0.0) -> Solid:
    return ("box", z0, z1, {"af": af, "id": id_})


ZE = Z["crank"][1]
# 3/8 bolt, 1/2 OD spacer, washer and thin nylock heights
D38, S12 = 9.525, 12.7
BOTH = (1, -1)
W = 1.65
NY = 7.1
ROOT = 7.50
ELEVATOR_YIELD = 248.0
POST_YIELD = 895.0
ROD_YIELD = 720.0
DISC_YIELD = 205.0  # annealed 304
HEAD = 3.6
NECK = 6.2
SPRING_FREE, SPRING_FLAT = 8 * 0.059 * 25.4, 8 * 0.040 * 25.4
SPRING_SET = 8 * 0.049 * 25.4
SPRING_LIMIT = 1846.0
POST_SEAT = Z["reaction"][1] + 0.1
POST_HEAD = POST_SEAT + W
JOURNAL = DISC_A + DISC
SPLINE = JOURNAL + 5.6
CAP = DISC_C + DISC
SPRINGS = CAP + W
LOCK = SPRINGS + SPRING_SET + W
END = LOCK + NY + 5.6
COUPLING_AF = 9 / 16 * 25.4
HEX_ID = 14.45
LASER_TOL = 0.127
BUSH = 0.25 * 25.4


def hex_bore(start: float, width: float, od: float) -> Solid:
    return ("tube", start, start + width, {"od": od, "hex_id": HEX_ID})


def elev(h: float, out: float, L: float) -> list[Solid]:
    """Head seats at h. Overall length includes the head and tapered underside."""
    top = h - HEAD * out
    end = top + L * out
    shoulder = h - 1.6 * out
    neck = h + NECK * out
    diameters = (HEAD_OD, 14.0) if out > 0 else (14.0, HEAD_OD)
    return [
        cyl(min(top, shoulder), max(top, shoulder), HEAD_OD),
        cyl(min(neck, end), max(neck, end), D38),
        sq(min(h, neck), max(h, neck), D38),
        ("cone", min(shoulder, h), max(shoulder, h), {"od": diameters[0], "od2": diameters[1]}),
    ]


# bolts and nuts
_hw(
    "bolt_A",
    "elevator bolt 3/8-16 x 2-1/2 trimmed to 2-1/4 overall (arm axle)",
    2,
    0.83,
    0.044,
    BD,
    "14865",
    _u("14865"),
    "stand",
    BOTH,
    (A_S,),
    elev(ZIN, 1, 57.15),
)
_hw(
    "bolt_K",
    "elevator bolt 3/8-16 x 2-1/2 trimmed to 2-1/4 overall (link pin)",
    2,
    0.83,
    0.044,
    BD,
    "14865",
    _u("14865"),
    "tray",
    BOTH,
    (KT,),
    elev(Z["rib2"][0], 1, 57.15),
)
_hw(
    "bolt_H",
    "elevator bolt 3/8-16 x 1-1/4 (prop hinge, prop tail)",
    4,
    0.53,
    0.028,
    BD,
    "14861",
    _u("14861"),
    "stand",
    BOTH,
    (H,),
    elev(Z["plate"][0], 1, 31.75),
)
_hw(
    "bolt_tail",
    "  its places on the prop tail",
    0,
    0,
    0,
    BD,
    "14861",
    "",
    "prop",
    BOTH,
    ((-TAIL, 0),),
    elev(Z["plate"][0] - 0.2, 1, 31.75),
)
_hw(
    "bolt_P",
    "hex bolt 3/8-16 x 1-3/4 (lip pivot)",
    2,
    0.26,
    0.034,
    BD,
    "221",
    _u("221"),
    "stand",
    BOTH,
    ((0, 0),),
    [hexa(91.6, 97.7, 14.3), cyl(97.7, 142.15, D38)],
)
_hw(
    "bolt_post",
    "hex bolt 3/8-16 x 3 (reaction post), SAE grade 8, grind head to 4.5 mm",
    1,
    0.84,
    0.043,
    BD,
    "621",
    _u("621"),
    "stand",
    (1,),
    (POST_S,),
    [hexa(POST_HEAD, POST_HEAD + 4.5, 14.3), cyl(POST_HEAD - 76.2, POST_HEAD, D38)],
)
_hw(
    "bolt_left",
    "hex bolt 3/8-16 x 2-3/4 (left shaft end), grade 5",
    1,
    0.60,
    0.046,
    BD,
    "14999",
    _u("14999"),
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(165.5, 171.6, 14.3), cyl(95.65, 165.5, D38)],
)
_hw(
    "nylock",
    "thin nylock 3/8-16 (A, K, H, tail, P, post, spring pack)",
    12,
    0.08,
    0.006,
    BD,
    "18199",
    _u("18199"),
    "stand",
    BOTH,
    (A_S,),
    [hexa(157.70, 157.70 + NY, 14.3, D38)],
)
_hw(
    "nylock_K",
    "  its places on K",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "tray",
    BOTH,
    (KT,),
    [hexa(143.65, 143.65 + NY, 14.3, D38)],
)
_hw(
    "nylock_H",
    "  its places on H",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "stand",
    BOTH,
    (H,),
    [hexa(140.30, 140.30 + NY, 14.3, D38)],
)
_hw(
    "nylock_tail",
    "  its places on the prop tail",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "prop",
    BOTH,
    ((-TAIL, 0),),
    [hexa(140.30, 140.30 + NY, 14.3, D38)],
)
_hw(
    "nylock_P",
    "  its places on P",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "stand",
    BOTH,
    ((0, 0),),
    [hexa(132.45, 132.45 + NY, 14.3, D38)],
)
_hw(
    "nylock_post",
    "  its place on the reaction post",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "stand",
    (1,),
    (POST_S,),
    [hexa(116.75 - NY, 116.75, 14.3, D38)],
)
_hw(
    "rod",
    "B7 threaded rod 3/8-16 x 3 ft. Dry assemble, springs set. Measure from coupling mouth "
    "facing the centre to the outer face of the last pack jam nut. Add 21.5 mm, cut to ±0.5 mm, "
    "chamfer both ends ≤1 mm, leave 3.5 ±0.5 mm proud of the pack nut",
    1,
    7.63,
    round(0.137 * (END + 3.5 + 86.15) / 307.45, 5),
    BD,
    "23749",
    _u("23749"),
    "pinion",
    (1,),
    ((0, 0),),
    [cyl(-86.15, END + 3.5, D38)],
)
_hw(
    "coupling",
    "coupling nut 3/8-16 x 1-3/4, gauge 44–45 mm",
    1,
    1.08,
    0.045,
    BD,
    "12116",
    _u("12116"),
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(68.15, 112.6, COUPLING_AF, D38)],
)
_hw(
    "nut_in",
    "hex nut 3/8-16 (inside the right plate)",
    1,
    0.1,
    0.0076,  # 14.3 AF hex less tapped bore, 8.3 mm thick
    BD,
    "2650",
    _u("2650"),
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(104.3, 112.6, 14.3, D38)],
)
_hw(
    "jam",
    "jam nut 3/8-16 (disc A, spring lock, left coupling)",
    3,
    0.06,
    0.0052,  # same section as full nut, 5.6 mm thick
    BD,
    "2662",
    _u("2662"),
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(JOURNAL, SPLINE, 14.3, D38), hexa(LOCK + NY, END, 14.3, D38)],
)
_hw(
    "nylock_pack",
    "  spring setting",
    0,
    0,
    0,
    BD,
    "18199",
    "",
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(LOCK, LOCK + NY, 14.3, D38)],
)
_hw(
    "spline",
    "Coupling nut 3/8-16 x 1-3/4, 9/16 AF. Cut 1 mm below C, Permatex 27100, jam at 20 N m",
    1,
    1.08,
    round(0.045 * (CAP - 1 - SPLINE) / 44.45, 5),
    BD,
    "12116",
    _u("12116"),
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(SPLINE, CAP - 1, COUPLING_AF, D38)],
)
# The $39 minimum covers five discs (one A and four B/C) and two bushes.
_hw(
    "disc_A",
    "304 disc A, OD 44.8, bore 9.7 x .125 in, bond to flange",
    1,
    39,
    0.03816,
    "SendCutSend",
    "custom A",
    "https://sendcutsend.com/",
    "pinion",
    (1,),
    ((0, 0),),
    [tube(DISC_A, JOURNAL, 44.8, 9.7)],
    "304 stainless steel",
    estimated=True,
)
_hw(
    "disc_BC",
    "304 discs B/C, OD 44, hex 14.45 AF x .125 in, including two spares. "
    "Allow at most 1 mm free turn at the rim on the coupling. Otherwise fit a spare "
    "or bed the hex in epoxy on the waxed coupling",
    2,
    0,
    0.03405,
    "SendCutSend",
    "custom B/C",
    "https://sendcutsend.com/",
    "pinion",
    (1,),
    ((0, 0),),
    [hex_bore(z, DISC, 44) for z in (DISC_B, DISC_C)],
    "304 stainless steel",
    buy=4,
)
_hw(
    "bush",
    "Mild steel bushes OD 24.75, hex 14.45 AF x .250 in, as cut (too small for shop deburring). "
    "File both edges and sand the OD until each turns freely in the race by hand",
    2,
    0,
    0.01497,
    "SendCutSend",
    "custom bush",
    "https://sendcutsend.com/",
    "pinion",
    (1,),
    ((0, 0),),
    [hex_bore(z, BUSH, 24.75) for z in ((SPLINE + DISC_B - BUSH) / 2, ZE - (T + BUSH) / 2)],
    "mild steel",
)
_hw(
    "sprag",
    "CSK25 one-way bearing, 25 x 52 x 15. Confirm a plain bore before ordering. "
    "If supplied with an inner keyway, mask and fill it flush with epoxy "
    "before bonding the race washer",
    1,
    29.81,
    0.14,
    "Bearings Direct",
    "CSK25",
    "https://bearingsdirect.com/csk25-one-way-clutch-overrunning-keyway-bearing-nss25/",
    "stand",
    (1,),
    (B_S,),
    [tube(CSK, CSK + RACE, 52, 25)],
    "bearing steel",
)
_hw(
    "carbon",
    "Carbontex 0.76 mm, 4 x 7.5 in sheet. Race pair 27.2 x 31, crank pair 32.0 x 42.0",
    4,
    26 / 4,
    round(math.pi / 8 * sum(b**2 - a**2 for a, b in (RACE_FACE, CRANK_FACE)) * CARBON * 1.6e-6, 5),
    "Smooth Drag",
    "Carbontex .030",
    "https://smoothdrag.com/",
    "stand",
    (1,),
    (B_S,),
    [tube(z, z + CARBON, *RACE_FACE[::-1]) for z in (JOURNAL, CSK + RACE)],
    "carbon",
    buy=1,
    pack=4,
    pack_price=26,
)
_hw(
    "carbon_crank",
    "  pair bonded to crank",
    0,
    0,
    0,
    "Smooth Drag",
    "Carbontex .030",
    "",
    "crank",
    (1,),
    ((0, 0),),
    [tube(z, z + CARBON, *CRANK_FACE[::-1]) for z in (DISC_B + DISC, ZE)],
    "carbon",
)
_hw(
    "jam_left",
    "  one of them, tight against the coupling's inner end, so the load cannot screw the "
    "coupling in "
    "along the rod",
    0,
    0,
    0,
    BD,
    "2662",
    "",
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(62.55, 68.15, 14.3, D38)],
)
_hw(
    "fender2_left",
    "Fender washer 3/8 x 2, finish to 1.6 mm (left bolt)",
    1,
    0.35,
    0.024,
    BD,
    "7631",
    _u("7631"),
    "pinion",
    (-1,),
    ((0, 0),),
    [tube(163.9, 165.5, 50.8, 10.3)],
)
_hw(
    "dowel",
    "dowel pin 3/16 x 1-1/8, hardened",
    14,
    0.337,
    0.004,
    "Olander",
    "18R112DOWA",
    "https://www.olander.com/items/18R112DOWA",
    "pinion",
    BOTH,
    [tuple(pol(RP, PIN_A0 + 2 * math.pi * i / Z1)) for i in range(Z1)],
    [cyl(134.11, 134.11 + PINL, PIND)],
    "hardened steel",
    buy=15,
)
# spacers and washers
_hw(
    "sp34",
    "4130 tube .500 OD x .384 ID x 12 in for all sleeves, finish OD to 12.70 mm. "
    "Cut 3/4 long (shaft, lip, post, axle). Shorten lip by measured bolt shortage, "
    "post to 0.10 mm arm play, "
    "lip also by excess washer thickness",
    7,
    0.695625,
    0.008,
    "Grainger",
    "786HZ0",
    "https://www.grainger.com/product/Alloy-Steel-Round-Tube-4130-786HZ0",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(112.6, 131.65, S12, 9.6)],
    buy=2,
    pack_price=11.13,
)
_hw(
    "sp34_P",
    "  two of them at the lip, face to suit SAE washers",
    0,
    0,
    0,
    "Grainger",
    "786HZ0",
    "",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(99.35, 118.4, S12, 9.6)],
)
_hw(
    "sp34_post",
    "  one plus one 1 in spacer on the reaction post",
    0,
    0,
    0,
    "Grainger",
    "786HZ0",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(135.65, POST_SEAT, S12, 9.6)],
)
_hw(
    "sp34_A",
    "  two at A",
    0,
    0,
    0,
    "Grainger",
    "786HZ0",
    "",
    "stand",
    BOTH,
    (A_S,),
    [tube(137.0, 156.05, S12, 9.6)],
)
_hw(
    "sp1",
    "4130 tube as above, 1 long (K, post)",
    3,
    0.9275,
    0.011,
    "Grainger",
    "786HZ0",
    "https://www.grainger.com/product/Alloy-Steel-Round-Tube-4130-786HZ0",
    "tray",
    BOTH,
    (KT,),
    [tube(116.6, 142.0, S12, 9.6)],
    buy=0,
    pack_price=0,
)
_hw(
    "sp54",
    "4130 tube as above, 32.25 mm including extension (pinion hubs)",
    2,
    1.1776329,
    0.014,
    "Grainger",
    "786HZ0",
    "https://www.grainger.com/product/Alloy-Steel-Round-Tube-4130-786HZ0",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(131.65, 163.9, S12, 9.6)],
    buy=0,
    pack_price=0,
)
_hw(
    "ny58",
    "nylon spacer 3/8 plus 8 thin washers, finish to 15.875 mm (K, post)",
    3,
    1.01,
    0.003,
    BD,
    "13769",
    _u("13769"),
    "tray",
    BOTH,
    (KT,),
    [tube(116.6, 132.475, 19.05, 12.9)],
    "nylon",
)
_hw(
    "ny58_post",
    "  one of them on the reaction post",
    0,
    0,
    0,
    BD,
    "13769",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(135.65, 151.525, 19.05, 12.9)],
    "nylon",
)
_hw(
    "ny12",
    "nylon spacer 3/8 plus 4 thin washers, finish to 12.7 mm (post)",
    1,
    1.01,
    0.002,
    BD,
    "13769",
    _u("13769"),
    "stand",
    (1,),
    (POST_S,),
    [tube(151.525, 164.225, 19.05, 12.9)],
    "nylon",
)
_hw(
    "ny_post",
    "Nylon spacer, bore 12.9 x OD 19.05, trim to centre reaction arm",
    1,
    1.01,
    0.0009,
    BD,
    "13769",
    _u("13769"),
    "stand",
    (1,),
    (POST_S,),
    [tube(167.0634, Z["reaction"][0], 19.05, 12.9)],
    "nylon",
)
_hw(
    "ny18",
    "nylon spacer 3/8 cut to 1/8 long (A)",
    2,
    1.01,
    0.002,
    BD,
    "13769",
    _u("13769"),
    "stand",
    BOTH,
    (A_S,),
    [tube(137.0, 140.175, 19.05, 12.9)],
    "nylon",
)
_hw(
    "nyw",
    "nylon washers 1/2 ID, .032 thick including 28 spacer fillers (P, K, A, shaft, post)",
    77,  # 28 fillers, 30 at P, 6 each A/K, 3 post and 4 shaft
    0.069,
    0.00015,  # Ø19.05 × 12.9 × .8128 nylon, 1.15 g/cm³
    "Olander",
    "FWN-50-750-032",
    "https://www.olander.com/items/FWN-50-750-032",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(99.35, 106.6652, 19.05, 12.9), tube(113.5232, 118.4, 19.05, 12.9)],
    "nylon",
    buy=140,
)
_hw(
    "nyw_K",
    "  their places at K",
    0,
    0,
    0,
    "Olander",
    "FWN-50-750-032",
    "",
    "tray",
    BOTH,
    (KT,),
    [tube(132.475, 134.9134, 19.05, 12.9)],
    "nylon",
)
_hw(
    "nyw_A",
    "  their places at A",
    0,
    0,
    0,
    "Olander",
    "FWN-50-750-032",
    "",
    "stand",
    BOTH,
    (A_S,),
    [tube(140.175, 142.6134, 19.05, 12.9)],
    "nylon",
)
_hw(
    "nyw_post",
    "  their places on the reaction post",
    0,
    0,
    0,
    "Olander",
    "FWN-50-750-032",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(164.225, 166.6634, 19.05, 12.9)],
    "nylon",
)
_hw(
    "nyw_B",
    "  assembled packs on shaft, including fine shims",
    0,
    0,
    0,
    "Olander",
    "FWN-50-750-032",
    "",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(130.8, 132.7, 19.05, 12.9)],
    "nylon",
)
_hw(
    "fine_post",
    "0.10 mm shims 13 ID x 19 OD, five 1 × 6 in strips. "
    "Shim B to 1.9 ±0.05 each side, 0.4 total play. "
    "Shim under post spacer to centre arm on race",
    10,
    0.266,
    0.00012,
    "Walmart",
    "20093853072",
    "https://www.walmart.com/ip/20093853072",
    frame="stand",
    sides=(1,),
    at=(POST_S,),
    solids=[tube(166.6634, 167.0634, 19, 13)],
    buy=1,
    pack=35,
    pack_price=9.31,
)
_hw(
    "fender1",
    "fender washer 3/8 x 1-1/4, finish to 1.6 mm (K, post)",
    6,
    0.19,
    0.009,
    BD,
    "2970",
    _u("2970"),
    "tray",
    BOTH,
    (KT,),
    [tube(113.4, 116.6, 31.75, 10.3)],
)
_hw(
    "fender1_post",
    "  two of them on the reaction post",
    0,
    0,
    0,
    BD,
    "2970",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(130.8, 134.0, 31.75, 10.3)],
)
_hw(
    "washer",
    "washer 3/8 SAE (A, K, H, tail, P, post, springs)",
    21,
    0.06,
    0.00324,  # Ø20.6 × 10.3 × 1.65 SAE steel, 7.85 g/cm³
    BD,
    "2978",
    _u("2978"),
    "stand",
    BOTH,
    (A_S,),
    [tube(156.05, 157.70, 20.6, 10.3)],
)
_hw(
    "washer_K",
    "  at K",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "tray",
    BOTH,
    (KT,),
    [tube(142.0, 143.65, 20.6, 10.3)],
)
_hw(
    "washer_H",
    "  at H, both sides of the prop",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "stand",
    BOTH,
    (H,),
    [tube(130.8, 132.45, 20.6, 10.3), tube(138.65, 140.30, 20.6, 10.3)],
)
_hw(
    "washer_tail",
    "  at the prop tail",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "prop",
    BOTH,
    ((-TAIL, 0),),
    [tube(130.8, 132.45, 20.6, 10.3), tube(138.65, 140.30, 20.6, 10.3)],
)
_hw(
    "washer_P",
    "  at P",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(130.8, 132.45, 20.6, 10.3), tube(97.7, 99.35, 20.6, 10.3)],
)
_hw(
    "washer_post",
    "  on the reaction post, both ends",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "stand",
    (1,),
    (POST_S,),
    [
        tube(134.0, 135.65, 20.6, 10.3),
        tube(POST_SEAT, POST_HEAD, 20.6, 10.3),
        tube(116.75, 118.4, 20.6, 10.3),
    ],
)
_hw(
    "belleville",
    "302 Belleville 3/8, four opposed pairs in series, set crank slip by 39 N pull",
    8,
    2.652,
    0.003,
    "Olander",
    "B0750-040S",
    "https://www.olander.com/items/B0750-040S",
    "pinion",
    (1,),
    ((0, 0),),
    [
        (
            "tube",
            SPRINGS + i * SPRING_SET / 8,
            SPRINGS + (i + 1) * SPRING_SET / 8,
            {"od": 19.05, "id": 9.652, "rise": (-1) ** i * (SPRING_SET - SPRING_FLAT) / 8},
        )
        for i in range(8)
    ],
    "302 stainless steel",
)
_hw(
    "washer_pack",
    "  spring seats",
    0,
    0,
    0,
    BD,
    "2978",
    "",
    "pinion",
    (1,),
    ((0, 0),),
    [tube(CAP, SPRINGS, 20.6, 10.3), tube(LOCK - W, LOCK, 20.6, 10.3)],
)
# pins, knob
_hw(
    "pin_C",
    "clevis pin 5/16 x 1-1/8, head underside to hole centre 22.8-23.5 mm (C)",
    2,
    0.39,
    0.0122,
    "Ziegler Bolt",
    "31N112PCL",
    "https://www.zieglerbolt.com/fasteners/pins/clevis-pins/5-16-x-1-1-8-oal-906-el-clevis-pin-plain",
    "link",
    BOTH,
    ((0, 0),),
    [cyl(132.36, 134.9, 11.28), cyl(134.9, 163.475, 7.90)],
    "plain steel",
)
_hw(
    "shim_C",
    "5/16 SAE washer finished to 15.9 OD x 1 mm (C)",
    2,
    0.05,
    0.001,
    BD,
    "2977",
    _u("2977"),
    "link",
    BOTH,
    ((0, 0),),
    [tube(155.9, 156.9, 15.9, 8.4)],
)
_hw(
    "pin_lock",
    "push-button ring pin 1/4 x 3/4 grip with tether (prop lock, left, pushed in from outside)",
    1,
    20.51,
    0.012,
    "Grainger",
    "410F19",
    "https://www.grainger.com/product/Quick-Release-Pin-Ring-Handle-410F19",
    "prop",
    (-1,),
    ((-PLG, 0),),
    [cyl(138.65, 144.0, 12.0), cyl(116.0, 138.65, 6.35)],
)
_hw(
    "clip",
    "hitch clip (C pins)",
    2,
    0.12,
    0.002,
    BD,
    "27196",
    _u("27196"),
    "link",
    BOTH,
    ((0, 0),),
    [tube(157.2964, 159.3284, 14.0, 7.9)],
    "spring steel",
)
_hw(
    "knob",
    "plastic ball knob 1-1/4 with 1/4-20 insert, black, 20 g at most",
    1,
    0.72,
    0.020,
    "Grainger",
    "3GDD8",
    "https://www.grainger.com/product/INNOVATIVE-COMPONENTS-Hand-Knob-Ball-3GDD8",
    "crank",
    (1,),
    ((CRANK, 0),),
    [tube(ZE + 1.6, ZE + 1.6 + KNOB, KNOB, 6.4)],
    "plastic, painted",
)
_hw(
    "knob_bolt",
    "hex bolt 1/4-20 x 1 (knob; its shank turns in the crank)",
    1,
    0.09,
    0.009,
    BD,
    "195",
    _u("195"),
    "crank",
    (1,),
    ((CRANK, 0),),
    [
        hexa(ZE - 12.1, ZE - 7.8, 11.1),
        tube(ZE - 7.8, ZE - 6.2, 15.9, 6.6),
        cyl(ZE - 7.8, ZE + 17.6, 6.35),
        tube(ZE, ZE + 1.6, 15.9, 6.6),
    ],
)
# soft goods
_hw(
    "light",
    "rechargeable light bar, 200 x 14 x 8 mm or near",
    1,
    4.79,
    0.075,
    "Walmart",
    "20841407354",
    "https://www.walmart.com/ip/20841407354",
    "tray",
    (0,),
    ((71.6, -42.0),),
    [("box", -100.0, 100.0, {"w": 14.0, "h": 8.0})],
    "aluminium",
)
_hw(
    "strap",
    "Black 1 in × 4 ft cam buckle, closed loop 6–24 in, 200 lb working limit, 600 lb break. "
    "Proof for one hour at 1.5×, verify ≤5% extension, ≤2 mm web and "
    "50 × 35 × 18 mm cam envelope before use. Shipping estimated",
    2,
    8.99 / 2,
    0.0905,  # PowerTye lists 181 g/pair
    "PowerTye",
    "45004-2",
    "https://www.powertye.com/products/1in-4ft-cam-buckle-lashing-straps?variant=40970253697133",
    "tray",
    at=((155, 5), (453, 40)),
    material="webbing and metal",
    pack=2,
    buy=1,
    pack_price=8.99,
)
_hw(
    "pads",
    "rubber rest pads, cut to 10 × 12.4 × 5 mm under the ribs",
    2,
    1.079,
    0.0015,
    "Walmart",
    "20006217013",
    "https://www.walmart.com/ip/20006217013",
    "stand",
    BOTH,
    ((420, PAN[1] + 2.5),),
    [("box", 101.0, 113.4, {"w": 10.0, "h": 5.0})],
    "rubber",
    buy=1,
    pack=10,
    pack_price=10.79,
)
_hw(
    "feet",
    "stick-on rubber feet: toes, rear feet, chins",
    6,
    1.079,
    0.002,
    "Walmart",
    "20006217013",
    "https://www.walmart.com/ip/20006217013",
    "stand",
    material="rubber",
    buy=0,
    pack=10,
    pack_price=0,
)
_hw(
    "cork",
    "cork sheet 2 mm, V's and heel board",
    1,
    10.59,
    0.020,
    "Walmart",
    "19229566802",
    "https://www.walmart.com/ip/19229566802",
    "tray",
    material="cork",
)
_hw(
    "loops",
    "elastic loops (park the lift-out V and tie the light bar)",
    4,
    0.0772222,
    0.001,
    "Walmart",
    "10320282",
    "https://www.walmart.com/ip/10320282",
    "stand",
    material="elastic",
    buy=1,
    pack=36,
    pack_price=2.78,
)
_hw(
    "glue",
    "wood glue 4 oz",
    1,
    3.48,
    0.050,
    "Walmart",
    "46356954",
    "https://www.walmart.com/ip/46356954",
    material="consumables",
    supply=True,
)
_hw("knob_washers", "1/4 SAE washers, knob", 2, 0.05, 0, BD, "2976", _u("2976"))
_hw(
    "epoxy",
    "Gorilla clear two-part epoxy, .85 fl oz",
    1,
    6.78,
    0,
    "Walmart",
    "46356949",
    "https://www.walmart.com/ip/46356949",
    supply=True,
)
_hw(
    "threadlocker",
    "Permatex 27100 high-strength red, 6 mL, spline thread only. Allow 24 h cure on zinc",
    1,
    7.00,
    0,
    "Walmart",
    "19868954",
    "https://www.walmart.com/ip/19868954",
    supply=True,
)
_hw(
    "stain",
    "Minwax dark walnut half pint",
    1,
    8.48,
    0,
    "Walmart",
    "17300047",
    "https://www.walmart.com/ip/17300047",
    supply=True,
)
_hw(
    "wax",
    "Minwax natural paste wax 1 lb",
    1,
    17.89,
    0,
    "Walmart",
    "21469752",
    "https://www.walmart.com/ip/21469752",
    supply=True,
)
for item in HARDWARE:
    key = item["key"]
    if key in {"bolt_A", "bolt_K", "bolt_H", "bolt_tail"}:
        item["material"] = "low-carbon steel, 248 MPa assumed yield"
    elif key == "bolt_post":
        item["material"] = "SAE grade 8 steel, 895 MPa yield"
    elif key == "rod":
        item["material"] = "ASTM A193 B7 steel, 720 MPa yield"
    elif item["supply"]:
        item["material"] = "consumables"
    elif item["part_number"] == "786HZ0":
        item["material"] = "4130 steel"
    elif key in {"pin_lock", "fine_post"}:
        item["material"] = "304 stainless steel"
    elif key in {"pin_C", "dowel"}:
        item["material"] += (
            ", 248 MPa assumed yield" if key == "pin_C" else ", 390 MPa assumed yield"
        )
