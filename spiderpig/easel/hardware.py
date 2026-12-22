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
    CR0,
    CRANK,
    DOG_FREE,
    ELB,
    FING_TOUCH,
    HEAD_OD,
    KNOB,
    KT,
    PIN_A0,
    PIND,
    PINL,
    POST_S,
    RP,
    SHIM,
    WEIGHT,
    Z1,
)
from .frames import ZIN, Sinv, Z, pol
from .stand import PAN, PLG, TAIL, H

Solid = tuple[str, float, float, dict[str, float]]
HARDWARE: list[dict[str, Any]] = []
# CLP-0312-1125 has a 9/64 cross-hole. Seat the 0.080 wire 0.4 mm
# outboard of its centre. Model the loop, check the leg sweep separately.
C_GRIP_MM = 0.906 * 25.4
C_HOLE_MM = 9 / 64 * 25.4
CLIP_SHIFT_MM = 0.4
CLIP_RADIUS_MM = 16.0
BD, HD, AZ = "Bolt Depot", "Home Depot", "Amazon"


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


ZE = Z["crank"][1]  # the elbow's bought parts stack from here
# 3/8 bolt, 1/2 OD spacer, washer and thin nylock heights
D38, S12 = 9.525, 12.7
BOTH = (1, -1)
W = 1.6
NY = 5.6


# flat-headed elevator bolt from face h
def elev(h: float, out: float, L: float) -> list[Solid]:
    return [
        cyl(h - 3.6 * out, h, HEAD_OD) if out > 0 else cyl(h, h + 3.6, HEAD_OD),
        cyl(min(h, h + out * L), max(h, h + out * L), D38),
    ]


# bolts and nuts
_hw(
    "bolt_A",
    "elevator bolt 3/8-16 x 2 (arm axle, link pin)",
    2,
    0.70,
    0.040,
    BD,
    "14864",
    _u("14864"),
    "stand",
    BOTH,
    (A_S,),
    elev(ZIN, 1, 50.8),
)
_hw(
    "bolt_K",
    "elevator bolt 3/8-16 x 2 (link pin)",
    2,
    0.70,
    0.040,
    BD,
    "14864",
    _u("14864"),
    "tray",
    BOTH,
    (KT,),
    elev(Z["rib2"][0], 1, 50.8),
)
_hw(
    "bolt_H",
    "elevator bolt 3/8-16 x 1-1/4 (prop hinge, prop tail, pawl's weight)",
    5,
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
    _u("14861"),
    "prop",
    BOTH,
    ((-TAIL, 0),),
    elev(Z["plate"][0] - 0.2, 1, 31.75),
)
_hw(
    "bolt_weight",
    "  its place on the pawl's tail",
    0,
    0,
    0,
    BD,
    "14861",
    _u("14861"),
    "stand",
    (1,),
    (Sinv(WEIGHT),),
    [*elev(Z["pawl"][1], -1, 31.75), hexa(161.5, 167.1, 14.3, D38)],
)
_hw(
    "bolt_elbow",
    "elevator bolt 3/8-16 x 2 (crank elbow)",
    1,
    0.70,
    0.040,
    BD,
    "14864",
    _u("14864"),
    "crank",
    (1,),
    ((ELB, 0),),
    elev(Z["hub"][0], 1, 50.8),
)
_hw(
    "bolt_P",
    "hex bolt 3/8-16 x 1-3/4 (lip pivot)",
    2,
    0.28,
    0.034,
    BD,
    "",
    "estimate",
    "stand",
    BOTH,
    ((0, 0),),
    [hexa(91.6, 97.7, 14.3), cyl(97.7, 142.15, D38)],
)
_hw(
    "bolt_post",
    "hex bolt 3/8-16 x 2-3/4 (pawl post)",
    1,
    0.40,
    0.043,
    BD,
    "",
    "estimate",
    "stand",
    (1,),
    (POST_S,),
    [hexa(175.3, 181.4, 14.3), cyl(105.45, 175.3, D38)],
)
_hw(
    "bolt_left",
    "hex bolt 3/8-16 x 2-1/2 (left shaft end)",
    1,
    0.40,
    0.043,
    BD,
    "224",
    "estimate",
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(165.5, 171.6, 14.3), cyl(102.0, 165.5, D38)],
)
_hw(
    "nylock",
    "thin nylock 3/8-16 (A, K, H, tail, P, post, elbow, pawl)",
    13,
    0.08,
    0.006,
    BD,
    "18199",
    _u("18199"),
    "stand",
    BOTH,
    (A_S,),
    [hexa(157.8, 157.8 + NY, 14.3, D38)],
)
_hw(
    "nylock_K",
    "  its places on K",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "tray",
    BOTH,
    (KT,),
    [hexa(143.6, 143.6 + NY, 14.3, D38)],
)
_hw(
    "nylock_H",
    "  its places on H",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "stand",
    BOTH,
    (H,),
    [hexa(140.2, 140.2 + NY, 14.3, D38)],
)
_hw(
    "nylock_tail",
    "  its places on the prop tail",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "prop",
    BOTH,
    ((-TAIL, 0),),
    [hexa(140.2, 140.2 + NY, 14.3, D38)],
)
_hw(
    "nylock_P",
    "  its places on P",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "stand",
    BOTH,
    ((0, 0),),
    [hexa(132.4, 132.4 + NY, 14.3, D38)],
)
_hw(
    "nylock_post",
    "  its place on the pawl post",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "stand",
    (1,),
    (POST_S,),
    [hexa(111.2, 116.8, 14.3, D38)],
)
_hw(
    "nylock_elbow",
    "  its place on the elbow",
    0,
    0,
    0,
    BD,
    "18199",
    _u("18199"),
    "crank",
    (1,),
    ((ELB, 0),),
    [hexa(ZE + 18.1, ZE + 18.1 + NY, 14.3, D38)],
)
# shaft
_hw(
    "rod",
    "threaded rod 3/8-16 x 1 ft, uncut",
    1,
    1.60,
    0.135,
    BD,
    "23637",
    "https://boltdepot.com/Threaded_rod_Zinc_plated_steel_3_8-16",
    "pinion",
    (1,),
    ((0, 0),),
    [cyl(-94.3, 210.5, D38)],
)
_hw(
    "coupling",
    "coupling nut 3/8-16 x 1-3/4",
    1,
    1.08,
    0.045,
    BD,
    "12116",
    "estimate",
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(68.15, 112.6, 15.9, D38)],
)
_hw(
    "nut_in",
    "hex nut 3/8-16 (inside the right plate)",
    1,
    0.10,
    0.011,
    BD,
    "2650",
    "estimate",
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(104.3, 112.6, 14.3, D38)],
)
_hw(
    "jam",
    "jam nut 3/8-16 (ratchet journal, two on the finger, one locking the coupling)",
    4,
    0.06,
    0.007,
    BD,
    "2662",
    "estimate",
    "pinion",
    (1,),
    ((0, 0),),
    [hexa(167.1, 172.7, 14.3, D38), hexa(190.7, 196.3, 14.3, D38), hexa(204.4, 210.0, 14.3, D38)],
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
    "estimate",
    "pinion",
    (-1,),
    ((0, 0),),
    [hexa(62.55, 68.15, 14.3, D38)],
)
_hw(
    "sqnut",
    "square nut 3/8-16 (crank hub)",
    1,
    0.19,
    0.011,
    BD,
    "7312",
    _u("7312"),
    "crank",
    (1,),
    ((0, 0),),
    [sq(178.66, 186.96, 15.9, D38)],
)
_hw(
    "sqnut2",
    "square nut 3/8-16 (finger)",
    1,
    0.19,
    0.011,
    BD,
    "7312",
    _u("7312"),
    "pinion",
    (1,),
    ((0, 0),),
    [sq(196.3, 204.4, 15.9, D38)],
    turn=CR0 + FING_TOUCH + DOG_FREE,
)
_hw(
    "fender2",
    "fender washer 3/8 x 2 (hub and left bolt)",
    2,
    0.35,
    0.024,
    BD,
    "7631",
    _u("7631"),
    "crank",
    (1,),
    ((0, 0),),
    [tube(177.06, 178.66, 50.8, 10.3)],
)
_hw(
    "uss34",
    "USS washer 3/4, 2 in OD, 13/16 bore (outer brake face; its bore clears the journal nut), "
    "epoxied under the hub",
    1,
    0.45,
    0.050,
    BD,
    "",
    "estimate",
    "crank",
    (1,),
    ((0, 0),),
    [tube(173.3, 177.06, 50.8, 20.6)],
)
_hw(
    "brake_face",
    "heavy fender 3/8 x 2 x 1/8 (inner brake face)",
    1,
    1.0,
    0.048,
    "The Nutty Company",
    "",
    "https://www.nutty.com/washers/heavy-fender-washers/",
    "pinion",
    (1,),
    ((0, 0),),
    [tube(163.9, 167.1, 50.8, 10.3)],
)
_hw(
    "fender2_left",
    "  one of them, left",
    0,
    0,
    0,
    BD,
    "7631",
    _u("7631"),
    "pinion",
    (-1,),
    ((0, 0),),
    [tube(163.9, 165.5, 50.8, 10.3)],
)
_hw(
    "sae58",
    "SAE washer 5/8 (ratchet journal round the jam nut)",
    1,
    0.15,
    0.010,
    BD,
    "",
    "estimate",
    "pinion",
    (1,),
    ((0, 0),),
    [tube(167.5, 169.9, 33.3, 17.0)],
)
_hw(
    "dowel",
    "dowel pin 3/16 x 1-1/8, hardened",
    14,
    0.25,
    0.004,
    AZ,
    "",
    "estimate",
    "pinion",
    BOTH,
    [tuple(pol(RP, PIN_A0 + 2 * math.pi * i / Z1)) for i in range(Z1)],
    [cyl(134.11, 134.11 + PINL, PIND)],
    "hardened steel",
)
# spacers and washers
_hw(
    "sp34",
    "steel spacer 1/2 OD, 3/8 ID, 3/4 long (shaft, lip, post)",
    6,
    0.88,
    0.008,
    HD,
    "Hillman 59364",
    "https://www.homedepot.com/b/Hardware-Fasteners-Spacers/N-5yc1vZc2fd",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(112.6, 131.65, S12, 9.6)],
)
_hw(
    "sp34_P",
    "  two of them at the lip",
    0,
    0,
    0,
    HD,
    "",
    "",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(99.35, 118.4, S12, 9.6)],
)
_hw(
    "sp34_post",
    "  two of them on the pawl post",
    0,
    0,
    0,
    HD,
    "",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(135.6, 173.7, S12, 9.6)],
)
_hw(
    "sp1",
    "steel spacer 1/2 OD, 3/8 ID, 1 long (A, K)",
    4,
    1.23,
    0.011,
    HD,
    "",
    "https://www.homedepot.com/b/Hardware-Fasteners-Spacers/N-5yc1vZc2fd",
    "stand",
    BOTH,
    (A_S,),
    [tube(130.8, 156.2, S12, 9.6)],
)
_hw(
    "sp1_K",
    "  two of them at K",
    0,
    0,
    0,
    HD,
    "",
    "",
    "tray",
    BOTH,
    (KT,),
    [tube(116.6, 142.0, S12, 9.6)],
)
_hw(
    "shim",
    "steel extension shim, 10 x 12 x 0.5 mm, inside each pinion spacer",
    2,
    0.25,
    0.00014,
    "WKOOA",
    "W29211",
    "https://www.wkooa.com/fr/product/10x12x0-5-"
    "shim-washers-stainless-steel-round-metric-din988-w29211",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(132.15 - SHIM, 132.15, 12.0, 10.0)],
)
_hw(
    "sp54",
    "steel spacer 1/2 OD, 3/8 ID, 1-1/4 long (pinion hubs)",
    2,
    1.50,
    0.014,
    HD,
    "",
    "estimate",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(132.15, 163.9, S12, 9.6)],
)
_hw(
    "sp12",
    "steel spacer 1/2 OD, 3/8 ID, 1/2 long (elbow, the dog's anvil)",
    1,
    0.80,
    0.005,
    HD,
    "",
    "estimate",
    "crank",
    (1,),
    ((ELB, 0),),
    [tube(ZE + 3.8, ZE + 16.5, S12, 9.6)],
)
_hw(
    "ny58",
    "nylon spacer 3/4 OD, 1/2 ID, 5/8 long (K, post)",
    3,
    0.60,
    0.003,
    HD,
    "",
    "estimate",
    "tray",
    BOTH,
    (KT,),
    [tube(116.6, 132.5, 19.05, 12.8)],
    "nylon",
)
_hw(
    "ny58_post",
    "  one of them on the pawl post",
    0,
    0,
    0,
    HD,
    "",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(135.6, 151.475, 19.05, 12.8)],
    "nylon",
)
_hw(
    "ny12",
    "nylon spacer 3/4 OD, 1/2 ID, 1/2 long (post)",
    1,
    0.55,
    0.002,
    HD,
    "",
    "estimate",
    "stand",
    (1,),
    (POST_S,),
    [tube(151.475, 164.175, 19.05, 12.8)],
    "nylon",
)
_hw(
    "ny38",
    "nylon spacer 3/4 OD, 1/2 ID, 3/8 long (A)",
    2,
    0.50,
    0.002,
    HD,
    "",
    "estimate",
    "stand",
    BOTH,
    (A_S,),
    [tube(130.8, 140.325, 19.05, 12.8)],
    "nylon",
)
_hw(
    "nyw",
    "nylon washers 1/2 ID, 1/16 and 1/32, to choose from (P, K, A, shaft, post)",
    36,
    0.12,
    0.0004,
    AZ,
    "",
    "estimate",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(99.35, 106.49375, 22.0, 12.9), tube(113.6375, 118.4, 22.0, 12.9)],
    "nylon",
)
_hw(
    "nyw_K",
    "  their places at K",
    0,
    0,
    0,
    AZ,
    "",
    "",
    "tray",
    BOTH,
    (KT,),
    [tube(132.5, 134.8, 19.05, 12.8)],
    "nylon",
)
_hw(
    "nyw_A",
    "  their places at A",
    0,
    0,
    0,
    AZ,
    "",
    "",
    "stand",
    BOTH,
    (A_S,),
    [tube(140.325, 143.5, 19.05, 12.8)],
    "nylon",
)
_hw(
    "nyw_post",
    "  their places on the pawl post",
    0,
    0,
    0,
    AZ,
    "",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(164.175, 166.55625, 19.05, 12.8)],
    "nylon",
)
_hw(
    "nyw_B",
    "  their places on the shaft",
    0,
    0,
    0,
    AZ,
    "",
    "",
    "pinion",
    BOTH,
    ((0, 0),),
    [tube(130.85, 132.4375, 22.0, 12.9)],
    "nylon",
)
_hw(
    "fender1",
    "fender washer 3/8 x 1-1/4 (K, post, elbow)",
    8,
    0.19,
    0.009,
    BD,
    "2970",
    "estimate",
    "tray",
    BOTH,
    (KT,),
    [tube(113.4, 116.6, 31.75, 10.3)],
)
_hw(
    "fender1_post",
    "  two of them on the pawl post",
    0,
    0,
    0,
    BD,
    "",
    "",
    "stand",
    (1,),
    (POST_S,),
    [tube(130.8, 134.0, 31.75, 10.3)],
)
_hw(
    "fender1_elbow",
    "  two of them at the elbow",
    0,
    0,
    0,
    BD,
    "",
    "",
    "crank",
    (1,),
    ((ELB, 0),),
    [tube(ZE, ZE + 1.6, 31.75, 10.3), tube(ZE + 16.5, ZE + 18.1, 31.75, 10.3)],
)
_hw(
    "washer",
    "washer 3/8 USS (A, K, H, tail, P, post)",
    19,
    0.09,
    0.007,
    BD,
    "2996",
    "estimate",
    "stand",
    BOTH,
    (A_S,),
    [tube(156.2, 157.8, 22.2, 10.3)],
)
_hw(
    "washer_K", "  at K", 0, 0, 0, BD, "", "", "tray", BOTH, (KT,), [tube(142.0, 143.6, 22.2, 10.3)]
)
_hw(
    "washer_H",
    "  at H, both sides of the prop",
    0,
    0,
    0,
    BD,
    "",
    "",
    "stand",
    BOTH,
    (H,),
    [tube(130.8, 132.4, 22.2, 10.3), tube(138.6, 140.2, 22.2, 10.3)],
)
_hw(
    "washer_tail",
    "  at the prop tail",
    0,
    0,
    0,
    BD,
    "",
    "",
    "prop",
    BOTH,
    ((-TAIL, 0),),
    [tube(130.8, 132.4, 22.2, 10.3), tube(138.6, 140.2, 22.2, 10.3)],
)
_hw(
    "washer_P",
    "  at P",
    0,
    0,
    0,
    BD,
    "",
    "",
    "stand",
    BOTH,
    ((0, 0),),
    [tube(130.8, 132.4, 22.2, 10.3), tube(97.7, 99.35, 22.2, 10.3)],
)
_hw(
    "washer_post",
    "  on the pawl post, both ends",
    0,
    0,
    0,
    BD,
    "",
    "",
    "stand",
    (1,),
    (POST_S,),
    [
        tube(134.0, 135.6, 22.2, 10.3),
        tube(173.7, 175.3, 22.2, 10.3),
        tube(116.8, 118.4, 22.2, 10.3),
    ],
)
_hw(
    "belleville",
    "Belleville washer 3/8 (elbow)",
    2,
    0.90,
    0.003,
    "Albany County Fasteners",
    "",
    "https://www.albanycountyfasteners.com/belleville-"
    "conical-washers-18-8-stainless-steel-p/111202.htm",
    "crank",
    (1,),
    ((ELB, 0),),
    [tube(ZE + 1.6, ZE + 3.8, 20.0, 10.0)],
    "spring steel",
)
# pins, knob
_hw(
    "jam_elbow",
    "jam nut 3/8-16 (lock against the elbow nylock)",
    1,
    0.06,
    0.007,
    BD,
    "2662",
    "estimate",
    "crank",
    (1,),
    ((ELB, 0),),
    [hexa(ZE + 18.1 + NY, ZE + 18.1 + NY + 5.6, 14.3, D38)],
)
_hw(
    "pin_C",
    "clevis pin 5/16 x 1-1/8, head underside to hole centre 22.8-23.5 mm (C)",
    2,
    1.25,
    0.0122,
    "G.L. Huyett",
    "CLP-0312-1125",
    "https://kscdirect.com/itemDetail/7068455/clevis-pin-5-16-x-1-1-8-low-carbon-steel/",
    "link",
    BOTH,
    ((0, 0),),
    [cyl(132.36, 134.9, 11.28), cyl(134.9, 163.475, 7.90)],
    "plain steel",
)
_hw(
    "shim_C",
    "5/16 shim washer, 1 mm (C)",
    2,
    0.15,
    0.001,
    BD,
    "",
    "estimate",
    "link",
    BOTH,
    ((0, 0),),
    [tube(155.9, 156.9, 15.9, 8.4)],
)
_hw(
    "pin_lock",
    "ring detent pin 1/4 x 3/4 grip, on a cord (prop lock, left, pushed in from outside)",
    1,
    3.5,
    0.012,
    AZ,
    "",
    "estimate",
    "prop",
    (-1,),
    ((-PLG, 0),),
    [cyl(138.6, 144.0, 12.0), cyl(116.0, 138.6, 6.35)],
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
    "wooden ball knob 1-1/4 with 1/4-20 insert, black, 20 g at most",
    1,
    2.5,
    0.018,
    AZ,
    "",
    "estimate",
    "crank",
    (1,),
    ((CRANK, 0),),
    [tube(ZE + 1.6, ZE + 1.6 + KNOB, KNOB, 6.4)],
    "birch, painted",
)
_hw(
    "knob_bolt",
    "hex bolt 1/4-20 x 1 and two washers (knob; its shank turns in the crank)",
    1,
    0.20,
    0.009,
    BD,
    "",
    "estimate",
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
    12.97,
    0.075,
    "Walmart",
    "",
    "estimate",
    "tray",
    (0,),
    ((71.6, -40.0),),
    [("box", -100.0, 100.0, {"w": 14.0, "h": 8.0})],
    "aluminium",
)
_hw(
    "strap",
    "hook-and-loop strap 1 in, bottle strap 3 ft and two light ties, of a 12 ft roll",
    1,
    4.33,
    0.030,
    "Michaels",
    "",
    "https://michaels.com/velcro-brand-one-wrap-roll-12ft/10298898.html",
    "tray",
    material="nylon",
)
_hw(
    "pads",
    "rubber rest pads 5 mm on the belly panel, under the ribs",
    2,
    0.50,
    0.003,
    AZ,
    "",
    "estimate",
    "stand",
    BOTH,
    ((420, PAN[1] + 2.4),),
    [("box", 101.0, 113.4, {"w": 20.0, "h": 4.8})],
    "rubber",
)
_hw(
    "feet",
    "stick-on rubber feet: toes, rear feet, chins",
    6,
    0.50,
    0.002,
    AZ,
    "",
    "estimate",
    "stand",
    material="rubber",
)
_hw(
    "cork",
    "cork sheet 2 mm, V's and heel board",
    1,
    3.0,
    0.020,
    AZ,
    "",
    "estimate",
    "tray",
    material="cork",
)
_hw(
    "loops",
    "elastic loops (park the lift-out V)",
    2,
    0.25,
    0.001,
    AZ,
    "",
    "estimate",
    "stand",
    material="elastic",
)
_hw(
    "glue",
    "wood glue, epoxy, red threadlocker, walnut stain, paste wax: shares",
    1,
    10.0,
    0.050,
    AZ,
    "",
    "estimate",
    material="consumables",
)
SHIPPING = {"Ponoko": 18.0, "Bolt_Depot": 9.0, "others": 6.0}  # estimates
