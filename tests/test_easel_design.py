"""Drawing regression values recorded from the reinforced Easel, independent of build/."""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any

import numpy as np
import pytest
from scipy.optimize import brentq
from shapely import LineString, Point, Polygon, box

from spiderpig.easel import design as d
from spiderpig.easel.fit import Sweep

pytestmark = pytest.mark.construction

# Net area, (min x, min y, max x, max y) and all internal cut centres in mm.
OUTLINES = {
    "plate": (
        56578.06104,
        (-14.99906, -163.99906, 741.84293, 43.99906),
        [
            (0.0, -0.0),
            (78.51863, -13.74371),
            (92.0, 21.0),
            (119.97074, -72.1874),
            (137.25322, -82.25299),
            (170.84, -99.5),
            (191.9824, -40.66862),
            (242.0, -127.2),
            (254.0, -106.5),
            (288.0, -109.1),
            (305.53801, -67.46286),
            (330.0, -109.1),
            (373.76008, -59.46891),
            (379.0, -88.0),
            (402.0, -88.0),
            (402.23592, -65.00121),
            (451.0, -109.1),
            (488.20763, -67.30834),
            (516.0, -109.1),
            (596.73472, -41.05469),
        ],
    ),
    "boss": (1061.54316, (-19.0, -19.0, 19.0, 19.0), [(-0.0, -0.0)]),
    "plate2": (
        31295.86856,
        (-14.99906, -163.99906, 314.0, 43.99906),
        [
            (-0.0, -0.0),
            (78.51863, -13.74371),
            (92.0, 21.0),
            (119.97074, -72.1874),
            (137.25322, -82.25299),
            (170.84, -99.5),
            (191.9824, -40.66862),
            (242.0, -127.2),
            (254.0, -106.5),
            (288.0, -109.1),
        ],
    ),
    "apron": (15696.0, (-30.0, -130.8, 30.0, 130.8), []),
    "apron2": (15696.0, (-30.0, -130.8, 30.0, 130.8), []),
    "panel": (
        42542.51625,
        (266.0, -130.8, 552.0, 130.8),
        [(274.0, -60.0), (274.0, 60.0), (298.0, -60.0), (298.0, 60.0), (388.0, -0.0), (522.0, 0.0)],
    ),
    "bridge": (10166.4, (-20.0, -130.8, 20.0, 130.8), []),
    "prop": (
        12410.50316,
        (-59.49866, -19.99866, 314.96144, 38.2),
        [(-46.0, 0.0), (-23.0, 0.0), (0.0, -0.0)],
    ),
    "arch": (30134.69293, (36.0, -157.0, 301.96278, 157.0), [(63.0, -135.55), (63.0, 135.55)]),
    "rib": (
        30024.95908,
        (-16.9988, -101.0, 602.9988, 41.9988),
        [(-0.0, 0.0), (61.0, -33.0), (340.0, 26.0), (340.32898, -40.88179), (400.0, -79.2)],
    ),
    "rib2": (
        23978.58431,
        (134.0, -101.0, 602.9988, 41.9988),
        [(340.0, 26.0), (340.32898, -40.88179), (400.0, -79.2)],
    ),
    "neckv": (10428.79032, (-113.4, -67.0, 113.4, -8.0), []),
    "sixv": (8389.28214, (-113.4, -25.0, 113.4, 33.30381), [(-24, -6), (24, -6)]),
    "doubler": (4833.28830, (-58.0, -25.0, 58.0, 32.33162), [(-24, -6), (24, -6)]),
    "liftv": (6592.72872, (-106.7, -20.0, 106.7, 18.19851), []),
    "heel": (15449.6, (-106.7, -22.0, 106.7, 54.0), []),
    "wheel": (
        18301.48494,
        (-132.79908, -193.21266, 28.02367, 108.20796),
        [
            (-79.36123, -24.21212),
            (-74.53713, 38.04985),
            (-35.85028, -71.91212),
            (-28.44011, -175.71329),
            (-0.0, 0.0),
        ],
    ),
    "sickle": (
        13347.20117,
        (-132.79908, -193.21266, 28.02367, 108.20796),
        [(-28.44011, -175.71329), (-0.0, 0.0)],
    ),
    "link": (4538.0182, (-13.99786, -15.99786, 207.99786, 15.99786), [(-0.0, -0.0), (192.0, -0.0)]),
    "flange": (
        1323.7154,
        (-22.4, -22.4, 22.4, 22.4),
        [
            (-14.4155, -6.94214),
            (-14.4155, 6.94214),
            (-3.56033, -15.59885),
            (-3.56033, 15.59885),
            (-0.0, 0.0),
            (9.97584, -12.5093),
            (9.97584, 12.5093),
            (16.0, 0.0),
        ],
    ),
    "reaction": (
        2696.27264,
        (-34.84893, -34.84893, 97.50302, 34.84893),
        [(0.0, 0.0), (83.45409, 0.0)],
    ),
    "crank": (8429.58564, (-27.99866, -27.99866, 198.49866, 27.99866), [(0.0, 0.0), (180.0, -0.0)]),
    "gauge": (558.0, (0.0, 0.0, 30.0, 18.6), []),
}

PLACEMENTS = [
    ("plate", "stand", 1, (0.0, 0.0, 124.6), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "plate",
        "stand",
        -1,
        (0.0, 0.0, -124.6),
        (1.0, 0.0, -0.0),
        (-0.0, 1.0, -0.0),
        (0.0, 0.0, -1.0),
    ),
    ("boss", "stand", 1, (92.0, 21.0, 130.8), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "boss",
        "stand",
        -1,
        (92.0, 21.0, -130.8),
        (1.0, 0.0, -0.0),
        (-0.0, 1.0, -0.0),
        (0.0, 0.0, -1.0),
    ),
    ("plate2", "stand", 1, (0.0, 0.0, 118.4), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "plate2",
        "stand",
        -1,
        (0.0, 0.0, -118.4),
        (1.0, 0.0, -0.0),
        (-0.0, 1.0, -0.0),
        (0.0, 0.0, -1.0),
    ),
    ("apron", "stand", 0, (242.0, -133.4, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    ("apron2", "stand", 0, (242.0, -127.2, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    ("panel", "stand", 0, (0.0, -112.2, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
    (
        "bridge",
        "stand",
        0,
        (127.05181, -79.89898, 0.0),
        (0.86412, -0.50328, 0.0),
        (0.0, 0.0, 1.0),
        (0.50328, 0.86412, 0.0),
    ),
    ("prop", "prop", 1, (0.0, 0.0, 132.45), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "prop",
        "prop",
        -1,
        (0.0, 0.0, -132.45),
        (1.0, 0.0, -0.0),
        (0.0, -1.0, -0.0),
        (0.0, 0.0, -1.0),
    ),
    ("arch", "prop", 0, (0.0, -32.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)),
    ("rib", "tray", 1, (0.0, 0.0, 107.2), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("rib", "tray", -1, (0.0, 0.0, -107.2), (1.0, 0.0, -0.0), (-0.0, 1.0, -0.0), (0.0, 0.0, -1.0)),
    ("rib2", "tray", 1, (0.0, 0.0, 101.0), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("rib2", "tray", -1, (0.0, 0.0, -101.0), (1.0, 0.0, -0.0), (-0.0, 1.0, -0.0), (0.0, 0.0, -1.0)),
    ("neckv", "tray", 0, (57.9, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)),
    (
        "sixv",
        "tray",
        0,
        (396.9, -102.80381, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
        (1.0, 0.0, 0.0),
    ),
    (
        "doubler",
        "tray",
        0,
        (390.7, -102.80381, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
        (1.0, 0.0, 0.0),
    ),
    ("liftv", "stand", 0, (284.0, -118.5, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ("heel", "tray", 0, (574.0, -80.37949, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)),
    ("wheel", "arm", 1, (0.0, 0.0, 143.5), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("wheel", "arm", -1, (0.0, 0.0, -143.5), (1.0, 0.0, -0.0), (-0.0, 1.0, -0.0), (0.0, 0.0, -1.0)),
    ("sickle", "arm", 1, (0.0, 0.0, 149.7), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "sickle",
        "arm",
        -1,
        (0.0, 0.0, -149.7),
        (1.0, 0.0, -0.0),
        (-0.0, 1.0, -0.0),
        (0.0, 0.0, -1.0),
    ),
    ("link", "link", 1, (0.0, 0.0, 135.0), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("link", "link", -1, (0.0, 0.0, -135.0), (1.0, 0.0, -0.0), (-0.0, 1.0, -0.0), (0.0, 0.0, -1.0)),
    (
        "flange",
        "pinion",
        1,
        (0.0, 0.0, 132.9),
        (0.7598, -0.65016, 0.0),
        (0.65016, 0.7598, 0.0),
        (0.0, 0.0, 1.0),
    ),
    (
        "flange",
        "pinion",
        -1,
        (0.0, 0.0, -132.9),
        (0.7598, -0.65016, -0.0),
        (0.65016, 0.7598, -0.0),
        (0.0, 0.0, -1.0),
    ),
    (
        "flange",
        "pinion",
        1,
        (0.0, 0.0, 157.7),
        (0.7598, -0.65016, 0.0),
        (0.65016, 0.7598, 0.0),
        (0.0, 0.0, 1.0),
    ),
    (
        "flange",
        "pinion",
        -1,
        (0.0, 0.0, -157.7),
        (0.7598, -0.65016, -0.0),
        (0.65016, 0.7598, -0.0),
        (0.0, 0.0, -1.0),
    ),
    (
        "reaction",
        "stand",
        1,
        (170.84, -99.5, 172.26),
        (0.99648, -0.08388, 0.0),
        (0.08388, 0.99648, 0.0),
        (0.0, 0.0, 1.0),
    ),
    ("crank", "crank", 1, (0.0, 0.0, 187.555), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
]


# A per-row digest records all fields, including source URL, units, positions and solids.
# Keep the key and quantity visible so a changed purchase localises to a single row.
def signature(row: dict[str, Any]) -> str:
    data = json.dumps(row, sort_keys=True, default=float)
    data = json.dumps(json.loads(data, parse_float=lambda x: round(float(x), 7)), sort_keys=True)
    return hashlib.sha256(data.encode()).hexdigest()


HARDWARE = {
    "bolt_A": (2, "e34faabb878199b55cb5adf72ac8e17dcb4047d8f87c9199133614cd83c7feb9"),
    "bolt_K": (2, "40c1093d9f70f2512b816885b3a2e030044f9e938b4c0e1c6036008ba4b63a19"),
    "bolt_H": (4, "457d1192fc76f96486306d51dc49d0c412e6e95a21fff5c60e71b05caab36718"),
    "bolt_tail": (0, "36610c341a85041507cc1075debcc443b8a3d535e369bc48e58cceb9add7b9f4"),
    "bolt_P": (2, "2946b8b383e949c7ef974509883474160a9cfa4b1493461eac2b8f47328a8265"),
    "bolt_post": (1, "ac955cd060c989f875936dd8c14709b9f05949f452d230fff99e13feb5ffbbf4"),
    "bolt_left": (1, "60ce305a052d86137a4ffd34ae6441fb43411cd835d9d220b3e1cc3b8c42faa3"),
    "nylock": (12, "e9a294b80b35f9a408b294d7e0f3482c5d20884c2aca73400855df571cfae884"),
    "nylock_K": (0, "65f03d267714f1485fc3aa80c666cb755f928eae5125872fdf43989d7673e0d2"),
    "nylock_H": (0, "298c1aa57b6e1474cb0f6d9d507f7b8c9848a5a73f01b17f5a83250698a7f1cd"),
    "nylock_tail": (0, "a66e8a582e9c80875367533177b1e903d948c3d30bd7d6fb7bcae511f4dce5ec"),
    "nylock_P": (0, "46bacef2fc4d4e91e42be17deb6a5691bed0e474371775cab34c390f902b306d"),
    "nylock_post": (0, "1b01716abb68a02a2ef9b47f709f195e207d5299193f4ebd9384e4febc0d0ea0"),
    "rod": (1, "110348a30002b05a9f3978c0d3b90a35374be26ea48041cf45ea11354246685c"),
    "coupling": (1, "c438c972701fa09644d0e9cb1a9a3cabb6c5d88492b531af1db56cbc6261d82d"),
    "nut_in": (1, "091c95a40fe56929a0af82cbdc9ca2da4dd07f33f12e93aac1b400a341b739d7"),
    "jam": (3, "dd8830a113091f6c366d99d2131e6b55a74c04b8930293ccb3d7338d6af0f375"),
    "nylock_pack": (0, "2078300d70fea63acffa49417e9848246fa96fc6bf0432d8bc70dc950dca2032"),
    "spline": (1, "6e2be9974426e9b411fb2d23560983c2b487c4a78fc0cec0297e2465bbcffd66"),
    "disc_A": (1, "65ef66866ddbf2ce324e36d4be20982fd03a8575089f758452b297b54f9dd821"),
    "disc_BC": (2, "c98f63485065ca921ff1233a861901f011a8aa4e121451857cd695bdec663786"),
    "bush": (2, "160c1d71d889a1b45c38bf03e151499a2aa5fb73b0f5ec16cc62920fb78838c4"),
    "sprag": (1, "30f063b32b3bddccad7431ab0609b07de0194c538b984a2258070809257ea86b"),
    "carbon": (4, "d773184d1479dd4127dd3a89a0a84daeaa2439915efc5e82f581678b66fe34fe"),
    "carbon_crank": (0, "27aae4f856cd897457918bc8d1fa5b65db20576ca0baa58e198c853988aa44d3"),
    "jam_left": (0, "ab7e1a21e11b96715ffbdb82c0ebe0b39f87fce8596cb39c206e524b25bd190d"),
    "fender2_left": (1, "941e848e5e7a052d20415eec9fa2f43d4c2a705eb727051f3c7a58f1ba468212"),
    "dowel": (14, "6b0f39ae269f36676f70198405ad7cdb4a679194217b1eb026c96a617cb60f6a"),
    "sp34": (7, "a34cc1d1b3d1cbc45a39bb41de3434d4f4289ba6aacb4c9d7d2b5ea6a012c3a0"),
    "sp34_P": (0, "55f11bd380121ca66e0e7c7bb3dcc2c2213ccb2a0ce6fee17d49111846397dd7"),
    "sp34_post": (0, "8ff1bbdf43f62130fb51ba0ff01ac6a73951e23ec421eee1daede815d4c48538"),
    "sp34_A": (0, "36c39564502127980156531066474f1478981ad31e9f7d14f5df50bcb0dfaf75"),
    "sp1": (3, "62af7a340623ed8b8f25ad4ed133d9a28a4b33c3f999602017479c95a0fda988"),
    "sp54": (2, "8e33b9824ee2c0b2348d0715b58e23d676c9fad9d7ec24c87d09c60fd707c0ec"),
    "ny58": (3, "845cc6bb9ec2df487c1a9e1d110e21edcf1572da7ca29c860fa001e2305f7cd3"),
    "ny58_post": (0, "fc375f9a4a1aa65bc07321e916ee53b1a917a95fb91fca8befef07b71eab553d"),
    "ny12": (1, "b71b1445e44383c1cd145a8b012c243eab30fd93fefbc78d2d3c5510b9d50320"),
    "ny_post": (1, "bb1e39f411aa8928b27a9ce4a1ab0f4f7d7418fe4996aba15ed9d13f4d2c6537"),
    "ny18": (2, "0d373feafdd0c4d776dbb1289fc737384eb11be1657af2a067933b362a9c6002"),
    "nyw": (77, "3a0ac3719de09fd7dffea1e8c15eaeb49d27a78a17c47527a93abb0732e214ed"),
    "nyw_K": (0, "5b9988eb940b7b9bbf9c65c21fc99774488ef32b5556d5cc393be3bb475f897f"),
    "nyw_A": (0, "508c31607ff328904eee4148076eef200877718e91603e3aeca25f7cc7187c15"),
    "nyw_post": (0, "ab998332071c945abaee0abd29a96dfda428f62703ebf9d5743845089f25155e"),
    "nyw_B": (0, "6b858bf3be769e3d17f59d7f055a23834f97e82d03744b4aae4bf01425a6a86e"),
    "fine_post": (10, "4fc6fa18b176246859793a2fa80f86647beea8809f5b33d1093be84d0ca9a082"),
    "fender1": (6, "185d4848299c4fcfd443d1b1fe197b874076fc791af442385030a4e2b1efce4a"),
    "fender1_post": (0, "2dd35224c3e39d9739017c841fbaf5ec2106c1b788fe2ba837a395d775e79f1d"),
    "washer": (21, "6ad284dff609aa3a1f8dd3769ceb4c20b377aefe497c356e6d3b8cb06bcc55b9"),
    "washer_K": (0, "5dec90ec8ebae300dc1037079da2c112c80d67a73ef3160a149843c7a4117ced"),
    "washer_H": (0, "49a17139b0152c72fa42f129366fb89d18f27c6163ac124570ae9e2fecff7add"),
    "washer_tail": (0, "5340d01d6fa24125d951eacb197255cbae8cb8ca6cbea5cf2fd8d0a476ef857e"),
    "washer_P": (0, "903e45a41d5adb0244106021503f673587fc0cd7b1892b1495b4f0fe98a6a70b"),
    "washer_post": (0, "9f1973cf61413636fbbc2c890e8fe73eefcaf6ae6462cbae2f58d3e872b82149"),
    "belleville": (8, "ac800987b255ec03fbc832e3160921ea0315d652c717976a9ae6140b7f0c69c0"),
    "washer_pack": (0, "659c0f61823508327bcc5d007edc9a39ea0cdbc3b85828d6381d449da2776781"),
    "pin_C": (2, "78bad625e8dd88cdc204c2afda92883592a3348663f0840c765fc1a4069f76c7"),
    "shim_C": (2, "95f55a8be476ca0d5768ffa3ada8018006738c5c6df60fe0ab7ab22017869bf1"),
    "pin_lock": (1, "2f9fbdc7520463d9b50dfa827cbfb0b5840cf9c1339fa218b8f7a57b0184cda4"),
    "clip": (2, "63d4965e36eae57f4ff093a4094b8d86679e8d11bdc2d5d319fdc00016a5030a"),
    "knob": (1, "114ea29eaf0917459850b96a00f76e61c4fc3371cd9716b3d9382d62445cdba2"),
    "knob_bolt": (1, "cdb3b72d0c94c95cc9f437b1c65862ca03a914e5654968f14910720607ba6cf3"),
    "light": (1, "ad929c020b1e478f28f24d8d7c59616bc38c7aa64eba46638042791cdb0452a9"),
    "strap": (2, "c770294a7e86d6a6bd3cbdd6cc92d76da1399ebe3c685ac287b8011d8db609ef"),
    "pads": (2, "0bbf809502c4408a796696787075d09e100f4e9ece96c3c7ad431b0eb72343cd"),
    "feet": (6, "2971c13fc9208e35d05e224a0099275ca6d7692ae63a4f012ee915c1c96fed34"),
    "cork": (1, "add80bcc9380e48c908bdafd0d845c2f52901d6f886cadb4d9e973780049eafa"),
    "loops": (4, "3a84cc258ee2405ad2d681860f533f6f755a02a008a6698b9daae6c0de6a80ce"),
    "glue": (1, "b595d3c010eb90d2532f92edba5e2f0df9bc80afc3bffa38fc7975842e12bec2"),
    "knob_washers": (2, "33af7800bf823b1ffa80d4e894b5e4556032964d98be03ec2ba156f52c52c0b5"),
    "epoxy": (1, "c757412cf79a3e75997c80a051f079db360d5ae007a8eb1a4399b87ca7f36f0f"),
    "threadlocker": (1, "7fa2a028c09b803cde66f94b1595c255e4d6b3171ed33d877ebc502069e06b4b"),
    "stain": (1, "9b7b1dabbce5afa1c68cd48734f74135c902f28ca4988cc28811b85afc4a23fe"),
    "wax": (1, "a795ff12214decf19cc2574bcb1c28c82dd206959c92ef054ff4c30c1c5c637e"),
}


def test_recorded_outlines() -> None:
    assert d.PART.keys() == OUTLINES.keys()
    for key, (area, bounds, centres) in OUTLINES.items():
        outline = d.PART[key]["outline"]
        assert isinstance(outline, Polygon)
        assert outline.is_valid
        assert outline.area == pytest.approx(area, abs=0.00001)
        assert outline.bounds == pytest.approx(bounds, abs=0.00001)
        observed = sorted((c.x, c.y) for c in (Polygon(i).centroid for i in outline.interiors))
        np.testing.assert_allclose(observed, centres, atol=0.00001)


def test_rear_seat_and_tab_fit() -> None:
    seat = d.PART["sixv"]["outline"]
    doubler = d.PART["doubler"]["outline"]
    assert doubler.equals(seat.intersection(box(-58, -25, 58, 33)))
    placed = {p["part"]: p["origin"] for p in d.PLACED}
    u, v, _ = placed["sixv"]
    assert placed["doubler"] == pytest.approx((u - d.T, v, 0))
    for key in ("rib", "rib2"):
        rib = d.PART[key]["outline"]
        slot = next(Polygon(i) for i in rib.interiors if Polygon(i).contains(Point(400, -80)))
        z = sum(d.Z[key]) / 2
        tab = seat.intersection(LineString([(z, -50), (z, 50)]))
        footprint = box(u, v + tab.bounds[1], u + d.T, v + tab.bounds[3])
        assert slot.contains(footprint)
        assert slot.bounds == pytest.approx(footprint.buffer(0.1).bounds)
        assert rib.intersection(LineString([(400, -120), (400, -89)])).length == pytest.approx(12)


def test_concentric_blade_ends_and_matching_plies() -> None:
    # Sample the exposed semicircles away from the rim and spokes.
    chord = math.atan2(*d.CR[::-1])
    for centre, radius, direction in (
        (np.zeros(2), 19.5, chord + math.atan2(27, 85) + math.pi),
        (d.CR, 17.5, chord - math.atan2(44, 36)),
    ):
        for a in np.linspace(-1.5, 1.5, 61):
            p = Point(centre + d.pol(radius, direction + a))
            assert p.distance(d.sickle_poly().exterior) < 0.005
    assert d.sickle_poly().difference(d.wheel_poly()).area < 1e-6


def test_recorded_assembly() -> None:
    for row, (part, frame, side, *coords) in zip(d.PLACED, PLACEMENTS, strict=True):
        assert (row["part"], row["frame"], row["side"]) == (part, frame, side)
        np.testing.assert_allclose([row[k] for k in ("origin", "x", "y", "t")], coords, atol=1e-5)
    assert len(d.HARDWARE) == len(HARDWARE)
    assert {h["key"]: (h["qty"], signature(h)) for h in d.HARDWARE} == HARDWARE


def test_linkage_and_ratio() -> None:
    for tilt in map(int, d.TILTS):
        q = d.pose(tilt)
        k, c = d.solve(tilt)
        assert math.dist(d.A, c) == pytest.approx(178)
        assert math.dist(k, c) == pytest.approx(192)
        assert q["link"][:2] == pytest.approx(c)
        assert q["pinion"][2] == pytest.approx(-8 * q["arm"][2])
        assert q["crank"][2] - d.CR0 == pytest.approx(q["pinion"][2])
        assert q["tray"][:2] == pytest.approx((0, 550))


def check_pivots(q: dict, tilt: float, locked: bool) -> None:
    """Use transformed cut centres, independent of the construction helper functions."""
    parts = [(k, side, g) for k, side, kind, g, *_ in d.solids(q) if kind == "wood"]
    k, c = d.solve(tilt)
    post = d.POST
    prop_angle = q["prop"][2]
    tail = d.HW - d.TAIL * d.pol(1, prop_angle)
    lock = d.HW - d.PLG * d.pol(1, prop_angle)
    knob = d.B + d.CRANK * d.pol(1, q["crank"][2])
    pivots = [
        (d.P, ("plate", "plate2", "rib")),
        (d.A, ("plate", "plate2", "wheel", "sickle")),
        (d.B, ("plate", "plate2", "flange", "reaction", "crank")),
        (k, ("rib", "rib2", "link")),
        (c, ("wheel", "sickle", "link")),
        (d.HW, ("plate", "prop")),
        (post, ("plate", "plate2", "reaction")),
        (knob, ("crank",)),
        (tail, ("prop",)),
        (lock, ("prop", "plate") if locked else ("prop",)),
    ]
    for point, keys in pivots:
        for key in keys:
            matches = [g for name, _, g in parts if name == key]
            assert len(matches) == d.PART[key]["qty"]
            for outline in matches:
                error = min(Polygon(h).centroid.distance(Point(point)) for h in outline.interiors)
                assert error < 1e-5, (key, point, error)
    # The tail follows a continuous slot, so its centroid is not the pin axis.
    for key, _, g in parts:
        if key == "plate":
            assert g.distance(Point(tail)) > 4.76


def test_holes_at_rest() -> None:
    q = d.pose(-50)
    check_pivots(q, -50, True)
    assert q["crank"][2] == pytest.approx(q["stand"][2])


@pytest.mark.slow
def test_pivots_and_interference_over_travel() -> None:
    sweep = Sweep()
    for angle in map(int, d.TILTS):
        q = d.pose(angle)
        check_pivots(q, angle, True)
        assert not sweep.interference(q), angle
        assert not sweep.interference(q, all_cranks=True), angle
    for fraction in np.linspace(0, 1, 91):
        locked = fraction in (0, 1)
        q = d.fold_pose(fraction)
        check_pivots(q, -50, locked)
        assert not sweep.interference(q, unlocked=not locked), fraction
        assert not sweep.interference(q, unlocked=not locked, all_cranks=True), fraction


@pytest.mark.slow
def test_crank_phases_and_slip() -> None:
    """Use actual pinion phases for one revolution, then sweep all slipped orientations."""
    sweep = Sweep()
    for step in range(24):
        turns = step / 24
        tilt = brentq(
            lambda t, target=turns: d.arm_angle(t) * d.RED / math.tau - target, -50.0, 30.0
        )
        assert not isinstance(tilt, tuple)
        q = d.pose(tilt)
        assert not sweep.interference(q)
        assert not sweep.interference(q, all_cranks=True)
