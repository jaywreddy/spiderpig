"""Drawing regression values recorded from the reviewed v2, independent of build/."""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any

import numpy as np
import pytest
from scipy.optimize import brentq
from shapely import Point, Polygon

from spiderpig.easel import design as d
from spiderpig.easel.fit import Sweep

pytestmark = pytest.mark.construction

# Net area, (min x, min y, max x, max y) and all internal cut centres in mm.
OUTLINES = {
    "plate": (
        54798.00738,
        (-14.99906, -154.79906, 741.84293, 43.99906),
        [
            (0.0, -0.0),
            (92.0, 21.0),
            (119.97074, -72.1874),
            (137.25322, -82.25299),
            (170.84, -99.5),
            (191.82199, -41.43369),
            (254.0, -106.5),
            (288.0, -109.1),
            (300.26316, -70.44137),
            (330.0, -109.1),
            (373.51876, -59.2251),
            (379.0, -88.0),
            (402.0, -88.0),
            (402.23592, -65.00121),
            (451.0, -109.1),
            (488.20763, -67.30834),
            (516.0, -109.1),
            (596.73472, -41.05469),
        ],
    ),
    "plate2": (
        29399.65899,
        (-14.99906, -154.79906, 314.0, 43.99906),
        [
            (-0.0, -0.0),
            (92.0, 21.0),
            (119.97074, -72.1874),
            (137.25322, -82.25299),
            (170.84, -99.5),
            (191.82199, -41.43369),
            (254.0, -106.5),
            (288.0, -109.1),
        ],
    ),
    "panel": (
        42542.51625,
        (266.0, -130.8, 552.0, 130.8),
        [(274.0, -60.0), (274.0, 60.0), (298.0, -60.0), (298.0, 60.0), (388.0, -0.0), (522.0, 0.0)],
    ),
    "bridge": (10166.4, (-20.0, -130.8, 20.0, 130.8), []),
    "prop": (
        12413.68345,
        (-59.49866, -19.99866, 314.96144, 38.2),
        [(-46.0, 0.0), (-23.0, -0.0), (0.0, -0.0)],
    ),
    "arch": (30143.75293, (36.0, -157.0, 301.96278, 157.0), [(63.0, -135.5), (63.0, 135.5)]),
    "rib": (
        28148.40098,
        (-16.9988, -101.0, 602.9988, 41.9988),
        [
            (-0.0, 0.0),
            (61.0, -33.0),
            (171.5, -48.0),
            (340.0, 26.0),
            (340.32898, -40.88179),
            (400.0, -80.0),
            (453.5, -83.5),
        ],
    ),
    "rib2": (
        21530.42882,
        (150.0, -101.0, 602.9988, 41.9988),
        [(171.5, -48.0), (340.0, 26.0), (340.32898, -40.88179), (400.0, -80.0), (453.5, -83.5)],
    ),
    "neckv": (6622.29032, (-113.4, -44.0, 113.4, -8.0), []),
    "sixv": (8355.0762, (-113.4, -25.0, 113.4, 32.33162), []),
    "liftv": (6592.72872, (-106.7, -20.0, 106.7, 18.19851), []),
    "heel": (15449.6, (-106.7, -22.0, 106.7, 54.0), []),
    "wheel": (
        16580.1128,
        (-132.79912, -189.21209, 20.9988, 108.20809),
        [
            (-80.06243, -24.44978),
            (-75.07496, 38.30751),
            (-35.61291, -72.14291),
            (-28.44011, -175.71329),
            (-0.0, 0.0),
        ],
    ),
    "sickle": (
        11441.25263,
        (-132.79912, -189.21209, 20.9988, 108.20809),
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
    "ratchet": (4583.69455, (-44.12574, -44.75349, 45.0, 44.80671), [(0.0, -0.0)]),
    "pawl": (
        2377.03491,
        (-68.37954, -34.91647, 49.58651, 31.53268),
        [(-0.0, 0.0), (38.58718, -23.91713)],
    ),
    "hub": (4658.08591, (-30.0, -30.0, 71.0, 30.0), [(-0.0, -0.0), (45.0, -0.0)]),
    "crank": (6336.20525, (-26.0, -26.0, 147.0, 26.0), [(0.0, 0.0), (135.0, -0.0)]),
    "finger": (1522.69524, (-17.0, -17.0, 56.0, 17.0), [(-0.0, -0.0)]),
    "gauge": (558.0, (0.0, 0.0, 30.0, 18.6), []),
}

# Frame, side and the four placement vectors, rounded only for platform precision.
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
    ("prop", "prop", 1, (0.0, 0.0, 132.4), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
    ("prop", "prop", -1, (0.0, 0.0, -132.4), (1.0, 0.0, -0.0), (0.0, -1.0, -0.0), (0.0, 0.0, -1.0)),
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
        "ratchet",
        "pinion",
        1,
        (0.0, 0.0, 167.1),
        (-0.40987, -0.91214, 0.0),
        (0.91214, -0.40987, 0.0),
        (0.0, 0.0, 1.0),
    ),
    (
        "pawl",
        "stand",
        1,
        (254.0, -106.5, 167.1),
        (0.64279, 0.76604, 0.0),
        (-0.76604, 0.64279, 0.0),
        (0.0, 0.0, 1.0),
    ),
    ("hub", "crank", 1, (0.0, 0.0, 178.66), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("crank", "crank", 1, (45.0, 0.0, 184.86), (1.0, 0.0, 0.0), (-0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    (
        "finger",
        "pinion",
        1,
        (0.0, 0.0, 196.3),
        (0.98877, 0.14946, 0.0),
        (-0.14946, 0.98877, 0.0),
        (0.0, 0.0, 1.0),
    ),
]


# A per-row digest records all fields, including source URL, units, positions and solids.
# Keep the key and quantity visible so a changed purchase localises to a single row.
def signature(row: dict[str, Any]) -> str:
    data = json.dumps(row, sort_keys=True, default=float)
    data = json.dumps(json.loads(data, parse_float=lambda x: round(float(x), 7)), sort_keys=True)
    return hashlib.sha256(data.encode()).hexdigest()


HARDWARE = {
    "bolt_A": (2, "5645b4bb98bf0856535392f4b921bd91a53be3d827f575e60cac150ef41f33db"),
    "bolt_K": (2, "1fb1a5f3036d6c66fc2c811df56f38240a85b7108970636fa559065e583d0c74"),
    "bolt_H": (5, "c14f0b3c03af59300b3df5fe9e51b86cd6c5577183e2d426c7aab6b8a858d3be"),
    "bolt_tail": (0, "ae9175e03d71b32a165073ca9f9f260d8e455729ecf1823a2d29c1742743a92f"),
    "bolt_weight": (0, "45ae4cb4daebd1a470e23775eb460dc148b1ff410417b086ea91ef24d31c3adf"),
    "bolt_elbow": (1, "85f8efbe5f85a49b59e47e419fffbe10ca67480cbf894e0a3273ea929a1ee066"),
    "bolt_P": (2, "2ce6a923fbfd2aa4d53bcbec3e1a514ddbb50f36e4229be26d4d5f121d871b6b"),
    "bolt_post": (1, "d186416092f2a32c7d35701e3226575ee7f6473e0b1fe4054412639eb4948350"),
    "bolt_left": (1, "4df4b1d56787c83eeb48948f4673dfe15a971a095db9c4260690a1cd1efbfdbb"),
    "nylock": (13, "70d7d7599c5fb7d3b2edb4469b04b67d5ea09b384be8950fb8fd5ca68527a0f0"),
    "nylock_K": (0, "856760aaa7c17381b38ab9e326cec90279630d30c2213cf36d95439a06cc14e6"),
    "nylock_H": (0, "2e3f94893e55b6e774167b23d594d5d5fba6d68ebcec668ab97fcee9262ec865"),
    "nylock_tail": (0, "0e4ae819913c9f27d237b5780c1c9eede19d4a34ed573ca13fe1ec83b5e969b5"),
    "nylock_P": (0, "995b818d1428e3f4a48d1e8f6e78656694a9f50dc3b0ee6e65c405a70701669a"),
    "nylock_post": (0, "b23b81ff28544fc5fe002afcecbb46a304fe160bc3f9c2fd0ff864e2e18e2319"),
    "nylock_elbow": (0, "66164d282d573eccdf4f5b88ba28dfee78b3ebb136978a0c6cc7833f5b9f1e24"),
    "rod": (1, "0ca248f8a846b4d390aab7d23880ea96e34a267964bfc5bac53479668b34f551"),
    "coupling": (1, "5ab2b65f0111031963382a01e6681ab939dca0625d066bbfdd90dcb0cac98592"),
    "nut_in": (1, "4199bd71ff86477203f36bd787c70b8494acc22a1c450f2a7a3e436845625c6f"),
    "jam": (4, "72fdd22c74f518715538b72c57e17ba0d7646feb82a17b8dda8bc0d512a91d93"),
    "jam_left": (0, "e6bb8f98d7218c119a0a6ea81b2062882fac5111503b7be91a65389dfde41074"),
    "sqnut": (1, "808a4b4f20f529e6ffa45205ab41f8ae0dbba3dd494c2ae46048fb25e018bada"),
    "sqnut2": (1, "7317e1714c5ec3bc89b840184ff66221495c915d8c11aef997dc04b05b789193"),
    "fender2": (2, "cc9164aa69168b2d779b55d851f17f3f9395d33b9ec786f6d35e7f900c85b11d"),
    "uss34": (1, "a7764b396dd35573950531d2ac426e870b24c571272811c3a0c5f7af49eaab4f"),
    "brake_face": (1, "c7cbcbd153fe879c20c0ab76c1e9457a129a21e393c9bae20d331a8d5336ca16"),
    "fender2_left": (0, "1174094577a1935001011348316fffefac580cb137e712f3e2ae3681e7274f29"),
    "sae58": (1, "bb1c7acbd0c8a74ef380f34a99225243a26f410ced966042cc17428c996d22a3"),
    "dowel": (14, "6ba11671a258e7ea75990ee63cb0fcff39f691d838c4f141af9905dc559e964d"),
    "sp34": (6, "81756a1453e1c7285821790987fc9729c53aa6a469aeafd1567c2b9242a1dda3"),
    "sp34_P": (0, "b8269c53fbc538cb5e4f27c06daf748ef9f1eee19888226cd727bf6be12c23d0"),
    "sp34_post": (0, "0e29908209486d3490a59c6c0a4c907eec63864d965ff8b91d64eef6ed125ea9"),
    "sp1": (4, "f6da78bde651f6939ebeb1af08a15ebf9001c2111af994907ac98a80b8fc4bc0"),
    "sp1_K": (0, "7939e450b98ec24fdab7516e2998be0c2248d92c0eb4161226ba3fb653923f0f"),
    "shim": (2, "ce6172ce15a5a5768efe6991f9eb2bb80409155a7b804e9b7c250fbed51f8ca4"),
    "sp54": (2, "60b7feedda50170c600b0a0b243f405341e601d4250965eb581ef0ff597a51ec"),
    "sp12": (1, "3405b6b3a5833b8aa61fc2cbc65f111e21920220903fca0bba066aa4b6ce267a"),
    "ny58": (3, "c2a92e4e57404ca784e45738f3717b2a6dc26775c2c2a4a31a446910df5ca2e3"),
    "ny58_post": (0, "8eefd5392ab904a5527c11bd12805e5f8a20665bdb49e006cc9c6404ea3162c5"),
    "ny12": (1, "538607e92e84b9aafceb32a1e7809c9ebb02823e7636f60cb391ecd9bcda40f4"),
    "ny38": (2, "18f8e87531191102bba66c107e6a43c7626a5bdfbb29954427d74b45bb62caac"),
    "nyw": (36, "7c202a07dc290e8f7bf7721dd8ad3d4e974784e22568ea05d6dcc00063c94df8"),
    "nyw_K": (0, "6b7c1fc69fd7a4f3dcc1766f45daaf21211f773567c0ef5730d20eacc1a39b71"),
    "nyw_A": (0, "7737ae1ad47a879bfe131a28d40677d0a42401dc79d4cde50456c941c1790e56"),
    "nyw_post": (0, "30e51ad5084c2ab2de96002874fe692f3ebdf82312a46c5c229d219d6745b808"),
    "nyw_B": (0, "0c205d561b2c25b49cb302e43b34b7bae49dd406dca073949dff070aadf1ed2a"),
    "fender1": (8, "d4dd789b944af7ab3e8e949c4f609277c648ac3aa3b87b0fef98edf3e9c42d4e"),
    "fender1_post": (0, "615a517aaad9b73f9b1b91e006c723a9f925ba488c344a5db2bc173cf6b049ea"),
    "fender1_elbow": (0, "c476b853ab32d15f674aaaa88c3f61f2551559b521feb6a0e0d0202da521a13f"),
    "washer": (19, "232bd37134292bb6292ee08b1556cc750f3aa701e1f5b99febe0f660afed6634"),
    "washer_K": (0, "b283c9cd6daa988ab7fc7318153296c67567fd8aa7b54e5896924c16aba40891"),
    "washer_H": (0, "32c08ef76877e95cf9d46f30a1b43e184da542213bec69164822b93aa953feef"),
    "washer_tail": (0, "b240921e9ee45e1c190c0bca7e4ffc0de20c44721b51a17cfa60fa674ee66cee"),
    "washer_P": (0, "f961a0e8018ebcb66d13841fa935fbf9ef0ffed918e037bcccdf4c42694e7185"),
    "washer_post": (0, "635f975a70f68a6e4265e3fb855339f0fbf1901edc6e6b280ce3f9b52e3c0921"),
    "belleville": (2, "6c75ccfff8b17a0e5edf60c566514433d3876521faccf3df9d97a10f4a079ed1"),
    "jam_elbow": (1, "2b5ffc6fcabbe5814dbf9c0f458f15a46414ab64b5c31c4785a8a006249ff76c"),
    "pin_C": (2, "3dbd0053711a67c32c136a77bb1ed428890c1107f305055232ec4ac8e913ca01"),
    "shim_C": (2, "b18fc862ce4f643f768808df1805c12398594e7f0ca1e4c1911a363332d4b565"),
    "pin_lock": (1, "d31bbbff7173b6f4a30aa5103c5500b2a983097118bdb3d54f0ea53482070656"),
    "clip": (2, "e34fc1ec2d49532ecf71a7f83e82f76592490c5568b2fca7f807494af913a0fb"),
    "knob": (1, "024b0a5f081215c9a3d1a82bb6670a329433c8d05ebe2691501c7d406800b015"),
    "knob_bolt": (1, "4ff357e9368d9b9e2c984c7c3e31a30b78c35c77887273971c7e4ead470336ea"),
    "light": (1, "4c55205bfbbc3b72b3cf5df7eb1360f5abcd313d1bb55e738ad3dcdc81b4ece7"),
    "strap": (1, "2334f4d8e120cb582a18066a6fda4196e088cf2351ed888470e05524fe08523e"),
    "pads": (2, "83dcd1cbcef6db4592e81f3986d22f72d87302662e922c4aca96c72baf573421"),
    "feet": (6, "6236d7beba69c3a45960d16f21134d9dd1478b315abf644220a61bb5f19f0cb8"),
    "cork": (1, "5e271e6cff9a475e5569d72036a4b1b1d6758651d75da24b25c09b0168f9f726"),
    "loops": (2, "f48852337016f306d0dd9d2507b8644ee2c650e9f11739909e835aa5f7f1a78f"),
    "glue": (1, "5bfa0ffaabbfd60b317667424bc1b5f4fba50a339d3a9a164d82a98da9bae409"),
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
    elbow = d.B + d.ELB * d.pol(1, q["crank"][2])
    knob = d.B + d.CRANK * d.pol(1, q["crank"][2])
    pivots = [
        (d.P, ("plate", "plate2", "rib")),
        (d.A, ("plate", "plate2", "wheel", "sickle")),
        (d.B, ("plate", "plate2", "flange", "ratchet", "hub", "finger")),
        (k, ("rib", "rib2", "link")),
        (c, ("wheel", "sickle", "link")),
        (d.HW, ("plate", "prop")),
        (post, ("plate", "plate2", "pawl")),
        (elbow, ("hub", "crank")),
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
    check_pivots(d.pose(-50), -50, True)


@pytest.mark.slow
def test_pivots_and_interference_over_travel() -> None:
    sweep = Sweep()
    for angle in map(int, d.TILTS):
        q = d.pose(angle)
        check_pivots(q, angle, True)
        assert not sweep.interference(q), angle
    for fraction in np.linspace(0, 1, 21):
        locked = fraction in (0, 1)
        q = d.fold_pose(fraction)
        check_pivots(q, -50, locked)
        assert not sweep.interference(q, unlocked=not locked), fraction


@pytest.mark.slow
def test_crank_phases_and_brake_backoff() -> None:
    """Use actual pinion phases for one revolution, keeping the dog keyed to the shaft."""
    sweep = Sweep()
    for step in range(24):
        turns = step / 24
        tilt = brentq(
            lambda t, target=turns: d.arm_angle(t) * d.RED / math.tau - target, -50.0, 30.0
        )
        assert not isinstance(tilt, tuple)
        for backoff in (0.0, 0.5 * d.DOG_FREE, d.DOG_FREE):
            q = d.pose(tilt, crank_turn=turns - backoff / math.tau)
            assert not sweep.interference(q), (step, backoff)
