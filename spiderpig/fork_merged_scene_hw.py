"""The merged Fork's installed hardware, one Solid per piece, at its installed place.

Stacks follow the One tool report (docs/agentlib/pourer/forms/onetool/ONETOOL.md, "Pivot"
table: one washer at each head, three at each lock, the gap fillers) and hardware.csv's
`application` column. Washers in a gap are sized within the SAE range (selected by
thickness, as the basket says); a gap the listed pieces cannot fill is reported with its
numbers, never stretched. Pieces with no position yet (no geometry for them in the
variant) are returned unplaced: drawn in the kit and the pack only.
"""
from __future__ import annotations

import math
from collections import Counter
from functools import partial
from itertools import pairwise

import numpy as np
from shapely import Polygon, box

from spiderpig import cradle_forms as f
from spiderpig import fork_merged_scene_parts as sp
from spiderpig import fork_thin as th
from spiderpig.fork_merged_identity import O2_NUT_STACK
from spiderpig.fork_merged_scene_parts import (
    ITEMS,
    LOCK,
    NUT,
    R12,
    R14,
    SPACER,
    WASH,
    Prism,
    Q,
    Solid,
    along,
    disc,
    hexa,
    mat4,
    ring,
)

INCH = 25.4


class Shop:
    """Hands out numbered instances of each basket item, so every piece has an identity."""

    def __init__(self, basket):
        self.basket = dict(basket)
        self.used: Counter = Counter()
        self.solids: list[Solid] = []
        self.issues: list[str] = []

    def take(self, key: str, name, body, prisms, place, where, group=None, finish="zinc",
             material="steel", role="pivot", label=None):
        item = ITEMS.get(key, key)
        if group is None:
            group = "plain" if where.startswith("plain") else "drive"
        self.used[item] += 1
        n = self.used[item]
        if n > self.basket.get(item, 0):
            self.issues.append(f"{item}: piece {n} needed ({where}), basket has "
                               f"{self.basket.get(item, 0)}")
        s = Solid(f"h:{item}#{n}", name, str(label or LABELS.get(key, item)), "hardware",
                  str(item),
                  group, body, material, finish, role, prisms, place, item=str(item),
                  where=where)
        self.solids.append(s)
        return s

    def leftovers(self):
        """The basket's pieces nothing placed: one unplaced Solid each (kit and pack)."""
        for item, qty in self.basket.items():
            for _ in range(qty - self.used[item]):
                key = next((k for k, v in ITEMS.items() if v == item), item)
                shape = LOOSE.get(key)
                if shape is None and "dowel pin" in item:
                    shape = partial(dowel_shape, sp.inches(item) * INCH)
                if shape is None:
                    self.issues.append(f"{item}: no drawable shape")
                    continue
                s = self.take(key, LABELS.get(key, item), "frame", shape(), mat4(),
                              "unplaced", group="loose", finish=FINISH.get(key, "zinc"),
                              material=MATERIAL.get(key, "steel"))
                s.placed = False
        return [s for s in self.solids if not s.placed]


LABELS = {"rod": "1/2-13 threaded rod, 24 in", "nut": "1/2-13 hex nut",
          "lock": "1/2-13 nylon lock nut", "bolt45": "1/2-13 x 4-1/2 Grade 8 bolt",
          "bolt8": "1/2-13 Grade 8 O2 bolt", "wash": "1/2 SAE washer",
          "fender": "1/2 x 2 fender washer", "nylon": "1/2 nylon washer",
          "spacer": "15/16 aluminium spacer", "pin": "1/4-20 x 4-1/2 level pin",
          "thumb": "1/4-20 spade thumb screw", "square": "1/4-20 square nut",
          "carriage": "1/4-20 x 1-1/2 carriage bolt",
          "carriage7": "1/4-20 x 7 carriage bolt", "elevator": "1/4-20 elevator bolt",
          "wing": "1/4-20 wing nut", "fender14": "1/4 x 1 fender washer",
          "lock14": "1/4-20 nylon lock nut", "wash14": "1/4 SAE washer",
          "strap": "1 in cam strap", "spring": "compression spring", "funnel": "8 in funnel",
          "dowel3": "1/2 x 3 dowel pin", "pawl": "1/2 x 2 hold bolt",
          "dowel1": "1/2 x 1 dowel pin", "dowel15": "1/2 x 1-1/2 dowel pin",
          "dowel125": "1/2 x 1-1/4 dowel pin", "dowel25": "1/2 x 2-1/2 dowel pin"}
FINISH = {"bolt45": "grade 8", "bolt8": "grade 8", "spacer": "aluminium", "nylon": "nylon",
          "dowel3": "dowel", "dowel1": "dowel", "dowel15": "dowel", "dowel125": "dowel",
          "dowel25": "dowel",
          "strap": "webbing", "funnel": "polypropylene", "spring": "music wire"}
MATERIAL = {"nylon": "clear", "funnel": "black", "strap": "strap"}


# ---- shapes (own frame: axis along z, the seating face at z 0, the part on +z) -----------

def hex_bolt(length, af=sp.HEAD["af"], h=sp.HEAD["h"], r=R12):
    return [Prism(hexa(af), -h, 0.0), Prism(disc(r), 0.0, length)]


def nut_shape(af=NUT["af"], h=NUT["h"], r=R12):
    return [Prism(hexa(af).difference(disc(r)), 0.0, h)]


def lock_shape(af=LOCK["af"], h=LOCK["h"], hexh=LOCK["hex"], r=R12):
    return [Prism(hexa(af).difference(disc(r)), 0.0, hexh),
            Prism(ring(af / 2 * 0.9, r), hexh, h)]


def washer_shape(od, idd, t):
    return [Prism(ring(od / 2, idd / 2), 0.0, t)]


def dowel_shape(length, r=R12, c=0.6):
    return [Prism(disc(r - c), 0.0, c), Prism(disc(r), c, length - c),
            Prism(disc(r - c), length - c, length)]


def carriage_shape(length=1.5 * INCH):
    """Dome (0.594 in, 0.141 in high, as three steps), square neck, shank."""
    rd, hd = 7.54, 3.6
    dome = [Prism(disc(rd * k), -hd * (1 - j / 3), -hd * (1 - (j + 1) / 3))
            for j, k in enumerate((1.0, 0.85, 0.55))]
    return [*dome, Prism(box(-R14, -R14, R14, R14), 0.0, 4.0), Prism(disc(R14), 4.0, length)]


def elevator_shape(length=1.5 * INCH):
    """Flat 25.6 mm head, 2.49 mm, square neck, shank."""
    return [Prism(disc(12.8), -2.49, 0.0), Prism(box(-R14, -R14, R14, R14), 0.0, 6.0),
            Prism(disc(R14), 6.0, length)]


def thumb_shape(length=2 * INCH):
    """Spade head 21.1 x 13.2 x 3 mm on a 12.7 mm shoulder, 2 in shank."""
    return [Prism(box(-10.55, -1.5, 10.55, 1.5), -15.2, -2.0),
            Prism(disc(6.35), -2.0, 0.0), Prism(disc(R14), 0.0, length)]


def wing_shape(h=14.0):
    hub = disc(6.6).difference(disc(R14))
    wings = box(-15.0, -1.6, 15.0, 1.6).difference(disc(R14))
    return [Prism(hub, 0.0, 6.0), Prism(hub.union(wings), 6.0, h)]


def square_shape():
    s = Q["sq"] / 2
    return [Prism(box(-s, -s, s, s).difference(disc(R14)), 0.0, Q["sq_h"])]


def hex14_bolt(length):
    return [Prism(hexa(Q["af"]), -Q["head_h"], 0.0), Prism(disc(R14), 0.0, length)]


def lock14_shape(height=Q["lock_h"]):
    return [Prism(hexa(Q["af"]).difference(disc(R14)), 0.0, 5.6),
            Prism(ring(5.0, R14), 5.6, height)]


def spring_shape():
    return [Prism(ring(5.0, 4.0), 0.0, 25.0)]


def coil_shape():
    """A 1 in x 6 ft cam strap coiled: webbing roll 64 mm across, buckle beside it."""
    return [Prism(ring(32.0, 9.0), 0.0, 25.4),
            Prism(box(34.0, -19.0, 70.0, 19.0), 0.0, 22.0)]


FUNNEL = [(0.0, 7.0), (55.0, 7.0), (70.0, 14.0), (165.0, 101.6), (172.0, 101.6)]


def funnel_shape():
    """The 8 in funnel's envelope as stacked discs (checks and packing)."""
    out = []
    for (z0, r0), (z1, r1) in pairwise(FUNNEL):
        n = max(1, int((z1 - z0) / 12))
        for j in range(n):
            a, b = z0 + (z1 - z0) * j / n, z0 + (z1 - z0) * (j + 1) / n
            out.append(Prism(disc(max(r0, r1) if r1 == r0 else r0 + (r1 - r0) * (j + 1) / n),
                             a, b))
    return out


def funnel_mesh(n=48, wall=1.6):
    """A turned thin-walled funnel: spout, cone and a rolled rim, both faces."""
    prof = [(z, r) for z, r in FUNNEL]
    outer = [(z, r) for z, r in prof]
    inner = [(z, max(r - wall, 1.0)) for z, r in reversed(prof)]
    loop = outer + inner
    t = np.arange(n) * 2 * math.pi / n
    p = np.array(loop)
    v = np.stack([p[:, 1, None] * np.cos(t), p[:, 1, None] * np.sin(t),
                  np.broadcast_to(p[:, 0, None], (len(p), n))], -1).reshape(-1, 3)
    m = len(loop)
    fs = []
    for i in range(m):
        j = (i + 1) % m
        for k in range(n):
            k1 = (k + 1) % n
            a, b, c, d = i * n + k, i * n + k1, j * n + k, j * n + k1
            fs += [[a, c, b], [b, c, d]]
    return v, np.array(fs)


LOOSE = {
    "nut": nut_shape, "lock": lock_shape,
    "wash": lambda: washer_shape(WASH["od"], WASH["id"], WASH["t"]),
    "fender": lambda: washer_shape(sp.FENDER_OD, WASH["id"], sp.FENDER_T),
    "nylon": lambda: washer_shape(sp.NYLON_OD, WASH["id"], sp.NYLON_T),
    "spacer": lambda: washer_shape(SPACER["od"], SPACER["id"], 15 / 16 * INCH),
    "bolt45": lambda: hex_bolt(sp.inches(ITEMS["bolt45"]) * INCH),
    "bolt8": lambda: hex_bolt(sp.inches(ITEMS["bolt8"]) * INCH),
    "pin": lambda: hex14_bolt(4.5 * INCH), "thumb": thumb_shape, "square": square_shape,
    "carriage": carriage_shape, "elevator": elevator_shape, "wing": wing_shape,
    "fender14": lambda: washer_shape(Q["fender_od"], 7.1, Q["fender_t"]),
    "lock14": lock14_shape,
    "wash14": lambda: washer_shape(Q["wash_od"], 7.1, Q["wash_t"]),
    "strap": coil_shape, "spring": spring_shape, "funnel": funnel_shape,
    "rod": lambda: [Prism(disc(R12), 0.0, 24 * INCH)],
    "carriage7": lambda: carriage_shape(7 * INCH),
    "dowel3": lambda: dowel_shape(3 * INCH), "pawl": lambda: hex_bolt(2 * INCH),
    "dowel1": lambda: dowel_shape(INCH), "dowel15": lambda: dowel_shape(1.5 * INCH),
    "dowel125": lambda: dowel_shape(1.25 * INCH), "dowel25": lambda: dowel_shape(2.5 * INCH),
}


# ---- pivots ------------------------------------------------------------------------------

def pivots(z):
    """(name, body, centre, wood (lo, hi), head end, bolt key, head washers, gaps, nut end).
    gaps: (z0, z1, [item keys]) inside the wood span; nut end: keys from the wood outward
    before the lock nut."""
    g = th.mech()
    k = tuple(g["K_loc"])
    rib = (z.get("rib", (131.0, 0.0))[0], z.get("rib_band", (0.0, 167.0))[1])
    link = z.get("link", (171.2, 207.2))
    bell_lo = z.get("bell_band", (z["bell"][0] - 2 * sp.T, 0.0))[0]
    post_lo = z.get("lip_ring", (z["frame"][0] - 2 * sp.T, 0.0))[0]
    # merged: the post's doubler is bored at O2 (A's has a 30 mm relief there)
    o2_lo = z["post_inner"][0] if "post_inner" in z else (
        z["doubler"][0] if "doubler" in z else z["frame"][0])
    if sp.inches(ITEMS["bolt8"]) != 9.0:
        raise ValueError("O2 needs the 9 in Grade 8 bolt for full nut engagement")
    t = z["tower"]
    plain_gap = [(z["tower_inner"][1], z["rib_band_a"][0], ["wash"] * 3)] if (
        "tower_inner" in z) else [(t[1], -rib[0] - sp.T, ["spacer", "wash", "wash", "wash"])]
    return [
        ("driven lip", "frame", th.LIP_XY, (rib[0], z["frame"][1]), "lo", "bolt45", 1,
         [(rib[1], post_lo, ["wash"])], ["wash"] * 3),
        ("plain lip", "frame", th.LIP_XY, (t[0], -rib[0]), "hi", "bolt45", 1,
         plain_gap,
         ["spacer", "wash"]),
        ("X", "tray", k, (rib[0], link[1]), "lo", "bolt45", 0,
         [(rib[1], link[0], ["wash"])], ["wash"] * 3),
        ("K", "o2", k, (link[0], z["bell"][1] + sp.T), "hi", "bolt45", 1,
         [(link[1], bell_lo, ["wash"])], ["wash"] * 3),
        ("O2", "o2", (0.0, 0.0), (o2_lo, z["plate"][1]), "hi", "bolt8", 1,
         [(z["frame"][1], bell_lo, ["wash", "wash"]),
          (z["cheek"][1], z["outer_bell"][0], ["spacer"] * 2 + ["wash"] * 7),
          (z["outer_bell"][1], z["plate"][0], ["wash", "wash"])],
         list(O2_NUT_STACK)),
    ]


THICK = {"wash": WASH["t"], "spacer": 15 / 16 * INCH, "nylon": sp.NYLON_T,
         "fender": sp.FENDER_T}


def piece(key, t):
    if key == "wash":
        return washer_shape(WASH["od"], WASH["id"], t)
    if key == "spacer":
        return washer_shape(SPACER["od"], SPACER["id"], t)
    raise KeyError(key)


def fill(gap, keys, where, issues):
    """Thicknesses for the gap's pieces: washers sized within the SAE range to take up the
    play; the pieces that do not fit are dropped (returned) and reported."""
    keys = list(keys)
    fixed = sum(THICK[k] for k in keys if k != "wash")
    while fixed > gap + 1e-6 and "spacer" in keys:
        keys.remove("spacer")
        fixed -= THICK["spacer"]
    n = keys.count("wash")
    lo, hi = WASH["range"]
    dropped = []
    while n and fixed + n * lo > gap + 1e-6:
        keys.remove("wash")
        dropped.append("wash")
        n -= 1
    t = min(max((gap - fixed) / n, lo), hi) if n else 0.0
    play = gap - fixed - n * t
    if play > 0.6 or dropped or len(keys) < 1:
        issues.append(f"{where}: gap {gap:.2f} mm, pieces {keys} fill {gap - play:.2f} "
                      f"(play {play:.2f} mm{', dropped ' + str(dropped) if dropped else ''})")
    return [(k, THICK[k] if k != "wash" else t) for k in keys], play


def bolt_stacks(shop, z):
    for name, body, c, (lo, hi), head, bolt, nh, gaps, nut_end in pivots(z):
        sign = 1 if head == "lo" else -1           # +1: the bolt runs toward +z
        start = lo if head == "lo" else hi
        end = hi if head == "lo" else lo
        zc = start
        for _ in range(nh):                          # head washers, outward from the wood
            zc -= sign * WASH["t"]
            shop.take("wash", "1/2 SAE washer", body,
                      piece("wash", WASH["t"]), along("z", (*c, zc), flip=sign < 0),
                      f"{name}, under the head")
        length = sp.inches(ITEMS[bolt]) * INCH
        shop.take(bolt, f"{name} pivot bolt", body,
                  hex_bolt(length), along("z", (*c, zc), flip=sign < 0), f"{name} pivot",
                  finish="grade 8")
        tip = zc + sign * length
        for z0, z1, keys in gaps:
            a, b = sorted((z0, z1))
            pieces, _ = fill(b - a, keys, f"{name} gap z {a:.1f}-{b:.1f}", shop.issues)
            zc2 = a
            for key, t in pieces:
                shop.take(key, LABELS[key], body, piece(key, t),
                          along("z", (*c, zc2)), f"{name}, in the gap",
                          finish="aluminium" if key == "spacer" else "zinc")
                zc2 += t
        zc = end
        for key in nut_end:
            t = THICK[key]
            shop.take(key, LABELS[key], body, piece(key, t),
                      along("z", (*c, min(zc, zc + sign * t))), f"{name}, under the lock",
                      finish="aluminium" if key == "spacer" else "zinc")
            zc += sign * t
        shop.take("lock", "1/2-13 nylon lock nut", body, lock_shape(),
                  along("z", (*c, zc), flip=sign < 0), f"{name}, lock")
        engaged = sign * (tip - zc)
        if engaged < LOCK["h"] + 1.0:
            shop.issues.append(f"{name}: bolt tip {engaged:.1f} mm past the lock face, needs "
                               f"{LOCK['h'] + 1:.1f} (full nut and a thread)")


# ---- the drive ---------------------------------------------------------------------------

def dowel_items():
    """{length in: basket item} of the 1/2 in dowel pins."""
    return {sp.inches(item): item for item in sp.basket() if "dowel pin" in item}


def a_drive(shop, blocks):
    """A's thrust collars: fender, nylon, a jam pair each end; A's hub and wheel between
    the outer pair's nuts (the scene's reading: A never placed its wheel)."""
    s = sp.drive_stack()
    tb = blocks["thrust"]["s"]
    for sign in (-1, 1):
        def at(x, t, sign=sign):
            return along("x", (sign * x - (t if sign < 0 else 0.0), 0.0, 0.0))
        end = "outer" if sign > 0 else "inner"
        shop.take("fender", "1/2 x 2 fender washer", "shaft",
                  washer_shape(sp.FENDER_OD, WASH["id"], sp.FENDER_T), at(tb, sp.FENDER_T),
                  f"thrust {end} end", role="drive")
        shop.take("nylon", "1/2 nylon washer", "shaft",
                  washer_shape(sp.NYLON_OD, WASH["id"], sp.NYLON_T),
                  at(tb + sp.FENDER_T, sp.NYLON_T), f"thrust {end} end",
                  finish="nylon", material="clear", role="drive")
        shop.take("nut", "thrust collar nut", "shaft", nut_shape(), at(s["nut1"], NUT["h"]),
                  f"thrust {end} jam pair", role="drive")
        x2 = s["nut2"] if sign > 0 else s["nut1"] + NUT["h"]
        shop.take("nut", "thrust collar nut", "shaft", nut_shape(), at(x2, NUT["h"]),
                  f"thrust {end} jam pair", role="drive")
    shop.issues.append("spinner: the wheel's spinner hole (r 34) is backed by the 90 mm hub; "
                       "no seat for the carriage head or lock nut, left unplaced")


def basket_item(text):
    """The basket row an owner's free text names (its leading words), else the text."""
    head = text.split(",")[0].strip().lower()
    return next((i for i in sp.basket() if i.lower().startswith(head)), text)


def merged_drive(shop, spin_yz):
    """fork_merged_drive's own placements (`places()`): every collar piece on the screw by
    its s span, the wheel keeper, the pawl, its nut and spring on the shield ear; the
    spinner bolt, washers and keeper on the placed wheel's square hole."""
    d = sp.drive_mod()
    st = d.stack()
    pl = d.places()

    def at(span, flip=False):
        a, b = span
        return along("x", (b if flip else a, 0.0, 0.0), flip=flip)

    for key, spots in pl.items():
        if not key.startswith("hw:"):
            continue
        name = key[3:]
        for spot in spots:
            if spot.get("frame") != "screw":
                continue
            span = spot["s"]
            t = span[1] - span[0]
            end = "inner" if span[0] < 0 else "outer"
            where = f"thrust {end} collar, {name.replace('_', ' ')}"
            body = "shaft" if name == "fender" else "screw"
            if name == "fender":
                shop.take("fender", "1/2 x 2 fender washer", body,
                          washer_shape(sp.FENDER_OD, WASH["id"], t), at(span), where,
                          role="drive")
            elif name == "nylon":
                shop.take("nylon", "1/2 nylon washer", body,
                          washer_shape(sp.NYLON_OD, WASH["id"], t), at(span), where,
                          role="drive", finish="nylon", material="clear")
            elif name in ("sae", "wheel_washer", "spacer"):
                n = max(1, round(t / WASH["t"]))
                for j in range(n):
                    a0 = span[0] + j * t / n
                    shop.take("wash", "1/2 SAE washer", body,
                              washer_shape(WASH["od"], WASH["id"], t / n),
                              at((a0, a0 + t / n)), where, role="drive")
            elif name == "wheel_nut":
                shop.take("lock", "1/2-13 nylon lock nut", body, lock_shape(), at(span), where,
                          role="drive")
            elif name.endswith("nut"):
                shop.take("nut", "thrust collar nut", body, nut_shape(h=t), at(span), where,
                          role="drive")
            else:
                shop.issues.append(f"drive '{name}' at s {span}: no basket item matched")
    pw = d.pawl()
    px, py = d.pawl_point()
    for spot in pl.get("hw:pawl", []):
        tip, top = spot["z"]
        head = pw["head_base_z"]
        item = basket_item(spot.get("item", ""))
        shop.take(item, "hold pawl", "frame",
                  [Prism(hexa(19.05), 0.0, top - head), Prism(disc(R12), -(head - tip), 0.0)],
                  mat4(None, (px, py, head)), "hold pawl in the shield ear, head +z",
                  role="drive", label="1/2-13 x 2 hex bolt (pawl)")
        ear = d.SHIELD_Z[1]
        shim = head - ear
        n = round(shim / WASH["t"]) if shim > 0.5 else 0
        for j in range(n):
            t = shim / n
            shop.take("wash", "1/2 SAE washer", "frame", washer_shape(WASH["od"], WASH["id"], t),
                      along("z", (px, py, ear + j * t)), "hold pawl shim under the head",
                      role="drive")
    for spot in pl.get("hw:pawl_nut", []):
        z0, _z1 = spot["z"]
        shop.take("lock", "1/2-13 nylon lock nut", "frame", lock_shape(),
                  along("z", (px, py, z0)), "hold pawl spring seat", role="drive")
    for spot in pl.get("hw:pawl_spring", []):
        z0, z1 = spot["z"]
        ri = d.SPRING["id_min"] / 2 + 0.2
        shop.take("spring", "hold pawl spring", "frame", [Prism(ring(ri + 1.4, ri), 0.0,
                                                                 z1 - z0)],
                  along("z", (px, py, z0)), "hold pawl, nut to ear", finish="music wire",
                  role="drive")
    # spinner: on the placed wheel's own square hole (`fork_merged_scene_parts.wheel_frame`)
    y, z = spin_yz
    w0, w1 = st["wheel"]
    shop.take("carriage", "spinner bolt", "screw", carriage_shape(),
              along("x", (w0, y, z)), "handwheel spinner", role="drive")
    k0, k1 = st["knob"]
    gap = k0 - w1
    n = round(gap / Q["wash_t"]) if gap > 0.5 else 0
    for j in range(n):
        shop.take("wash14", "1/4 SAE washer", "screw",
                  washer_shape(Q["wash_od"], 7.1, gap / n),
                  along("x", (w1 + j * gap / n, y, z)), "spinner, wheel to knob", role="drive")
    shop.take("lock14", "1/4-20 nylon lock nut", "screw", lock14_shape(),
              along("x", (k1, y, z)), "spinner knob keeper", role="drive")


def column(shop, mod, v):
    """fork_merged's column bolts as its `v.dims["column_bolts"]` records them: 1/4-20
    carriage bolts along z, square neck in the pocket on the outer face (z hi), fender and
    lock nut on the inner face (z lo)."""
    dims = getattr(v, "dims", {}) or {}
    recs = dims.get("column_bolts") or (dims.get("checks") or {}).get("column_bolts") or []
    for r in recs:
        (x, y), (z0, z1) = r["at"], r["z"]
        nominal = float(r.get("len_in", 7.0)) * INCH
        z1 -= r["recess"]
        length = nominal
        key = "carriage7" if abs(nominal - 7 * INCH) < 1e-6 else ITEMS["carriage"]
        od, bore, head_shim = r["head_washer"]
        fender, nut = r["nut_washer_t"], r["nut_height"]
        shop.take("3/8 in SAE washer", "3/8 SAE head washer", "frame",
                  washer_shape(od, bore, head_shim), along("z", (x, y, z1)),
                  "drive column, under head", role="drive")
        shop.take(key, "column bolt", "frame", carriage_shape(length),
                  along("z", (x, y, z1 + head_shim), flip=True), "drive column, shoe to frame",
                  role="drive")
        shop.take("fender14", "1/4 x 1 fender washer", "frame",
                  washer_shape(Q["fender_od"], 7.1, fender),
                  along("z", (x, y, z0 - fender)), "drive column, inside the frame",
                  role="drive")
        shop.take("lock14", "1/4-20 nylon lock nut", "frame", lock14_shape(nut),
                  along("z", (x, y, z0 - fender), flip=True),
                  "drive column, inside the frame", role="drive")
        tip = z1 + head_shim - length
        nut_end = z0 - fender - nut
        if tip > nut_end - INCH / 20:
            shop.issues.append(f"column bolt at ({x:g}, {y:g}): tip z {tip:.1f} short of the "
                               f"lock nut's far face {nut_end:.1f} (needs a thread past it)")


def drive(shop, mod, wheel=None):
    from spiderpig import fork_onetool as ot
    pins = getattr(mod, "PINS", ot.PINS)
    stack = getattr(mod, "pin_stack", ot.pin_stack)
    blocks = getattr(mod, "BLOCKS", ot.BLOCKS)
    g = th.mech()
    n_loc, a = tuple(g["N_loc"]), tuple(g["A"])
    for name, (kind, _side, inches, *_rest) in pins.items():
        st = stack(name)
        key = dowel_items().get(inches)
        if key is None:
            shop.issues.append(f"{name}: needs a {inches:g} in dowel, basket has "
                               f"{sorted(dowel_items())}")
            continue
        body, c = ("o2", n_loc) if kind == "swivel" else ("frame", a)
        shop.take(key, f"{name} trunnion pin", body, dowel_shape(st["hi"] - st["lo"]),
                  along("z", (*c, st["lo"])), f"{name} trunnion", finish="dowel")
    # Clamp bolts: two per block on the diagonal, head on plate 1, washer and lock on 2.
    neck = getattr(mod, "NECK", {}).get("holes", {})
    for kind, b in blocks.items():
        body = "nut" if kind == "swivel" else "shaft"
        hs, hz = neck[kind][0] if kind in neck else b["holes"]
        for sx in (-1, 1):
            # block frame (s, y', z): own z along +y'; own x -> s, own y -> z
            r = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])   # own z -> +y', own y -> -z
            c = (sx * hs, -sp.T, sx * hz)
            shop.take("carriage", "block clamp bolt", body, carriage_shape(),
                      mat4(r, c), f"{kind} block clamp")
            shop.take("wash14", "1/4 SAE washer", body,
                      washer_shape(Q["wash_od"], 7.1, Q["wash_t"]),
                      mat4(r, (sx * hs, sp.T, sx * hz)), f"{kind} block clamp")
            shop.take("lock14", "1/4-20 nylon lock nut", body, lock14_shape(),
                      mat4(r, (sx * hs, sp.T + Q["wash_t"], sx * hz)), f"{kind} block clamp")
    # The two travellers in the swivel window, flats toward the pins (z).
    for x0 in (-NUT["h"], 0.0):
        shop.take("nut", "swivel traveller nut", "nut", nut_shape(), along("x", (x0, 0, 0)),
                  "swivel window, traveller", role="drive")
    if wheel is not None:
        merged_drive(shop, wheel[0])
        shop.take("lock", "Rod end nut", "screw", lock_shape(),
                  along("x", (199.6 - LOCK["h"], 0, 0)), "flush at rod end", role="drive")
    else:
        a_drive(shop, blocks)
    for x in (-404.0, -393.0, -102.0, -91.0):
        shop.take("nut", "travel stop nut", "screw", nut_shape(), along("x", (x, 0, 0)),
                  "travel stop pair", role="drive")
    shop.take("rod", "1/2-13 screw", "screw", [Prism(disc(R12), -410.0, -410 + 24 * INCH)],
              along("x", (0, 0, 0)), "the screw, -410 to +199.6 mm from A", role="drive")


# ---- seats, base, level pins -------------------------------------------------------------

def seats(shop):
    front, rear, heel = th.lean_stations()
    nut_z = 103.0
    for station, (u, v) in (("neck", front[-1]), ("rear", rear[-1]), ("heel", heel[-1])):
        for side in (-1, 1):
            face = side * 143.0
            flip = side > 0                     # the head outside, the screw pointing in
            shop.take("fender14", "1/4 x 1 fender washer", "tray",
                      washer_shape(Q["fender_od"], 7.1, Q["fender_t"]),
                      along("z", (u, v, face if side > 0 else face - Q["fender_t"])),
                      f"{station} seat, side {side:+d}", group="cross")
            shop.take("thumb", "seat thumb screw", "tray", thumb_shape(),
                      along("z", (u, v, face + side * Q["fender_t"]), flip=flip),
                      f"{station} seat, side {side:+d}", group="cross")
            zc = side * (nut_z + 3.5) - Q["sq_h"] / 2
            shop.take("square", "seat square nut", "tray", square_shape(),
                      along("z", (u, v, zc)), f"{station} seat T-slot, side {side:+d}",
                      group="cross")


def base(shop):
    for x in (-72.0, 440.0):
        for zc, grp in ((-130.0, "plain"), (151.0, "drive")):
            shop.take("elevator", "bridge elevator bolt", "frame", elevator_shape(),
                      along("y", (x, 3.0, zc)), f"bridge lock x {x:g}, z {zc:g}", group=grp,
                      role="base")
            shop.take("fender14", "1/4 x 1 fender washer", "frame",
                      washer_shape(Q["fender_od"], 7.1, Q["fender_t"]),
                      along("y", (x, 2 * sp.T, zc)), f"bridge lock x {x:g}, z {zc:g}",
                      group=grp, role="base")
            shop.take("wing", "bridge wing nut", "frame", wing_shape(),
                      mat4(sp.rx(-90.0) @ sp.rz(90.0), (x, 2 * sp.T + Q["fender_t"], zc)),
                      f"bridge lock x {x:g}, z {zc:g}", group=grp, role="base")


def level_pins(shop):
    """At LEVEL: head inside the rib, through rib and post, wing nut on the outside tip.
    Returned so the scene can move them (they come out to pour)."""
    out = []
    hole = (0.0, th.LIP_XY[1] - th.PARK_PIN["r"])
    for side, grp in ((1, "drive"), (-1, "plain")):
        face = side * 131.0
        length = 4.5 * INCH
        b = shop.take("pin", "level pin", "frame", hex14_bolt(length),
                      along("z", (*hole, face), flip=side < 0), f"level pin, {grp} side",
                      group=grp)
        w = shop.take("wing", "level pin keeper", "frame", wing_shape(),
                      along("z", (*hole, face + side * (length - 14.0)), flip=side < 0),
                      f"level pin keeper, {grp} side", group=grp)
        out += [b, w]
    return out


RECEIVER_TOP = (-72.0, 262.0, 0.0)     # fork_travel's carafe mouth on the receiver pad


def extras(shop):
    """The funnel in the carafe's mouth, spout 40 mm in; the four straps as coils (their
    installed webbing is the scene's context mesh, `of` these)."""
    x, y, z = RECEIVER_TOP
    s = shop.take("funnel", "8 in funnel", "frame", funnel_shape(),
                  along("y", (x, y - 40.0, z)), "in the carafe on the receiver pad",
                  group="loose", finish="polypropylene", material="black", role="receiver")
    s.mesh = funnel_mesh()
    for n in range(4):
        c = shop.take("strap", "1 in cam strap", "frame", coil_shape(), mat4(),
                      ("body strap", "body strap", "shoulder leg", "shoulder leg")[n],
                      group="loose", finish="webbing", material="strap", role="cradle")
        c.placed = False      # drawn coiled; on the bottle it is the webbing mesh


def all_hardware(mod, v, basket, wheel=None):
    sp.resolve()
    shop = Shop(basket)
    z = sp.planes(mod)
    bolt_stacks(shop, z)
    if "lip_sleeve" in v.dims.get("checks", {}):
        from spiderpig import fork_merged_lip as insert
        shop.take(insert.ITEM, "driven lip sleeve", "frame",
                  washer_shape(insert.OD, insert.ID, insert.LENGTH),
                  along("z", (*th.LIP_XY, 188.0 - insert.LENGTH / 2)), "driven lip, in the post",
                  finish="aluminium", label="1-3/8 lip sleeve")
    drive(shop, mod, wheel)
    seats(shop)
    base(shop)
    column(shop, mod, v)
    pins = level_pins(shop) if shop.basket.get(ITEMS["pin"]) else []
    extras(shop)
    loose = shop.leftovers()
    return shop, pins, loose


__all__ = ["Polygon", "Shop", "all_hardware", "coil_shape", "f", "funnel_mesh"]
