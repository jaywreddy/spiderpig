"""Swing the front outrigger under the drive box, keeping both portals together."""
from __future__ import annotations

import math

import numpy as np
from shapely import Point, box

from spiderpig import fork_fold_basket as basket
from spiderpig import fork_fold_feet as feet
from spiderpig import fork_fold_scene as sc
from spiderpig import fork_merged as merged
from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_scene_hw as hw
from spiderpig import fork_merged_scene_parts as sp

LATCH = "1/4-20 x 1-1/4 in Grade 5 hex bolt"
X, Z = feet.BRIDGE["x"][0], 323.
TRAVEL = 8.8
PAVER = "Holland 8 x 4 x 2-1/4 in concrete paver"
STONE = (68., -166., 271.2, -64.4)


def apply(v):
    feet.apply(v)
    # A gravity bolt. Its locknut stays trapped between the top guide
    # and the arm during movement, then drops into the registered bore.
    guide = Point(X, Z).buffer(19).difference(Point(X, Z).buffer(3.5))
    merged._set(v, "guide", "Captive pin guide, bond on front bridge", guide, 1, "bridge")
    v.place["guide"] = lambda _: [("y", 24., 36., "frame", "base", None)]
    for key, xy in (("bridge", (0, Z)), ("outrigger", (Z - feet.PIVOT_Z, 0))):
        p = merged._profile(v, key)
        assert p is not None
        p.poly = p.poly.difference(Point(*xy).buffer(7.25))
    # A second hole in a side ear captures the folded foot in transit.
    toe = merged._profile(v, "outrigger")
    assert toe is not None
    lug = feet.f.capsule((-16, 14), (-16, 51), 16.)
    edge = feet.f.join(feet.Polygon(toe.poly.exterior), lug, fillet=5)
    assert isinstance(edge, feet.Polygon)
    moving = feet.Polygon(edge.exterior, list(toe.poly.interiors))
    toe.poly = moving.difference(Point(-16, 51).buffer(7.25))
    v.pockets["outrigger"][0].face = "underside"
    for name, key in (("Idle runner", "runner-a"), ("Drive runner", "runner-b")):
        v.shapes[name] = next(p.poly for p in v.profiles if p.key == key)


def update(model):
    q = hw.Q
    for i, (item, where, pos, axis, body) in enumerate(feet.hardware()):
        x, y, z = pos
        if "elevator" in item:
            shape = hw.elevator_shape()
            y = 3.
        elif "washer" in item:
            shape = hw.washer_shape(q["fender_od"], 7.1, q["fender_t"])
        else:
            shape = hw.lock14_shape()
        model.hardware.append(sp.hw(f"base:{i+1}", item, item, body, shape,
                                     sp.along(axis, (x, y, z)), where, group="base", role="base"))
    model.hardware.extend([
        sp.hw("latch:drop", LATCH, "Lift to unlock", "frame", hw.hex14_bolt(31.75),
              sp.along("y", (X, 36., Z), flip=True), "front bridge pin", "grade 5",
              group="base", role="base"),
        sp.hw("latch:stop", sp.ITEMS["lock14"], "Captive stop", "frame", hw.lock14_shape(),
              sp.along("y", (X, 14.25, Z), flip=True), "inside drop bore", group="base",
              role="base")])
    plan = box(STONE[0], -STONE[3], STONE[2], -STONE[1])
    model.hardware.append(sp.hw("base:ballast", PAVER, "Fixed ballast", "frame",
                                [sp.Prism(plan, 13., 70.15)], sp.along("y", (0., 0., 0.)),
                                "bonded to plain runner", "concrete", "black", "base", "base"))


def supplies():
    return [basket.supply(LATCH, "0.13", "Bolt Depot", "325", basket.BOLT + "325",
                          "Captive drop latch. Select 31.75 mm under head"),
            basket.supply(PAVER, "1.00", "Home Depot", "10154770",
                          "https://www.homedepot.com/p/206619520",
                          "Permanent ballast, minimum 2.65 kg, gauge before bonding",
                          evidence="allowance"),
            basket.supply("PL 500 10 oz", "6.48", "Home Depot", "1654392",
                          "https://www.homedepot.com/p/203266767", "Bond ballast to runner",
                          category="supplies")]


def packed(model, home):
    """The ring travels with the two shoulder straps. Lay the accessories under the tray."""
    f = home.copy()
    for s in model.wood:
        if s.key == "outrigger":
            f[s.id] = feet.arm_matrix("front", "stowed") @ np.linalg.inv(
                feet.arm_matrix("front", "deployed"))
        if s.key == "collar":
            lift = 37. - min(p.lo for p in s.prisms)
            f[s.id] = sp.along("y", (-72., lift, 0.)) @ np.linalg.inv(s.place)
    for s in model.hardware:
        if s.item == hw.ITEMS["funnel"]:
            f[s.id] = sp.along("y", (40., 0., 0.)) @ np.linalg.inv(s.place)
        if s.item == hw.ITEMS["strap"]:
            i = int(s.id.split("#")[-1]) - 1
            f[s.id] = sp.along("y", (258., (i % 2) * 26., 46. if i < 2 else -22.))
    return f


def poses(model):
    rest = sc.assembled(model, -50., False)
    pack = packed(model, rest)
    arm = next(s.id for s in model.wood if s.key == "outrigger")
    opened = rest.copy()
    opened[arm] = feet.arm_matrix("front", "deployed", False) @ np.linalg.inv(
        feet.arm_matrix("front", "deployed"))
    for key in ("latch:drop", "latch:stop"):
        opened[key] = sp.mat4(None, (0., TRAVEL, 0.))
    upright = rest.copy()
    upright[arm] = pack[arm]
    return {"packed": pack, "step1": upright, "step2": opened, "step3": rest,
            "step4": sc.assembled(model, 0., False)}


def checks(machine):
    """Carry the empty overturning limit and the separate receiver through the base.

    The drive-side support line joins two toes. At incipient roll the
    vertical reactions sum to W. Use the smallest CG x, the near edge
    of the front toe and the extreme rear corner to bound front load.
    """
    result = []
    weight = max(r["mass_kg"] for r in machine.values()) * 9.81
    x = min(r["cg_xz_mm"][0] for r in machine.values())
    reaction = weight * (432 - x) / (432 - (X + 25))
    t = mc.T_MIN

    def jam(part, action, stress, rating):
        result.append(mc._row(part, action, "jam", stress, rating, source="fold"))

    # Toe transmits its moment via the last 10 mm of bridge and the bolt.
    bolt = reaction * (530 - 375) / (375 - feet.PIVOT_Z)
    moment = reaction * (530 - 230)
    anchor = moment / (230 - 151 - 5)
    jam("Outrigger", "tip at edge, bridge bears 5 mm in", reaction * 155 * 6 / (50*t*t),
        "bend")
    jam("Outrigger", "bolt head seat less open slot", bolt / (math.pi*12.8**2 - 26*7), "face")
    jam("Outrigger", "head punching, slot interrupts perimeter",
        bolt / ((math.pi*25.6 - 14)*(t - 3)), "rolling")
    jam("Outrigger", "contact on last 10 mm of bridge", (reaction + bolt) / 500, "face")
    jam("Base bridge", "root over runner, full tip moment", moment * 6 / (93*t*t), "bend")
    jam("Base bridge", "at pin hole, no load spread across bore",
        reaction * (530 - Z) * 6 / (85.5*t*t), "bend")
    jam("Base bridge", "root bolt face", anchor / 420., "face")
    result.append(mc._steel("Base bolt", "axial at bridge and toe", "jam",
                            max(bolt, anchor) / 20.5, "G2"))
    # Retain the runner tongue against a friction-limited shove across
    # the tip. The drop pin takes the orthogonal extraction component.
    force = .6 * reaction * (530 - feet.PIVOT_Z) / (feet.PIVOT_Z - 225)
    jam("Outrigger", "tongue bearing", force / (t * 10), "bear")
    jam("Outrigger", "tongue root in-plane shear", force / (24*t), "shear")
    jam("Drive runner", "notch wall in-plane shear", force / (2*10*t), "shear")
    jam("Outrigger", "drop stop side bearing on 5 mm", .6*reaction / (5*9), "bear")
    jam("Guide", "slide extraction in glue shear", .6*reaction / (math.pi*(19**2-7.25**2)),
        "rolling")
    result.append(mc._steel("Captive stop", "thread root with 24 mm lever", "jam",
                            .6*reaction * 24 / (math.pi * 4.7**3 / 32), "G5"))
    for name in ("Landing", "Stretcher"):
        jam(name, "half portal roll per bridge, net at bolt", 50*550/2 * 6/(57*t*t), "bend")
    result.append(mc._row("Landing", "80 N receiver over 226 mm", "work",
                          80 * 226/4 * 6/(64*t*t), "bend", source="fold"))
    result.append(mc._row("Receiver pad", "80 N receiver, 46 mm offset", "work",
                          80*46*6/(110*t*t), "bend", source="fold"))
    return result
