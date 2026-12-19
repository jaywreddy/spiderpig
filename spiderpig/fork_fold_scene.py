"""The folding Fork in the project's offline viewer, using the actual cut profiles."""
from __future__ import annotations

from collections import Counter

import numpy as np
from shapely import Point, Polygon

from spiderpig import fork_fold_seats as seats
from spiderpig import fork_fold_structure as drive
from spiderpig import fork_merged as original
from spiderpig import fork_merged_drive as wheel
from spiderpig import fork_merged_scene as scene
from spiderpig import fork_merged_scene_hw as hardware
from spiderpig import fork_merged_scene_pack as pack
from spiderpig import fork_merged_scene_parts as sp


def controls(v):
    """A plain wheel and permanent solid thrust lands. No indexing or lost travel."""
    p = next(p for p in v.profiles if p.key == "drive-wheel")
    p.poly = Polygon(Point(0, 0).buffer(wheel.WHEEL_R, quad_segs=64).exterior,
                     list(p.poly.interiors))
    p.part = "Handwheel, hex drive and square spinner seat"
    p = next(p for p in v.profiles if p.key == "fuse-washer")
    p.poly = Point(0, 0).buffer(26.6).difference(Point(0, 0).buffer(6.75))
    p.key = "thrust-land"
    p.part = "Solid thrust land, both collars"
    v.pockets.pop("fuse-washer")
    v.place[p.key] = lambda _: [("x", *wheel.stack()[k], "shaft", "drive", None)
                                for k in ("fuse", "inner_fuse")]


def common(v, spec):
    """Hardware inherited from the merged study, less the base and index plunger.

    The idle-side gap becomes service travel. Moving both the spacer and
    the locknut 12 mm outboard lets the post carry the full second ply.
    """
    with drive.geometry(spec):
        wood, unplaced = sp.wood(original, v)
    if unplaced:
        raise ValueError(f"Unplaced wood {unplaced}")
    spin = sp.wheel_frame(wood)
    if "spinner" in v.dims:
        spin = v.dims["spinner"], 0., wheel.WHEEL_R
    assert spin is not None
    knob = next(s for s in wood if s.key == "spinner-knob")
    if not np.any(knob.place[1:3, 3]):
        knob.place = sp.mat4(None, (0., *spin[0])) @ knob.place
    shop, pins, _loose = hardware.all_hardware(original, v, sp.basket(), spin)
    hard = []
    for s in shop.solids:
        if ((scene.is_pawl(s) and "spinner" not in v.dims) or s.role == "base"
                or s.where == "plain lip, in the gap"):
            continue
        if s.where in ("plain lip, under the lock", "plain lip, lock"):
            s.place[2, 3] += seats.POST[0] - original.Z["tower"][0]
        if s.item in (sp.ITEMS["bolt45"], sp.ITEMS["bolt8"]):
            pivot = "O2" if s.item == sp.ITEMS["bolt8"] else {
                "driven": "lip", "plain": "plain_lip"}.get(s.where.split()[0], s.where.split()[0])
            grade = spec.grade(pivot)[1:]
            s.label = s.label.replace("Grade 8", f"Grade {grade}")
            s.item = s.key = s.item.replace("Grade 8", f"Grade {grade}")
            s.id = s.id.replace("Grade 8", f"Grade {grade}")
            s.finish = f"grade {grade}"
        hard.append(s)
    return scene.Scene("spiderpig.fork_fold", wood, hard, scene.context(), pins,
                       shop.issues, wheel=spin, variant=v)


def assembled(model, angle, bottle=True, guard=True, held=True):
    return scene.assembled(model, angle, bottle=bottle, guard=guard, held=held)


def export(model, sequence, setup, detail, *, check=True):
    """Each setup pose is a mapping of component ID to world transform or None."""
    frames = {n: assembled(model, a) for n, a in (("hero", scene.HERO), ("rest", scene.REST),
                                                ("pour", scene.POUR))}
    frames["drive"] = assembled(model, scene.HERO, bottle=False, guard=False)
    frames["limiter"], notes, direction = detail
    frames.update(setup)
    solids = model.wood + model.hardware
    if Counter(s.item for s in model.hardware) != Counter(sp.basket(model.variant.basket_path)):
        raise ValueError("Installed hardware and manifest differ")
    kit, table = pack.kit_layout(solids)
    frames["kit"] = {s.id: kit[s.id] @ np.linalg.inv(s.place) for s in solids}
    anim = {"pour": [assembled(model, t, held=False) for t in scene.SWEEP]}
    meta = scene.metrics(model, frames, {"order": list(setup)}, table)
    count = len(setup) - 1
    rep = scene.check(model, frames, pose=assembled, setup_count=count) if check else {}
    data = scene.export(model, frames, anim, meta, rep, sequence=sequence,
                        focus=lambda *_: None)
    data["version"] = "fork-fold-scene/1"
    data["foldActions"] = count
    data["source"]["provisional"] = not check or bool(data["issues"])
    for step in data["steps"]:
        if step["name"] == "limiter":
            step["notes"] = notes
            step["camera"]["dir"] = direction
    return data, rep
