"""The merged Fork as one scene for the viewer: assembled, in use, laid out, packed and
set up, every wood piece from the variant's own profiles and every installed hardware
piece of hardware.csv, each with its own identity.

    uv run python -m spiderpig.fork_merged_scene --output viewer/public/fork.json

Steps (by name): hero, rest, pour, drive, kit, packed, step1 .. step11. The contract and
the measured results: build/fork/merged/scene-contract.md and scene.md; the check report
build/fork/merged/scene-check.json. fork_travel's own scene is untouched.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
import shapely
from scipy.spatial.transform import Rotation

from spiderpig import fork_merged_scene_hw as hw
from spiderpig import fork_merged_scene_pack as pk
from spiderpig import fork_merged_scene_parts as sp
from spiderpig.fork_merged_identity import geometry
from spiderpig.fork_merged_scene_parts import Solid, apply, mat4, rx, ry

OUT = Path("build/fork/merged")
HERO, REST, POUR = 16.0, -50.0, 30.0
SWEEP = [float(t) for t in range(-50, 31, 2)]
LEVEL = 0.0
FLOOR_GAP = 2.0           # mm between packed groups (foam-free, strapped)

STEPS = [
    ("hero", "scene", HERO, "The Fork, assembled",
     "Tray at +16°, a 6 L methuselah strapped in, funnel in the carafe."),
    ("rest", "scene", REST, "At rest", "The tray parked at −50°, bottle loaded."),
    ("pour", "scene", POUR, "Full pour", "The full swing, −50° to +30°, by the handwheel."),
    ("drive", "scene", HERO, "The drive",
     "Guard removed: screw, swivel and thrust blocks, bell pair, the X–K link."),
    ("kit", "scene", None, "Every piece",
     "Each cut part and each piece of installed hardware, laid out."),
    ("packed", "scene", LEVEL, "Packed",
     "Both sides travel at LEVEL. The loose seats and bridges fit between them."),
    ("step1", "setup", LEVEL, "Stand the drive half",
     "Lift the drive half out and stand it on its runner. A helper steadies it from now "
     "until the base is locked."),
    ("step2", "setup", LEVEL, "Unstrap the loose parts",
     "Release the cam strap; lay out the plain half, three crosspieces and two bridges."),
    ("step3", "setup", LEVEL, "Landing bridge",
     "Slide the landing bridge, with the receiver pad, in sideways under the drive "
     "runner's front wing nut (open slot)."),
    ("step4", "setup", LEVEL, "Slide the plain half onto the front bridge",
     "Stand the plain half on the landing bridge, 10 mm out, its front wing nut over the "
     "slot. Steady both halves."),
    ("step5", "setup", LEVEL, "Hook the rear bridge under both wings",
     "Slide the rear bridge in under the two rear wing nuts. Leave all four loose."),
    ("step6", "setup", LEVEL, "Hang the seats",
     "Hang the heel rest, rear saddle and neck blade in the drive rib's mortises."),
    ("step7", "setup", LEVEL, "Close the 10 mm gap at the seats",
     "Slide the plain side in 10 mm so the tenons enter its rib. Check every shoulder."),
    ("step8", "setup", LEVEL, "Tighten all four wing nuts", "Tighten the four wing nuts by hand."),
    ("step9", "setup", LEVEL, "Lock the seats",
     "Fit and snug the six thumb screws, opposite pairs."),
    ("step10", "setup", LEVEL, "Release the transport strap",
     "Support the tray and release the strap holding the plain rib at LEVEL."),
    ("step11", "setup", LEVEL, "Sweep empty",
     "Sweep the empty tray a few turns each way."),
]
NAMES = [s[0] for s in STEPS]
ASSEMBLED = {"hero", "rest", "pour", "drive"}


@dataclass
class Scene:
    module: str
    wood: list
    hardware: list
    context: list
    pins: list
    issues: list = field(default_factory=list)
    wheel: tuple | None = None          # spinner (y', z), a notch's angle, rim radius
    variant: object = None

    @property
    def solids(self):
        return [*self.wood, *self.hardware, *self.context]


# ---- context: the bottle, its webbing, the carafe (fork_travel's meshes) ------------------

def legs(size="methuselah"):
    """The two shoulder legs (1 in webbing) from the collar's slots to the heel: the collar
    module's own path (`fork_mounts._leg_path` at `collar.end`, radial `collar.RADIUS`, the
    heel slots' elevation). None without the collar module."""
    try:
        from spiderpig import fork_merged_collar as collar
    except ImportError:
        return []
    from spiderpig import fork_mounts as mounts
    path, _ = mounts._leg_path(size, {"ub": collar.end(size), "outer": collar.RADIUS})
    elev = math.radians(mounts._phi()[0])
    out = []
    half = collar.WIDTH / 2
    for n, side in enumerate((-1, 1), 1):
        pts = np.array([(u, rad * math.sin(elev) + d * math.cos(elev),
                         side * (rad * math.cos(elev) - d * math.sin(elev)))
                        for u, rad in path for d in (-half, half)])
        tri = np.array([[i, i + 1, i + 2] if i % 2 == 0 else [i + 1, i, i + 2]
                        for i in range(len(pts) - 2)])
        fc = np.vstack((tri, tri[:, ::-1]))
        out.append(Solid(f"c:shoulder-leg#{n}", "Shoulder leg", "Shoulder leg", "strap",
                         "Shoulder leg", "bottle", "tray", "strap", "webbing", "cradle", [],
                         mat4(), mesh=(pts, fc)))
    return out


def context(size="methuselah"):
    from spiderpig import fork_travel as ft
    out = []
    shoulder = legs(size)
    for p in ft.build(size).parts:
        role, mat, name = p["role"], p["material"], p["name"]
        kind = None
        if role == "bottle":
            kind = "bottle" if name != "Drip band" else None
        elif role == "receiver" and name in ("Receiver", "Wine"):
            kind = "receiver"
        elif (role == "cradle" and mat == "strap" and name in ("Body strap", "Strap tail")) or (
                name == "Bridle" and not shoulder):
            kind = "strap"
        if kind is None:
            continue
        v = np.array(p["vertices"], float).reshape(-1, 3)
        fc = np.array(p["faces"]).reshape(-1, 3)
        n = sum(1 for s in out if s.name == name) + 1
        body = "tray" if "poses" in p else "frame"
        s = Solid(f"c:{name.lower().replace(' ', '-')}#{n}", name, name, kind, name,
                  "bottle", body, mat, "", role, [], mat4(), mesh=(v, fc))
        out.append(s)
    return out + shoulder


def build(module=None, size="methuselah"):
    mod, v, note = sp.load(module)
    if note:
        print("warning:", note, file=sys.stderr)
    wood, unplaced = sp.wood(mod, v)
    wheel = sp.wheel_frame(wood)
    if wheel is not None:                # the knob sits on the wheel's spinner hole
        for s in wood:
            if s.key == "spinner-knob" and abs(s.place[1, 3]) < 1e-9 and \
                    abs(s.place[2, 3]) < 1e-9:
                s.place = mat4(None, (0.0, *wheel[0])) @ s.place
    shop, pins, _loose = hw.all_hardware(mod, v, sp.basket(), wheel)
    issues = [f"wood not placed: {k}" for k in unplaced] + shop.issues
    if mod.__name__ != "spiderpig.fork_merged":
        issues.insert(0, note or f"source is {mod.__name__}, not fork_merged")
    return Scene(mod.__name__, wood, shop.solids, context(size), pins, issues,
                 wheel=wheel, variant=v)


# ---- where each part is at each step ------------------------------------------------------

def half(s: Solid):
    """Which rigid group a solid travels with when the machine comes apart."""
    if s.kind == "wood":
        if s.key in ("saddle-neck", "saddle-neck-b"):
            return "neck"
        if s.key.startswith("saddle-rear"):
            return "rear"
        if s.key == "heel-rest":
            return "heel"
        if s.key in ("bridge", "bridge-foot", "receiver-pad") or s.group == "base":
            return "landing" if s.body_vertices()[:, 0].mean() < 184.0 else "stretcher"
        if s.group in ("loose", "bottle"):
            return "bag"               # fitted with the bottle (the shoulder collar)
        return "drive" if s.group in ("drive", "guard") else "plain"
    if s.kind == "hardware":
        if s.item == hw.ITEMS["funnel"]:
            return "funnel"
        if not s.placed or s.group == "loose" or s.name in ("seat thumb screw",) or \
                (s.name == "1/4 x 1 fender washer" and "seat" in s.where):
            return "bag"
        if s.name == "seat square nut":
            return {"neck": "neck", "rear": "rear", "heel": "heel"}[s.where.split()[0]]
        return "plain" if s.group == "plain" else "drive"
    return "context"


LEAD = 25.4 / 13          # 1/2-13 screw, mm per turn


def phase(scene, tilt, held=True):
    """The screw's turn (deg) at tilt: continuous with the travel from LEVEL, and when held
    snapped to put a rim notch under the frame-fixed pawl (the hold only stops there)."""
    if scene.wheel is None:
        return 0.0
    from spiderpig import fork_thin as th
    g = th.mech()
    i = sp.tilt_index(tilt)
    run = 360.0 * (np.linalg.norm(g["A"] - g["N"][i]) - np.linalg.norm(g["A"] - g["N"][50]))
    run /= LEAD
    _spin, notch, r = scene.wheel
    d = sp.drive_mod()
    px, py = d.pawl_point()

    def target(j):
        y = apply(np.array([[px, py, th.SCREW_Z]]),
                  np.linalg.inv(sp.bodies(j)["shaft"]))[0][1]
        return math.degrees(math.acos(max(-1.0, min(1.0, y / r)))) - notch

    if not held:
        return run + target(50)
    step = 360.0 / d.NOTCH["n"]
    t = target(i)
    return t + step * round((run - t) / step)


def is_pawl(s):
    return s.kind == "hardware" and s.where.startswith("hold pawl")


def assembled(scene, tilt, bottle=True, guard=True, pins_in=False, held=True):
    """{id: world 4x4 or None} with the machine assembled at tilt; held: the pawl in a
    notch, else lifted (cranking)."""
    b = sp.bodies(sp.tilt_index(tilt), phase(scene, tilt, held))
    lift = mat4() if held or scene.wheel is None else mat4(
        None, (0.0, 0.0, sp.drive_mod().pawl()["lift"]))
    out = {}
    for s in scene.solids:
        w = b[s.body]
        if not s.placed:
            w = None
        if s.kind == "hardware" and s.item == hw.ITEMS["funnel"]:
            w = b["frame"] if bottle else None
        if (s.kind in ("bottle", "strap", "receiver") or s.group == "loose") and not bottle:
            w = None
        if not guard and s.group == "guard" and s.key != "shoe":
            w = None
        if w is not None and is_pawl(s):
            w = lift @ w
        out[s.id] = w
    if not pins_in:
        out.update(pins_out(scene))
    return out


def pins_out(scene):
    """Level pins and keepers out, lying on the table beside the drive runner's foot."""
    out = {}
    pins = [s for s in scene.pins if s.name == "level pin"]
    keeps = [s for s in scene.pins if s.name == "level pin keeper"]
    for n, (p, k) in enumerate(zip(pins, keeps, strict=True)):
        z = 262.0 + 30.0 * n
        # own z (the shank) along +x, head down at x 520, the keeper on the tip
        r = ry(90.0)
        out[p.id] = mat4(r, (520.0, 6.6, z)) @ np.linalg.inv(p.place)
        out[k.id] = mat4(r, (520.0 + 114.3 - 14.0, 6.6, z)) @ np.linalg.inv(k.place)
    return out


def table_spots(scene, ids, origin, width=600.0, gap=8.0):
    """A small flat lay for the given solids at a table origin (x, z)."""
    ss = [s for s in scene.solids if s.id in ids]
    lay, _ = pk.kit_layout(ss, gap=gap, wood_w=width, hw_w=width)
    t = mat4(None, (origin[0], 0.0, origin[1]))
    return {s.id: t @ lay[s.id] @ np.linalg.inv(s.place) for s in ss}


WING_RAISE = 9.0          # loose wing nut and washer: the bridge (y 12-24) slides under


def is_wing(s):
    return s.kind == "hardware" and "bridge lock" in s.where and s.name != \
        "bridge elevator bolt"


# ---- packing -----------------------------------------------------------------------------

UP = rx(-90.0)              # machine +z (the drive side's outside) up


def lay_downs(ups="xyz", yaws=(0.0, 90.0)):
    """Rotations putting each named machine axis up (a capital: down), at each yaw."""
    table = {"x": sp.rz(90.0), "X": sp.rz(-90.0), "y": np.eye(3), "Y": rx(180.0),
             "z": UP, "Z": rx(90.0)}
    return [ry(yaw) @ table[a] for a in ups for yaw in yaws]


ALL = "xXyYzZ"
YAW4 = (0.0, 90.0, 180.0, 270.0)


def pack(scene, order=None, pad=200):
    """The bundle at LEVEL: the drive half mechanism up, then each group dropped where it
    adds least to the bundle's box: the plain half over its 24 lay-downs, the crosspieces,
    bridges, funnel and the bag of loose hardware flat. Each rests at its lowest
    collision-free height on a 2.5 mm plan grid (column-wise: nothing tucks under an
    overhang, so the result is conservative). {id: world}, groups, report."""
    b = sp.bodies(sp.tilt_index(LEVEL), phase(scene, LEVEL))
    groups: dict[str, list] = {}
    for s in scene.solids:
        g = half(s)
        if g != "context":
            groups.setdefault(g, []).append(s)
    bag = table_spots(scene, {s.id for s in groups["bag"]}, (0.0, 0.0), width=260.0,
                      gap=3.0)

    def entries(g, r):
        out = []
        for s in groups[g]:
            w = bag[s.id] if g == "bag" else b[s.body]
            if is_wing(s):
                w = mat4(None, (0.0, WING_RAISE, 0.0)) @ w
            out.append((s, mat4(r) @ w))
        return out

    loose = ["landing", "stretcher", "heel", "rear", "neck", "funnel", "bag"]
    order = order or ["plain", *loose]
    placed: dict[str, np.ndarray] = {}
    d = pk.Height(entries("drive", UP))
    pc = int(pad / d.pitch)
    nx, nz = np.shape(d.top)[0], np.shape(d.top)[1]
    top: Any = np.full((nx + 2 * pc, nz + 2 * pc), -1e6)
    top = pk.stamp(top, d, pc, pc, 0)
    placed["drive"] = mat4(None, pk.world_of(d, pc, pc, 0)) @ mat4(UP)
    box_ = [pc, pc, pc + nx, pc + nz, float(d.top.max())]
    report = {"order": ["drive"], "rests_mm": {"drive": 0.0}}
    for g in order:
        rots = lay_downs("zZ", YAW4) if g == "plain" else lay_downs(ALL, YAW4) \
            if g == "funnel" else (
            lay_downs("y") if g == "bag" else lay_downs(ALL, (0.0, 90.0)))
        best = None
        for r in rots:
            h = pk.Height(entries(g, r))
            for height, ox, oz, rest in pk.drop(top, h, FLOOR_GAP, 8, top.shape):
                x0, z0 = min(box_[0], ox), min(box_[1], oz)
                x1 = max(box_[2], ox + int(h.top.shape[0]))
                z1 = max(box_[3], oz + int(h.top.shape[-1]))
                hgt = max(height, box_[4])
                cost = ((x1 - x0) * (z1 - z0) * hgt, hgt, height)
                if best is None or cost < best[0]:
                    best = (cost, r, h, ox, oz, rest, (x0, z0, x1, z1, hgt))
        assert best is not None
        _c, r, h, ox, oz, rest, found = best
        box_ = list(found)
        top = pk.stamp(top, h, ox, oz, rest)
        placed[g] = mat4(None, pk.world_of(h, ox, oz, rest)) @ mat4(r)
        report["order"].append(g)
        report["rests_mm"][g] = round(rest * h.pitch, 1)
    out = {}
    for g in groups:
        for s, w in entries(g, np.eye(3)):
            out[s.id] = placed[g] @ w
    report["box_mm"] = [round((box_[2] - box_[0]) * d.pitch, 1), round(box_[4] * d.pitch, 1),
                        round((box_[3] - box_[1]) * d.pitch, 1)]
    return out, groups, report


def best_pack(scene):
    """Both orders (plain half first, or the loose groups first); the smaller bundle."""
    loose = ["landing", "stretcher", "heel", "rear", "neck", "funnel", "bag"]
    runs = [pack(scene, ["plain", *loose]), pack(scene, [*loose, "plain"]),
            pack(scene, [*loose[:2], "plain", *loose[2:]])]
    out, groups, rep = min(runs, key=lambda r: np.prod(r[2]["box_mm"]))
    # centre the bundle in plan, its lowest point on the table
    by = {s.id: s for s in scene.solids}
    v = np.vstack([apply(by[i].own_mesh()[0], w @ by[i].place) for i, w in out.items()])
    lo, hi = v.min(0), v.max(0)
    t = mat4(None, (-(lo[0] + hi[0]) / 2, -lo[1], -(lo[2] + hi[2]) / 2))
    return {i: t @ w for i, w in out.items()}, groups, rep


# ---- one transform per part per step ------------------------------------------------------

def frames_for(scene, checks=True):
    """{step: {id: world or None}}, {anim step: [{id: world}]}, measurements."""
    frames = {}
    frames["hero"] = assembled(scene, HERO)
    frames["rest"] = assembled(scene, REST)
    frames["pour"] = assembled(scene, POUR)
    frames["drive"] = assembled(scene, HERO, guard=False)
    kit_ids = [s for s in scene.solids if s.kind in ("wood", "hardware")]
    kit, table = pk.kit_layout(kit_ids)
    frames["kit"] = {s.id: (kit[s.id] @ np.linalg.inv(s.place) if s.id in kit else None)
                     for s in scene.solids}
    packed, groups, prep = best_pack(scene)
    frames["packed"] = {s.id: packed.get(s.id) for s in scene.solids}
    frames.update(setup(scene, packed, groups))
    anim = {"pour": [assembled(scene, t, held=False) for t in SWEEP],
            "step11": [assembled(scene, t, bottle=False, held=False) for t in SWEEP]}
    return frames, anim, {"table": table, "pack": prep}


def setup(scene, packed, groups):
    """step1 .. step11, from the opened bundle (set 1.3 m along +x) to ready to load. The
    drive half stands first (a helper steadies it); what it leaves in the bundle settles
    onto the table; the landing bridge goes on the drive side, then the plain half comes
    to it. step4 is the first step with both halves standing apart, each on its own
    runner (the frame `fork_merged_balance` measures each half alone in)."""
    lvl = assembled(scene, LEVEL, bottle=False, pins_in=True)
    away = mat4(None, (1300.0, 0.0, 0.0))
    bundle = {k: away @ w for k, w in packed.items()}
    gid = {s.id: g for g, ss in groups.items() for s in ss}
    loose = ("neck", "rear", "heel", "landing", "stretcher", "funnel")
    aside = table_spots(scene, {s.id for g in loose for s in groups[g]}, (-1250.0, -950.0))
    bag = table_spots(scene, {s.id for s in groups["bag"]}, (-1250.0, 420.0), width=300.0)
    rest = [g for g in groups if g != "drive"]
    # the bundle without the drive half (step1), and the plain half alone (steps 2-3)
    opened = settle([[(s, bundle[s.id]) for s in groups[g]] for g in rest])
    plain_out = settle([[(s, bundle[s.id]) for s in groups["plain"]]])
    out_pins = pins_out(scene)
    fit = {"landing": 3, "stretcher": 5, "neck": 6, "rear": 6, "heel": 6, "funnel": 99}
    seat = {s.id for s in groups["bag"] if s.name == "seat thumb screw" or (
        s.name == "1/4 x 1 fender washer" and "seat" in s.where)}
    out = {}
    for n in range(1, 12):
        st = {}
        dz = -10.0 if n < 7 else 0.0
        for s in scene.solids:
            g = gid.get(s.id, "context")
            w = None
            if g in ("drive", "plain"):
                if g == "plain" and n < 4:
                    w = opened[s.id] if n == 1 else plain_out[s.id]
                elif s in scene.pins and n >= 10:
                    w = out_pins[s.id]
                else:
                    w = lvl[s.id]
                    if w is not None and is_wing(s) and n < 8:
                        w = mat4(None, (0.0, WING_RAISE, 0.0)) @ w
                    if w is not None and g == "plain":
                        w = mat4(None, (0.0, 0.0, dz)) @ w
            elif g in loose:
                w = opened[s.id] if n < 2 else (aside[s.id] if n < fit[g] else lvl[s.id])
            elif g == "bag":
                w = opened[s.id] if n < 2 else (lvl[s.id] if s.id in seat and n >= 9
                                                 else bag[s.id])
            st[s.id] = w
        out[f"step{n}"] = st
    return out


def settle(groups, pitch=2.5, gap=FLOOR_GAP):
    """Rigid groups [(solid, world)] dropped straight down, lowest first, onto the table
    and onto each other (the plan grid of `pack`); {id: world}. A group that reaches the
    table rests with its lowest vertex at y 0."""
    hs = sorted(((pk.Height(e, pitch), e) for e in groups if any(s.prisms for s, _ in e)),
                key=lambda t: t[0].lo[1])
    x0 = min(int(h.lo[0]) for h, _ in hs) - 2
    z0 = min(int(h.lo[2]) for h, _ in hs) - 2
    nx = max(int(h.lo[0]) + h.top.shape[0] for h, _ in hs) - x0 + 2
    nz = max(int(h.lo[2]) + h.top.shape[1] for h, _ in hs) - z0 + 2
    top: Any = np.full((nx, nz), -1e6)
    out = {}
    for h, ents in hs:
        ox, oz = int(h.lo[0]) - x0, int(h.lo[2]) - z0
        rest = pk.rest_at(top, h, ox, oz, math.ceil(gap / pitch))
        top = pk.stamp(top, h, ox, oz, rest)
        dy = (rest - h.lo[1]) * pitch
        if rest == 0.0:             # on the table: its mesh, not its voxels, touches it
            dy = -min(float(apply(s.own_mesh()[0], w @ s.place)[:, 1].min()) for s, w in ents)
        for s, w in ents:
            out[s.id] = mat4(None, (0.0, dy, 0.0)) @ w
    return out


# ---- checks ------------------------------------------------------------------------------

def glass(size="methuselah", step=5.0):
    """Check-only solid: the bottle's turned profile (cradle_forms.SIZES) on the tray's
    u axis, discs of the smaller radius of each 5 mm step. Not exported."""
    from spiderpig import cradle_forms as f
    b = f.SIZES[size]
    us = np.arange(0.0, b.length + 1e-9, step)
    prisms = [sp.Prism(sp.disc(min(b.radius_at(a), b.radius_at(c))), a, c)
              for a, c in pairwise(us)]
    return Solid("check:bottle", "bottle (check)", "bottle", "bottle", size, "bottle",
                 "tray", "glass", "", "bottle", prisms, sp.along("x", (0.0, 0.0, 0.0)))


def check(scene, frames, cache=None, *, pose=assembled, setup_count=11):
    """Volume shared by any two solids at each assembled tilt (machine sweep), packed, and
    each setup step; kit overlaps in plan. Returns a report."""
    cache = {} if cache is None else cache
    by = {s.id: s for s in scene.solids}
    rep = {}

    def run(name, st):
        ents = [(by[i], w) for i, w in st.items() if w is not None and by[i].prisms]
        return pk.clashes(ents, cache=cache)

    bottle = glass()
    by[bottle.id] = bottle
    for t in (REST, -25.0, LEVEL, HERO, POUR):
        st = pose(scene, t)
        st[bottle.id] = sp.bodies(sp.tilt_index(t))["tray"]
        rep[f"assembled {t:+.0f}"] = run("a", st)
    rep["packed"] = run("packed", frames["packed"])
    for n in range(1, setup_count + 1):
        key = f"step{n}"
        rep[key] = run(key, frames[key])
    # kit: plan footprints must not overlap
    polys = []
    for s in scene.solids:
        w = frames["kit"].get(s.id)
        if w is None:
            continue
        v = apply(s.own_mesh()[0], w @ s.place)
        polys.append((s.id, shapely.MultiPoint(v[:, [0, 2]]).convex_hull))
    tree = shapely.STRtree([p for _, p in polys])
    rep["kit plan overlaps"] = [
        (sid, polys[j][0]) for i, (sid, p) in enumerate(polys)
        for j in tree.query(p, predicate="intersects")
        if j > i and p.intersection(polys[j][1]).area > 1.0]
    return rep


# ---- export ------------------------------------------------------------------------------

def frame(w, visible=True):
    if w is None:
        return [0, 0, 0, 0, 0, 0, 1, 0]
    q = Rotation.from_matrix(w[:3, :3]).as_quat()
    return [*np.round(w[:3, 3], 3).tolist(), *np.round(q, 7).tolist(), int(visible)]


def bounds_of(scene, st):
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for s in scene.solids:
        w = st.get(s.id)
        if w is None:
            continue
        v = apply(s.own_mesh()[0], w @ s.place)
        lo, hi = np.minimum(lo, v.min(0)), np.maximum(hi, v.max(0))
    return lo, hi


# What each later setup step changes: the plate zooms its view on these (the step's camera
# target and radius); every other step's camera fits all it shows.
SEATS = ("heel", "rear", "neck")
FOCUS = {
    "step4": lambda s, g: g == "landing" or (is_wing(s) and front(s)),
    "step5": lambda s, g: g == "stretcher" or (is_wing(s) and not front(s)),
    "step6": lambda s, g: g in SEATS or s.key in ("rib-a", "rib-b"),
    "step7": lambda s, g: g in SEATS or s.key in ("rib-a", "rib-band-a"),
    "step8": lambda s, g: g in ("landing", "stretcher") or is_wing(s),
    "step9": lambda s, g: g in SEATS or (s.kind == "hardware" and "seat" in s.where),
    "step10": lambda s, g: s.body == "tray" and s.kind == "wood" and g != "bag",
    "step11": lambda s, g: (s.body == "tray" and s.kind == "wood" and g != "bag")
    or s.key in ("drive-wheel", "spinner-knob"),
}
def front(s):
    """Whether a base piece sits at the landing (front) end of the runners."""
    return bool(s.body_vertices()[:, 0].mean() < 184.0)


FOCUS_MIN_R = 160.0       # mm: a zoomed view never closes in tighter than this


def focus_box(scene, name, st):
    """The bounds of what step `name` is about, or None (fit everything)."""
    test = FOCUS.get(name)
    if test is None:
        return None
    ids = {s.id for s in scene.solids if test(s, half(s))}
    lo, hi = bounds_of(scene, {i: w for i, w in st.items() if i in ids})
    return (lo, hi) if np.all(np.isfinite(lo)) else None


CAMERA = {"hero": (-0.62, 0.42, 0.66), "rest": (0.0, 0.05, 1.0), "pour": (0.0, 0.05, 1.0),
          "drive": (0.55, 0.35, 0.76), "kit": (-0.25, 0.92, 0.3),
          "packed": (-0.6, 0.55, 0.58),
          # setup: the plate's one direction (viewer/src/fork/plates.ts DIRS.setup), but the
          # rear bridge from behind the plain side, where the drive box does not hide it
          **{f"step{n}": (-0.9, 0.62, 1.0) for n in range(1, 12)},
          "step5": (0.35, 0.9, -1.0)}


def export(scene, frames, anim, meta, rep, *, sequence=STEPS, focus=focus_box):
    steps = []
    for name, kind, tilt, title, body in sequence:
        lo, hi = bounds_of(scene, frames[name])
        d = np.array(CAMERA.get(name, (-0.62, 0.42, 0.66)))
        flo, fhi = focus(scene, name, frames[name]) or (lo, hi)
        r = float(np.linalg.norm(fhi - flo)) / 2
        if flo is not lo:
            r = max(FOCUS_MIN_R, 1.1 * r)
        st = {"name": name, "title": title, "body": body, "kind": kind,
              "tilt_deg": tilt, "bounds": {"min": lo.round(1).tolist(),
                                            "max": hi.round(1).tolist()},
              "camera": {"target": ((flo + fhi) / 2).round(1).tolist(),
                         "dir": (d / np.linalg.norm(d)).round(4).tolist(),
                         "radius": round(r, 1)}}
        if name in anim:
            st["anim"] = {"tilt_deg": SWEEP, "seconds": 6, "loop": "pingpong"}
        if name == "packed":
            st["dims"] = dims(lo, hi)
        steps.append(st)
    parts = []
    for s in scene.solids:
        v, fc = s.own_mesh()
        v = apply(v, s.place)                  # body frame
        mid = (v.min(0) + v.max(0)) / 2
        off = mat4(None, mid)
        fr = []
        for name, *_ in sequence:
            w = frames[name].get(s.id)
            fr.append(frame(None if w is None else w @ off, w is not None))
        p = {"id": s.id, "name": s.name, "label": s.label, "kind": s.kind,
             "key": s.key, "group": s.group, "body": s.body, "role": s.role,
             "material": s.material, "finish": s.finish,
             "qty_key": s.item or s.key,
             "vertices": np.round(v - mid, 2).flatten().tolist(),
             "faces": np.asarray(fc).flatten().tolist(), "frames": fr}
        if s.kind == "hardware":
            p["item"], p["where"] = s.item, s.where
        if s.kind == "strap":
            p["of"] = "One inch cam straps 4-pack"
        moving = s.body != "frame" or is_pawl(s)
        if moving:
            p["sweep"] = {k: [frame(None if a[s.id] is None else a[s.id] @ off,
                                    a[s.id] is not None) for a in seq]
                          for k, seq in anim.items()}
        parts.append(p)
    lo, hi = bounds_of(scene, frames["packed"])
    return {"version": "fork-merged-scene/1",
            "source": {"geometry": geometry(scene.variant),
                       "module": scene.module, "commit": commit(), "size": "methuselah",
                       "provisional": provisional(scene, rep)},
            "steps": steps, "box": (hi - lo).round(1).tolist(), "parts": parts,
            "metrics": meta, "issues": scene.issues + rep_issues(rep)}


HARD = ("needed", "not placed", "unknown", "no drawable", "no basket item", "needs a",
        "failed", "source is")


def provisional(scene, rep):
    """True unless the scene is fork_merged's, every piece placed and counted against the
    basket, and (when checked) nothing shares volume."""
    return (scene.module != "spiderpig.fork_merged"
            or any(h in i for i in scene.issues for h in HARD)
            or any(bool(v) for v in rep.values()))


def dims(lo, hi):
    lo, hi = np.round(lo, 1), np.round(hi, 1)
    return [{"a": [lo[0], lo[1], hi[2]], "b": [hi[0], lo[1], hi[2]],
             "text": f"{hi[0] - lo[0]:.0f} mm"},
            {"a": [hi[0], lo[1], lo[2]], "b": [hi[0], lo[1], hi[2]],
             "text": f"{hi[2] - lo[2]:.0f} mm"},
            {"a": [hi[0], lo[1], hi[2]], "b": [hi[0], hi[1], hi[2]],
             "text": f"{hi[1] - lo[1]:.0f} mm"}]


def rep_issues(rep):
    out = []
    for k, v in rep.items():
        if v:
            out.append(f"{k}: {len(v)} overlaps, largest {v[0]}")
    return out


def commit():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ""


def metrics(scene, frames, prep, table):
    wood = scene.wood
    hard = list(scene.hardware)
    lo, hi = bounds_of(scene, frames["packed"])
    size = hi - lo
    # the bundle laid with its least dimension as the depth
    dep = float(min(size))
    by_item: dict[str, list] = {}
    for s in hard:
        by_item.setdefault(s.item, [0, 0])
        by_item[s.item][0] += 1
        by_item[s.item][1] += int(s.placed)
    return {
        "wood_pieces": len(wood), "profiles": len({s.key for s in wood}),
        "hardware_pieces": len(hard), "hardware_items": len(by_item),
        "hardware_unplaced": sum(1 for s in hard if not s.placed and s.item not in (
            hw.ITEMS["strap"],)),
        "hardware": {k: {"pieces": a, "installed_in_scene": b} for k, (a, b) in
                     sorted(by_item.items())},
        "packed_mm": {"x": round(float(size[0]), 1), "y_up": round(float(size[1]), 1),
                      "z": round(float(size[2]), 1)},
        "packed_litres": round(float(np.prod(size)) / 1e6, 1),
        "packed_depth_mm": round(dep, 1),
        "pack_order": prep["order"],
        "kit_table_mm": [round(table[2] - table[0]), round(table[3] - table[1])],
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--output", type=Path, default=Path("viewer/public/fork.json"))
    ap.add_argument("--module", default=None, help="variant module (default fork_merged, "
                    "else fork_onetool)")
    ap.add_argument("--check", action="store_true", help="intersection checks; exit 1 on any")
    args = ap.parse_args(argv)
    scene = build(args.module)
    frames, anim, info = frames_for(scene)
    meta = metrics(scene, frames, info["pack"], info["table"])
    rep = check(scene, frames) if args.check else {}
    if rep:
        meta["checks"] = {k: len(v) for k, v in rep.items()}
        OUT.mkdir(parents=True, exist_ok=True)
        (OUT / "scene-check.json").write_text(json.dumps(
            {"metrics": {k: v for k, v in meta.items() if k != "hardware"},
             "issues": scene.issues, "clashes": rep}, indent=1))
    data = export(scene, frames, anim, meta, rep)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    print(json.dumps({k: v for k, v in meta.items() if k != "hardware"}, indent=1))
    for i in data["issues"]:
        print("issue:", i)
    if args.check and any(rep.values()):
        sys.exit(1)


if __name__ == "__main__":
    main()


__all__ = ["build", "check", "export", "frames_for", "main", "math"]
