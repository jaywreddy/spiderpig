"""Flat-pack layout of a pourer form from its own meshes: which modules come apart, how they
are posed and turned for storage, and where each sits in a conservative shelf stack.

``pack(key, parts)`` takes one assembled ``Model.parts`` list (the viewer schema of
``viewer/src/forms/data.ts``: flat ``vertices``/``faces``, optional per-θ ``poses`` and
``spin``, an optional ``pack_group`` tag) and returns ``(packed, metrics)``: the packed
parts in the same schema, every one static (no ``poses``, ``spin`` or ``pack_group``), and
JSON-ready metrics. Lengths are mm; the packed scene is y up, the footprint on x and z,
centred on x = z = 0 and standing on y = 0.

How it decides, in order (each choice is listed again in ``metrics["assumptions"]``):

1. The glassware goes: roles ``bottle`` and ``receiver``. Everything else is kept, the
   straps, guards and every fastener included.
2. Modules. A part's ``pack_group`` wins. Untagged: ``Plinth``, ``Landing``, ``Receiver
   seat`` and any static ``base`` part across z = 0 are the plinth board, one piece; the
   rigid body carrying most ``cradle`` parts is the tray (glued, one module, on the
   existing forms); the rest is the left (z > 0, the builder's ``rib-left`` side) or right
   (z <= 0) frame half, its feet, haunches, links, drive and guard still on it. An
   untagged tray part on a form whose tray is tagged joins the nearest tagged tray group
   (a bearing land its rib).
3. Pins: a ``pivot`` part named ``<joint> shaft|washer|face|socket|inner stub`` belongs to
   the pin assembly of that joint (same path, contiguous along its axis). An assembly
   locates every part whose outline (2-D hull across its axis) holds its axis and whose
   span along it comes within ``AXIAL_TOL`` of the assembly's. One module located: it
   stays in, with that module. Two or more: it is undone for packing and travels in the
   loose-pin bag, and it is reported in ``metrics["undo"]``.
4. Tagged forms only (``pinned_ribs``): a ``rib-left`` / ``rib-right`` whose undone pins
   join it to one frame half only stays pinned to that half (the side's pins stay
   assembled; the rib leaves the V supports, heel gate and straps instead).
5. Storage frame: a module of one rigid body may take its own frame (the tray's: bottle
   axis on x); otherwise every body of the module takes one common pose row, the one of
   the ``N`` solved rows with the smallest bounding box, so the linkage left on a frame
   half is in a configuration it really reaches. The thinnest box side is turned to y.
6. Shelf stack: modules are boxes inflated by ``clearance``; layers are filled tallest
   first with MaxRects (best short side fit, 90 degree turns in plane), each layer resting
   on an ideal flat shelf at the top of the one below plus ``clearance``. The footprint is
   searched on a grid, with three greedy fill orders, for the smallest used volume. Not a
   proof of optimality.

Clearance is checked on the packed vertices' axis-aligned boxes (``min_gap_mm``), which
over-states every module's room, so no two modules can interpenetrate.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import re
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np
from shapely import MultiPoint, Point

GLASS = {"bottle", "receiver"}
PLINTH_NAMES = {"Plinth", "Receiver seat", "Landing"}
PIN = re.compile(r"^(?P<joint>.+) (?P<piece>shaft|washer|face|socket|inner stub)$")
FASTENERS = {"Floor bolt": "unscrew from the plinth"}
"""Fasteners whose mesh is the head only and that hold a module to another."""
TRAY_TAGS = ("rib-left", "rib-right", "front", "rear", "heel", "straps")
FRAMES = ("left-frame", "right-frame")
LEFT_Z = 1
"""The builder tags the +z rib ``rib-left`` (``cradle_forms.open_sides``): +z is left."""
AXIAL_TOL = 3.5
"""mm: a pin end this close to a face along its axis locates that part (the swivel nut's
trunnion stubs stop 0-3 mm short of it)."""
CLEARANCE = 10.0
BAG_GAP = 3.0
VARIANTS = {"reed": "relay", "fork": "relay", "loop": "orbit"}
"""The new forms and the existing mechanism each one reuses."""
LABELS = {
    "plinth": "Plinth board", "tray": "Glued tray", "left-frame": "Left frame half",
    "right-frame": "Right frame half", "pins": "Loose pins (bagged)",
    "rib-left": "Left side rib", "rib-right": "Right side rib", "front": "Front V support",
    "rear": "Rear V support", "heel": "Heel gate", "straps": "Straps",
}
THIN_TO_Y = (np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]),   # x thin: new y = old x
             np.eye(3, dtype=int),
             np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]))   # z thin: new y = old z
"""Proper rotations (row-vector convention, ``v @ R``) that turn axis k to y."""
TURN_Y = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])
"""A quarter turn about y (x -> z): a footprint rotated in plane."""


@dataclass
class Item:
    index: int
    part: dict
    local: np.ndarray
    poses: np.ndarray | None
    tag: str | None

    @property
    def sig(self):
        return "static" if self.poses is None else self.poses.round(3).tobytes()

    def at(self, row):
        if self.poses is None or row is None:
            return self.local
        x, y, z, deg = self.poses[row]
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return self.local @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (x, y, z)


@dataclass
class Assembly:
    joint: str
    items: list[Item]
    module: str | None = None
    located: list[str] = field(default_factory=list)


def _box(v):
    return np.vstack((v.min(0), v.max(0)))


def _side(z):
    return "left-frame" if z * LEFT_Z > 0 else "right-frame"


def _box_gap(a, b):
    """Largest separation along any axis; negative when the boxes overlap."""
    return float(max(np.max(b[0] - a[1]), np.max(a[0] - b[1])))


def _on_plinth(it, row):
    """A static base part across the centre plane (both sides' feet stand on it)."""
    z = _box(it.at(row))[:, 2]
    return it.part["role"] == "base" and it.poses is None and z[0] < 0 < z[1]


def _items(parts):
    rows = None
    items = []
    for i, p in enumerate(parts):
        v = np.asarray(p["vertices"], float).reshape(-1, 3)
        poses = None
        if p.get("poses") is not None:
            poses = np.asarray(p["poses"], float)
            if poses.ndim != 2 or poses.shape[1] != 4:
                raise ValueError(f"parts[{i}] {p['name']}: poses must be rows of 4")
            if rows is not None and len(poses) != rows:
                raise ValueError(f"parts[{i}] {p['name']}: {len(poses)} pose rows, not {rows}")
            rows = len(poses)
        items.append(Item(i, p, v, poses, p.get("pack_group")))
    return items, rows or 1


def _assemblies(pins, row):
    by: dict[tuple, list[Item]] = defaultdict(list)
    for it in pins:
        match = PIN.match(it.part["name"])
        assert match
        by[(match["joint"], it.sig)].append(it)
    out = []
    for (joint, _), group in by.items():
        # Split one joint name on one path into its separate pins (left and right Lip).
        spans = sorted(((_box(it.at(row))[:, 2], it) for it in group), key=lambda s: s[0][0])
        clusters: list[list] = []
        for span, it in spans:
            if clusters and span[0] <= clusters[-1][0] + 1:
                clusters[-1][0] = max(clusters[-1][0], span[1])
                clusters[-1][1].append(it)
            else:
                clusters.append([span[1], [it]])
        out += [Assembly(joint, members) for _, members in clusters]
    return out


class _Hulls:
    def __init__(self, row):
        self.row, self.cache = row, {}

    def holds(self, it, axis, point):
        key = (it.index, axis)
        if key not in self.cache:
            v = np.delete(it.at(self.row), axis, axis=1)
            self.cache[key] = MultiPoint(np.unique(v.round(2), axis=0)).convex_hull
        return self.cache[key].buffer(0.01).contains(Point(point))


def _locate(asm, parts, module_of, hulls, row):
    v = np.vstack([it.at(row) for it in asm.items])
    shafts = [it for it in asm.items if it.part["name"].endswith((" shaft", " inner stub"))]
    sv = np.vstack([it.at(row) for it in shafts or asm.items])
    axis = int(np.argmax(np.ptp(sv, axis=0)))
    lo, hi = v[:, axis].min() - AXIAL_TOL, v[:, axis].max() + AXIAL_TOL
    centre = np.delete((sv.min(0) + sv.max(0)) / 2, axis)
    found = set()
    for it in parts:
        b = _box(it.at(row))
        if b[1, axis] <= lo or b[0, axis] >= hi:
            continue
        flat = np.delete(b, axis, axis=1)
        if np.any(centre < flat[0] - 0.01) or np.any(centre > flat[1] + 0.01):
            continue
        if hulls.holds(it, axis, centre):
            found.add(module_of[it.index])
    return sorted(found)


def _modules(items, row, pinned_ribs):
    """Every non-glass part's module, the pin assemblies and the notes made on the way."""
    notes = []
    pins = [it for it in items if it.part["role"] == "pivot" and PIN.match(it.part["name"])]
    body = [it for it in items if it not in pins]
    votes: dict = defaultdict(int)
    for it in body:
        votes[it.sig] += it.part["role"] == "cradle" and it.sig != "static"
    tray_sig = max(votes, key=lambda s: votes[s]) if votes and max(votes.values()) else None
    module_of: dict[int, str] = {}
    pending = []
    for it in body:
        if it.tag:
            module_of[it.index] = it.tag
        elif it.part["name"] in PLINTH_NAMES or _on_plinth(it, row):
            module_of[it.index] = "plinth"
        elif it.sig == tray_sig:
            pending.append(it)
        else:
            module_of[it.index] = _side(_box(it.at(row))[:, 2].mean())
    tagged_tray = {module_of[it.index] for it in body
                   if it.tag and it.sig == tray_sig}
    boxes = defaultdict(list)
    for it in body:
        if it.index in module_of:
            boxes[module_of[it.index]].append(_box(it.at(row)))
    for it in pending:
        if tagged_tray:
            b = _box(it.at(row))
            near = min(sorted(tagged_tray),
                       key=lambda m: min(_box_gap(b, o) for o in boxes[m]))
            module_of[it.index] = near
            notes.append(f"untagged tray part {it.part['name']!r} joins {near!r}")
        else:
            module_of[it.index] = "tray"
    hulls = _Hulls(row)
    asms = _assemblies(pins, row)

    def classify():
        for a in asms:
            tags = {it.tag for it in a.items if it.tag}
            a.located = _locate(a, body, module_of, hulls, row)
            if tags:
                a.module = sorted(tags)[0]
            elif len(a.located) == 1:
                a.module = a.located[0]
            else:
                a.module = None
            if not a.located:
                notes.append(f"pin {a.joint!r} locates no part; bagged")

    classify()
    merged = {}
    if pinned_ribs and any(it.tag for it in items):
        for rib in ("rib-left", "rib-right"):
            joins = {m for a in asms if a.module is None and rib in a.located
                     for m in a.located} - {rib}
            frames = joins & set(FRAMES)
            if len(frames) == 1 and joins <= frames | set(TRAY_TAGS) | {"tray"}:
                frame = frames.pop()
                for k, m in module_of.items():
                    if m == rib:
                        module_of[k] = frame
                merged.setdefault(frame, []).append(rib)
        if merged:
            classify()
    return module_of, asms, merged, notes


def _frame_choice(members, rows):
    """The storage frame of a module: its own (one rigid body) or a common pose row."""
    sigs = {it.sig for it in members}
    candidates: list[int | None] = list(range(rows)) if any(it.poses is not None
                                                            for it in members) else [None]
    if len(sigs) == 1:
        candidates.insert(0, None)
    best = None
    for r in candidates:
        v = np.vstack([it.at(r) for it in members])
        d = np.ptp(v, axis=0)
        score = (round(float(np.prod(d)), -3), float(d.min()))
        if best is None or score < best[0]:
            best = (score, r)
    assert best is not None
    return best[1]


def _upright(v):
    """Turn the thinnest side of the box to y and put the box's low corner at 0."""
    k = int(np.argmin(np.ptp(v, axis=0)))
    v = v @ THIN_TO_Y[k]
    return v - v.min(0), k


def _maxrects(rects, width, depth):
    """Place what fits of ``rects`` [(id, w, d)] in width x depth. Best short side fit."""
    free = [(0.0, 0.0, width, depth)]
    placed = {}
    for rid, w, d in rects:
        best = None
        for fx, fz, fw, fd in free:
            for rot, (a, b) in enumerate(((w, d), (d, w))):
                if a <= fw + 1e-9 and b <= fd + 1e-9:
                    score = (min(fw - a, fd - b), max(fw - a, fd - b), fz, fx)
                    if best is None or score < best[0]:
                        best = (score, (fx, fz, a, b, bool(rot)))
        if best is None:
            continue
        x, z, a, b, rot = best[1]
        placed[rid] = (x, z, rot)
        new = []
        for fx, fz, fw, fd in free:
            if x >= fx + fw or x + a <= fx or z >= fz + fd or z + b <= fz:
                new.append((fx, fz, fw, fd))
                continue
            if x > fx:
                new.append((fx, fz, x - fx, fd))
            if x + a < fx + fw:
                new.append((x + a, fz, fx + fw - x - a, fd))
            if z > fz:
                new.append((fx, fz, fw, z - fz))
            if z + b < fz + fd:
                new.append((fx, z + b, fw, fz + fd - z - b))
        free = [r for r in new if not any(
            o is not r and o[0] <= r[0] and o[1] <= r[1] and o[0] + o[2] >= r[0] + r[2]
            and o[1] + o[3] >= r[1] + r[3] and o != r for o in new)]
        free = list(dict.fromkeys(free))
    return placed


ORDERS = (lambda w, h, d: (-h, -w * d), lambda w, h, d: (-w * d, -h),
          lambda w, h, d: (-max(w, d), -h))
"""The greedy fill orders tried: tallest, largest footprint, longest side first."""


def _layers(dims, width, depth, gap, order=ORDERS[0]):
    """Shelf layers of boxes ``dims`` {id: (w, h, d)} inflated by ``gap``, or None."""
    left = sorted(dims, key=lambda k: (*order(*dims[k]), k))
    layers = []
    while left:
        rects = [(k, dims[k][0] + gap, dims[k][2] + gap) for k in left]
        placed = _maxrects(rects, width + gap, depth + gap)
        if not placed:
            return None
        layers.append(placed)
        left = [k for k in left if k not in placed]
    return layers


def _stack(dims, gap, step=20.0, flat=False):
    """Layers bottom up on the footprint (x by z) of least used volume (``flat``: fewest
    layers, then least area)."""
    long_ = max(max(w, d) for w, _, d in dims.values())
    short = max(min(w, d) for w, _, d in dims.values())
    reach = sum(max(w, d) for w, _, d in dims.values()) + gap * len(dims)
    best = None
    for width in np.arange(long_, min(reach, 2 * long_) + step, step):
        for depth, order in itertools.product(np.arange(short, width + step, step), ORDERS):
            layers = _layers(dims, width, depth, gap, order)
            if layers is None:
                continue
            ux = max(x + (dims[k][2] if r else dims[k][0])
                     for lay in layers for k, (x, _, r) in lay.items())
            uz = max(z + (dims[k][0] if r else dims[k][2])
                     for lay in layers for k, (_, z, r) in lay.items())
            h = sum(max(dims[k][1] for k in lay) for lay in layers) + gap * (len(layers) - 1)
            score = ((len(layers), round(ux * uz, -2), max(ux, uz)) if flat
                     else (round(ux * uz * h, -4), max(ux, uz), h))
            if best is None or score < best[0]:
                best = (score, layers)
    assert best is not None
    return sorted(best[1], key=lambda lay: -sum(dims[k][0] * dims[k][2] for k in lay))


def _bag(asms, gap):
    """The undone pins laid flat in one tight bundle: (vertices per item, extents)."""
    blocks = {}
    for n, a in enumerate(asms):
        v = np.vstack([it.at(None) for it in a.items])
        offsets = np.cumsum([0] + [len(it.local) for it in a.items])
        up, _ = _upright(v)
        blocks[n] = (up, offsets)
    dims = {n: tuple(np.ptp(up, axis=0)) for n, (up, _) in blocks.items()}
    layers = _stack(dims, gap, step=5.0, flat=True)
    placed = {}
    y = 0.0
    for lay in layers:
        for n, (x, z, rot) in lay.items():
            up, offsets = blocks[n]
            v = up @ TURN_Y if rot else up
            v = v - v.min(0) + (x, y, z)
            for it, a, b in zip(asms[n].items, offsets[:-1], offsets[1:], strict=True):
                placed[it.index] = v[a:b]
        y += max(dims[n][1] for n in lay) + gap
    return placed


def pack(key: str, parts: list[dict], *, clearance: float = CLEARANCE,
         pinned_ribs: bool = True, row: int = 0) -> tuple[list[dict], dict]:
    """Packed static parts and metrics for one assembled form (the module docstring)."""
    items, rows = _items(parts)
    removed = defaultdict(int)
    for it in items:
        if it.part["role"] in GLASS:
            removed[it.part["role"]] += 1
    keep = [it for it in items if it.part["role"] not in GLASS]
    if not keep:
        raise ValueError(f"{key}: nothing left to pack")
    row = min(max(row, 0), rows - 1)
    module_of, asms, merged, notes = _modules(keep, row, pinned_ribs)
    tagged = any(it.tag for it in keep)
    if key in VARIANTS and not tagged:
        notes.append(f"{key}: no pack_group tags, so its tray packs as one glued module")
    for a in asms:
        if a.module:
            for it in a.items:
                module_of[it.index] = a.module
    undone = [a for a in asms if a.module is None]
    members: dict[str, list[Item]] = defaultdict(list)
    for it in keep:
        if it.index in module_of:
            members[module_of[it.index]].append(it)

    # Each module upright in its storage frame, low corner at the origin.
    shapes: dict[str, np.ndarray] = {}
    spans: dict[str, list] = {}
    frames: dict[str, int | None] = {}
    turned: dict[str, str] = {}
    for name, its in members.items():
        r = _frame_choice(its, rows)
        frames[name] = r
        v, k = _upright(np.vstack([it.at(r) for it in its]))
        turned[name] = "xyz"[k]
        shapes[name], spans[name] = v, list(its)
    if undone:
        bag = _bag(undone, BAG_GAP)
        its = [it for a in undone for it in a.items]
        shapes["pins"] = np.vstack([bag[it.index] for it in its])
        spans["pins"], frames["pins"], turned["pins"] = its, None, "own"

    dims = {n: tuple(float(x) for x in np.ptp(v, axis=0)) for n, v in shapes.items()}
    layers = _stack(dims, clearance)
    final: dict[int, np.ndarray] = {}
    layout = {}
    y = 0.0
    for level, lay in enumerate(layers):
        for name, (x, z, rot) in lay.items():
            v = shapes[name] @ TURN_Y if rot else shapes[name]
            v = v - v.min(0) + (x, y, z)
            start = 0
            for it in spans[name]:
                final[it.index] = v[start:start + len(it.local)]
                start += len(it.local)
            layout[name] = {"layer": level, "turned_in_plane": rot}
        y += max(dims[n][1] for n in lay) + clearance
    allv = np.vstack(list(final.values()))
    lo, hi = allv.min(0), allv.max(0)
    shift = np.array([(lo[0] + hi[0]) / 2, lo[1], (lo[2] + hi[2]) / 2])

    packed, index_of = [], {}
    for it in keep:
        p = {k: it.part[k] for k in ("name", "material", "role")}
        p["vertices"] = np.round(final[it.index] - shift, 3).flatten().tolist()
        p["faces"] = list(it.part["faces"])
        index_of[it.index] = len(packed)
        packed.append(p)

    boxes = {n: _box(np.vstack([final[it.index] for it in spans[n]]) - shift) for n in spans}
    names = list(spans)
    gaps = [_box_gap(boxes[a], boxes[b]) for i, a in enumerate(names) for b in names[i + 1:]]
    ref = np.vstack([it.at(row) for it in keep])
    size = hi - lo
    assembled = np.ptp(ref, axis=0)
    modules = []
    for n in names:
        b = boxes[n]
        modules.append({
            "name": n, "label": LABELS.get(n, n), "parts": len(spans[n]),
            "part_indices": sorted(index_of[it.index] for it in spans[n]),
            "storage_row": frames[n], "frame": "own" if frames[n] is None else "pose row",
            "thin_axis_to_y": turned[n], "merged": merged.get(n, []),
            "size_mm": [round(float(x), 1) for x in b[1] - b[0]],
            "min_mm": [round(float(x), 1) for x in b[0]], **layout[n]})
    undo = [{"joint": a.joint,
             "side": _side(np.vstack([it.at(row) for it in a.items])[:, 2].mean())[:-6],
             "joins": a.located, "meshes": len(a.items)} for a in undone]
    releases = defaultdict(lambda: defaultdict(int))
    for it in keep:
        if it.tag and it.part["role"] == "pivot" and module_of.get(it.index) == it.tag:
            releases[it.tag][it.part["name"]] += 1
    fasteners = defaultdict(int)
    for it in keep:
        if it.part["name"] in FASTENERS and module_of.get(it.index) != "plinth":
            fasteners[it.part["name"]] += 1
    level_y, level_info = 0.0, []
    for level, lay in enumerate(layers):
        h = max(dims[n][1] for n in lay)
        level_info.append({"layer": level, "y0_mm": round(level_y, 1), "height_mm": round(h, 1),
                           "modules": sorted(lay)})
        level_y += h + clearance
    metrics = {
        "key": key, "mechanism": VARIANTS.get(key, key), "axes": "y up; footprint x by z; mm",
        "packed_mm": {a: round(float(s), 1) for a, s in zip("xyz", size, strict=True)},
        "envelope_mm": {a: round(float(s) + clearance, 1) for a, s in zip("xyz", size,
                                                                          strict=True)},
        "packed_l": round(float(np.prod(size)) / 1e6, 1),
        "assembled_mm": {a: round(float(s), 1) for a, s in zip("xyz", assembled, strict=True)},
        "assembled_l": round(float(np.prod(assembled)) / 1e6, 1),
        "reference_row": row,
        "clearance_mm": clearance,
        "min_gap_mm": round(min(gaps), 2) if gaps else None,
        "module_count": len(modules), "module_names": names, "modules": modules,
        "layers": level_info,
        "undo": undo,
        "quick_releases": [{"module": g, "fittings": dict(f)} for g, f in releases.items()],
        "unbolt": [{"name": n, "count": c, "action": FASTENERS[n]} for n, c in fasteners.items()],
        "removed": dict(removed), "tagged": tagged, "notes": notes,
        "assumptions": [
            "Glassware (bottle, receiver) removed; straps, guards and fasteners kept.",
            "Untagged tray is glued and rigid; frame halves keep feet, haunches, floor-bolt "
            "heads, links, drive and guards on them.",
            f"A pin is undone when its axis lies in the outline of parts of two modules "
            f"within {AXIAL_TOL} mm along it; undone pins travel bagged.",
            "A module of several bodies is stored at one of the solved pose rows (a reached "
            "configuration); detached linkages folding past that range are not modelled.",
            "Thinnest box side vertical; 90 degree turns only; ideal flat shelf per layer, "
            "no shelf thickness, padding or wrapping.",
            "Ribs on tagged forms stay pinned to their frame half" if pinned_ribs and tagged
            else "No rib stays pinned to a frame half.",
        ],
        "uncertainty": [
            "Clearance is over axis-aligned boxes, so real gaps are larger; nesting is not "
            "used, so the stack is not optimal.",
            "Pin detection reads meshes (outline hull and axial span), not the design intent; "
            "check metrics['undo'] against the drawings.",
            "Glue, screw and bolt joints other than modelled pins come from names and tags.",
            "The footprint search is a 20 mm grid over greedy MaxRects layers in three fill "
            "orders.",
            "No mass, stack load or transport vibration check.",
        ],
    }
    return packed, metrics


def main():
    from spiderpig import cradle_forms as forms

    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("keys", nargs="*", default=list(forms.OPTIONS))
    args = ap.parse_args()
    for key in args.keys:
        _, m = pack(key, forms.build(key).parts)
        keep = ("packed_mm", "packed_l", "assembled_l", "module_names", "min_gap_mm", "undo")
        print(json.dumps({key: {k: m[k] for k in keep}}, indent=1))


if __name__ == "__main__":
    main()
