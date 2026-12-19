"""Nest the merged Fork's cut list on two 24 x 48 in panels for a 1/4 in router bit.

Input: the variant's final `v.profiles` (`fork_thin.Profile`: key, part, poly, qty) and,
to draw them, its `v.pockets` ({key: [Pocket]}). Nothing is mirrored, so a pocket stays on
the face it was drawn on; pieces only turn. A part `GRAIN` times as long as it is wide
keeps its length along the panel's 48 in (the face grain); the rest turn in 45 degree steps.

Rules for the bit: its centre runs 3.175 mm outside every part, so two parts `gap` apart
leave a web of gap - 6.35 mm between their paths, never a shared or recut edge, and the
`trim` keeps the bit's edge off the panel's factory edge (squareness, clamps). The nest
takes the loosest rung of `LADDER` that holds every piece: the sheet study's 15 / 10 mm
first, never under `FLOOR`.

Method: true-shape bottom-left fill on a `RES` raster. One fftconvolve per piece and turn
finds every free position on a panel at once; both masks are grown by half the gap plus
half a cell's diagonal, so a free cell is free in exact geometry too. Each piece is then
slid left and down in exact geometry (shapely) until it sits at the gap. Small pieces may
land inside the big cut-outs. A seeded local search over the order (swaps and moves,
evaluated in batches, the same answer for any number of workers) keeps the nest that
places every piece and leaves the longest offcut on panel 2.

Changed profiles: a nest is cached on every outline, quantity and rule
(`SPIDERPIG_NEST_CACHE`, `off` recomputes), and the last order found seeds the next search
(`latest.json` beside the cache, else the folder's nest.csv), so an edited part re-nests
from the old order with a short search instead of from scratch.

    uv run python -m spiderpig.fork_merged_nest --out docs/agentlib/pourer/forms/merged
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import random
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any, cast

import numpy as np
import shapely
from scipy import fft as sp_fft
from shapely import Polygon, box
from shapely.affinity import rotate, translate
from shapely.geometry.polygon import orient
from shapely.ops import polylabel

from spiderpig.fork_merged_identity import geometry

PANEL = (1219.2, 609.6)          # 48 x 24 in, x along the 48 in (the face grain)
PANELS = 2
BIT = 6.35                       # 1/4 in
LADDER = ((15.0, 10.0), (14.0, 9.5), (13.5, 9.0), (13.0, 8.5), (12.7, 8.0))  # (trim, gap)
FLOOR = LADDER[-1]               # 1/2 in trim; bit + 1.65 mm web between paths
GRAIN = 3.0
FREE_TURNS = 8
RES = 2.0                        # mm per raster cell
SEED = 20261214
VERSION = 1                      # bump when the method changes (the cache key holds it)
ALGO = {"rounds": 16, "batch": 8, "fit_rounds": 8}
OUT = Path(__file__).resolve().parents[1] / "docs/agentlib/pourer/forms/merged"


# ---- pieces ------------------------------------------------------------------------------

@dataclass(frozen=True)
class Piece:
    key: str
    copy: int                    # 1-based within the profile's qty
    number: int                  # the key's number: profile order, 1-based
    part: str
    turns: tuple                 # absolute turns (deg) about the profile's own origin
    locked: bool                 # grain-locked: long side along the 48 in
    area: float
    length: float                # long side of the least box


@dataclass
class Place:
    piece: Piece
    panel: int                   # 1-based
    angle: float                 # deg about the profile's origin, then (dx, dy)
    dx: float
    dy: float
    poly: Polygon
    seq: int


@dataclass
class Nest:
    trim: float
    gap: float
    places: list
    unplaced: list
    mode: str
    order: list = field(default_factory=list)     # [(key, copy)] as placed
    evals: int = 0
    cached: bool = False


def profiles_of(v):
    """The cut list the nest reads: the variant's final profiles (no `v.parts`)."""
    return list(v.profiles)


def _digest(poly):
    return hashlib.sha256(shapely.set_precision(poly, 1e-4).wkb).hexdigest()


def _base_angle(poly):
    """The turn of the least box with its long side along x, and that box's aspect."""
    hull = poly.convex_hull
    xy = np.asarray(hull.minimum_rotated_rectangle.exterior.coords)

    def size(d):
        x0, y0, x1, y1 = rotate(hull, d, origin=(0, 0)).bounds
        return x1 - x0, y1 - y0

    cands = sorted({round(-math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 90.0, 6)
                    for a, b in pairwise(xy)} | {0.0})
    areas = {d: math.prod(size(d)) for d in cands}
    best = min(cands, key=lambda d: (areas[d], d))
    if areas[0.0] <= areas[best] * 1.0005:          # drawn square to the box: keep it
        best = 0.0
    w, h = size(best)
    if h > w:
        best, (w, h) = best + 90.0, (h, w)
    return best % 360.0, w, h


def _distinct_turns(poly, turns):
    """Drop turns whose outline repeats an earlier one (discs, symmetric plates)."""
    keep, seen = [], []
    for a in turns:
        g = rotate(poly, a, origin=(0, 0))
        g = translate(g, -g.bounds[0], -g.bounds[1])
        if any(g.symmetric_difference(s).area < 1.0 for s in seen):
            continue
        keep.append(a)
        seen.append(g)
    return tuple(keep)


def pieces(v):
    out = []
    for n, p in enumerate(profiles_of(v), 1):
        base, w, h = _base_angle(p.poly)
        locked = w >= GRAIN * h
        steps = (0, 180) if locked else tuple(k * 360 / FREE_TURNS for k in range(FREE_TURNS))
        turns = _distinct_turns(p.poly, tuple(round((base + s) % 360, 6) for s in steps))
        out += [Piece(p.key, c, n, p.part, turns, locked, p.poly.area, w)
                for c in range(1, p.qty + 1)]
    return out


# ---- raster fill -------------------------------------------------------------------------

def _c():
    """Half a cell's diagonal: how far a cell's centre can be from any point in it."""
    return RES * math.sqrt(0.5)


def _grid(n):
    return (np.arange(n) + 0.5) * RES


class _Shapes:
    """Per (key, turn): the turned outline at the origin and its two grown masks."""

    def __init__(self, polys, gap):
        self.polys, self.gap, self.memo = polys, gap, {}

    def get(self, key, angle):
        k = (key, angle)
        if k not in self.memo:
            g = rotate(self.polys[key], angle, origin=(0, 0))
            ox, oy = -g.bounds[0], -g.bounds[1]
            g0 = translate(g, ox, oy)
            grow = self.gap / 2 + _c()
            pad = math.ceil(grow / RES) + 1
            nx = math.ceil(g0.bounds[2] / RES) + 2 * pad
            ny = math.ceil(g0.bounds[3] / RES) + 2 * pad
            gx, gy = np.meshgrid(_grid(nx) - pad * RES, _grid(ny) - pad * RES)
            move = shapely.contains_xy(Polygon(g0.exterior).buffer(grow, quad_segs=8), gx, gy)
            core = shapely.contains_xy(Polygon(g0.exterior).buffer(-2 * RES), gx, gy)
            self.memo[k] = (g0, ox, oy, pad, move.astype(np.float32)[::-1, ::-1].copy(),
                            int(core.sum()))
        return self.memo[k]


class _Panel:
    def __init__(self, trim, gap):
        self.trim, self.gap = trim, gap
        self.nx, self.ny = math.ceil(PANEL[0] / RES), math.ceil(PANEL[1] / RES)
        gx, gy = np.meshgrid(_grid(self.nx), _grid(self.ny))
        inner = box(trim + _c(), trim + _c(), PANEL[0] - trim - _c(), PANEL[1] - trim - _c())
        self.occ = (~shapely.contains_xy(inner, gx, gy)).astype(np.float32)
        self.polys: list[Polygon] = []
        self.boxes = np.empty((0, 4))
        self.spectra: dict = {}                  # FFT size -> the occupancy's spectrum

    def room(self):
        """Free cells: a piece whose outline covers more cannot fit (a quick refusal)."""
        return int(self.occ.size - np.count_nonzero(self.occ))

    def free(self, mask):
        if mask.shape[0] > self.ny or mask.shape[1] > self.nx:
            return np.empty((0, 2), int)
        mh, mw = mask.shape
        # sizes in steps of 32 cells, so pieces of a like size share one occupancy spectrum
        size = (sp_fft.next_fast_len(self.ny + -(-(mh - 1) // 32) * 32, real=True),
                sp_fft.next_fast_len(self.nx + -(-(mw - 1) // 32) * 32, real=True))
        if size not in self.spectra:
            self.spectra[size] = sp_fft.rfft2(self.occ, size)
        full = cast(np.ndarray,
                    sp_fft.irfft2(self.spectra[size] * sp_fft.rfft2(mask, size), size))
        return np.argwhere(full[mh - 1:self.ny, mw - 1:self.nx] < 0.5)

    def ok(self, poly, near=None):
        x0, y0, x1, y1 = poly.bounds
        t = self.trim - 1e-6
        if x0 < t or y0 < t or x1 > PANEL[0] - t or y1 > PANEL[1] - t:
            return False
        near = self.polys if near is None else near
        return not near or bool(np.all(shapely.distance(poly, near) >= self.gap - 1e-6))

    def near(self, poly, margin):
        """Placed parts whose boxes come within `margin` of the piece's box."""
        x0, y0, x1, y1 = poly.bounds
        b = self.boxes
        hit = ((b[:, 0] <= x1 + margin) & (b[:, 2] >= x0 - margin)
               & (b[:, 1] <= y1 + margin) & (b[:, 3] >= y0 - margin))
        return [self.polys[i] for i in np.flatnonzero(hit)]

    def slide(self, poly, axis):
        """Move toward the origin along `axis` as far as exact geometry allows (the raster
        leaves at most a cell and two half diagonals of slack)."""
        reach = 2 * RES + 2 * _c() + 1.0
        near = self.near(poly, reach + self.gap + 1.0)

        def moved(t):
            return translate(poly, -t, 0) if axis == 0 else translate(poly, 0, -t)

        total = 0.0
        for _ in range(8):
            hi = min(reach, poly.bounds[axis] - self.trim)
            if hi < 0.01:
                break
            if self.ok(moved(hi), near):
                poly, total = moved(hi), total + hi
                near = self.near(poly, reach + self.gap + 1.0)
                continue
            lo = 0.0
            for _ in range(11):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if self.ok(moved(mid), near) else (lo, mid)
            poly, total = moved(lo), total + lo
            break
        return poly, total

    def add(self, poly):
        grow = self.gap / 2 + _c()
        x0, y0, x1, y1 = poly.bounds
        j0, i0 = max(int((x0 - grow) / RES) - 1, 0), max(int((y0 - grow) / RES) - 1, 0)
        j1 = min(int((x1 + grow) / RES) + 2, self.nx)
        i1 = min(int((y1 + grow) / RES) + 2, self.ny)
        gx, gy = np.meshgrid(_grid(self.nx)[j0:j1], _grid(self.ny)[i0:i1])
        cover = shapely.contains_xy(poly.buffer(grow, quad_segs=8), gx, gy)
        self.occ[i0:i1, j0:j1] = np.maximum(self.occ[i0:i1, j0:j1], cover)
        self.polys.append(poly)
        self.boxes = np.vstack([self.boxes, poly.bounds])
        self.spectra.clear()


MODES = ("x", "y", "bx", "by")     # left-first or bottom-first; b: every panel competes


def _fill(items, shapes, trim, gap, mode):
    """Bottom-left fill of `items` (Pieces, in order) over the panels; exact slides.

    "x" keeps each piece's right edge least, "y" its top; a plain mode fills panel 1 before
    panel 2, a "b" mode puts each piece on whichever panel scores it best."""
    panels = [_Panel(trim, gap) for _ in range(PANELS)]
    places, left = [], []
    along = mode[-1]
    for pc in items:
        best = None
        for k, panel in enumerate(panels, 1):
            room = panel.room()
            for angle in pc.turns:
                g0, ox, oy, pad, mask, cells = shapes.get(pc.key, angle)
                if cells > room:
                    continue
                free = panel.free(mask)
                if not len(free):
                    continue
                x0 = (free[:, 1] + pad) * RES
                y0 = (free[:, 0] + pad) * RES
                w, h = g0.bounds[2], g0.bounds[3]
                a, b = (np.round(x0 + w, 3), y0) if along == "x" else (np.round(y0 + h, 3), x0)
                j = np.lexsort((b, a))[0]
                score = (0 if mode[0] == "b" else k, a[j], b[j], k, angle)
                if best is None or score < best[0]:
                    best = (score, k, angle, ox + x0[j], oy + y0[j])
            if best is not None and mode[0] != "b":
                break
        if best is None:
            left.append(pc)
            continue
        _, k, angle, dx, dy = best
        panel = panels[k - 1]
        poly = translate(rotate(shapes.polys[pc.key], angle, origin=(0, 0)), dx, dy)
        for axis in ((0, 1, 0) if along == "x" else (1, 0, 1)):
            poly, t = panel.slide(poly, axis)
            if axis == 0:
                dx -= t
            else:
                dy -= t
        panel.add(poly)
        places.append(Place(pc, k, angle, dx, dy, poly, len(places)))
    return places, left


def _score(places, left):
    used = [max((p.poly.bounds[2] for p in places if p.panel == k), default=0.0)
            for k in range(1, PANELS + 1)]
    return (round(sum(p.area for p in left), 1), len(left), round(used[-1], 2),
            round(used[0], 2))


# ---- search ------------------------------------------------------------------------------

_JOB: dict[str, Any] = {}


def _run(job):
    order, mode = job
    items = [_JOB["items"][i] for i in order]
    places, left = _fill(items, _JOB["shapes"], _JOB["trim"], _JOB["gap"], mode)
    where = {id(pc): i for pc, i in zip(items, order, strict=True)}
    return _score(places, left), [(where[id(p.piece)], p.panel, p.angle, p.dx, p.dy)
                                  for p in places]


def _workers():
    if os.environ.get("SPIDERPIG_WORKERS") == "0":
        return 0
    n = os.environ.get("SPIDERPIG_NEST_WORKERS")
    return int(n) if n else min(6, max((os.cpu_count() or 2) // 3, 1))


def _evaluate(jobs, pool):
    return list(pool.map(_run, jobs)) if pool is not None else [_run(j) for j in jobs]


def _mutate(order, rng):
    o = list(order)
    if len(o) < 2:
        return tuple(o)
    i, j = sorted(rng.sample(range(len(o)), 2))
    r = rng.random()
    if r < 0.45:
        o[i], o[j] = o[j], o[i]
    elif r < 0.8:
        o.insert(i, o.pop(j))                      # pull a later piece forward
    else:
        k = min(j + rng.randint(1, 4), len(o))
        o[i:k] = o[i:k][::-1]                      # reverse a short run
    return tuple(o)


def _promote(order, missing, rng):
    """Pull a piece the fill left over to an earlier place in the order."""
    o = list(order)
    i = rng.choice(missing)
    at = o.index(i)
    o.insert(rng.randint(0, max(at - 1, 0)), o.pop(at))
    return tuple(o)


def _seeds(items, warm):
    n = range(len(items))
    keys = {
        "area": lambda i: (-items[i].area, i),
        "length": lambda i: (-items[i].length, i),
        "locked": lambda i: (not items[i].locked, -items[i].area, i),
        "box": lambda i: (-items[i].length * items[i].area, i),
    }
    out = [(tuple(sorted(n, key=fn)), m) for fn in keys.values() for m in MODES]
    if warm:
        out.insert(0, warm)
    return out


def _search(items, polys, trim, gap, warm, rounds, stop_on_fit, pool_size):
    """Seeded local search over the order; returns (score, mode, order, raw places)."""
    _JOB.update(items=items, shapes=_Shapes(polys, gap), trim=trim, gap=gap)
    for pc in items:                              # build masks before workers fork
        for a in pc.turns:
            _JOB["shapes"].get(pc.key, a)
    rng = random.Random(SEED)
    pool = None
    if pool_size:
        import multiprocessing as mp
        pool = mp.get_context("fork").Pool(pool_size)
    try:
        jobs = _seeds(items, warm)
        res = _evaluate(jobs, pool)
        evals = len(jobs)
        k = min(range(len(jobs)), key=lambda i: (res[i][0], i))
        best = (res[k][0], jobs[k][1], jobs[k][0], res[k][1])
        for _ in range(rounds):
            if stop_on_fit and best[0][1] == 0:
                break
            placed = {r[0] for r in best[3]}
            missing = [i for i in best[2] if i not in placed]
            jobs = [((_promote(best[2], missing, rng) if missing and rng.random() < 0.5
                      else _mutate(best[2], rng)),
                     best[1] if rng.random() < 0.8 else rng.choice(MODES))
                    for _ in range(ALGO["batch"])]
            res = _evaluate(jobs, pool)
            evals += len(jobs)
            k = min(range(len(jobs)), key=lambda i: (res[i][0], i))
            if res[k][0] <= best[0]:                # ties move on: plateaus are common
                best = (res[k][0], jobs[k][1], jobs[k][0], res[k][1])
    finally:
        if pool is not None:
            pool.close()
            pool.join()
    return best, evals


# ---- cache and warm start ----------------------------------------------------------------

def _cache_dir():
    root = os.environ.get("SPIDERPIG_NEST_CACHE", "")
    if root == "off":
        return None
    return Path(root) if root else Path.home() / ".cache" / "spiderpig" / "fork-nest"


def cache_key(v):
    h = hashlib.sha256(json.dumps([VERSION, PANEL, PANELS, LADDER, GRAIN, FREE_TURNS, RES,
                                   SEED, ALGO]).encode())
    for p in profiles_of(v):
        h.update(f"{p.key}|{p.qty}|{_digest(p.poly)}".encode())
    return h.hexdigest()[:24]


def _warm_order(items, folder):
    """The last order found ((key, copy) list), mapped onto today's pieces."""
    seq, mode = [], "x"
    d = _cache_dir()
    if folder is not None and (Path(folder) / "nest.csv").exists():
        with (Path(folder) / "nest.csv").open() as fh:
            rows = sorted((r for r in csv.DictReader(fh) if r["seq"]),
                          key=lambda r: int(r["seq"]))
        if not rows:
            return None
        seq, mode = [(r["key"], int(r["copy"])) for r in rows], rows[0].get("mode", "x")
    elif d is not None and (d / "latest.json").exists():
        last = json.loads((d / "latest.json").read_text())
        seq, mode = [tuple(x) for x in last["order"]], last["mode"]
    if not seq:
        return None
    index = {(pc.key, pc.copy): i for i, pc in enumerate(items)}
    order = [index[k] for k in seq if k in index]
    rest = sorted(set(range(len(items))) - set(order), key=lambda i: -items[i].area)
    for i in rest:                                 # new pieces go in by area
        at = next((n for n, j in enumerate(order) if items[j].area < items[i].area),
                  len(order))
        order.insert(at, i)
    return tuple(order), mode if mode in MODES else "x"


def _build(items, polys, trim, gap, mode, order, raw, evals):
    places = [Place(items[i], panel, angle, dx, dy,
                    translate(rotate(polys[items[i].key], angle, origin=(0, 0)), dx, dy), s)
              for s, (i, panel, angle, dx, dy) in enumerate(raw)]
    done = {(p.piece.key, p.piece.copy) for p in places}
    left = [pc for pc in items if (pc.key, pc.copy) not in done]
    return Nest(trim, gap, places, left, mode,
                [(items[i].key, items[i].copy) for i in order], evals)


_MEMO: dict[str, Nest] = {}


def _from_csv(items, polys, path):
    """The committed nest.csv as the nest, when it is of these very profiles and holds."""
    if not path.exists():
        return None
    with path.open() as fh:
        rows = list(csv.DictReader(fh))
    digests = {k: _digest(p)[:12] for k, p in polys.items()}
    index = {(pc.key, pc.copy): i for i, pc in enumerate(items)}
    try:
        if {(r["key"], int(r["copy"])) for r in rows} != set(index) or len(rows) != len(index) \
                or any(r["sha"] != digests.get(r["key"]) for r in rows):
            return None
        if any(bool(r["panel"]) != bool(r["seq"]) for r in rows):
            return None
        rows = sorted((r for r in rows if r["panel"]), key=lambda r: int(r["seq"]))
        if not rows:
            return None
        raw = [(index[(r["key"], int(r["copy"]))], int(r["panel"]), float(r["turn_deg"]),
                float(r["dx_mm"]), float(r["dy_mm"])) for r in rows]
        n = _build(items, polys, float(rows[0]["rule_trim_mm"]),
                   float(rows[0]["rule_gap_mm"]), rows[0]["mode"], [x[0] for x in raw], raw, 0)
    except (KeyError, ValueError):
        return None
    n.cached = True
    # Keep the precise layout of a failed attempt reproducible, too. The release
    # gate still checks the entire cut list and reports every missing piece.
    return None if len(nest_faults(n, items)) != len(n.unplaced) else n


def nest(v, folder=None, workers=None):
    """The nest of `v` on the loosest rung of `LADDER` that holds every piece: the folder's
    nest.csv when it is of these profiles and holds, else the cache, else a search."""
    key = cache_key(v)
    if key in _MEMO:
        return _MEMO[key]
    items = pieces(v)
    polys = {p.key: p.poly for p in profiles_of(v)}
    if folder is not None:
        n = _from_csv(items, polys, Path(folder) / "nest.csv")
        if n is not None:
            _MEMO[key] = n
            return n
    d = _cache_dir()
    hit = d / f"{key}.json" if d is not None else None
    if hit is not None and hit.exists():
        data = json.loads(hit.read_text())
        index = {(pc.key, pc.copy): i for i, pc in enumerate(items)}
        raw = [(index[(k, c)], panel, a, dx, dy) for k, c, panel, a, dx, dy in data["places"]]
        n = _build(items, polys, data["trim"], data["gap"], data["mode"],
                   [index[tuple(x)] for x in data["order"]], raw, 0)
        n.cached = True
        if not nest_faults(n, items):
            _MEMO[key] = n
            return n
    pool = _workers() if workers is None else workers
    warm = _warm_order(items, folder)
    # The floor first (the likeliest fit), then each looser rung from the last fit while
    # it still fits, then the longest offcut on panel 2 at the loosest rung that held.
    total, best, fitted = 0, None, False
    for trim, gap in LADDER[::-1]:
        (score, mode, order, raw), evals = _search(items, polys, trim, gap, warm,
                                                    ALGO["fit_rounds"], True, pool)
        total += evals
        if score[1]:
            best = best or (trim, gap, mode, order, raw)
            break
        best, warm, fitted = (trim, gap, mode, order, raw), (order, mode), True
    assert best is not None                        # LADDER is not empty
    if fitted:
        trim, gap = best[:2]
        (score, mode, order, raw), evals = _search(items, polys, trim, gap, warm,
                                                    ALGO["rounds"], False, pool)
        total += evals
        best = (trim, gap, mode, order, raw)
    trim, gap, mode, order, raw = best
    n = _build(items, polys, trim, gap, mode, order, raw, total)
    if d is not None and hit is not None and not n.unplaced:
        d.mkdir(parents=True, exist_ok=True)
        rec = {"trim": trim, "gap": gap, "mode": mode, "order": n.order,
               "places": [(p.piece.key, p.piece.copy, p.panel, p.angle, p.dx, p.dy)
                          for p in n.places]}
        hit.write_text(json.dumps(rec))
        (d / "latest.json").write_text(json.dumps(rec))
    _MEMO[key] = n
    return n


# ---- checks ------------------------------------------------------------------------------

def nest_faults(n, items):
    """Every piece once, inside the trim, `gap` clear of its neighbours, grain kept."""
    out = [f"{pc.key} #{pc.copy}: not placed on {PANELS} panels" for pc in n.unplaced]
    if n.trim < FLOOR[0] - 1e-9 or n.gap < FLOOR[1] - 1e-9:
        out.append(f"rules {n.trim} / {n.gap} mm under the floor {FLOOR}")
    seen = [(p.piece.key, p.piece.copy) for p in n.places]
    want = [(pc.key, pc.copy) for pc in items]
    if sorted(seen + [(p.key, p.copy) for p in n.unplaced]) != sorted(want):
        out.append("placed pieces differ from the cut list")
    if len(set(seen)) != len(seen):
        out.append("a piece is placed twice")
    inner = box(n.trim, n.trim, PANEL[0] - n.trim, PANEL[1] - n.trim).buffer(1e-6)
    for p in n.places:
        name = f"{p.piece.key} #{p.piece.copy}"
        if not 1 <= p.panel <= PANELS:
            out.append(f"{name}: invalid panel {p.panel}")
        if not p.poly.is_valid:
            out.append(f"{name}: invalid outline")
        if not inner.covers(p.poly):
            out.append(f"{name}: inside the {n.trim} mm trim")
        if p.piece.locked:
            x0, y0, x1, y1 = p.poly.bounds
            if y1 - y0 > x1 - x0:
                out.append(f"{name}: across the grain")
    for k in range(1, PANELS + 1):
        on = [p for p in n.places if p.panel == k]
        polys = [p.poly for p in on]
        if len(polys) < 2:
            continue
        a, b = shapely.STRtree(polys).query(polys, predicate="dwithin", distance=n.gap - 1e-4)
        for i, j in zip(a, b, strict=True):
            if i < j:
                out.append(f"panel {k}: {on[i].piece.key} #{on[i].piece.copy} and "
                           f"{on[j].piece.key} #{on[j].piece.copy} "
                           f"{polys[i].distance(polys[j]):.2f} mm apart")
    return out


def faults(v, folder: Path | None = OUT):
    """What keeps the cut list off two panels for a 1/4 in bit; [] when it nests. The
    committed nest.csv in `folder` stands when it is of these profiles and holds."""
    out = [f"{p.key}: not one valid outline" for p in profiles_of(v)
           if p.poly.geom_type != "Polygon" or not p.poly.is_valid]
    if out:
        return out
    return nest_faults(nest(v, folder), pieces(v))


def margins(n):
    """Achieved (trim, gap) in mm, measured, over both panels."""
    trim = min(min(p.poly.bounds[0], p.poly.bounds[1], PANEL[0] - p.poly.bounds[2],
                   PANEL[1] - p.poly.bounds[3]) for p in n.places)
    gap = math.inf
    for k in range(1, PANELS + 1):
        polys = [p.poly for p in n.places if p.panel == k]
        if len(polys) > 1:
            a, b = shapely.STRtree(polys).query(polys, predicate="dwithin",
                                                distance=n.gap + 20)
            d = [polys[i].distance(polys[j]) for i, j in zip(a, b, strict=True) if i < j]
            gap = min([gap, *d])
    return trim, gap


def _cut(poly):
    return sum(r.length for r in (poly.exterior, *poly.interiors))


def area_bound(v, trim, gap):
    """Lower bound independent of the placement heuristic, including holes.

    Inflating all material by half the clearance yields disjoint interiors.
    The buffers are contained by the trimmed blanks expanded by the same radius.
    Round offsets are polygonal chords so computed material area errs low.
    """
    required = sum(p.qty * p.poly.buffer(gap / 2, quad_segs=24).area for p in profiles_of(v))
    available = PANELS * math.prod(x - 2 * trim + gap for x in PANEL)
    return {"required_mm2": math.floor(required), "available_mm2": math.ceil(available),
            "deficit_mm2": max(0, math.floor(required) - math.ceil(available))}


def stats(v, n=None):
    n = n or nest(v, OUT)
    trim, gap = margins(n)
    out = {"geometry": geometry(v), "area_bound": area_bound(v, n.trim, n.gap),
           "panel_mm": list(PANEL), "bit_in": 0.25, "rule_trim_mm": n.trim,
           "rule_gap_mm": n.gap, "trim_mm": round(trim, 2), "gap_mm": round(gap, 2),
           "pieces": len(n.places) + len(n.unplaced), "unplaced": len(n.unplaced),
           "profiles": len(profiles_of(v)), "mode": n.mode, "evals": n.evals,
           "cached": n.cached, "panels": []}
    for k in range(1, PANELS + 1):
        on = [p for p in n.places if p.panel == k]
        net = sum(p.poly.area for p in on)
        used = max((p.poly.bounds[2] for p in on), default=0.0)
        out["panels"].append({
            "panel": k, "pieces": len(on), "yield_pct": round(100 * net / math.prod(PANEL), 1),
            "used_length_mm": round(used, 1),
            "offcut_mm": [round(PANEL[0] - used - n.gap / 2, 1), PANEL[1]],
            "cut_m": round(sum(_cut(p.poly) for p in on) / 1000, 2),
            "holes": sum(len(p.poly.interiors) for p in on)})
    return out


# ---- output ------------------------------------------------------------------------------

def short(part):
    """The key's name: the part text before its first comma or bracket."""
    for sep in (",", " ("):
        part = part.split(sep)[0]
    return part.strip()


def key_names(profs):
    """Short names for the key, a clause longer where two parts would read alike."""
    first = [short(p.part) for p in profs]
    names = list(first)
    for i, name in enumerate(first):
        if first.count(name) > 1:
            clauses = [c.strip() for c in profs[i].part.split(",")]
            names[i] = ", ".join(clauses[:2]) if len(clauses) > 1 else profs[i].part
            if names[i].count("(") > names[i].count(")"):
                names[i] = names[i][:names[i].rindex("(")].rstrip()
    return names


def _label(poly):
    """(x, y, radius) of the widest clear spot for the part's number."""
    p = polylabel(poly, tolerance=0.5)
    return p.x, p.y, poly.exterior.distance(p) if not poly.interiors else min(
        r.distance(p) for r in (poly.exterior, *poly.interiors))


def _pockets(v, place):
    """The piece's pockets, turned and moved as the piece is, clipped to it."""
    out = []
    for pk in getattr(v, "pockets", {}).get(place.piece.key, []):
        g = translate(rotate(pk.poly, place.angle, origin=(0, 0)), place.dx, place.dy)
        g = g.intersection(Polygon(place.poly.exterior))
        out += [(q, pk) for q in getattr(g, "geoms", [g]) if q.geom_type == "Polygon"
                and q.area > 1]
    return out


def _svg_path(poly, h):
    rings = [orient(poly, 1.0).exterior, *orient(poly, 1.0).interiors]
    return " ".join("M" + " L".join(f"{x:.2f},{h - y:.2f}" for x, y in r.coords[:-1]) + "Z"
                    for r in rings)


INK, WOOD, CUT, HOLE, POCKET = "#2a241c", "#ead2a8", "#a3402a", "#246a8a", "#c49a62"


def panel_svg(v, n, k, st):
    """Panel `k` to scale in mm (print at 100 %): layers trim, cut, holes, pockets, labels."""
    w, h = PANEL
    on = [p for p in n.places if p.panel == k]
    ps = st["panels"][k - 1]
    top, pad = 74.0, 18.0
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w + 2 * pad:.1f}mm" '
        f'height="{h + top + pad:.1f}mm" viewBox="{-pad} {-top} {w + 2 * pad:.1f} '
        f'{h + top + pad:.1f}" font-family="DejaVu Sans, Arial, sans-serif">',
        '<defs><pattern id="hatch" width="4" height="4" patternUnits="userSpaceOnUse" '
        'patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="4" '
        f'stroke="{CUT}" stroke-width="0.5" stroke-opacity="0.55"/></pattern></defs>',
        f'<rect x="{-pad}" y="{-top}" width="{w + 2 * pad:.1f}" height="{h + top + pad:.1f}" '
        'fill="#fdfaf4"/>',
        f'<text x="{w}" y="{-top + 26}" font-size="12" fill="{INK}" text-anchor="end">'
        f'Fork {geometry(v)}</text>',
        f'<text x="0" y="{-top + 26}" font-size="20" font-weight="700" fill="{INK}">'
        f'Fork {getattr(v, "arm", "merged")}, panel {k} of {PANELS}: {ps["pieces"]} pieces</text>',
        f'<text x="0" y="{-top + 48}" font-size="12.5" fill="#5b5146">'
        f'48 × 24 in, 12 mm birch plywood, 1/4 in bit. Trim at least {n.trim:g} mm '
        f'(measured {st["trim_mm"]:.1f}), gaps at least {n.gap:g} mm (measured '
        f'{st["gap_mm"]:.1f}). {ps["yield_pct"]} % of the panel, {ps["cut_m"]} m of cut. '
        'Numbers as in nest.csv and the key; pockets hatched, depths in the DXFs.</text>',
        f'<text x="{w}" y="{-top + 48}" font-size="12.5" fill="#5b5146" text-anchor="end">'
        'grain runs left to right</text>',
        *([f'<text x="0" y="{-top + 66}" font-size="13" font-weight="700" fill="{CUT}">'
           f'Does not fit: {len(n.unplaced)} pieces left over ('
           + ", ".join(f"{pc.number} {pc.key}" for pc in n.unplaced[:8])
           + (", …" if len(n.unplaced) > 8 else "") + '). Not a cutting file.</text>']
          if n.unplaced else []),
        f'<rect id="panel" x="0" y="0" width="{w}" height="{h}" fill="#f4ecdc" '
        'stroke="#7d8a86" stroke-width="0.8"/>',
        f'<rect id="trim" x="{n.trim}" y="{n.trim}" width="{w - 2 * n.trim:.1f}" '
        f'height="{h - 2 * n.trim:.1f}" fill="none" stroke="#8f9c97" stroke-width="0.5" '
        'stroke-dasharray="5 4"/>',
        '<g id="cut">']
    out += [f'<path d="{_svg_path(p.poly, h)}" fill="{WOOD}" fill-rule="evenodd" '
            f'stroke="{CUT}" stroke-width="0.7"/>' for p in on]
    out.append(f'</g><g id="holes" fill="none" stroke="{HOLE}" stroke-width="0.7">')
    out += [f'<path d="{_svg_path(Polygon(r), h)}"/>' for p in on for r in p.poly.interiors]
    out.append(f'</g><g id="pockets" stroke="{POCKET}" stroke-width="0.5" '
               'stroke-dasharray="2 1.5">')
    for p in on:
        for q, pk in _pockets(v, p):
            out.append(f'<path d="{_svg_path(q, h)}" fill="url(#hatch)">'
                       f'<title>{pk.label}: {pk.depth:g} mm from the {pk.face}</title></path>')
    out.append(f'</g><g id="labels" fill="{INK}" text-anchor="middle" font-weight="700" '
               'stroke="#fdfaf4" stroke-width="2.2" paint-order="stroke">')
    for p in on:
        x, y, r = _label(p.poly)
        size = max(7.0, min(24.0, 1.15 * r))
        out.append(f'<text x="{x:.1f}" y="{h - y + 0.36 * size:.1f}" font-size="{size:.1f}">'
                   f'{p.piece.number}<title>{p.piece.key} #{p.piece.copy}: '
                   f'{p.piece.part}</title></text>')
    out.append("</g></svg>")
    return "\n".join(out)


CSV_FIELDS = ["panel", "number", "copy", "key", "part", "seq", "mode", "turn_deg", "dx_mm",
              "dy_mm", "x0_mm", "y0_mm", "x1_mm", "y1_mm", "area_cm2", "cut_m",
              "holes", "pockets", "grain_locked", "rule_trim_mm", "rule_gap_mm", "sha", "geometry"]


def csv_rows(v, n):
    """One row per piece. The piece on the panel is the profile (as in v.profiles, the DXF
    before its origin shift) turned `turn_deg` about (0, 0), then moved (dx, dy); panel
    origin at its lower left, x along the 48 in. A piece left over has no panel."""
    digests = {p.key: _digest(p.poly)[:12] for p in profiles_of(v)}
    pockets = getattr(v, "pockets", {})
    rows = []
    for p in sorted(n.places, key=lambda q: (q.panel, q.piece.number, q.piece.copy)):
        x0, y0, x1, y1 = p.poly.bounds
        rows.append({
            "panel": p.panel, "number": p.piece.number, "copy": p.piece.copy,
            "key": p.piece.key, "part": p.piece.part, "seq": p.seq, "mode": n.mode,
            "turn_deg": f"{p.angle:.13g}", "dx_mm": f"{p.dx:.10f}", "dy_mm": f"{p.dy:.10f}",
            "x0_mm": f"{x0:.2f}", "y0_mm": f"{y0:.2f}", "x1_mm": f"{x1:.2f}",
            "y1_mm": f"{y1:.2f}", "area_cm2": f"{p.poly.area / 100:.1f}",
            "cut_m": f"{_cut(p.poly) / 1000:.3f}", "holes": len(p.poly.interiors),
            "pockets": len(pockets.get(p.piece.key, [])), "grain_locked": p.piece.locked,
            "rule_trim_mm": n.trim, "rule_gap_mm": n.gap, "sha": digests[p.piece.key]})
    rows += [{"panel": "", "number": pc.number, "copy": pc.copy, "key": pc.key,  # left over
              "part": pc.part, "seq": "", "mode": n.mode, "grain_locked": pc.locked,
              "rule_trim_mm": n.trim, "rule_gap_mm": n.gap, "sha": digests[pc.key]}
             for pc in n.unplaced]
    tag = geometry(v)
    for row in rows:
        row["geometry"] = tag
    return rows


def overflow(v, n, folder):
    """Lay out omitted pieces separately, with the original numbers, for a quote.

    The two-sheet result stays a failure. No overflow piece is added to its CSV.
    """
    if not n.unplaced:
        return None
    items = n.unplaced
    shapes = {p.key: p.poly for p in profiles_of(v)}
    (_, mode, order, raw), evals = _search(items, shapes, n.trim, n.gap, None, 2, False, 0)
    extra = _build(items, shapes, n.trim, n.gap, mode, order, raw, evals)
    if nest_faults(extra, items) or any(p.panel != 1 for p in extra.places):
        return None
    st = stats(v, extra)
    length = math.ceil(max(p.poly.bounds[2] for p in extra.places) + n.trim)
    path = folder / "overflow.svg"
    title = f"Additional stock required · {length} mm minimum along grain · review only"
    heading = f"Fork {getattr(v, 'arm', 'merged')}, panel 1 of {PANELS}"
    path.write_text(panel_svg(v, extra, 1, st).replace(heading, title)
                    .replace("nest.csv", "overflow.csv"))
    with (folder / "overflow.csv").open("w", newline="") as fh:
        wr = csv.DictWriter(fh, CSV_FIELDS, lineterminator="\n")
        wr.writeheader()
        wr.writerows(csv_rows(v, extra))
    return {"pieces": len(items), "length_mm": length, "width_mm": PANEL[1],
            "trim_mm": st["trim_mm"], "gap_mm": st["gap_mm"]}


def write(v, folder, image=True, *, layout=None):
    """panel_24x48_{1,2}.svg, nest.csv and (`image`) panels.webp in `folder`; the stats,
    with the placements' file, the plate's path and the faults. A cut list that does not fit
    is written as nested, its left-over pieces listed (nest.csv rows with no panel, a
    banner on the plate and the SVGs), never squeezed: `faults(v)` stays non-empty."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    n = layout if layout is not None else nest(v, folder)
    st = stats(v, n)
    st["faults"] = nest_faults(n, pieces(v))
    files = []
    for k in range(1, PANELS + 1):
        path = folder / f"panel_24x48_{k}.svg"
        path.write_text(panel_svg(v, n, k, st))
        files.append(str(path))
    path = folder / "nest.csv"
    with path.open("w", newline="") as fh:
        wr = csv.DictWriter(fh, CSV_FIELDS, lineterminator="\n")
        wr.writeheader()
        wr.writerows(csv_rows(v, n))
    files.append(str(path))
    st["overflow"] = overflow(v, n, folder)
    if st["overflow"]:
        files.extend(str(folder / fn) for fn in ("overflow.csv", "overflow.svg"))
    if image:
        files.append(str(render(v, n, st, folder / "panels.webp")))
        files.append(str(render(v, n, st, folder / "panels-dark.webp", dark=True)))
    st["files"] = files
    st["placements"] = str(path)
    st["plate"] = str(folder / "panels.webp") if image else None
    return st


# ---- the plate ---------------------------------------------------------------------------

# One token table for the plate (and the SVGs above): every colour the drawing uses.
TOKENS = {"paper": "#fdfaf4", "panel": "#f2e9d8", "wood": WOOD, "cut": CUT, "hole": HOLE,
          "pocket": POCKET, "ink": INK, "muted": "#665b4f", "rule": "#8f9c97",
          "chip": "#3b3128", "chip_text": "#fdfaf4"}


def _where(n, number):
    on = [p.panel for p in n.places if p.piece.number == number]
    left = sum(pc.number == number for pc in n.unplaced)
    if left:
        return f"×{left + len(on)}, {left} not placed" + (f", {len(on)} cut" if on else "")
    counts = {k: on.count(k) for k in sorted(set(on))}
    qty = len(on)
    if len(counts) == 1:
        (k,) = counts
        return f"panel {k}" if qty == 1 else f"×{qty}, panel {k}"
    split = ", ".join(f"{k} ({c})" for k, c in counts.items())
    return f"×{qty}, panels {split}"


def render(v, n, st, path, dpi=230, dark=False):
    """panels.webp: both panels to one scale, every piece numbered, the full key below.

    Reproducible: matplotlib (Agg, DejaVu Sans) from the nest alone, then Pillow's lossless
    WebP; the same nest gives the same pixels."""
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import patheffects
    from matplotlib import pyplot as plt
    from matplotlib.patches import FancyBboxPatch, PathPatch, Rectangle
    from matplotlib.path import Path as MPath
    from PIL import Image

    t = (dict(TOKENS, paper="#1c1e1e", panel="#393b39", wood="#cfac7a", cut="#9f4d29",
              ink="#fcf5e7", muted="#d3c8b9", chip="#f2dbb6", chip_text="#26201a",
              hole="#20536e", pocket="#785b38") if dark else TOKENS)
    w, h = PANEL
    profs = profiles_of(v)
    cols = 3
    rows = math.ceil(len(profs) / cols)
    m, head, cap, between, row_h = 40.0, 146.0, 46.0, 34.0, 30.0
    key_h = 70.0 + rows * row_h
    W = w + 2 * m
    H = m + head + PANELS * (h + cap) + (PANELS - 1) * between + 40 + key_h + m
    fig_w = 16.0
    unit_pt = fig_w * 72 / W                      # points per drawing mm
    fig = plt.figure(figsize=(fig_w, fig_w * H / W), dpi=dpi)
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)                             # y down, like a page
    ax.axis("off")
    fig.patch.set_facecolor(t["paper"])

    def text(x, y, s, size, **kw):
        kw.setdefault("color", t["ink"])
        return ax.text(x, y, s, fontsize=size * unit_pt, family="DejaVu Sans", **kw)

    # pyplot's Agg canvas has it; the stubs type fig.canvas as FigureCanvasBase
    renderer = fig.canvas.get_renderer()  # pyright: ignore[reportAttributeAccessIssue]

    def right(artist):
        """The artist's right edge in drawing units, measured without a full draw."""
        return artist.get_window_extent(renderer).transformed(ax.transData.inverted()).x1

    tag = geometry(v)
    text(W - m, m + 34, f"Fork {tag}", 15, ha="right", color=t["muted"], va="baseline")
    total = len(n.places) + len(n.unplaced)
    if n.unplaced:
        warning = "#ffb497" if dark else t["cut"]
        text(m, m + 34, f"Two 24 × 48 in panels hold {len(n.places)} of {total} pieces",
             34, weight="bold", color=warning, va="baseline")
        note = f"{len(n.unplaced)} pieces still need stock. Review only."
        if st.get("overflow"):
            note += f" See overflow.svg for the remaining {st['overflow']['length_mm']} × 610 mm."
        text(m, m + 68, note, 17, color=warning, va="baseline")
    else:
        text(m, m + 34, "The Fork on two 24 × 48 in panels", 34,
             weight="bold", va="baseline")
        text(m, m + 68, f"{total} pieces of 12 mm birch plywood from {len(profs)} profiles, "
             "cut with a 1/4 in bit. Grain runs left to right.", 17, color=t["muted"],
             va="baseline")
    text(m, m + 94, f"Trim at least {n.trim:g} mm and gaps at least {n.gap:g} mm between parts "
         f"(measured {st['trim_mm']:.1f} and {st['gap_mm']:.1f}). Numbers match nest.csv and "
         "the panel drawings.", 17, color=t["muted"], va="baseline")
    # legend
    lx, ly = m, m + 128
    for label, kind in (("Through cut", "cut"), ("Hole", "hole"),
                        ("Pocket (depth and face in the part's DXF)", "pocket"),
                        ("Trim line", "trim")):
        if kind == "pocket":
            ax.add_patch(Rectangle((lx, ly - 11), 30, 14, facecolor=t["wood"],
                                   edgecolor=t["pocket"], hatch="////", lw=0.8))
        elif kind == "trim":
            ax.plot([lx, lx + 30], [ly - 4, ly - 4], color=t["rule"], lw=1.2, ls=(0, (4, 3)))
        else:
            ax.plot([lx, lx + 30], [ly - 4, ly - 4], color=t[kind], lw=2.2)
        lab = text(lx + 38, ly, label, 15, color=t["muted"], va="baseline")
        lx = right(lab) + 34

    halo = [patheffects.withStroke(linewidth=3.2, foreground=t["paper"])]
    y = m + head
    for k in range(1, PANELS + 1):
        ox, oy = m, y

        def tx(poly, ox=ox, oy=oy):
            """Panel mm (y up) to page units (y down)."""
            verts, codes = [], []
            for ring in (orient(poly, 1.0).exterior, *orient(poly, 1.0).interiors):
                xy = np.asarray(ring.coords)
                verts += [(ox + a, oy + h - b) for a, b in xy]
                codes += [MPath.MOVETO] + [MPath.LINETO] * (len(xy) - 2) + [MPath.CLOSEPOLY]
            return MPath(verts, codes)

        ax.add_patch(Rectangle((ox, oy), w, h, facecolor=t["panel"], edgecolor=t["rule"],
                               lw=1.0))
        ax.add_patch(Rectangle((ox + n.trim, oy + n.trim), w - 2 * n.trim, h - 2 * n.trim,
                               fill=False, edgecolor=t["rule"], lw=0.8, ls=(0, (5, 4))))
        on = [p for p in n.places if p.panel == k]
        for p in on:
            ax.add_patch(PathPatch(tx(p.poly), facecolor=t["wood"], edgecolor=t["cut"],
                                   lw=1.0, joinstyle="round"))
            for r in p.poly.interiors:
                ax.add_patch(PathPatch(tx(Polygon(r)), fill=False, edgecolor=t["hole"],
                                       lw=0.9))
            for q, _ in _pockets(v, p):
                ax.add_patch(PathPatch(tx(q), facecolor="none", edgecolor=t["pocket"],
                                       hatch="////", lw=0.6))
        for p in on:
            x, yy, r = _label(p.poly)
            size = max(11.0, min(30.0, 1.2 * r))
            text(ox + x, oy + h - yy, str(p.piece.number), size, weight="bold",
                 ha="center", va="center", path_effects=halo)
        ps = st["panels"][k - 1]
        text(ox, oy + h + 32, f"Panel {k}: {ps['pieces']} pieces, {ps['yield_pct']} % of the "
             f"panel, {ps['cut_m']} m of cut, {ps['holes']} holes. Free length at the right "
             f"end: {ps['offcut_mm'][0]:.0f} mm.", 16, color=t["muted"], va="baseline")
        y += h + cap + between

    # key
    y += 6
    text(m, y + 26, "Key", 22, weight="bold", va="baseline")
    text(m + 70, y + 26, "number, part, and where its pieces are cut", 16, color=t["muted"],
         va="baseline")
    col_w = w / cols
    names = key_names(profs)
    for i, name in enumerate(names):
        c, r = divmod(i, rows)
        x0, y0 = m + c * col_w, y + 62 + r * row_h
        ax.add_patch(FancyBboxPatch((x0, y0 - 18), 34, 23, boxstyle="round,pad=0,rounding_size=5",
                                    facecolor=t["chip"], edgecolor="none"))
        text(x0 + 17, y0 - 6.5, str(i + 1), 14.5, weight="bold", color=t["chip_text"],
             ha="center", va="center")
        where = _where(n, i + 1)
        tag = text(x0 + 44, y0, where, 14, color=t["muted"], va="baseline")
        room = x0 + col_w - 24 - (right(tag) - x0 - 44)
        txt = text(x0 + 44, y0, name, 15, va="baseline")
        while right(txt) + 9 > room and len(name) > 8:
            name = name[:-2].rstrip(" ,(") + "…"
            name = name.replace("……", "…")
            txt.set_text(name)
        tag.set_x(right(txt) + 9)
    path = Path(path)
    png = path.with_suffix(".png")
    fig.savefig(png, dpi=dpi, facecolor=t["paper"])
    plt.close(fig)
    with Image.open(png) as im:
        exif = Image.Exif()
        exif[270] = f"Fork {geometry(v)}"
        im.convert("RGB").save(path, "WEBP", lossless=True, method=6, exif=exif)
    png.unlink()
    return path


def _variant(name):
    import importlib
    mod = importlib.import_module(f"spiderpig.{name}")
    return mod.variant()


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--variant", default="fork_merged",
                    help="module whose variant() gives the profiles (fork_onetool: arm A)")
    ap.add_argument("--no-image", action="store_true")
    a = ap.parse_args(argv)
    v = _variant(a.variant)
    st = write(v, a.out, image=not a.no_image)
    print(json.dumps(st, indent=1))
    bad = faults(v)
    if bad:
        print("\n".join(bad))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
