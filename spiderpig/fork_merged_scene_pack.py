"""Measure the merged Fork scene: solid-solid intersections, the kit's flat lay and the
packed bundle.

Occupancy is exact geometry sampled on a grid: a voxel centre belongs to a solid when it
lies inside one of its prisms, eroded by `erode` so that faces in contact (a bolt in its
bore, a washer on a face) are not counted. Meshes without prisms (the bottle, webbing,
the carafe) take no part in the checks; the scene says so.
"""
from __future__ import annotations

import math
from typing import Any, cast

import numpy as np
import shapely
from shapely import Polygon

from spiderpig.fork_merged_scene_parts import Solid, apply, mat4, ry

PITCH = 1.0
ERODE = 0.25


def voxels(solid: Solid, world, pitch=PITCH, erode=ERODE):
    """Integer voxel coordinates (n, 3) of the solid under the world transform."""
    w = world @ solid.place
    inv = np.linalg.inv(w)
    out = []
    for p in solid.prisms:
        poly = p.poly.buffer(-erode) if erode else p.poly
        if poly.is_empty or p.hi - p.lo <= 2 * erode:
            continue
        x0, y0, x1, y1 = poly.bounds
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1)
                            for z in (p.lo, p.hi)])
        wc = apply(corners, w)
        lo = np.floor(wc.min(0) / pitch).astype(int)
        hi = np.ceil(wc.max(0) / pitch).astype(int)
        axes = [np.arange(a, b + 1) for a, b in zip(lo, hi, strict=True)]
        grid = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
        if len(grid) > 40_000_000:
            raise ValueError(f"{solid.id}: {len(grid)} samples")
        own = apply(grid * pitch, inv)
        keep = (own[:, 2] > p.lo + erode) & (own[:, 2] < p.hi - erode)
        own, g = own[keep], grid[keep]
        inside = shapely.contains_xy(poly, own[:, 0], own[:, 1])
        out.append(g[inside])
    if not out:
        return np.zeros((0, 3), int)
    # Each grid cell is visited once per prism, already in xyz order. Deduplicate
    # only overlapping prisms, sorting packed integers instead of structured rows.
    if len(out) == 1:
        return out[0]
    cells = np.vstack(out)
    _, which = np.unique(keys(cells), return_index=True)
    return cells[which]


def keys(v):
    v = np.asarray(v, np.int64) + (1 << 20)
    return (v[:, 0] << 42) | (v[:, 1] << 21) | v[:, 2]


def clashes(entries, pitch=PITCH, erode=ERODE, ignore=None, cache=None):
    """Pairs of solids that share volume: [(mm3, id a, id b)], largest first.
    entries: [(solid, world)]. ignore(a, b) -> bool skips a pair."""
    ks, ids = [], []
    for n, (s, w) in enumerate(entries):
        ck = (s.id, w.round(6).tobytes())
        vox = cache.get(ck) if cache is not None else None
        if vox is None:
            vox = keys(voxels(s, w, pitch, erode))
            if cache is not None:
                cache[ck] = vox
        ks.append(vox)
        ids.append(np.full(len(vox), n))
    k = np.concatenate(ks)
    i = np.concatenate(ids)
    order = np.argsort(k, kind="stable")
    k, i = k[order], i[order]
    dup = np.nonzero(k[1:] == k[:-1])[0]
    pairs: dict = {}
    for d in dup:
        a, b = sorted((int(i[d]), int(i[d + 1])))
        if a != b:
            pairs[(a, b)] = pairs.get((a, b), 0) + 1
    out = []
    for (a, b), n in pairs.items():
        sa, sb = entries[a][0], entries[b][0]
        if ignore and ignore(sa, sb):
            continue
        out.append((round(n * pitch**3, 1), sa.id, sb.id))
    return sorted(out, reverse=True)


# ---- lying flat --------------------------------------------------------------------------

def flat_rotation(solid: Solid):
    """Own frame -> table: wood face down; hardware longer than wide on its side."""
    v, _ = solid.own_mesh()
    ext = v.max(0) - v.min(0)
    if solid.kind == "wood" or ext[2] <= 1.6 * max(ext[0], ext[1]):
        r = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])      # own z -> up
    else:
        r = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])       # own z -> x, own x -> up
    pts = v @ r.T
    hull = shapely.MultiPoint(pts[:, [0, 2]]).convex_hull
    rect = cast(Polygon, hull.minimum_rotated_rectangle)
    c = np.array(rect.exterior.coords)[:4]
    e = c[1] - c[0]
    ang = math.degrees(math.atan2(e[1], e[0]))
    r2 = ry(ang) @ r
    pts = v @ r2.T
    lo, hi = pts.min(0), pts.max(0)
    if hi[0] - lo[0] < hi[2] - lo[2]:
        r2 = ry(90.0) @ r2
        pts = v @ r2.T
        lo, hi = pts.min(0), pts.max(0)
    return r2, lo, hi


def footprint(solid, r):
    v, _ = solid.own_mesh()
    pts = v @ r.T
    return shapely.MultiPoint(pts[:, [0, 2]]).convex_hull


def kit_layout(solids, gap=14.0, wood_w=2000.0, hw_w=1100.0):
    """Knolling on a table at y 0: wood by size on the left, each hardware item as a grid
    block on the right. {id: world 4x4}, table (x0, z0, x1, z1)."""
    from rectpack import newPacker
    flat = {s.id: flat_rotation(s) for s in solids}
    wood = [s for s in solids if s.kind == "wood"]
    hard = [s for s in solids if s.kind != "wood"]
    out = {}

    def put(s, x, z):
        r, lo, _hi = flat[s.id]
        out[s.id] = mat4(r, (x - lo[0], -lo[1], z - lo[2]))

    # wood: a guillotine pack, the largest first, in a strip wood_w wide
    pk = newPacker(rotation=False)
    for n, s in enumerate(wood):
        _r, lo, hi = flat[s.id]
        pk.add_rect(math.ceil(hi[0] - lo[0] + gap), math.ceil(hi[2] - lo[2] + gap), n)
    widest = max((math.ceil(flat[s.id][2][0] - flat[s.id][1][0] + gap) for s in wood),
                 default=0)
    wood_w = float(max(wood_w, widest))
    pk.add_bin(int(wood_w), 100000)
    pk.pack()  # pyright: ignore[reportAttributeAccessIssue]
    zmax = 0.0
    for _b, x, z, _w, h, n in pk.rect_list():
        put(wood[n], float(x), float(z))
        zmax = max(zmax, z + h)
    if len(pk.rect_list()) != len(wood):
        raise ValueError("kit: wood did not pack")
    # hardware: one block per item, instances in a near-square grid, shelves
    groups: dict[str, list] = {}
    for s in hard:
        groups.setdefault(s.item or s.key or s.name, []).append(s)
    x0 = wood_w + 120.0 if wood else 0.0
    x, z, shelf = x0, 0.0, 0.0
    for _item, ss in sorted(groups.items(), key=lambda kv: -max(
            flat[s.id][2][0] - flat[s.id][1][0] for s in kv[1])):
        w = max(flat[s.id][2][0] - flat[s.id][1][0] for s in ss) + gap / 2
        h = max(flat[s.id][2][2] - flat[s.id][1][2] for s in ss) + gap / 2
        cols = max(1, min(len(ss), round(math.sqrt(len(ss) * h / w)) or 1))
        cols = max(1, min(len(ss), int(max(1, (hw_w - 1) // w)) if cols * w > hw_w else cols))
        rows = math.ceil(len(ss) / cols)
        bw, bh = cols * w + gap, rows * h + gap
        if x + bw > x0 + hw_w and x > x0:
            x, z, shelf = x0, z + shelf, 0.0
        for n, s in enumerate(ss):
            put(s, x + (n % cols) * w, z + (n // cols) * h)
        x += bw
        shelf = max(shelf, bh)
    zmax = max(zmax, z + shelf)
    return out, (0.0, 0.0, x0 + hw_w, zmax)


# ---- the bundle --------------------------------------------------------------------------

class Height:
    """Top and bottom of a rigid group's occupied columns on a plan grid (x, z), mm."""

    def __init__(self, entries, pitch=2.5):
        # grown by most of a cell so a washer thinner than the pitch still shows
        vox = [voxels(s, w, pitch, -0.6 * pitch) for s, w in entries if s.prisms]
        v = np.vstack([a for a in vox if len(a)])
        self.pitch = pitch
        self.lo = v.min(0)
        v = v - self.lo
        nx, _, nz = v.max(0) + 1
        top = np.full((nx, nz), -np.inf)
        bot = np.full((nx, nz), np.inf)
        np.maximum.at(top, (v[:, 0], v[:, 2]), v[:, 1] + 1)
        np.minimum.at(bot, (v[:, 0], v[:, 2]), v[:, 1])
        # one cell of margin: sampling may miss a sliver between centres
        from scipy.ndimage import grey_dilation
        t = np.where(np.isfinite(top), top, -1e6)
        b = np.where(np.isfinite(bot), bot, 1e6)
        self.top: Any = grey_dilation(t, size=(3, 3)) + 1
        self.bot: Any = -grey_dilation(-b, size=(3, 3)) - 1
        self.size = np.array([nx, v[:, 1].max() + 1, nz]) * pitch
        self.origin = self.lo * pitch          # world mm of cell (0, 0, 0)


def rest_at(base_top: Any, h: Height, ox, oz, g):
    bx, bz = base_top.shape[0], base_top.shape[1]
    hx, hz = h.bot.shape[0], h.bot.shape[1]
    x1, z1 = min(bx, ox + hx), min(bz, oz + hz)
    if x1 <= ox or z1 <= oz:
        return 0.0
    t = base_top[ox:x1, oz:z1]
    b = h.bot[: x1 - ox, : z1 - oz]
    return max(0.0, float(np.max(t - b)) + g)


def drop(base_top: Any, h: Height, gap=2.0, step=8, limit=None, refine=True):
    """Lowest resting y (cells) for h over the base's top map at plan offsets inside
    `limit` cells: a `step` grid, then every cell round the best few;
    [(height, ox, oz, rest)]."""
    bx, bz = base_top.shape[0], base_top.shape[1]
    hx, hz = h.bot.shape[0], h.bot.shape[1]
    lx, lz = limit if limit is not None else (max(bx, hx), max(bz, hz))
    g = math.ceil(gap / h.pitch)
    top = float(h.top.max())
    out = []
    for ox in range(0, max(1, lx - hx + 1), step):
        for oz in range(0, max(1, lz - hz + 1), step):
            rest = rest_at(base_top, h, ox, oz, g)
            out.append((rest + top, ox, oz, rest))
    if refine and step > 1:
        seen = {(o[1], o[2]) for o in out}
        for _hgt, cx, cz, _r in sorted(out)[:6]:
            for ox in range(max(0, cx - step), min(max(1, lx - hx + 1), cx + step + 1)):
                for oz in range(max(0, cz - step), min(max(1, lz - hz + 1), cz + step + 1)):
                    if (ox, oz) in seen:
                        continue
                    seen.add((ox, oz))
                    rest = rest_at(base_top, h, ox, oz, g)
                    out.append((rest + top, ox, oz, rest))
    return out


def stamp(base_top: Any, h: Height, ox, oz, rest):
    hx, hz = h.top.shape[0], h.top.shape[1]
    need = (max(base_top.shape[0], ox + hx), max(base_top.shape[1], oz + hz))
    if need != base_top.shape:
        nb = np.full(need, -1e6)
        nb[: base_top.shape[0], : base_top.shape[1]] = base_top
        base_top = nb
    region = base_top[ox:ox + hx, oz:oz + hz]
    base_top[ox:ox + hx, oz:oz + hz] = np.maximum(region, h.top + rest)
    return base_top


def world_of(h: Height, ox, oz, rest):
    """Translation that puts a group (as voxelized) at plan cell (ox, oz), resting at rest."""
    return np.array([ox, rest, oz]) * h.pitch - h.origin


__all__ = [
    "Height",
    "Polygon",
    "clashes",
    "drop",
    "flat_rotation",
    "footprint",
    "kit_layout",
    "stamp",
    "voxels",
    "world_of",
]
