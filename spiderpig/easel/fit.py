"""Interference and access checks in the assembly's side view.

A flat extrusion has a constant side view for its entire z interval. A
crossboard has a different section at each z. Clip the board to the mating
solid's full z interval before projecting, so even a thin bolt head counts.
"""

from __future__ import annotations

import math
from itertools import combinations
from typing import Any

import numpy as np
import shapely as sh
from shapely.affinity import translate

from .records import Check, Results, resolve

# Allow tessellation of nominal mating cylinders. Ratchet and pawl are
# represented in engagement. In use the pawl lifts as each tooth passes.
AREA_TOL_MM2 = 0.3
DEPTH_TOL_MM = 0.05


class Sweep:
    def __init__(self, design: Any = None):
        self.d = resolve(design)
        self.boards = {p["part"]: p for p in self.d.PLACED if abs(p["t"][2]) < 0.5}
        self.projections: dict[tuple, Any] = {}

    def projection(self, key: str, lo: float, hi: float) -> Any:
        """Local side footprints of every connected strip in the clipped board."""
        cache_key = (key, lo, hi)
        if cache_key in self.projections:
            return self.projections[cache_key]
        r = self.boards[key]
        outline = self.d.PART[key]["outline"]
        o, x, y, t = (np.asarray(r[k]) for k in ("origin", "x", "y", "t"))
        z_index = 0 if abs(x[2]) > 0.5 else 1
        z_axis, other = (x, y) if z_index == 0 else (y, x)
        a, b = sorted(((lo - o[2]) / z_axis[2], (hi - o[2]) / z_axis[2]))
        bounds = list(outline.bounds)
        bounds[z_index] = a
        bounds[z_index + 2] = b
        slab = outline.intersection(sh.box(*bounds))
        pieces = []
        for part in sh.get_parts(slab):
            if part.area < 1e-6:
                continue
            ends = [o[:2] + other[:2] * part.bounds[i] for i in (1 - z_index, 3 - z_index)]
            pieces.append(
                sh.Polygon([*ends, ends[1] + t[:2] * self.d.T, ends[0] + t[:2] * self.d.T])
            )
        result = self.projections[cache_key] = sh.union_all(pieces)
        return result

    def interference(self, q: dict, *, unlocked: bool = False) -> dict[tuple[str, str], float]:
        """Return unintended common areas for one pose. Remove the lock only during folding."""
        parts = [r for r in self.d.solids(q, ("pin_lock",) if unlocked else ()) if r[2] != "board"]
        footprints = np.array([r[3] for r in parts], dtype=object)
        lo, hi = np.asarray([r[4:] for r in parts]).T
        hits = {}

        def record(k: str, m: str, area: float) -> None:
            if area > AREA_TOL_MM2 and {k, m} != {"ratchet", "pawl"}:
                hits[k, m] = max(hits.get((k, m), 0.0), float(area))

        tree = sh.STRtree(footprints)
        i, j = tree.query(footprints)
        mask = (i < j) & (np.minimum(hi[i], hi[j]) - np.maximum(lo[i], lo[j]) > DEPTH_TOL_MM)
        i, j = i[mask], j[mask]
        areas = sh.area(sh.intersection(footprints[i], footprints[j]))
        for ix in np.flatnonzero(areas > AREA_TOL_MM2):
            record(parts[i[ix]][0], parts[j[ix]][0], areas[ix])
        # First cull against each board's complete envelope, then clip only candidates.
        envelopes = {}
        for key, r in self.boards.items():
            entire = self.projection(key, -1e4, 1e4)
            frame = q[r["frame"]]
            g = envelopes[key] = self.d.place(entire, *frame)
            for index in tree.query(g, predicate="intersects"):
                trimmed = self.projection(key, lo[index] + 0.001, hi[index] - 0.001)
                if trimmed.is_empty:
                    continue
                area = self.d.place(trimmed, *frame).intersection(footprints[index]).area
                record(key, parts[index][0], area)
        for k, m in combinations(self.boards, 2):
            if not envelopes[k].intersects(envelopes[m]):
                continue
            # Both boards can change section. Split at profile vertices as well as
            # at the regular grid so narrow ears and tabs cannot be skipped.
            levels = set()
            for key in (k, m):
                r = self.boards[key]
                idx = 0 if abs(r["x"][2]) > 0.5 else 1
                levels.update(sh.get_coordinates(self.d.PART[key]["outline"])[:, idx])
            z = np.sort(list(levels))
            for mid in (z[:-1] + z[1:]) / 2:
                a, b = (self.d.board_at(self.boards[key], mid, q) for key in (k, m))
                record(k, m, a.intersection(b).area)
        return hits


def overlap_check(hits: dict, case: str) -> Check:
    worst = max(hits.values(), default=0.0)
    if hits:
        case += f" {max(hits, key=hits.__getitem__)}"
    return Check("fit", worst, "<=", AREA_TOL_MM2, "mm²", case)


def fit_checks(design: Any = None) -> Results:
    d = resolve(design)
    sweep = Sweep(d)
    rows = Results()
    for angle in d.TILTS[::8]:
        rows.append(overlap_check(sweep.interference(d.pose(angle)), f"{angle:+d} deg"))
    for fraction in np.linspace(0.2, 1, 5):
        hits = sweep.interference(d.fold_pose(fraction), unlocked=fraction < 1)
        rows.append(overlap_check(hits, f"fold {fraction:.0%}"))
    return rows


def folded(design: Any = None) -> Results:
    """Size the box in the slab frame, but measure floor clearance on the actual tangent."""
    d = resolve(design)
    q = d.fold_pose(1)
    uv = []
    zz = []
    sweep = Sweep(d)
    for key, _side, kind, g, z0, z1 in d.solids(q):
        if kind == "board":
            idx = 0 if abs(g["x"][2]) > 0.5 else 1
            zz.extend(d.PART[key]["outline"].bounds[idx::2])
            g = d.place(sweep.projection(key, -1e4, 1e4), *q[g["frame"]])
        else:
            zz.extend([z0, z1])
        uv.extend(d.Sinv(v) for v in g.convex_hull.exterior.coords)
    length, depth = np.ptp(uv, axis=0)
    width = max(zz) - min(zz)
    volume = length * depth * width / 1e6
    rows = Results()
    case = f"{length:.1f} x {width:.1f} x {depth:.1f} mm"
    rows.rule("folded", volume, "<=", 70, "L", case)
    rows.rule("folded_aim", volume, "<=", 45, "L", case)
    centre, radius = d.CHIN
    arch = (d.H[0] + d.ARCH_END, d.H[1] - d.NP - d.T)
    angle = math.atan2(arch[1] - centre[1], arch[0] - centre[0]) + math.asin(
        radius / math.dist(centre, arch)
    )
    normal = np.array([-math.sin(angle), math.cos(angle)])
    pawl = next(r[3] for r in d.solids(q) if r[0] == "pawl")
    gap = min(
        (d.Sinv(v) - np.asarray(centre)) @ normal + radius for v in pawl.convex_hull.exterior.coords
    )
    rows.rule("pawl_gap", gap, ">=", 2, "mm", "chins to arch, seated pawl, before rubber feet")
    return rows


def access(design: Any = None) -> Results:
    """Check the swept bottle profiles and preserve the falling stream's path."""
    d = resolve(design)
    profiles = {}
    for k, bottle in d.BOTTLES.items():
        pr = bottle.profile()
        shape = sh.Polygon([(u, r) for u, r in pr] + [(u, -r) for u, r in reversed(pr)])
        profiles[k] = translate(shape, 0, d.AXIS[k] - (d.SINK if k == "imperial" else 0))
    bridge, rod = d.slab(d.BRIDGE), d.disc(d.B, 8.4)
    header = d.header_side(d.ANG_OPEN)
    obstacles = {"rod": rod, "bridge": bridge, "panel": d.slab(d.BELLY)}
    rows = Results()
    distances = []
    stream = []
    moving = []
    for t in d.TILTS:
        for k, profile in profiles.items():
            bottle = d.tray(profile, t)
            distances.append((bottle.bounds[1], f"{k} {t:+d} table"))
            distances.append((profile.distance(d.LED), f"{k} light"))
            distances.extend(
                (bottle.distance(g), f"{k} {t:+d} {name}") for name, g in obstacles.items()
            )
        if t >= -20:
            lip = max(d.world(0, d.AXIS[k] - r, t)[0] for k, r in d.NECK_R.items())
            for g in (bridge, rod, header, d.tray(d.LED, t), d.tray(d.NECKV, t)):
                section = g.intersection(sh.box(-400, 0, 900, d.P[1] + 10))
                if not section.is_empty:
                    stream.append((max(section.bounds[0] - lip, lip - section.bounds[2]), t))
        if t % 2 == 0:
            moving.append(d.tray(sh.union_all([d.LED, d.NECKV, *[profiles[k] for k in d.SIX]]), t))
    distance, case = min(distances)
    rows.rule("bottles", distance, ">", 3, "mm", case)
    gap, angle = min(stream)
    rows.rule("mouth", gap, ">", 4, "mm", f"stream at {angle:+d} deg")
    sweep = sh.union_all([*obstacles.values(), header, d.PARKED, *moving])

    def last_clear(shape: Any) -> int:
        return next((x for x in range(40, -91, -1) if shape(x).distance(sweep) >= 3), -91)

    limit = last_clear(lambda x: sh.Polygon(d.receiver(240, 300, x)))
    typical = last_clear(d.decanter)
    rows.rule("bay", limit, ">=", 0, "mm", f"240 x 300 mm box, usual decanter to x {typical}")
    return rows
