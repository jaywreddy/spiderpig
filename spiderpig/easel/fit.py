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

# Allow tessellation of nominal mating cylinders.
AREA_TOL_MM2 = 0.3
DEPTH_TOL_MM = 0.05


class Sweep:
    def __init__(self, design: Any = None):
        self.d = resolve(design)
        self.boards = {p["part"]: p for p in self.d.PLACED if abs(p["t"][2]) < 0.5}
        self.projections: dict[tuple, Any] = {}
        self.board_overlaps: dict[tuple, float] = {}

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

    def crank_envelope(self) -> list[tuple]:
        """Annuli swept through a whole turn. Exclude the crank's own fasteners."""
        d = self.d
        centre = sh.Point(*d.B)

        def ring(inner, outer):
            return centre.buffer(outer + 0.01, 128).difference(centre.buffer(inner, 128))

        g = d.PART["crank"]["outline"]
        radius = max(math.hypot(*xy) for xy in g.exterior.coords)
        bore = sh.Point(0, 0).distance(g)
        parts = [("crank", 1, "wood", ring(bore, radius), *d.Z["crank"])]
        for h in d.HARDWARE:
            if h["key"] in ("knob", "knob_bolt"):
                for solid in h["solids"]:
                    r = solid["od"] / 2 if "od" in solid else solid["af"] / math.sqrt(3)
                    parts.append(
                        (
                            h["key"],
                            1,
                            "metal",
                            ring(d.CRANK - r, d.CRANK + r),
                            solid["z0"],
                            solid["z1"],
                        )
                    )
        return parts

    def interference(
        self, q: dict, *, unlocked: bool = False, all_cranks: bool = False
    ) -> dict[tuple[str, str], float]:
        """Return unintended common areas for one pose. Remove the lock only during folding."""
        parts = [r for r in self.d.solids(q, ("pin_lock",) if unlocked else ()) if r[2] != "board"]
        moving = {"crank", "knob", "knob_bolt"}
        if all_cranks:
            parts = [r for r in parts if r[0] not in moving] + self.crank_envelope()
        footprints = np.array([r[3] for r in parts], dtype=object)
        lo, hi = np.asarray([r[4:] for r in parts]).T
        hits = {}

        def record(k: str, m: str, area: float) -> None:
            if all_cranks and k in moving and m in moving:
                return
            if area > AREA_TOL_MM2:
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
            # A shared glue face has zero area in side view. No clipped
            # section can overlap more than the two full projections.
            if envelopes[k].intersection(envelopes[m]).area <= AREA_TOL_MM2:
                continue
            # The tray stays at rest throughout the fold.
            pair = (k, m, q[self.boards[k]["frame"]], q[self.boards[m]["frame"]])
            if pair in self.board_overlaps:
                record(k, m, self.board_overlaps[pair])
                continue
            # Split at profile vertices so narrow ears and tabs cannot be skipped.
            levels = set()
            for key in (k, m):
                r = self.boards[key]
                idx = 0 if abs(r["x"][2]) > 0.5 else 1
                levels.update(sh.get_coordinates(self.d.PART[key]["outline"])[:, idx])
            z = np.sort(list(levels))
            worst = 0.0
            for mid in (z[:-1] + z[1:]) / 2:
                a, b = (self.d.board_at(self.boards[key], mid, q) for key in (k, m))
                worst = max(worst, a.intersection(b).area)
            self.board_overlaps[pair] = worst
            record(k, m, worst)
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
    obstacles = {"rod": rod, "bridge": bridge, "panel": d.slab(d.BELLY), "apron": d.slab(d.APRON)}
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


class Payload:
    """Conservative projections of the seated glass, both webs and each cam.

    Keep segments short in z near the horns. A single envelope from the
    collar to the bight would fill in the opening through the cleat.
    """

    def __init__(self, d: Any, key: str):
        from . import straps

        self.key = key
        self.parked = key in d.SIX
        bottle = d.BOTTLES[key]
        self.d = d
        axis = d.AXIS[key]
        profile = bottle.profile()
        glass = sh.Polygon(
            [(x, axis + y) for x, y in profile] + [(x, axis - y) for x, y in reversed(profile)]
        )
        self.parts: list[tuple[str, Any, float, float]] = [("glass", glass, -bottle.r, bottle.r)]
        self.hits = {}
        for route in straps.routes(key):
            band = straps.band(d, key, route)
            edges = band.edges
            r = straps.WEB / 2
            panels = np.concatenate([edges[:-1], edges[1:]], axis=1)
            strips = np.asarray(sh.convex_hull(sh.multipoints(panels[:, :, :2])))
            lo = panels[:, :, 2].min(axis=1) - r
            hi = panels[:, :, 2].max(axis=1) + r
            # Bound each web between adjacent cross sections, including
            # thickness at a fold. Union only after clipping to each rib.
            for name in ("rib", "rib2"):
                u, v = d.Z[name]
                for sign in (-1, 1):
                    x, y = sorted((u * sign, v * sign))
                    near = strips[(lo < y) & (hi > x)]
                    if len(near):
                        gap = min(sh.distance(near, d.PART[name]["outline"]))
                        if gap < r:
                            self.hits["strap", name] = r - gap
            # Group segments by the spaces between the two ribs. The
            # tall axle head can pass the collar in side view at rest.
            for mask in (hi < -95, lo > 95, (lo <= 95) & (hi >= -95)):
                if mask.any():
                    web = sh.union_all(sh.buffer(strips[mask], r))
                    self.parts.append(("strap", web, lo[mask].min(), hi[mask].max()))
            cam = straps.cam_points(band.buckle)
            self.parts.append(
                ("cam", sh.MultiPoint(cam[:, :2]).convex_hull, cam[:, 2].min(), cam[:, 2].max())
            )
        # Exact circular section against each fitted transverse seat.
        seats = [
            (p["part"], p["origin"][0] + d.T / 2, p["origin"][1])
            for p in d.PLACED
            if p["part"] in ("neckv", "sixv", "doubler")
        ]
        if key not in d.SIX:
            seats.append(("liftv", d.RV_U[key], d.APEX[key]))
        for name, u, v in seats:
            if u - d.T / 2 > bottle.length:
                continue
            shape = d.PART[name]["outline"]
            radius = max(
                bottle.radius_at(u - d.T / 2),
                bottle.radius_at(u + d.T / 2),
                *(y for x, y in profile if abs(x - u) < d.T / 2),
            )
            gap = shape.distance(sh.Point(0, axis - v)) - radius
            if gap < 0:
                self.hits["glass", name] = -gap
            side = sh.box(u - d.T / 2, v + shape.bounds[1], u + d.T / 2, v + shape.bounds[3])
            for part, g, *_ in self.parts[1:]:
                if g.intersects(side):
                    self.hits[part, name] = g.intersection(side).area
        for part, g, *_ in self.parts:
            for name, obstacle in (("heel", d.heel(key)), ("light", d.LED)):
                if g.intersects(obstacle):
                    self.hits[part, name] = g.intersection(obstacle).area
        # The glass and the web outside the bights must also miss the
        # rest of the tray hardware. Check the cam against the ribs here.
        for part, g, a, b in self.parts:
            if part == "strap":
                continue
            for name in ("rib", "rib2"):
                if max(-a, b) > d.Z[name][0]:
                    area = g.intersection(d.PART[name]["outline"]).area
                    if area > 0:
                        self.hits[part, name] = area

    def interference(self, q: dict, sweep: Sweep, solids: list) -> dict:
        hits = self.hits.copy()
        for part, g, a, b in self.parts:
            p = self.d.place(g, *q["tray"])
            sh.prepare(p)
            for name, _, kind, shape, lo, hi in solids:
                if name in ("neckv", "sixv", "doubler", "heel", "rib", "rib2", "light") or (
                    name == "liftv" and not self.parked
                ):
                    continue
                if kind == "board":
                    shape = self.d.place(sweep.projection(name, a, b), *q[shape["frame"]])
                elif b <= lo or a >= hi:
                    continue
                if p.intersects(shape):
                    hits[part, name] = p.intersection(shape).area
        return hits


def loaded_sweep(design: Any = None) -> Results:
    """Fold empty. At every operating degree test each loaded configuration."""
    d = resolve(design)
    sweep = Sweep(d)
    from .straps import long_neck

    loads = [Payload(d, k) for k in d.BOTTLES]
    trial = Payload(long_neck(d), "methuselah")
    trial.key += " +20 mm"
    loads.append(trial)
    worst = {load.key: (0, "") for load in loads}
    for angle in d.TILTS:
        q = d.pose(angle)
        solids = d.solids(q)
        for load in loads:
            hits = load.interference(q, sweep, solids)
            if hits:
                worst[load.key] = max(worst[load.key], (len(hits), f"{angle:+d} {list(hits)}"))
    rows = Results()
    for key, (count, case) in worst.items():
        rows.rule("loaded_fit", count, "=", 0, "clashes", f"{key} {case}".strip())
    return rows
