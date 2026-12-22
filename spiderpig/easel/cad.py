"""Easel solid model and OCCT neighbour report, millimetres and kilograms.

The laser paths sample circular edges as chords. Recover circles and short arcs
for STEP so a bore is a single bearing surface and the clearance calculation
doesn't compare thousands of tiny faces. OCCT distances and common volumes
are for these solids, including the design's simplified fastener envelopes.
No dimensions are inferred for consumables or flexible goods without solids.
"""

from __future__ import annotations

import copy
import csv
import math
from collections import Counter
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import build123d as bd
import numpy as np
import shapely as sh
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from .fit import Sweep
from .loads import PLY_KG_MM3, frame_masses
from .records import resolve

OUT = Path("build/easel")
ARC_MM = 0.006
# Bulk density estimates, kg/m³. Catalog weights include pack shares and
# consumables. Threaded shanks and washers here have smooth nominal surfaces.
DENSITY = {
    "birch": PLY_KG_MM3 * 1e9,
    "steel": 7850,
    "nylon": 1150,
    "aluminium": 2700,
    "plastic": 1100,
    "rubber": 1100,
    "carbon": 1600,
}
COLORS = {
    "birch": "burlywood",
    "walnut": "saddlebrown",
    "steel": "lightsteelblue",
    "nylon": "ivory",
    "aluminium": "silver",
    "rubber": "dimgray",
    "carbon": "black",
    "painted": "black",
}


def _arc(points: np.ndarray) -> bool:
    """Bound radial error on vertices and chords. Reject reversals and straight edges."""
    a, b, c = points[0], points[len(points) // 2], points[-1]
    m = np.array([b - a, c - a])
    if abs(np.linalg.det(m)) < 1e-7:
        return False
    center = a + np.linalg.solve(2 * m, (m * m).sum(axis=1))
    r = points - center
    radii = np.linalg.norm(r, axis=1)
    if np.max(np.abs(radii - radii[0])) > ARC_MM:
        return False
    cross = r[:-1, 0] * r[1:, 1] - r[:-1, 1] * r[1:, 0]
    if not (np.all(cross > 0) or np.all(cross < 0)):
        return False
    mid = (r[:-1] + r[1:]) / 2
    return bool(np.linalg.norm(mid, axis=1).min() >= radii[0] - ARC_MM)


def _wire(ring: Any) -> bd.Wire:
    pts = np.asarray(ring.coords)
    if len(pts) > 32:
        c = np.mean(pts[:-1], axis=0)
        radii = np.linalg.norm(pts - c, axis=1)
        if np.ptp(radii) < 1e-6:
            return bd.Wire.make_circle(float(radii.mean()), bd.Plane(origin=tuple(c)))
    pts = np.asarray(ring.simplify(0.001).coords)
    edges = []
    i = 0
    while i < len(pts) - 1:
        # Grow the longest usable arc exponentially, then bisect the last interval.
        lo, hi = 1, 3
        while i + hi < len(pts) and _arc(pts[i : i + hi + 1]):
            lo, hi = hi, hi * 2
        hi = min(hi, len(pts) - i)
        while lo > 1 and hi - lo > 1:
            mid = (lo + hi) // 2
            if _arc(pts[i : i + mid + 1]):
                lo = mid
            else:
                hi = mid
        a, b = tuple(pts[i]), tuple(pts[i + lo])
        if lo == 1:
            edges.append(bd.Edge.make_line(a, b))
        else:
            edges.append(bd.Edge.make_three_point_arc(a, tuple(pts[i + lo // 2]), b))
        i += lo
    return bd.Wire(edges)


@lru_cache(maxsize=64)
def _board(outline: sh.Polygon, thickness: float) -> bd.Solid:
    face = bd.Face(_wire(outline.exterior), [_wire(r) for r in outline.interiors])
    solid = bd.Solid.extrude(face, (0, 0, thickness))
    if not solid.is_valid or not math.isclose(
        solid.volume, outline.area * thickness, rel_tol=0.001
    ):
        raise ValueError("invalid board or volume")
    return solid


def _hardware(s: dict, mirror: bool = False) -> bd.Solid:
    if "rise" in s:
        # Positive rise puts the small rim outboard. Alternate to make opposed pairs.
        a, b = s["od"] / 2, s["id"] / 2
        h = s["z1"] - s["z0"]
        z = max(s["rise"], 0)
        w = max(-s["rise"], 0)
        section = bd.Wire.make_polygon([(a, 0, w), (b, 0, z), (b, 0, h - w), (a, 0, h - z)])
        return bd.Solid.revolve(bd.Face(section), 360, bd.Axis.Z)
    if s["shape"] == "cone":
        a, b = s["od"] / 2, s["od2"] / 2
        return bd.Solid.make_cone(b if mirror else a, a if mirror else b, s["z1"] - s["z0"])
    if "od" in s:
        outer = bd.Wire.make_circle(s["od"] / 2)
    elif s["shape"] == "hex":
        r = s["af"] / math.sqrt(3)
        outer = bd.Wire.make_polygon(
            [(r * math.cos(i * math.pi / 3), r * math.sin(i * math.pi / 3)) for i in range(6)]
        )
    elif s["shape"] == "box":
        w, h = (s["w"], s["h"]) if "w" in s else (s["af"], s["af"])
        outer = bd.Wire.make_rect(w, h)
    else:
        raise ValueError(s["shape"])
    holes = [bd.Wire.make_circle(s["id"] / 2)] if s.get("id") else []
    if "hex_id" in s:
        r = s["hex_id"] / math.sqrt(3)
        holes = [
            bd.Wire.make_polygon(
                [(r * math.cos(i * math.pi / 3), r * math.sin(i * math.pi / 3)) for i in range(6)]
            )
        ]
    return bd.Solid.extrude(bd.Face(outer, holes), (0, 0, s["z1"] - s["z0"]))


@dataclass
class Body:
    key: str
    frame: str
    solid: bd.Solid
    kg: float

    @property
    def name(self) -> str:
        return self.solid.label


def components(design: Any = None, *, keys: set[str] | None = None) -> list[Body]:
    """One body per placed ply and hardware primitive in its parent frame."""
    d = resolve(design)
    bodies = []
    counts = Counter()

    def add(k: str, frame: str, side: int, solid: bd.Solid, material: str, color: str) -> None:
        label = k + {0: "", 1: "-R", -1: "-L"}[side]
        counts[label] += 1
        solid.label = f"{label}-{counts[label]}"
        solid.color = bd.Color(COLORS[color])
        bodies.append(Body(k, frame, solid, solid.volume * DENSITY[material] * 1e-9))

    for row in d.PLACED:
        k = row["part"]
        if keys is not None and k not in keys:
            continue
        p = d.PART[k]
        # The supplied frame can be left handed. Build a right-handed plane
        # from x and y, moving its origin to the other face when necessary.
        x, y, t = (np.array(row[a]) for a in ("x", "y", "t"))
        z = np.cross(x, y)
        origin = np.array(row["origin"], dtype=float)
        if z @ t < 0:
            origin += t * p["sheet_mm"]
        plane = bd.Plane(origin=tuple(origin), x_dir=tuple(x), z_dir=tuple(z))
        solid = _board(p["outline"], p["sheet_mm"])
        assert isinstance(solid, bd.Solid)
        solid = solid.moved(plane.location)
        add(
            k,
            row["frame"],
            row["side"],
            solid,
            "birch",
            "walnut" if p["stain"] == "walnut" else "birch",
        )

    for h in d.HARDWARE:
        k = h["key"]
        if not h["solids"] or (keys is not None and k not in keys):
            continue
        material = next(m for m in DENSITY if m in h["material"])
        color = "painted" if "painted" in h["material"] else material
        if tuple(h["axis"]) != (0, 0, 1):
            raise ValueError(f"unsupported fastener axis for {k}")
        for s in h["solids"]:
            for side in h["sides"]:
                local = _hardware(s, side < 0)
                z = -s["z1"] if side < 0 else s["z0"]
                for x, y in h["position"]:
                    loc = bd.Location((x, y, z), (0, 0, math.degrees(h["turn"])))
                    add(k, h["frame"], side, local.moved(loc), material, color)
    return bodies


def place(parts: list[Body], pose: dict, *, withdrawn: bool = False) -> list[Body]:
    """At intermediate folds the lock pin has been pulled by its full length."""
    pull = 0.0
    if withdrawn:
        pin = [b.solid.bounding_box() for b in parts if b.key == "pin_lock"]
        if pin:
            pull = max(b.max.Z for b in pin) - min(b.min.Z for b in pin)
    out = []
    for b in parts:
        x, y, angle = pose[b.frame]
        loc = bd.Location((x, y, -pull if b.key == "pin_lock" else 0), (0, 0, math.degrees(angle)))
        out.append(Body(b.key, b.frame, b.solid.moved(loc), b.kg))
    return out


def assembly(bodies: list[Body]) -> bd.Compound:
    # XCAF keys product names by underlying shape. Copies of a dowel
    # otherwise all acquire the last dowel's label on STEP export.
    return bd.Compound(children=[copy.deepcopy(b.solid) for b in bodies], label="Easel")


def mass(bodies: list[Body]) -> tuple[float, np.ndarray]:
    kg = sum(b.kg for b in bodies)
    return kg, np.sum(
        [b.kg * np.array(tuple(b.solid.center(bd.CenterOf.MASS))) for b in bodies], axis=0
    ) / kg


def _common(a: bd.Solid, b: bd.Solid) -> float:
    common = BRepAlgoAPI_Common(a.wrapped, b.wrapped)
    if not common.IsDone():
        raise RuntimeError(f"boolean failed for {a.label}, {b.label}")
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(common.Shape(), props)
    return props.Mass()


class Surface:
    """Prune face pairs by their exact boxes before asking OCCT for extrema."""

    def __init__(self, b: Body):
        self.body = b
        self.faces = b.solid.faces()
        bounds = [f.bounding_box() for f in self.faces]
        self.low = np.array([tuple(bb.min) for bb in bounds])
        self.high = np.array([tuple(bb.max) for bb in bounds])
        self.min = self.low.min(axis=0)
        self.max = self.high.max(axis=0)

    def distance(self, other: Surface) -> float:
        delta = np.maximum(self.low[:, None] - other.high, other.low - self.high[:, None])
        lower = np.linalg.norm(np.maximum(delta, 0), axis=2).ravel()
        best = math.inf
        for index in lower.argsort():
            if lower[index] >= best:
                break
            i, j = divmod(int(index), len(other.faces))
            best = min(best, self.faces[i].distance_to(other.faces[j]))
            if best < 1e-7:
                return 0.0
        return best


# These are contacts, not exclusions. Still report the actual gap and volume.
THREADS = {
    "bolt_A": "nylock",
    "bolt_K": "nylock_K",
    "bolt_P": "nylock_P",
    "bolt_H": "nylock_H",
    "bolt_tail": "nylock_tail",
    "bolt_post": "nylock_post",
    "bolt_left": "coupling",
}
CONTACTS = {
    frozenset(("sixv", "doubler")): "glued seat",
    frozenset(("carbon", "sprag")): "bonded race lining",
    frozenset(("carbon_crank", "crank")): "bonded crank lining",
    frozenset(("sprag", "reaction")): "epoxy bond gap",
    frozenset(("pads", "rib")): "rest support",
    frozenset(("pads", "rib2")): "rest support",
    frozenset(("disc_A", "carbon")): "brake",
    frozenset(("disc_BC", "carbon")): "brake",
    frozenset(("disc_BC", "carbon_crank")): "slip clutch",
    frozenset(("pin_C", "clip")): "hitch clip",
    frozenset(("pin_C", "wheel")): "clevis fit",
    frozenset(("pin_C", "sickle")): "clevis fit",
    frozenset(("dowel", "flange")): "press fit",
    **{frozenset(pair): "thread" for pair in THREADS.items()},
    **{
        frozenset(("rod", k)): "thread"
        for k in ("coupling", "nut_in", "jam", "jam_left", "spline", "nylock_pack")
    },
}


def neighbours(
    bodies: list[Body], margin: float = 1.0, *, rigid: dict[tuple[str, str], dict] | None = None
) -> list[dict]:
    """Check all pairs whose boxes are within margin on every axis.

    A cache shared by poses of the same machine can reuse measurements
    between parts that move together. The lock pin can slide within its frame.
    """
    bounds = [Surface(b) for b in bodies]
    rows = []
    for aa, bb in combinations(bounds, 2):
        a, b = aa.body, bb.body
        overlap = min(np.minimum(aa.max, bb.max) - np.maximum(aa.min, bb.min))
        if overlap < -margin:
            continue
        names = a.name, b.name
        keys = frozenset((a.key, b.key))
        if rigid is not None and names in rigid:
            rows.append(rigid[names])
            continue
        gap = aa.distance(bb)
        # A body wholly inside another does not have intersecting surfaces.
        contained = any(
            np.all(x.min <= y.min + 1e-6) and np.all(x.max >= y.max - 1e-6)
            for x, y in ((aa, bb), (bb, aa))
        )
        volume = _common(a.solid, b.solid) if (gap < 1e-6 or contained) and overlap > 1e-6 else 0.0
        if volume > 1e-7:
            gap = 0.0
        row = {
            "a": a.name,
            "b": b.name,
            "gap_mm": gap,
            "common_mm3": volume,
            "intended": CONTACTS.get(keys, ""),
        }
        if rigid is not None and a.frame == b.frame and "pin_lock" not in keys:
            rigid[names] = row
        rows.append(row)
    return rows


def design_mass(pose: dict, design: Any = None, *, bare: bool = False) -> tuple[float, np.ndarray]:
    """Compare like assemblies. The STEP has no loops, bottle or consumables."""
    d = resolve(design)
    if bare:
        d = SimpleNamespace(**{**vars(d), "HARDWARE": [h for h in d.HARDWARE if h["solids"]]})
    frames = frame_masses(d)
    kg = sum(m for m, _ in frames.values())
    points = [
        m * np.array(d.place(sh.Point(*c), *pose[f]).coords[0]) for f, (m, c) in frames.items()
    ]
    return kg, np.sum(points, axis=0) / kg


def main(design: Any = None) -> None:
    d = resolve(design)
    OUT.mkdir(parents=True, exist_ok=True)
    parts = components(d)
    print(
        f"{len(parts)} solids. No envelope supplied for "
        + ", ".join(h["key"] for h in d.HARDWARE if not h["solids"])
    )
    rigid = {}
    poses = {
        "level": d.pose(0),
        "folded": d.fold_pose(1),
        "rest": d.fold_pose(0),
        "pour": d.pose(30),
        "mid-fold": d.fold_pose(0.5),
    }
    for name, q in poses.items():
        bodies = place(parts, q, withdrawn=name == "mid-fold")
        if name in {"level", "folded"}:
            path = OUT / ("easel.step" if name == "level" else "easel-folded.step")
            if not bd.export_step(assembly(bodies), path):
                raise OSError(path)
        kg, c = mass(bodies)
        ref, xy = design_mass(q, d)
        print(
            f"{name}  solids {kg:.3f} kg at {c.round(2)} mm"
            f"  design {ref:.3f} kg at xy {xy.round(2)} mm",
            flush=True,
        )
        rows = neighbours(bodies, rigid=rigid)
        with (OUT / f"contacts-{name}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        print(f"{len(rows)} neighbour pairs")
        for r in rows:
            if r["common_mm3"] > 1e-6:
                print(
                    f"  {r['a']} / {r['b']}  {r['common_mm3']:.6f} mm³"
                    f"  {r['intended'] or 'REVIEW'}",
                    flush=True,
                )

    # Supplement the five full OCCT reports with the intermediate poses,
    # using the same axially clipped extrusions as the design checks.
    sweep = Sweep(d)
    with (OUT / "contacts-sweep.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("motion", "position", "max_overlap_mm2", "pair"))
        for motion, samples in (("stroke", d.TILTS), ("fold", np.linspace(0, 1, 91))):
            for x in samples:
                folding = motion == "fold"
                hits = sweep.interference(
                    d.fold_pose(x) if folding else d.pose(x),
                    unlocked=folding and 0 < x < 1,
                    all_cranks=True,
                )
                writer.writerow(
                    (
                        motion,
                        x,
                        max(hits.values(), default=0),
                        max(hits, key=hits.__getitem__) if hits else "",
                    )
                )
                if hits:
                    raise ValueError((motion, x, hits))


if __name__ == "__main__":
    main()
