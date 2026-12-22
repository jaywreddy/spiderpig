"""Bake millimetre outlines, placements and motion for the offline Easel viewer."""

from __future__ import annotations

import itertools
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from shapely import MultiPoint, Point, Polygon, box
from shapely.geometry.base import BaseGeometry

DATA = Path(__file__).resolve().parents[2] / "viewer/public/easel.json"
FOLD_INTERVALS = 90
Row = dict[str, Any]


def _rings(polygon: BaseGeometry) -> list[list[list[float]]]:
    """Keep holes, with a display tolerance much smaller than one pixel."""
    shape = polygon.simplify(0.025)
    if not isinstance(shape, Polygon):
        raise ValueError("Expected one continuous outline per part")
    return [
        [[round(x, 3), round(y, 3)] for x, y in ring.coords[:-1]]
        for ring in (shape.exterior, *shape.interiors)
    ]


def _seat(d: Any, key: str) -> Row:
    """The magnum uses the opposite face of the heel board's locating ears."""
    bottle = d.BOTTLES[key]
    heel = d.PART["heel"]["outline"]
    flip = key == "magnum"
    ear_top = max(y for x, y in heel.exterior.coords if x == heel.bounds[2])
    height = d.HEEL_SEAT[key] + (ear_top if flip else 0)
    seat = {
        "heel": [d.heel_u(key), height, 0],
        "flip": flip,
        "lift": None if key in d.SIX else [d.RV_U[key] - d.T / 2, d.APEX[key], 0],
    }
    # A display skin for the flexible strap. Take its ends from the two rib slots.
    x0, y0, x1, y1 = d.STRAP[-1 if key in d.SIX else 0]
    start = (x0 + x1) / 2
    bottom = (y0 + y1) / 2
    radius = max(bottle.radius_at(u) for u in (x0, start, x1))
    circle = Point(0, d.AXIS[key]).buffer(radius, 48)
    half = sum(d.Z["rib"]) / 2
    hull = circle.union(box(-half, bottom - 1, half, bottom)).convex_hull
    band = (
        hull.buffer(1.8).difference(hull).intersection(box(-2 * half, bottom, 2 * half, 2 * radius))
    )
    return {
        "key": key,
        "profile": bottle.profile(),
        "axis": d.AXIS[key],
        "seat": seat,
        "strap": {"rings": _rings(band), "u": x0 + 1, "width": x1 - x0 - 2},
    }


def _hardware(rows: list[Row]) -> list[Row]:
    """Resolve repeat placements to the purchased item, including interleaved washer rows."""
    items = {h["key"]: h for h in rows if h["qty"]}
    result = []
    for row in rows:
        key = row["key"]
        parent = items.get(key)
        if parent is None:
            parent = items.get(key.rsplit("_", 1)[0])
        if parent is None:
            parent = next(h for h in items.values() if h["part_number"] == row["part_number"])
        fields = (
            "key",
            "name",
            "qty",
            "frame",
            "position",
            "axis",
            "turn",
            "sides",
            "solids",
            "material",
        )
        result.append({**{k: row[k] for k in fields}, "item": parent["key"]})
    return result


def _table_angle(d: Any, frames: set[str]) -> float:
    """Find the supporting edge under the folded wood, including the tucked prop."""
    pose = d.fold_pose(1)
    sx, sy, slab = pose["stand"]
    points = []
    for row in d.PLACED:
        if row["frame"] not in frames:
            continue
        x, y, a = pose[row["frame"]]
        c, s = math.cos(a - slab), math.sin(a - slab)
        offset = np.array([x - sx, y - sy]) @ np.array(
            [[math.cos(slab), -math.sin(slab)], [math.sin(slab), math.cos(slab)]]
        )
        outline = d.PART[row["part"]]["outline"]
        face = np.asarray(outline.exterior.coords) @ np.array([row["x"], row["y"]])
        for dz in (0, d.T):
            xyz = face + row["origin"] + np.array(row["t"]) * dz
            points.extend(xyz[:, :2] @ np.array([[c, s], [-s, c]]) + offset)
    hull = MultiPoint(points).convex_hull
    if not isinstance(hull, Polygon):
        raise ValueError("Folded frame has no support polygon")
    # The hull is clockwise. On its lower chain x decreases.
    a, b = max(itertools.pairwise(hull.exterior.coords), key=lambda edge: edge[0][0] - edge[1][0])
    return -slab - math.atan2(a[1] - b[1], a[0] - b[0])


def scene(design: Any = None) -> Row:
    """The browser moves each whole frame, including its hardware, from these samples."""
    if design is None:
        from spiderpig.easel import design
    parts = {}
    for part in design.PARTS:
        if part.get("tool"):
            continue
        outline = part["outline"]
        x0, y0, x1, y1 = outline.bounds
        parts[part["key"]] = {
            "name": part["name"],
            "qty": part["qty"],
            "stain": part["stain"],
            "size": [x1 - x0, y1 - y0, part["sheet_mm"]],
            "rings": _rings(outline),
        }
    tilts = list(map(int, design.TILTS))
    flat = _table_angle(design, {"stand", "prop"})
    return {
        "standRoll": _table_angle(design, {"stand"}),
        "roll": [flat * i / FOLD_INTERVALS for i in range(FOLD_INTERVALS + 1)],
        "parts": parts,
        "placed": design.PLACED,
        "hardware": _hardware(design.HARDWARE),
        "bottles": [_seat(design, key) for key in design.BOTTLES],
        "decanter": design.DECANT,
        "rest": tilts[0],
        "poses": [design.pose(t) for t in tilts],
        "fold": [design.fold_pose(i / FOLD_INTERVALS) for i in range(FOLD_INTERVALS + 1)],
    }


def write(path: Path = DATA, design: Any = None) -> None:
    """Keep the Vite and standalone builds on exactly the same input."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(scene(design), default=float, allow_nan=False, separators=(",", ":"))
    )


def main() -> None:
    write()
    print(f"{DATA} ({DATA.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
