"""Independent checks on the exported DXFs, hardware manifest and final viewer JSON.

The shop drawings and the viewer use very different coordinate systems. Comparing
solid volumes after subtracting pockets detects missing cuts without assuming a
part has the same orientation on the sheet and in the assembled machine.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from ezdxf.entities.lwpolyline import LWPolyline
from ezdxf.filemanagement import readfile
from scipy.spatial.transform import Rotation
from shapely import Polygon, union_all

from spiderpig import fork_merged_balance as balance
from spiderpig.fork_merged_export import DOCS, OUT
from spiderpig.fork_merged_identity import publication_errors

SCENE = Path("viewer/public/fork.json")
STEPS = ("hero", "rest", "pour", "drive", "kit", "packed", *(f"step{i}" for i in range(1, 12)))


def dxf_volume(path: Path, thickness=12.0) -> float:
    """Read the millimetre polylines back. Overlapping pockets on one face cut once."""
    doc = readfile(path)
    if doc.units != 4:
        raise ValueError(f"{path.name} must be in mm")
    layers = defaultdict(list)
    for line in doc.modelspace():
        if not isinstance(line, LWPolyline) or not line.closed or line.has_arc:
            raise ValueError(f"{path.name} requires closed, linear contours")
        layers[line.dxf.layer].append(Polygon(line.get_points("xy")))
    rings = sorted(layers.pop("CUT"), key=lambda p: -p.area)
    solid = rings[0].difference(union_all(rings[1:]))
    depths = defaultdict(list)
    for layer, polys in layers.items():
        match = re.fullmatch(r"POCKET_(\d+_\d+)MM_(.+)", layer)
        if match is None:
            raise ValueError(f"Unknown pocket layer {layer}")
        depth = float(match[1].replace("_", "."))
        # A clipped channel can have more than one loop, including islands.
        region = Polygon()
        for poly in polys:
            region = region.symmetric_difference(poly)
        depths[match[2]].append((depth, region.intersection(solid)))
    volume = solid.area * thickness
    for pockets in depths.values():
        deeper = Polygon()
        for depth, shape in sorted(pockets, key=lambda pair: -pair[0]):
            volume -= depth * shape.difference(deeper).area
            deeper = deeper.union(shape)
    return volume


def mesh_volume(part: dict) -> float:
    vertices = np.asarray(part["vertices"]).reshape(-1, 3)
    faces = np.asarray(part["faces"]).reshape(-1, 3)
    a, b, c = vertices[faces].transpose(1, 0, 2)
    return abs(float(np.einsum("ij,ij->", a, np.cross(b, c)))) / 6


def extent(parts, step: int) -> list[float]:
    corners = []
    for p in parts:
        *pose, visible = p["frames"][step]
        if visible:
            vertices = np.asarray(p["vertices"]).reshape(-1, 3)
            xyz = Rotation.from_quat(pose[3:]).apply(vertices) + pose[:3]
            corners.extend([xyz.min(axis=0), xyz.max(axis=0)])
    return np.ptp(corners, axis=0).round(3).tolist()


def audit(folder: Path, scene: dict, *, module="spiderpig.fork_merged", expected_steps=STEPS,
          views=None) -> dict:
    errors = []
    if scene["source"]["module"] != module or scene["source"]["provisional"]:
        errors.append(f"The viewer did not load the final geometry from {module}")
    tag = scene["source"].get("geometry")
    if not tag:
        errors.append("No geometry ID in the offline scene")
    steps = [step["name"] for step in scene["steps"]]
    if set(steps) != set(expected_steps) or len(steps) != len(expected_steps):
        raise ValueError(f"Expected all {len(expected_steps)} Fork views, got {steps}")
    kit = steps.index("kit")
    parts = scene["parts"]
    with (folder / "parts/parts.csv").open() as f:
        rows = list(csv.DictReader(f))
    if {r["geometry"] for r in rows} != {tag}:
        errors.append("Scene and parts list have different geometry IDs")
    if {p.name for p in (folder / "parts").glob("*.dxf")} != {r["file"] for r in rows}:
        errors.append("DXF directory and cutting list disagree")
    with (folder / "hardware.csv").open() as f:
        hardware = {p["item"]: int(p["pieces_used"]) for p in csv.DictReader(f)
                    if p["category"] == "installed"}
    wood = {Path(p["file"]).stem: int(p["qty"]) for p in rows}
    volumes = {key: dxf_volume(folder / "parts" / f"{key}.dxf") for key in wood}
    residuals = {}
    for p in parts:
        if p["kind"] == "wood":
            expected = volumes[p["key"]]
            error = abs(mesh_volume(p) / expected - 1)
            residuals[p["id"]] = round(100 * error, 5)
            if not math.isfinite(error) or error > 0.0035:
                errors.append(f"{p['id']} differs from its pocketed DXF by {error:.2%}")
    visible = [p for p in parts if p["frames"][kit][-1]]
    for name, want, got in [
        ("wood", Counter(wood), Counter(p["key"] for p in visible if p["kind"] == "wood")),
        ("hardware", Counter(hardware), Counter(p["item"] for p in visible if p.get("item"))),
    ]:
        if want != got:
            errors.append(f"Kit {name} missing {dict(want-got)}, extra {dict(got-want)}")
    if len({p["id"] for p in parts}) != len(parts):
        errors.append("Duplicate part ID")
    packed = extent(parts, steps.index("packed"))
    if any(dim > limit + 0.1 for dim, limit in zip(packed, scene["box"], strict=True)):
        errors.append(f"Packed extent {packed} exceeds quoted {scene['box']}")
    if math.prod(packed) > 150e6:
        errors.append(f"Bundle exceeds 150 L at {math.prod(packed) / 1e6:.2f} L")
    stability = balance.measure(scene) if views is None else balance.measure(scene, views)
    errors.extend(balance.faults(stability))
    return {"geometry": tag, "faults": errors, "wood_count": sum(wood.values()),
            "hardware_count": sum(hardware.values()), "packed_xyz_mm": packed,
            "balance": stability,
            "packed_litres": round(math.prod(packed) / 1e6, 3),
            "worst_volume_error_pct": max(residuals.values()), "volume_error_pct": residuals}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=OUT)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--published", action="store_true",
                        help="Require the same geometry ID on the plates, panels and CSVs")
    args = parser.parse_args(argv)
    result = audit(args.folder, json.loads(args.scene.read_text()))
    if args.published:
        result["faults"].extend(publication_errors(DOCS, result["geometry"]))
    (args.folder / "parity.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != "volume_error_pct"}, indent=2))
    return int(bool(result["faults"]))


if __name__ == "__main__":
    raise SystemExit(main())
