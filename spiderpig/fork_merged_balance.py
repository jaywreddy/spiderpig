"""Cross-check the centre of mass against the viewer solids and actual floor polygon.

The overturning load acts across the table at the lip. A corner of a runner or
a short foot only provides its full lever if the load path hits that corner.
The shortest distance to any edge screens every horizontal push direction.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation
from shapely import LineString, MultiPoint, Point

from spiderpig.fork_thin import LATERAL, LIP_XY


def properties(p):
    """Nominal kg and local centre, integrating oriented tetrahedra including voids."""
    if p["kind"] == "wood":
        density = 680
    elif p["finish"] == "concrete":
        density = 2.65e9 / (203.2 * 101.6 * 57.15)
    elif p["finish"] == "aluminium":
        density = 2700
    elif p["material"] == "steel":
        density = 7850
        # The meshes omit thread valleys. Reduce the rod by 20% and fastener
        # bodies by 5% rather than giving the machine credit for solid stock.
        if "threaded rod" in p["item"]:
            density *= 0.80
        elif "bolt" in p["item"] or "screw" in p["item"]:
            density *= 0.95
    else:
        return None
    xyz = np.asarray(p["vertices"]).reshape(-1, 3)
    tri = xyz[np.asarray(p["faces"]).reshape(-1, 3)]
    a, b, c = tri.transpose(1, 0, 2)
    vols = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    center = np.average(tri.sum(axis=1) / 4, weights=vols, axis=0)
    return abs(float(vols.sum())) * density * 1e-9, center, xyz


def measure(scene, views=("plain", "drive", "rest", "step11", "pour"), *, unsupported=()):
    """At setup step 4, on each runner alone. Then assembled, empty and unrestrained."""
    indices = {s["name"]: i for i, s in enumerate(scene["steps"])}
    components = []
    for p in scene["parts"]:
        if p["kind"] not in {"wood", "hardware"} or p["group"] == "loose":
            continue
        prop = properties(p)
        if prop is not None:
            components.append((p, *prop))

    def pose(which):
        separate = which in {"plain", "drive"}
        idx = indices["step4" if separate else which]
        mass, moment, contacts = 0., np.zeros(3), []
        for p, kg, c, xyz in components:
            if separate and p["group"] not in (("plain",) if which == "plain"
                                                else ("drive", "guard")):
                continue
            if not separate and p["name"].startswith("level pin"):
                continue
            *frame, visible = p["frames"][idx]
            if not visible:
                continue
            r = Rotation.from_quat(frame[3:])
            mass += kg
            moment += kg * (r.apply(c) + frame[:3])
            if p["kind"] == "wood" and p.get("key") not in unsupported:
                pts = r.apply(xyz) + frame[:3]
                contacts.extend(pts[np.abs(pts[:, 1]) < 0.025][:, [0, 2]])
        cg = moment / mass
        floor = MultiPoint(contacts).convex_hull
        x, _, z = cg
        lateral = floor.intersection(LineString([(x, -2000), (x, 2000)]))
        longitudinal = floor.intersection(LineString([(-2000, z), (2000, z)]))
        arms = {"plain": z - lateral.bounds[1], "drive": lateral.bounds[3] - z}
        arms["nearest"] = floor.boundary.distance(Point(x, z))
        if not longitudinal.is_empty:
            arms.update(front=x - longitudinal.bounds[0], rear=longitudinal.bounds[2] - x)
        return {
            "kg": mass, "cg_xyz_mm": cg.tolist(), "feet_xz_mm": list(floor.bounds),
            "stands": floor.contains(Point(x, z)),
            "levers_mm": arms,
            "sf": {k: mass * 9.81 * arm / (LATERAL * LIP_XY[1]) for k, arm in arms.items()},
        }

    return {k: pose(k) for k in views}


def faults(measurements):
    out = []
    for view, data in measurements.items():
        if not data["stands"]:
            out.append(f"{view} centre of mass lies outside its supports")
        if view in ("plain", "drive"):
            continue
        out.extend(f"{view} empty toward {side} SF {data['sf'][side]:.4f}"
                   for side in ("plain", "drive", "nearest") if not data["sf"][side] >= 1.4)
    return out
