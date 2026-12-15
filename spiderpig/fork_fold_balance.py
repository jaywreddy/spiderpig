"""Empty support polygon and gravity demand from the actual folding machine.

Integrate each rigid solid once. For a different bottle station the seats and
their fasteners move with their tenon centres. The bottle's contribution
comes from the individual remaining-fill samples, never a solid glass mesh.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation
from shapely import MultiPoint, Point

from spiderpig import fork_merged_balance as balance
from spiderpig import fork_mounts as mounts
from spiderpig import fork_thin as thin


def seat_index(p):
    for i, (key, label) in enumerate((("saddle-neck", "neck"), ("saddle-rear-a", "rear"),
                                      ("heel-rest", "heel"))):
        if p["key"] == key or p.get("where", "").startswith(f"{label} seat"):
            return i
    return None


def rigid_mass(data):
    """Empty mass including fasteners. Exclude all removable accessories."""
    props = []
    contacts = []
    hero = next(i for i, st in enumerate(data["steps"]) if st["name"] == "hero")
    for p in data["parts"]:
        if p["kind"] not in ("wood", "hardware") or p["group"] == "loose":
            continue
        prop = balance.properties(p)
        if prop is None:
            continue
        mass, center, xyz = prop
        *frame, visible = p["frames"][hero]
        if not visible:
            continue
        if p["kind"] == "wood":
            pts = Rotation.from_quat(frame[3:]).apply(xyz) + frame[:3]
            contacts.extend(pts[np.abs(pts[:, 1]) < 0.025][:, [0, 2]])
        props.append((p, mass, center))
    return props, MultiPoint(contacts).convex_hull


def sweep(data):
    """41 measured swing frames and 81 bottle inclinations in each setting."""
    props, floor = rigid_mass(data)
    if floor.area == 0:
        raise ValueError("The placed feet do not have a support polygon")
    mass = sum(kg for _, kg, _ in props)
    moment = np.zeros((41, 3))
    tray = np.zeros((41, 3))
    for part, kg, c in props:
        if "sweep" in part:
            seq = np.array(part["sweep"]["pour"])
        else:
            seq = np.tile(part["frames"][1], (41, 1))
        if not np.all(seq[:, -1]):
            raise ValueError(f"Missing swing part {part['id']}")
        mc = kg * (Rotation.from_quat(seq[:, 3:7]).apply(c) + seq[:, :3])
        moment += mc
        if part["body"] == "tray":
            tray += mc
    angles = np.arange(-50, 31, 2)
    a = np.radians(angles)
    lever = abs(thin.statics("jam")["torque"][0]) / thin.F_CASE["jam"]
    out = {}
    stations = thin.lean_stations()
    for n, key in enumerate(mounts.WINE_L):
        travel = np.zeros(2)
        for p, kg, _ in props:
            idx = seat_index(p)
            if idx is not None:
                bank = stations[idx]
                travel += kg * (np.asarray(bank[n]) - bank[-1])
        dx = travel[0] * np.cos(a) - travel[1] * np.sin(a)
        cg = moment[:, [0, 2]] / mass
        cg[:, 0] += dx / mass
        arms = [floor.boundary.distance(Point(x, z)) * (1 if floor.contains(Point(x, z)) else -1)
                for x, z in cg]
        i = int(np.argmin(arms))
        # Positive moment tends to return the heel towards the table. The slider
        # handwheel is not counterweight. Use only the tray and bottle for hold.
        tray_nm = (tray[:, 0] + dx) * 9.81 / 1000
        peak, screw = 0., 0.
        loaded = (math.inf, 0, "")
        for row in mounts.loads(key)["_rows"]:
            t = row["tilt"]
            rad = math.radians(t)
            arm = row["com_u"] * math.cos(rad) - row["com_v"] * math.sin(rad)
            # Bottle axis is at z=0. Include actual glass and retained
            # contents with the seat shifts for this station.
            weight = row["weight_n"]
            total = mass * 9.81 + weight
            center = Point((np.interp(t, angles, cg[:, 0]) * mass * 9.81 + weight * arm) / total,
                           np.interp(t, angles, cg[:, 1]) * mass * 9.81 / total)
            lever_arm = floor.boundary.distance(center) * (1 if floor.contains(center) else -1)
            sf = total * lever_arm / (thin.LATERAL * thin.LIP_XY[1])
            if sf < loaded[0]:
                loaded = (sf, t, row["fill"])
            torque = abs(row["weight_n"] * arm / 1000 + np.interp(t, angles, tray_nm))
            peak = max(peak, torque)
            screw = max(screw, torque * 1000 / lever[t + 50])
        out[key] = {"loaded_sf": loaded[0], "loaded_deg": loaded[1], "fill": loaded[2],
                    "mass_kg": mass, "cg_xz_mm": cg[i].tolist(), "tilt_deg": int(angles[i]),
                    "lever_mm": arms[i], "tipping_sf": mass * 9.81 * arms[i] /
                    (thin.LATERAL * thin.LIP_XY[1]), "tray_glass_peak_nm": float(peak),
                    "gravity_equivalent_N": float(screw)}
    return out


def checks(data):
    """The viewer's actual toes bound the nearest edge in every direction."""
    return [thin.Check("Machine", f"empty {k}, nearest edge at {r['tilt_deg']} deg (N mm)",
                       "jam", thin.LATERAL * thin.LIP_XY[1], r["mass_kg"] * 9.81 * r["lever_mm"])
            for k, r in data.items()]
