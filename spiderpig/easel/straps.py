"""Closed cam loops. One double band from horn to horn, no friction credited."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import SimpleNamespace
from typing import Any

import numpy as np
from shapely import LineString, box

from . import tray
from .records import Results

WIDTH = 25.4
WORKING_N = 890.0
MAX_COLLAR = 148.0  # aft edge from the lip, reject longer necks
LONG_NECK_N = 193.2  # minimum combined end load at 1.5x for the +20 mm trial
MAX_STRAIN = 0.05  # proof requirement, not a published elongation
BODY_TENSION = 10.0
WEB = 2.0  # verify web thickness and cam envelope on receipt
CAM = (50.0, 35.0, 18.0)
CORK_PULL = 300.0
LOOP = (6 * 25.4, 24 * 25.4)


@dataclass(frozen=True)
class Route:
    slot: int
    turns: int


def routes(key: str) -> list[Route]:
    return [Route(0, 1)] + ([Route(1, 0)] if key in (*tray.SIX, "jeroboam") else [])


@dataclass
class Band:
    edges: np.ndarray
    buckle: dict
    length: float
    span: float
    climb: float
    legs: np.ndarray
    start: float
    aft: float


def _collar(b: Any, start: float) -> tuple[np.ndarray, np.ndarray]:
    """A full width measured *along* the flared neck, never cropped at the V.

    Span the meridian with a 25.4 mm chord. Lift the chord just enough to
    clear every vertex of the piecewise-linear shoulder between its ends.
    """
    x, y = np.array(b.profile()).T
    radius = np.interp(start, x, y)
    lo, hi = start, start + WIDTH
    for _ in range(24):
        u = (lo + hi) / 2
        if math.hypot(u - start, np.interp(u, x, y) - radius) < WIDTH:
            lo = u
        else:
            hi = u
    us = np.array([start, hi])
    rs = np.interp(us, x, y)
    points = x[(x > start) & (x < hi)]
    lift = max(0.0, np.max(np.interp(points, x, y) - np.interp(points, us, rs), initial=0.0))
    return us, rs + lift


def _seat(b: Any, anchor: float, h: float, z: float) -> float:
    """Search all the way through the shoulder, on the loaded aft edge."""
    x, y = np.array(b.profile()).T
    u = np.arange(65.0, b.shoulder + 0.25, 0.25)
    r = np.interp(u, x, y) + WEB
    distance = math.hypot(h, z)
    angle = math.atan2(z, -h) - np.arccos(r / distance)
    lengths = 2 * np.sqrt(distance**2 - r * r + (anchor - u) ** 2) + r * (math.tau + 2 * angle)
    aft = u[np.argmin(lengths)]
    # The V's back face stops the front edge on short necks.
    lo, hi = 65.2, max(65.2, aft)
    for _ in range(24):
        test = (lo + hi) / 2
        if math.hypot(aft - test, b.radius_at(aft) - b.radius_at(test)) > WIDTH:
            lo = test
        else:
            hi = test
    return hi


def band(d: Any, key: str, route: Route) -> Band:
    """Both webs, their bights around the horn tips, and the cam on the outer web.

    The length setting is half the closed perimeter, including the two bights.
    The extra wrap rides on the first pair of webs where they overlap.
    """
    b = d.BOTTLES[key]
    root, underside, _, top = d.STRAP[route.slot]
    axis = d.AXIS[key]
    inner, outer = d.Z["rib2"][0], d.Z["rib"][1]
    anchor = root + 2.6 + WIDTH / 2
    ends = np.array([anchor - WIDTH / 2, anchor + WIDTH / 2])
    z = inner - 2 * WEB
    v = top + WEB
    h = axis - v
    start = _seat(b, ends[1], h, z) if route.turns else ends[0]
    us, radii = _collar(b, start)
    theta = math.atan2(z, -h) - math.acos((radii.mean() + WEB) / math.hypot(h, z))
    profile = np.array(b.profile()).T

    def pair(y, lateral):
        return np.column_stack((ends, np.full(2, y), np.full(2, lateral)))

    def layer(index):
        # Offset the second pass before the overlap, away from either tangent.
        a = np.linspace(-theta, theta + route.turns * math.tau, 161)
        extra = 2 * WEB * np.clip((a - math.pi) / 2, 0, 1) if route.turns else np.zeros_like(a)
        r = radii[:, None] + (index + 0.65) * WEB + extra
        arc = np.stack(
            (np.broadcast_to(us[:, None], r.shape), axis + r * np.cos(a), r * np.sin(a)), axis=2
        ).transpose(1, 0, 2)
        legs = []
        for side, edge in ((-1, arc[0]), (1, arc[-1])):
            base = pair(top + (0.65 + index) * WEB, side * z)
            p = np.linspace(edge, base, 81)
            across = p[:, 1] - p[:, 0]
            across *= WIDTH / np.linalg.norm(across, axis=1)[:, None]
            p = (
                p.mean(axis=1, keepdims=True)
                + np.array([-0.5, 0.5])[None, :, None] * across[:, None, :]
            )
            # A transverse tangent can cut the flared glass as u increases.
            # Drape both edges together over the furthest projecting point
            # of each section. Retain a straight run out to the horn.
            yz = p[:, :, 1:] - [axis, 0]
            direction = yz.mean(axis=1)
            direction /= np.linalg.norm(direction, axis=1)[:, None]
            along = np.einsum("ijk,ik->ij", yz, direction)
            # Check intermediate fibres too. A concave shoulder can stand
            # proud of the chord even when both edges clear.
            stations = np.linspace(p[:, 0, 0], p[:, 1, 0], 33)
            required = np.interp(stations, *profile) + (0.65 + index) * WEB
            lift = np.maximum(0, (required - np.linspace(along[:, 0], along[:, 1], 33)).max(axis=0))
            p[:, :, 1:] += lift[:, None, None] * direction[:, None, :]
            legs.append(p)
        return np.concatenate([legs[0][:0:-1], arc, legs[1][1:]]), legs[1]

    lower, leg = layer(0)
    upper, high = layer(1)

    def turn(side):
        # Down the inside, through the open throat, up the outside and
        # back across the top. No thread-through slot behind the side plate.
        c = 0.65 * WEB
        return np.array(
            [
                pair(top - c, side * (inner - c)),
                pair(underside - c, side * (inner - c)),
                pair(underside - c, side * (outer + c)),
                pair(top + c, side * (outer + c)),
                pair(top + c, side * inner),
            ]
        )

    # The outer straight run carries the buckle. Keep its metal outside
    # the web and clear of the glass. x along the strap, z away from glass.
    line = high.mean(axis=1)
    mid = len(line) // 2
    direction = line[mid + 1] - line[mid - 1]
    direction /= np.linalg.norm(direction)
    # The cam bridges a curved shoulder like a straight tangent. Twist
    # the web so its lever faces away from the glass at the contact point.
    slope = np.interp(line[mid, 0], profile[0][:-1], np.diff(profile[1]) / np.diff(profile[0]))
    normal = line[mid] - [line[mid, 0], axis, 0]
    normal[0] = -slope * np.linalg.norm(normal)
    normal -= direction * (direction @ normal)
    normal /= np.linalg.norm(normal)
    transverse = np.cross(normal, direction)
    span = 2 * float(min((line[mid] - line[0]) @ direction, (line[-1] - line[mid]) @ direction))
    centre = line[mid] + normal * (CAM[2] / 2 + WEB / 2)
    buckle = {
        "origin": centre.tolist(),
        "x": direction.tolist(),
        "y": transverse.tolist(),
        "t": normal.tolist(),
        "size": CAM,
    }
    # Twist both runs flat under the buckle. The two edge stations
    # remain a full width apart in the transition, even on the shoulder.
    if transverse[0] < 0:
        transverse = -transverse
    dist = (line - line[mid]) @ direction
    blend = np.clip((span / 2 - abs(dist) - 2) / max(1, (span - CAM[0]) / 2 - 2), 0, 1)
    for layer_path, height in ((upper, 0.0), (lower, -WEB)):
        run = layer_path[-len(high) :]
        across = run[:, 1] - run[:, 0]
        across += blend[:, None] * (WIDTH * transverse - across)
        across *= WIDTH / np.linalg.norm(across, axis=1)[:, None]
        centreline = run.mean(axis=1)
        tangent = line[mid] + dist[:, None] * direction + height * normal
        centreline += blend[:, None] * (tangent - centreline)
        run[:] = centreline[:, None, :] + np.array([-0.5, 0.5])[None, :, None] * across[:, None, :]
    # If a shoulder stands above that tangent, the whole rigid cam must
    # ride out with the webs. Move it as one part, fading to zero at the ends.
    for _ in range(8):
        gap = clearance(
            d, key, np.linspace(lower[-len(high) :, 0], lower[-len(high) :, 1], 33)
        ).min(axis=0)
        lift = np.max(np.maximum(0, 0.65 * WEB - gap) / np.maximum(0.01, blend))
        if lift < 0.001:
            break
        step = normal * min(lift, WEB)
        for run in (lower, upper):
            run[-len(high) :] += blend[:, None, None] * step
        buckle["origin"] = (np.array(buckle["origin"]) + step).tolist()
    edges = np.concatenate([lower, turn(1), upper[::-1], turn(-1)[::-1], lower[:1]])
    length = float(np.linalg.norm(np.diff(edges.mean(axis=1), axis=0), axis=1).sum() / 2)
    # Lower bound for slipping over the shoulder: shortest possible path
    # round a body cylinder. Omit all the extra length in the overlap.
    r = b.radius_at(b.shoulder) + WEB
    distance = math.hypot(z, h)
    climb = (
        2 * math.hypot(math.sqrt(distance**2 - r**2), anchor - b.shoulder)
        + r * (math.tau + 2 * (math.atan2(z, -h) - math.acos(r / distance)))
        - length
    )
    # At least two traversals of each horn thickness and height remain
    # in the closed loop even at the point of escape.
    climb += 2 * (outer - inner + top - underside)
    return Band(
        edges,
        buckle,
        length,
        span,
        climb,
        np.stack([p[-2] - p[-1] for p in (leg, high)]),
        start,
        float(us[-1]),
    )


def cam_points(cam: dict) -> np.ndarray:
    samples = [np.linspace(-s / 2, s / 2, math.ceil(s) + 1) for s in cam["size"]]
    xyz = np.array(np.meshgrid(*samples)).reshape(3, -1).T
    return np.array(cam["origin"]) + xyz @ np.array([cam[k] for k in ("x", "y", "t")])


def clearance(d: Any, key: str, points: np.ndarray) -> np.ndarray:
    return np.hypot(points[..., 1] - d.AXIS[key], points[..., 2]) - np.interp(
        points[..., 0], *np.array(d.BOTTLES[key].profile()).T
    )


def long_neck(d: Any) -> Any:
    """Move the untraced 6 L shoulder back 20 mm without reducing the load."""
    b = d.BOTTLES["methuselah"]
    test = replace(b, neck=b.neck + 20, shoulder=b.shoulder + 20)
    return SimpleNamespace(**{**vars(d), "BOTTLES": {**d.BOTTLES, b.key: test}})


def restraints(d: Any, key: str, weight: float, paths: list[Route]) -> Results:
    rows = Results()
    rows.rule("shoulder_capture", int(Route(0, 1) in paths), "=", 1, "turn", key + " front horns")
    if key in (*tray.SIX, "jeroboam"):
        rows.rule("roll_restraint", int(Route(1, 0) in paths), "=", 1, "strap", key + " rear horns")
    for route in paths:
        rows.extend(retention(d, key, weight, route))
        if key == "methuselah" and route.turns:
            rows.extend(retention(long_neck(d), key, weight, route, long=True))
    return rows


def retention(d: Any, key: str, weight: float, route: Route, *, long: bool = False) -> Results:
    rows = Results()
    path = band(d, key, route)
    side = "neck" if route.turns else "body"
    part = f"{key} {side}" + (" +20 mm" if long else "")
    fibres = np.linspace(path.edges[:, 0], path.edges[:, 1], 33)
    rows.rule("web_glass", float(clearance(d, key, fibres).min()) - WEB / 2, ">", 0, "mm", part)
    rows.rule("loop_min", path.length, ">=", LOOP[0], "mm", part)
    rows.rule("loop_max", path.length, "<=", LOOP[1], "mm", part)
    rows.rule(
        "cam_glass", float(clearance(d, key, cam_points(path.buckle)).min()), ">", 0, "mm", part
    )
    rows.rule("cam_space", path.span, ">=", CAM[0], "mm", part)
    if route.turns:
        rows.rule("collar_aft", round(path.aft, 4), "<=", MAX_COLLAR, "mm", part)
        rows.factor(
            part + " strap", "shoulder climb", MAX_STRAIN * path.length, path.climb, "proof stretch"
        )
    root, bottom, end, top = d.STRAP[route.slot]
    # Both glued plies must carry the full cantilever. Measure the common
    # section across the tongue and check the actual open throat and lip.
    a = root + 2.6
    wood = d.PART["rib"]["outline"].intersection(d.PART["rib2"]["outline"])
    depth = max(
        1e-9,
        min(
            LineString([(u, bottom), (u, top)]).intersection(wood).length
            for u in np.linspace(a, a + WIDTH, 31)
        ),
    )
    throat = box(a, bottom - 2 * WEB, end + 5, bottom - 0.01)
    rows.rule(
        "horn_open",
        throat.intersection(d.PART["rib"]["outline"].union(d.PART["rib2"]["outline"])).area,
        "<",
        1e-6,
        "mm²",
        part,
    )
    lip = wood.intersection(box(a + WIDTH, top - 1, end + 5, top + 10))
    rows.rule("horn_lip", 0 if lip.is_empty else lip.bounds[3] - top, ">=", WEB, "mm", part)
    rows.rule("horn_width", end - a, ">=", WIDTH, "mm", part)
    t = 2 * d.T
    bearing = WIDTH / 3
    # The band is continuous. Both webs share tension, both load the
    # horn. Bound either edge taking the load on just a third of the web.
    legs = path.legs / np.linalg.norm(path.legs, axis=2, keepdims=True)
    if route.turns:
        rows.rule("neck_down", float(legs[:, :, 1].min()), ">", 0, "fraction", part)
    for case, pull in (
        ("1.5x full corked +30°", 1.5 * weight * math.sin(math.radians(30))),
        ("jam", CORK_PULL),
    ):
        force = (
            pull / (2 * np.maximum(-legs[:, :, 0], 1e-9))
            if route.turns
            else np.full((2, 2), BODY_TENSION)
        )
        if long and case != "jam":
            force = np.maximum(force, LONG_NECK_N)
        x, y, z = np.abs(legs * force[:, :, None]).transpose(2, 0, 1)
        moment = np.array([a - root + bearing / 2, a + WIDTH - root - bearing / 2])
        axial = x / (t * depth)
        along = 6 * y * moment / (t * depth**2)
        across = 6 * z * moment / (depth * t**2)
        label = part + (" cork 300 N" if case == "jam" else " pour")
        rows.factor(label, "web tension", float(force.max()) / 2, WORKING_N * bearing / WIDTH, case)
        rows.stress(label, "horn in plane", float((along + axial).max()), "bend", case)
        rows.stress(label, "horn out of plane", float(across.max()), "bend", case)
        rows.stress(label, "horn combined", float((axial + along + across).max()), "bend", case)
        rows.stress(
            label, "horn shear", 1.5 * float(np.hypot(y, z).max()) / (t * depth), "shear", case
        )
        rows.stress(label, "horn bearing", float(force.max()) / (t * bearing), "bear", case)
        if route.turns:
            depth_v = tray.NECK_APEX - d.PART["neckv"]["outline"].bounds[1]
            front = (
                weight * math.cos(math.radians(50))
                if case == "jam"
                else 1.5 * weight * math.cos(math.radians(30))
            ) + 2 * y.max()
            rows.stress(
                "neck V",
                label + " plus collar",
                front * 214 / 4 / (d.T * depth_v**2 / 6),
                "bend",
                case,
            )
    return rows
