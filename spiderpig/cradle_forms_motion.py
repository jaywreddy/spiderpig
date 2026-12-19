"""The decanting cradles' real motion, tilt by tilt, for the plywood form studies.

Both cradles come from spiderpig's own linkage programs and compiled solver
(:func:`spiderpig.linkage.get`, :meth:`LegSolution.evaluate`), never a sketch of them:
``"hinge"`` is ``decanter_hinge`` (the four-bar O-M-E-G, the cradle hinged at the mouth G)
and ``"rcm"`` is ``decanter_rcm`` (the double parallelogram O1-O2-J-K-X-Y-J2 turning the
cradle about the empty mouth Lc, the crank-rocker O-M-P driving its lower arm).

:func:`motion` returns 81 rows, one per whole degree of tilt from -50° (rest, neck up) to
+30° (full tilt) on the crank's rising branch (the half turn that tips the bottle forward).
The tilt is the bottle axis's angle (mouth toward base) from +x, CCW positive. Each crank
angle is found by inverting the solver numerically (Brent's method on the branch, where the
tilt is checked strictly increasing); a target the linkage misses by no more than
:data:`END_TOL_DEG` (its toggle stops the swing a hair short) takes the toggle's own crank
angle, and the row reports the tilt actually reached. Points are mm in the forms' frame: x
toward the bottle's heel, y up, the lip (mouth) at :data:`LIP` ``(0, 550)``; the solver's
frame is shifted onto it (no rotation: both programs already have x toward the heel).

Three concepts are checked on that motion (:func:`concepts`):

* ``screw_hinge``: the budget pourer's direct leadscrew (trunnion :data:`ANCHOR` ``(240,
  430)``, the nut on the tray at :data:`NUT` ``u=25, v=-159`` in the tray's frame) on the
  real hinge: the tray rotates about G, so this is :mod:`spiderpig.cradle_budget_drive`'s
  kinematics exactly (the tests hold them equal).
* ``screw_rcm``: the same screw on B's cradle b6, with b2-b5 and the output kept and the
  rod b1 removed (no crank, no pin at the mouth): the tray's motion is the RCM's, its instant
  centre checked at the lip, and the parallelograms' fold margins and the screw's clearance
  to every remaining joint reported.
* ``fourbar_hinge``: the original hinge with its M-E rod and rotary input, the reference:
  the rod's length held, the transmission angle, the crank's sweep and its ratio.

``python -m spiderpig.cradle_forms_motion [hinge|rcm] [--json]`` prints a summary.
"""

from __future__ import annotations

import argparse
import json
import math
from functools import cache

import numpy as np
from scipy.optimize import brentq, minimize_scalar

from spiderpig.linkage import get

LIP = (0.0, 550.0)
"""The bottle's mouth (the lip) in the forms' frame, mm above the table."""
TILT_LO, TILT_HI = -50, 30
TILTS = tuple(range(TILT_LO, TILT_HI + 1))
END_TOL_DEG = 0.05
"""How far short of a target tilt a linkage's toggle may stop (deg): -50° on the hinge is
reached to 0.004°, so the row takes the toggle and reports the tilt it reaches."""
MONO_STEP_DEG = 0.25
"""The crank step the branch is sampled at for the monotonicity check."""
WANDER_TOL_MM = 1e-6

ANCHOR = (240.0, 430.0)
"""The direct screw's fixed trunnion (forms' frame, mm): the budget pourer's rear anchor."""
NUT = (25.0, -159.0)
"""The nut's pin on the tray, in the tray's frame: ``u`` along the bottle's axis from the
lip toward the heel, ``v`` that turned +90°."""

LINKAGES = {
    "hinge": ("decanter_hinge", "G", "E", ("G", "E", "M", "O")),
    "rcm": ("decanter_rcm", "Lc", "Ax",
            ("O1", "O2", "X", "Y", "J", "J2", "K", "P", "O", "M", "Lc")),
}
"""key -> (linkage, mouth point, a point on the bottle's axis behind it, joints reported)."""


def _solution(key: str):
    if key not in LINKAGES:
        raise KeyError(f"unknown cradle {key!r}; have {sorted(LINKAGES)}")
    lk = get(LINKAGES[key][0])
    return lk, lk.solve()


def _tilt_at(key: str, t) -> np.ndarray:
    """The tilt (deg) at crank angles ``t`` (rad)."""
    _, sol = _solution(key)
    _, mouth, axis, _ = LINKAGES[key]
    pts = sol.evaluate(np.atleast_1d(np.asarray(t, dtype=float)))
    d = pts[axis] - pts[mouth]
    return np.degrees(np.arctan2(d[..., 1], d[..., 0]))


@cache
def branch(key: str) -> tuple[float, float]:
    """The rising branch's crank angles (rad): the toggle at the least tilt, then the one at
    the most, ``hi > lo`` (unwrapped, so it may pass 2π)."""
    ts = np.radians(np.arange(0.0, 360.0, 1.0))
    tilt = _tilt_at(key, ts)

    def refine(i: int, sign: float) -> float:
        res = minimize_scalar(lambda x: sign * float(_tilt_at(key, x)[0]),
                              bounds=(ts[i] - math.radians(2), ts[i] + math.radians(2)),
                              method="bounded", options={"xatol": 1e-12})
        return float(res.x)

    lo = refine(int(tilt.argmin()), 1.0)
    hi = refine(int(tilt.argmax()), -1.0)
    while hi <= lo:
        hi += 2 * math.pi
    return lo, hi


@cache
def branch_check(key: str) -> dict:
    """The rising branch sampled every :data:`MONO_STEP_DEG`: strictly increasing tilt?"""
    lo, hi = branch(key)
    ts = np.linspace(lo, hi, max(2, int(math.degrees(hi - lo) / MONO_STEP_DEG) + 1))
    tilt = _tilt_at(key, ts)
    steps = np.diff(tilt)
    return {"monotone": bool(np.all(steps > 0)), "min_step_deg": float(steps.min()),
            "tilt_lo": float(tilt[0]), "tilt_hi": float(tilt[-1]),
            "crank_sweep_deg": math.degrees(hi - lo)}


def crank_for(key: str, tilt: float) -> float:
    """The crank angle (rad, on the rising branch) at a tilt (deg)."""
    lo, hi = branch(key)
    t_lo, t_hi = float(_tilt_at(key, lo)[0]), float(_tilt_at(key, hi)[0])
    if tilt <= t_lo:
        if t_lo - tilt > END_TOL_DEG:
            raise ValueError(f"{key} reaches {t_lo:.4f}°, not {tilt}°")
        return lo
    if tilt >= t_hi:
        if tilt - t_hi > END_TOL_DEG:
            raise ValueError(f"{key} reaches {t_hi:.4f}°, not {tilt}°")
        return hi
    return float(brentq(lambda x: float(_tilt_at(key, x)[0]) - tilt, lo, hi,  # type: ignore[arg-type]
                        xtol=1e-13))


def _shift(key: str) -> np.ndarray:
    _, sol = _solution(key)
    mouth = sol.evaluate(np.array([0.0]))[LINKAGES[key][1]][0]
    return np.asarray(LIP) - mouth


@cache
def _motion(key: str) -> tuple:
    if not branch_check(key)["monotone"]:
        raise ValueError(f"{key}: the tilt is not monotone on the rising branch")
    _, sol = _solution(key)
    _, mouth, axis, joints = LINKAGES[key]
    ts = np.array([crank_for(key, float(d)) for d in TILTS])
    pts = sol.evaluate(ts)
    shift = _shift(key)
    d = pts[axis] - pts[mouth]
    tilt = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    return tuple({"tilt": float(tilt[i]), "crank": float(math.degrees(ts[i]) % 360.0),
                  "points": {j: [float(v) for v in pts[j][i] + shift] for j in joints}}
                 for i in range(len(TILTS)))


def motion(key: str) -> list[dict]:
    """81 rows, tilt -50°..+30° by 1° on the rising branch: ``{"tilt": deg (as reached),
    "crank": deg in [0, 360), "points": {joint: [x, y]}}``, mm, x toward the heel, y up, the
    lip at (0, 550). A fresh copy each call."""
    return [{"tilt": r["tilt"], "crank": r["crank"],
             "points": {k: list(v) for k, v in r["points"].items()}} for r in _motion(key)]


# --- derived checks -----------------------------------------------------------------------


def mouth_wander(key: str) -> float:
    """The mouth's largest distance from :data:`LIP` over the 81 rows (mm)."""
    mouth = LINKAGES[key][1]
    return max(math.dist(r["points"][mouth], LIP) for r in _motion(key))


def _frame(tilt_deg: float) -> tuple[np.ndarray, np.ndarray]:
    t = math.radians(tilt_deg)
    return np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])


def nut_point(tilt_deg: float, nut=NUT) -> np.ndarray:
    """The nut's pin on a tray turning about the lip, at a tilt (deg)."""
    u, n = _frame(tilt_deg)
    return np.asarray(LIP) + nut[0] * u + nut[1] * n


def _seg_dist(p, a, b) -> float:
    p, a, b = (np.asarray(v, dtype=float) for v in (p, a, b))
    ab = b - a
    s = float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + s * ab)))


def _screw(key: str, removed: tuple[str, ...], anchor=ANCHOR, nut=NUT) -> dict:
    """The direct screw from ``anchor`` to the nut on the tray over ``key``'s real motion.
    The nut rides on the tray's own frame (the mouth and the axis point the solver gives),
    not an assumed rotation about the lip. ``clearance_mm``: each kept joint's least distance
    to the screw's axis in the side view (mm; out of plane is the layout's business), the
    ``removed`` ones (the rod and crank the screw replaces) left out."""
    _, sol = _solution(key)
    _, mouth, axis, joints = LINKAGES[key]
    ts = np.array([crank_for(key, float(d)) for d in TILTS])
    pts = sol.evaluate(ts)
    shift = _shift(key)
    m = pts[mouth] + shift
    d = pts[axis] - pts[mouth]
    u = d / np.linalg.norm(d, axis=1)[:, None]
    n = np.stack([-u[:, 1], u[:, 0]], axis=1)
    b = m + nut[0] * u + nut[1] * n
    vec = b - np.asarray(anchor)
    length = np.linalg.norm(vec, axis=1)
    tilt = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    arm = np.gradient(length, np.radians(tilt))      # dL/dθ: the screw's arm about the lip
    angle = np.degrees(np.arctan2(vec[:, 1], vec[:, 0]))
    others = [j for j in joints if j != mouth and j not in removed]
    clear = {j: min(_seg_dist(pts[j][i] + shift, anchor, b[i]) for i in range(len(ts)))
             for j in others}
    steps = np.diff(length)
    sign = 1 if steps.mean() > 0 else -1
    return {
        "anchor": list(anchor), "nut_uv": list(nut),
        "nut_lo": [float(v) for v in b[0]], "nut_hi": [float(v) for v in b[-1]],
        "length_lo_mm": float(length[0]), "length_hi_mm": float(length[-1]),
        "stroke_mm": float(abs(length[-1] - length[0])),
        "monotone": bool(np.all(sign * steps > 0)),
        "lengthens": sign > 0,
        "arm_min_mm": float(np.abs(arm).min()), "arm_max_mm": float(np.abs(arm).max()),
        # gravity's moment turns the tray toward -θ: F = -M/h, so h > 0 pushes the screw
        "under_gravity": "push" if sign > 0 else "pull",
        "screw_angle_deg": [float(angle.min()), float(angle.max())],
        "nut_wander_mm": float(max(np.linalg.norm(b[i] - nut_point(tilt[i], nut))
                                   for i in range(len(ts)))),
        "clearance_mm": {j: round(v, 2) for j, v in clear.items()},
        "length_mm": [float(v) for v in length],
        "arm_mm": [float(v) for v in arm],
    }


def _angle(a, o, b) -> float:
    """The angle a-o-b (deg)."""
    v, w = np.asarray(a) - np.asarray(o), np.asarray(b) - np.asarray(o)
    c = float(np.dot(v, w) / (np.linalg.norm(v) * np.linalg.norm(w)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _instant_centre(p0, p1, q0, q1) -> np.ndarray | None:
    """The rigid body's instant centre from two of its points at two nearby poses."""
    mid = []
    for a, b in ((p0, p1), (q0, q1)):
        a, b = np.asarray(a), np.asarray(b)
        mid.append(((a + b) / 2, b - a))
    (m1, d1), (m2, d2) = mid
    # points c with (c - m) . d = 0 for both
    a = np.array([d1, d2])
    if abs(np.linalg.det(a)) < 1e-12 * float(np.dot(d1, d1) + np.dot(d2, d2)):
        return None
    return np.linalg.solve(a, [np.dot(m1, d1), np.dot(m2, d2)])


def screw_hinge() -> dict:
    """The direct screw on the real hinge (b2 turning about G)."""
    return {"concept": "direct screw on the real hinge", "linkage": "decanter_hinge",
            "removed": ["b1 (rod M-E)", "crank O-M"], **_screw("hinge", ("M", "O"))}


def screw_rcm() -> dict:
    """The direct screw on B's cradle b6, b2-b5 kept, the rod b1 and the crank removed."""
    rep = _screw("rcm", ("M", "O"))
    lk, sol = _solution("rcm")
    ts = np.array([crank_for("rcm", float(d)) for d in TILTS])
    pts = sol.evaluate(ts)
    shift = _shift("rcm")
    # the parallelograms' fold margins: an interior angle near 0° or 180° folds flat
    folds = {"O1-J-K-O2 (b3, b4, b2)": [], "X-J-J2-Y (b4, b3, b5)": []}
    for i in range(len(ts)):
        p = {k: pts[k][i] for k in ("O1", "O2", "J", "K", "X", "J2", "Y")}
        a1 = _angle(p["O1"], p["J"], p["K"])
        a2 = _angle(p["X"], p["J"], p["J2"])
        folds["O1-J-K-O2 (b3, b4, b2)"].append(min(a1, 180 - a1))
        folds["X-J-J2-Y (b4, b3, b5)"].append(min(a2, 180 - a2))
    # the tray's instant centre, from X and Tf1 a hair either side of each row (X, Y and the
    # mouth are collinear, so X and Y alone leave it on their line)
    eps = 1e-5
    ic = []
    for t in ts:
        a, b = sol.evaluate(np.array([t - eps])), sol.evaluate(np.array([t + eps]))
        c = _instant_centre(a["X"][0], b["X"][0], a["Tf1"][0], b["Tf1"][0])
        if c is not None:
            ic.append(float(np.linalg.norm(c + shift - np.asarray(LIP))))
    # the copy arms' lengths held (the solver's own constraints, rechecked)
    arm = float(lk.params["arm"])
    span = float(lk.params["r2"] - lk.params["r1"])
    held = max(max(abs(np.linalg.norm(pts["J"][i] - pts["O1"][i]) - arm),
                   abs(np.linalg.norm(pts["K"][i] - pts["J"][i]) - span))
               for i in range(len(ts)))
    return {"concept": "direct screw on the RCM tray", "linkage": "decanter_rcm",
            "kept": ["b2", "b3", "b4", "b5", "b6 (output)"],
            "removed": ["b1 (rod M-P)", "crank O-M"],
            "mouth_pin": False,
            "fold_margin_deg": {k: float(min(v)) for k, v in folds.items()},
            "instant_centre_from_lip_mm": max(ic),
            "constraint_error_mm": held,
            "idle_bell_crank_P": "P rides on b2 with nothing on it",
            **rep}


def fourbar_hinge() -> dict:
    """The original hinge: crank O-M, rod M-E, the cradle G-E as the rocker, the reference."""
    lk, sol = _solution("hinge")
    ts = np.array([crank_for("hinge", float(d)) for d in TILTS])
    pts = sol.evaluate(ts)
    rod, rocker = float(lk.params["rod"]), float(lk.params["rocker"])
    rod_err = float(np.abs(np.linalg.norm(pts["E"] - pts["M"], axis=1) - rod).max())
    rocker_err = float(np.abs(np.linalg.norm(pts["E"] - pts["G"], axis=1) - rocker).max())
    trans = [_angle(pts["M"][i], pts["E"][i], pts["G"][i]) for i in range(len(ts))]
    trans = [min(a, 180 - a) for a in trans]
    tilt = np.array([r["tilt"] for r in _motion("hinge")])
    ratio = np.gradient(tilt, np.degrees(ts))      # tilt per crank degree
    chk = branch_check("hinge")
    return {"concept": "original four-bar hinge (reference)", "linkage": "decanter_hinge",
            "input": "rotary crank O-M", "rod_mm": rod, "rocker_mm": rocker,
            "rod_error_mm": rod_err, "rocker_error_mm": rocker_err,
            "transmission_min_deg": float(min(trans)),
            "transmission_at_rest_deg": float(trans[0]),
            "crank_sweep_deg": chk["crank_sweep_deg"],
            "tilt_per_crank_deg": [float(ratio.min()), float(ratio.max())],
            "mouth_wander_mm": mouth_wander("hinge")}


def concepts() -> dict:
    return {"screw_hinge": screw_hinge(), "screw_rcm": screw_rcm(),
            "fourbar_hinge": fourbar_hinge()}


def summary(key: str) -> dict:
    rows = _motion(key)
    return {"key": key, "linkage": LINKAGES[key][0], "rows": len(rows),
            "tilt": [rows[0]["tilt"], rows[-1]["tilt"]],
            "crank": [rows[0]["crank"], rows[-1]["crank"]],
            "mouth_wander_mm": mouth_wander(key), **branch_check(key)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="The decanting cradles' real motion and the drive concepts' checks")
    ap.add_argument("key", nargs="?", choices=sorted(LINKAGES))
    ap.add_argument("--json", action="store_true", help="the rows (with a key) or the checks")
    args = ap.parse_args(argv)
    if args.key and args.json:
        print(json.dumps(motion(args.key)))
        return 0
    out = {"motion": {k: summary(k) for k in ([args.key] if args.key else LINKAGES)},
           "concepts": concepts()}
    if not args.json:
        for c in out["concepts"].values():
            c.pop("length_mm", None)
            c.pop("arm_mm", None)
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
