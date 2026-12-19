"""A budget pourer's swing clearance: a standalone side-view screening study.

The default reproduces the first peg failure. The integrated design with
the revised box, offset receiver and funnel is in spiderpig.cradle_budget.

The tray turns about the bottle's mouth ``P`` (default ``(0, 550)`` mm over the table; x
toward the heel, y up) from ``theta_lo`` to ``theta_hi`` (default -50°, rest, neck up, to
+30°, pouring; CCW positive). The tray's own axes: ``u`` along the bottle into the rear, ``v``
up from it, the bottle's axis on ``v = 0`` with its mouth at ``u = 0``::

    U = (cos t, sin t)    V = (-sin t, cos t)    (x, y) = P + u U + v V

What moves, in the tray's frame (mm; :class:`Layout`):

- two cheeks ``cheek_gap`` apart (inside faces), their lower edge the polyline
  ``cheek_edge``; they stand outside a receiver narrower than the gap, so they are checked
  against the base only (and against the receiver too if it is not narrower);
- the front torsion box between the cheeks, ``box_u`` x ``box_v``, a 120° neck V on its top
  at ``neck_u`` (its apex ``-(r_neck + liner) / sin 60``);
- the rear V block, one ``rear_blank`` (262 x 108) ``rear_depth`` thick along ``u``, centred
  on the bottle's station (``rear_u``); its V's apex at ``-(r + liner) / sin 60`` and its
  bottom ``below_apex`` under the apex, set on peg holes in the cheeks;
- the padded heel stop, ``u = length + heel[0] .. length + heel[1]``, ``v = heel_v``;
- the bottle itself, its side-view silhouette (:meth:`Bottle.profile`).

Every centre piece spans the whole gap between the cheeks, so (conservatively) its whole
side-view outline counts against the receiver's: a cylinder ``receiver_d`` x ``receiver_h``
on the base board (top ``base_top``), centred under the mouth, and, if the cylinder fails,
the repo's tapered decanter (``construction.cradle.DECANTER_PROFILE``, a RIEDEL Ultra,
copied here as :data:`TAPERED`) scaled to the same diameter and height. The rule
(``cradle.RISER_CLEAR``'s first term): each piece's lowest point in every column over the
receiver at least ``rim_gap`` over the receiver's top in that column, over the whole swing.
Both outlines are piecewise linear, so their vertical gap is exact at the union of their
vertices' columns; the swing is sampled every ``step_deg`` and the worst sample refined to
``refine_deg``. Base clearance: every moving vertex (cheek edges included) at least
``base_gap`` over the base board. Seat checks per bottle: the rear block on the body (behind
the shoulder) and clear of the heel stop, its pegs' ligament to the cheek's lower edge, the
bottle over the box top, the heel stop inside the cheek.

Pure Python, no CAD: the five bottles are :data:`BOTTLES`, a copy of
``construction.cradle.SIZES``'s outlines (the test holds them equal) so this imports in
milliseconds. A screen of the outlines given, not a safety check: nothing here models
deflection, play, the cheeks' upper edges, hands or anything not listed.

``python -m spiderpig.cradle_budget_clearance`` prints the summary (``--json`` the dict).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass, field
from itertools import pairwise

SIN60 = math.sin(math.radians(60.0))


@dataclass(frozen=True)
class Bottle:
    """A bottle's outline (mm), as ``construction.cradle.BottleSize``'s."""

    key: str
    length: float
    r: float
    r_neck: float
    neck: float
    shoulder: float
    outline: tuple[tuple[float, float], ...] = ()

    def profile(self) -> list[tuple[float, float]]:
        """(u from the mouth, radius): ``BottleSize.profile``'s rule (the traced outline, or a
        cylinder neck, a quarter-cosine shoulder and a cylinder body)."""
        if self.outline:
            return [(float(x), float(r)) for x, r in self.outline]
        pts = [(0.0, self.r_neck), (self.neck, self.r_neck)]
        n = 8
        for i in range(1, n + 1):
            s = i / n
            x = self.neck + s * (self.shoulder - self.neck)
            pts.append((x, self.r_neck + (self.r - self.r_neck) * (1 - math.cos(s * math.pi)) / 2))
        pts.append((self.length, self.r))
        return pts

    def radius_at(self, u: float) -> float:
        return _interp(self.profile(), u)


_SAVERGLASS_4427 = (
    (0, 12.43), (2, 13.44), (5, 13.44), (7, 14.46), (10, 14.71), (15, 14.71), (17, 13.70),
    (20, 13.70), (43, 14.20), (72, 15.47), (75, 16.49), (78, 18.26), (87, 27.92), (94, 32.89),
    (101, 36.02), (108, 37.79), (112, 38.30), (300.5, 38.30))
_UNIVERRE_NGBD06QFR = (
    (0, 20.84), (3, 21.71), (6, 21.91), (8, 23.61), (9, 23.73), (22, 23.73), (24, 21.71),
    (30, 21.71), (81, 24.02), (85, 24.60), (92, 26.39), (102, 30.87), (108, 34.83),
    (112, 38.24), (116, 42.52), (123, 52.40), (129, 59.55), (136, 65.95), (143, 70.91),
    (152, 75.54), (161, 79.02), (170, 81.04), (175, 81.62), (184, 82.20), (215, 82.20),
    (217, 81.91), (243, 81.91), (244, 81.62), (271, 81.62), (272, 81.33), (477, 79.31),
    (487, 78.44), (490, 77.48), (493, 74.96))

BOTTLES = (
    Bottle("standard", 300.5, 38.3, 15.0, 80.0, 115.0, _SAVERGLASS_4427),
    Bottle("magnum", 356.0, 49.5, 15.5, 85.0, 150.0),
    Bottle("jeroboam", 470.0, 70.5, 19.0, 105.0, 190.0),
    Bottle("imperial", 493.0, 82.3, 23.5, 115.0, 195.0, _UNIVERRE_NGBD06QFR),
    Bottle("methuselah", 571.0, 87.0, 24.0, 128.0, 231.0),
)
"""``construction.cradle.SIZES``'s outlines (key, length, r, r_neck, neck, shoulder, the
traced outline), copied: importing the cradle takes seconds (build123d)."""

TAPERED = ((0.0, 28.6), (6.3, 38.8), (21.7, 84.2), (30.0, 95.8), (40.7, 102.5),
           (47.4, 100.8), (55.4, 91.2), (72.4, 52.4), (79.5, 41.3), (89.5, 32.3),
           (108.5, 22.9), (133.5, 18.3), (165.9, 19.0), (189.9, 23.9), (225.0, 37.1))
"""``construction.cradle.DECANTER_PROFILE`` (height, radius): the RIEDEL Ultra, 225 tall."""


@dataclass(frozen=True)
class Layout:
    """The budget tray's outlines and the rules (mm, degrees)."""

    pivot: tuple[float, float] = (0.0, 550.0)
    theta_lo: float = -50.0
    theta_hi: float = 30.0
    step_deg: float = 1.0
    refine_deg: float = 0.02
    base_top: float = 18.0                  # 18 mm plywood base, y = 0 .. 18
    receiver_d: float = 240.0
    receiver_h: float = 225.0
    receiver_x: float = 0.0
    rim_gap: float = 20.0
    base_gap: float = 10.0
    cheek_gap: float = 262.0                # between the cheeks' inside faces
    cheek_edge: tuple[tuple[float, float], ...] = (
        (-35.0, -195.0), (80.0, -195.0), (150.0, -125.0), (475.0, -125.0), (592.0, -70.0))
    box_u: tuple[float, float] = (32.0, 117.0)
    box_v: tuple[float, float] = (-140.0, -58.0)
    neck_u: tuple[float, float] = (42.0, 60.0)
    liner: float = 2.0                      # pad between a V's flanks and the glass
    rear_u: dict[str, float] = field(default_factory=lambda: {
        "standard": 225.0, "magnum": 260.0, "jeroboam": 345.0, "imperial": 370.0,
        "methuselah": 440.0})
    rear_depth: float = 36.0                # the block along u (two 18 mm plies; a guess)
    rear_blank: tuple[float, float] = (262.0, 108.0)
    below_apex: float = 18.0
    peg_d: float = 10.0                     # the rear block's pegs under its bottom
    peg_ligament: float = 10.0              # cheek material wanted between hole and edge
    heel: tuple[float, float] = (2.0, 20.0)
    heel_v: tuple[float, float] = (-58.0, 42.0)

    def receiver(self, shape: str) -> list[tuple[float, float]]:
        """The receiver's side-view outline (x, y), closed, counter-clockwise."""
        x0, y0 = self.receiver_x, self.base_top
        if shape == "cylinder":
            a = self.receiver_d / 2
            h = self.receiver_h
            return [(x0 - a, y0), (x0 + a, y0), (x0 + a, y0 + h), (x0 - a, y0 + h)]
        # the decanter's shape scaled to the receiver's envelope (diameter and height)
        sh = self.receiver_h / TAPERED[-1][0]
        sr = self.receiver_d / 2 / max(r for _, r in TAPERED)
        right = [(x0 + r * sr, y0 + h * sh) for h, r in TAPERED]
        left = [(x0 - r * sr, y0 + h * sh) for h, r in reversed(TAPERED)]
        return right + left

    def cheek_v(self, u: float) -> float:
        return _interp(self.cheek_edge, u)


def _interp(pts, x: float) -> float:
    if x <= pts[0][0]:
        return pts[0][1]
    for (xa, ya), (xb, yb) in pairwise(pts):
        if x <= xb:
            return ya if xb == xa else ya + (yb - ya) * (x - xa) / (xb - xa)
    return pts[-1][1]


def _rect(u0: float, u1: float, v0: float, v1: float) -> list[tuple[float, float]]:
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]


def neck_apex(b: Bottle, lay: Layout) -> float:
    return -(b.r_neck + lay.liner) / SIN60


def rear_apex(b: Bottle, lay: Layout) -> float:
    return -(b.r + lay.liner) / SIN60


def pieces(b: Bottle, lay: Layout) -> dict[str, list[tuple[float, float]]]:
    """Each centre piece's side-view outline in the tray frame (u, v)."""
    c = lay.rear_u[b.key]
    bottom = rear_apex(b, lay) - lay.below_apex
    prof = b.profile()
    bottle = [(u, -r) for u, r in prof] + [(u, r) for u, r in reversed(prof)]
    return {
        "box": _rect(lay.box_u[0], lay.box_u[1], lay.box_v[0], lay.box_v[1]),
        "neck_v": _rect(lay.neck_u[0], lay.neck_u[1], lay.box_v[1], neck_apex(b, lay)),
        "rear_block": _rect(c - lay.rear_depth / 2, c + lay.rear_depth / 2, bottom,
                            bottom + lay.rear_blank[1]),
        "heel_stop": _rect(b.length + lay.heel[0], b.length + lay.heel[1], *lay.heel_v),
        "bottle": bottle,
    }


def place(poly, theta_deg: float, pivot) -> list[tuple[float, float]]:
    t = math.radians(theta_deg)
    c, s = math.cos(t), math.sin(t)
    px, py = pivot
    return [(px + u * c - v * s, py + u * s + v * c) for u, v in poly]


def _edges(poly):
    return list(zip(poly, poly[1:] + poly[:1], strict=True))


def _envelope(edges, x: float, lower: bool) -> float | None:
    """The polygon's lowest (or highest) boundary point in column ``x``; None if it misses."""
    best = None
    for (xa, ya), (xb, yb) in edges:
        lo, hi = min(xa, xb), max(xa, xb)
        if x < lo or x > hi:
            continue
        if hi == lo:
            ys = (min(ya, yb),) if lower else (max(ya, yb),)
        else:
            ys = (ya + (yb - ya) * (x - xa) / (xb - xa),)
        for y in ys:
            if best is None or (y < best if lower else y > best):
                best = y
    return best


def vertical_gap(piece, receiver) -> tuple[float | None, float | None]:
    """(gap, column x): the least of the piece's lowest point less the receiver's highest,
    over the columns both occupy; (None, None) if they share no column."""
    lo = max(min(x for x, _ in piece), min(x for x, _ in receiver))
    hi = min(max(x for x, _ in piece), max(x for x, _ in receiver))
    if lo > hi:
        return None, None
    pe, re = _edges(piece), _edges(receiver)
    xs = {lo, hi} | {x for x, _ in piece if lo <= x <= hi} | {x for x, _ in receiver
                                                            if lo <= x <= hi}
    best, at = None, None
    for x in xs:
        a, b = _envelope(pe, x, True), _envelope(re, x, False)
        if a is None or b is None:
            continue
        if best is None or a - b < best:
            best, at = a - b, x
    return best, at


def _angles(lay: Layout) -> list[float]:
    n = max(1, math.ceil((lay.theta_hi - lay.theta_lo) / lay.step_deg))
    return [lay.theta_lo + (lay.theta_hi - lay.theta_lo) * i / n for i in range(n + 1)]


def _worst(f, lay: Layout) -> tuple[float | None, float | None]:
    """The least of ``f(theta)`` (None where it doesn't apply) over the swing: sampled, then
    the worst sample's neighbourhood at ``refine_deg``."""
    samples = [(f(t), t) for t in _angles(lay)]
    hits = [(g, t) for g, t in samples if g is not None]
    if not hits:
        return None, None
    g0, t0 = min(hits)
    a, b = max(lay.theta_lo, t0 - lay.step_deg), min(lay.theta_hi, t0 + lay.step_deg)
    n = max(1, math.ceil((b - a) / lay.refine_deg))
    for i in range(n + 1):
        t = a + (b - a) * i / n
        g = f(t)
        if g is not None and g < g0:
            g0, t0 = g, t
    return g0, t0


def _r(x: float | None, nd: int = 1) -> float | None:
    return None if x is None else round(x, nd)


def check_bottle(b: Bottle, lay: Layout, shape: str) -> dict:
    """One bottle's pieces against the receiver ``shape`` and the base, and its seat checks."""
    rec = lay.receiver(shape)
    out: dict = {"pieces": {}, "failures": []}
    for name, poly in pieces(b, lay).items():
        rim, rim_t = _worst(lambda t, p=poly: vertical_gap(place(p, t, lay.pivot), rec)[0], lay)
        base, base_t = _worst(lambda t, p=poly: min(y for _, y in place(p, t, lay.pivot))
                              - lay.base_top, lay)
        out["pieces"][name] = {"rim_gap_mm": _r(rim), "rim_theta_deg": _r(rim_t, 2),
                               "base_gap_mm": _r(base), "base_theta_deg": _r(base_t, 2)}
        if rim is not None and rim < lay.rim_gap:
            out["failures"].append(f"{b.key} {name}: {rim:.1f} mm over the {shape} receiver at "
                                   f"{rim_t:.1f} deg (< {lay.rim_gap:g})")
        if base is not None and base < lay.base_gap:
            out["failures"].append(f"{b.key} {name}: {base:.1f} mm over the base at "
                                   f"{base_t:.1f} deg (< {lay.base_gap:g})")
    rims = [(p["rim_gap_mm"], k) for k, p in out["pieces"].items() if p["rim_gap_mm"] is not None]
    out["rim_gap_mm"], out["worst_piece"] = min(rims) if rims else (None, None)
    out["seat"] = seat(b, lay)
    out["failures"] += out["seat"]["failures"]
    out["pass"] = not out["failures"]
    return out


def seat(b: Bottle, lay: Layout) -> dict:
    """The bottle's own fit in its pieces (tray frame)."""
    c = lay.rear_u[b.key]
    u0, u1 = c - lay.rear_depth / 2, c + lay.rear_depth / 2
    apex = rear_apex(b, lay)
    bottom = apex - lay.below_apex
    hole = bottom - lay.peg_d / 2
    steps = 20
    edge = max(lay.cheek_v(u0 + (u1 - u0) * i / steps) for i in range(steps + 1))
    ligament = hole - lay.peg_d / 2 - edge
    prof = b.profile()
    box_us = [lay.box_u[0], lay.box_u[1]] + [u for u, _ in prof
                                             if lay.box_u[0] < u < lay.box_u[1]]
    over_box = min(-b.radius_at(u) - lay.box_v[1] for u in box_us)
    v_runout = lay.cheek_gap / 2 / math.tan(math.radians(60.0))   # the V leaves the blank's side
    contact = b.r * math.sin(math.radians(30.0))       # flank contact, under the axis
    r = {
        "rear_u": c,
        "rear_apex_v": _r(apex),
        "rear_bottom_v": _r(bottom),
        "rear_behind_shoulder_mm": _r(u0 - b.shoulder),
        "rear_to_heel_mm": _r(b.length + lay.heel[0] - u1),
        "peg_ligament_mm": _r(ligament),
        "bottle_over_box_mm": _r(over_box),
        "neck_apex_v": _r(neck_apex(b, lay)),
        "neck_apex_over_box_mm": _r(neck_apex(b, lay) - lay.box_v[1]),
        "heel_inside_cheek_mm": _r(lay.cheek_edge[-1][0] - (b.length + lay.heel[1])),
        "blank_unused_top_mm": _r(lay.rear_blank[1] - lay.below_apex - v_runout),
        "flank_contact_margin_mm": _r(apex + v_runout - (-contact)),
    }
    f = []
    if r["rear_behind_shoulder_mm"] < 0:
        f.append(f"{b.key} rear block starts {-r['rear_behind_shoulder_mm']:.1f} mm ahead of "
                 "the shoulder")
    if r["rear_to_heel_mm"] < 0:
        f.append(f"{b.key} rear block overlaps the heel stop")
    if ligament < lay.peg_ligament:
        f.append(f"{b.key} rear pegs: {ligament:.1f} mm of cheek under the hole "
                 f"(< {lay.peg_ligament:g})")
    if over_box < 0:
        f.append(f"{b.key} bottle dips {-over_box:.1f} mm into the box top")
    if r["neck_apex_over_box_mm"] < 0:
        f.append(f"{b.key} neck V apex under the box top")
    if r["flank_contact_margin_mm"] < 0:
        f.append(f"{b.key} V flank contact above the blank's V")
    if r["heel_inside_cheek_mm"] < 0:
        f.append(f"{b.key} heel stop runs {-r['heel_inside_cheek_mm']:.1f} mm past the cheek")
    r["failures"] = f
    return r


def check_cheeks(lay: Layout) -> dict:
    """The cheeks' lower edges against the base (and the receiver, if not narrower)."""
    lateral = (lay.cheek_gap - lay.receiver_d) / 2
    edge = list(lay.cheek_edge)
    base, base_t = _worst(lambda t: min(y for _, y in place(edge, t, lay.pivot)) - lay.base_top,
                          lay)
    out = {"lateral_gap_mm": _r(lateral), "base_gap_mm": _r(base), "base_theta_deg": _r(base_t, 2),
           "failures": []}
    if base is not None and base < lay.base_gap:
        out["failures"].append(f"cheek edge {base:.1f} mm over the base at {base_t:.1f} deg")
    if lateral <= 0:
        rec = lay.receiver("cylinder")
        # the edge as a thin outline: its lowest points are what count
        poly = edge + [(u, v + 1.0) for u, v in reversed(edge)]
        rim, rim_t = _worst(lambda t: vertical_gap(place(poly, t, lay.pivot), rec)[0], lay)
        out["rim_gap_mm"], out["rim_theta_deg"] = _r(rim), _r(rim_t, 2)
        if rim is not None and rim < lay.rim_gap:
            out["failures"].append(f"cheek edge {rim:.1f} mm over the receiver at {rim_t:.1f} deg")
    out["pass"] = not out["failures"]
    return out


def sweep(lay: Layout | None = None, bottles=BOTTLES) -> dict:
    """The whole screen, JSON-compatible: the cylinder receiver first, the tapered one only
    for bottles the cylinder fails on clearance alone."""
    lay = lay or Layout()
    cheeks = check_cheeks(lay)
    res: dict = {}
    for b in bottles:
        cyl = check_bottle(b, lay, "cylinder")
        entry = {"cylinder": cyl, "receiver": "cylinder" if cyl["pass"] else None}
        if not cyl["pass"] and not cyl["seat"]["failures"]:
            tap = check_bottle(b, lay, "tapered")
            entry["tapered"] = tap
            if tap["pass"]:
                entry["receiver"] = "tapered"
        entry["pass"] = entry["receiver"] is not None
        res[b.key] = entry
    failures = list(cheeks["failures"])
    for e in res.values():
        if not e["pass"]:
            failures += e.get("tapered", e["cylinder"])["failures"]
    lay_d = asdict(lay)
    return {
        "layout": json.loads(json.dumps(lay_d)),
        "pass": not failures,
        "cylinder_pass": all(e["cylinder"]["pass"] for e in res.values()) and cheeks["pass"],
        "cheeks": cheeks,
        "bottles": res,
        "failures": failures,
        "note": "a side-view screen of the outlines given; not a safety check",
    }


RECOMMENDED = Layout(cheek_edge=((-35.0, -195.0), (80.0, -195.0), (160.0, -145.0),
                                 (475.0, -145.0), (592.0, -70.0)))
"""The smallest outline change found to pass: the cheek's lower edge 20 mm deeper, -145
from u = 160 to 475 (the ramp from -195 at 80 kept at the original's slope), so the rear
block's pegs keep cheek under them for the 6 L bottles; the saddle stations unchanged."""


def _summary(rep: dict) -> str:
    lines = [f"pass: {rep['pass']} (cylinder receiver: {rep['cylinder_pass']})",
             f"cheeks: lateral {rep['cheeks']['lateral_gap_mm']} mm, base "
             f"{rep['cheeks']['base_gap_mm']} mm at {rep['cheeks']['base_theta_deg']} deg"]
    for k, e in rep["bottles"].items():
        c = e["cylinder"]
        s = c["seat"]
        lines.append(f"{k:>10}: rim {c['rim_gap_mm']} ({c['worst_piece']}), receiver "
                     f"{e['receiver']}, pegs {s['peg_ligament_mm']}, rear-shoulder "
                     f"{s['rear_behind_shoulder_mm']}, over box {s['bottle_over_box_mm']}")
        for name, p in c["pieces"].items():
            lines.append(f"{'':>12}{name:>10}: rim {p['rim_gap_mm']} @ {p['rim_theta_deg']}, "
                         f"base {p['base_gap_mm']} @ {p['base_theta_deg']}")
    lines += [f"FAIL {f}" for f in rep["failures"]]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--recommended", action="store_true", help="the deeper cheek trial")
    args = ap.parse_args(argv)
    rep = sweep(RECOMMENDED if args.recommended else None)
    print(json.dumps(rep, indent=1) if args.json else _summary(rep))
    return 0 if rep["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ["BOTTLES", "RECOMMENDED", "TAPERED", "Bottle", "Layout", "check_bottle",
           "check_cheeks", "pieces", "place", "seat", "sweep", "vertical_gap"]
