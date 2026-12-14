"""Fork merged: trim non-critical wood so the cut list has a chance on two 24 x 48 panels.

`apply(v)` runs last on a `fork_merged.variant()` (after the structure, the collar, the
drive owner and `profiles`), in place. It touches only wood that carries no jam load and
leaves every tie, journal, arm, bore, tab and slot where it is:

- **Receiver pad** (`PAD`): the r78 disc becomes r48, a 19 mm rim round the receiver's
  57 mm base.
- **Screw shield** (`SHIELD`): its length (the reach along the screw, x) and its lower
  edge stay; the upper edge drops to the moving drive's envelope over the whole sweep plus
  `margin`, and never below the shoe it is glued to plus `shoe_rim`.
- **Plain tower** (`POST`): the post's free side (x > `x1`) is cut back between `y`, above
  the foot brace and below the thumb-screw window and the lip boss (the plain level pin's
  future r75 seat stays solid). The doubler is re-derived from it (A's `second_ply`).
- **Runners** (`RUNNER`): the inner edge is scalloped between the tab slots and the bridge
  crossings, never inside the front span `fork_thin.checks` reads, never closer than
  `wall` to a slot or head pocket, and only as deep as a both-ends version of the runner
  check allows at `RUNNER['sf']`.
- **Bridges** (`BRIDGE`): full width only over the runners (+- `keep`, where the slots,
  wing washers and elevator bolts are); `w` elsewhere (the drive outrigger's width).
- **Outriggers**: every gram trimmed lowers the tipping SF both ways, so the bridge ends
  then grow (each foot moved with them) until each side's SF is back to at least what it
  was before the trim (`TIP['target'] = "pre"`), in `TIP['step']` mm steps.

`report(v)` holds the area saved per part, the affected check rows before and after, the
local rows this module adds (`rows`), tipping, the halves standing alone, and the faults.
`python -m spiderpig.fork_merged_trim` writes build/fork/merged/trim/ (trim.json, DXFs of
the changed parts, before/after drawing).
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np
from shapely import Polygon, box
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_merged as m
from spiderpig import fork_onetool as A
from spiderpig import fork_thin as th

OUT = Path("build/fork/merged/trim")
T = m.T

PAD = {"r": 48.0, "receiver_r": 28.6}
SHIELD = {"margin": 25.0, "shoe_rim": 8.0, "step": 2}
POST = {"x1": 42.0, "y": (366.0, 462.0), "fillet": 24.0}
RUNNER = {"sf": "least", "wall": 8.0, "keep": 40.0, "front": {"runner-a": 274.0,
                                                            "runner-b": 207.0},
          "min_w": 60.0, "fillet": 20.0, "step": 10.0}
BRIDGE = {"w": 44.0, "keep": 12.0, "fillet": 10.0}
TIP = {"target": "pre", "step": 2.0, "max": 200.0}
SWAY_GROWTH = 1.10     # plain tower sway deflection may grow 10 % at most (stiffness, not strength)

# "strict" (the default): no section, sway or tipping SF ends up worse than the weakest
# already there. "gates": down to the gates only (runner both-ends SF 1.4, plain post cut
# back over its full free height, sway +35 %): the most this module can give.
PRESETS = {
    "strict": {"POST": {"x1": 42.0, "y": (366.0, 462.0)}, "RUNNER": {"sf": "least"},
               "SWAY_GROWTH": 1.10},
    "gates": {"POST": {"x1": 42.0, "y": (236.0, 462.0)}, "RUNNER": {"sf": 1.4},
              "SWAY_GROWTH": 1.35},
}


def use(preset):
    """Set the module's parameters to a `PRESETS` entry."""
    global SWAY_GROWTH
    p = PRESETS[preset]
    POST.update(p["POST"])
    RUNNER.update(p["RUNNER"])
    SWAY_GROWTH = p["SWAY_GROWTH"]


RUNNERS = {"runner-a": "Idle runner", "runner-b": "Drive runner"}
LOOSE = ("saddle", "heel-rest", "collar")       # carried apart when the halves stand alone
BASE_KEYS = ("bridge", "bridge-foot", "receiver-pad")


# ---- shapes ------------------------------------------------------------------------------

def _profile(v, key):
    return next(p for p in v.profiles if p.key == key)


def _set(v, key, poly):
    p = _profile(v, key)
    p.poly = A.finish(f.orient_polygons(poly))
    return p


def _close(poly, r):
    """Round the outline's inside corners at r, holes kept as they are."""
    outer = Polygon(poly.exterior).buffer(r, quad_segs=16).buffer(-r, quad_segs=16)
    outer = Polygon(th._one(outer).exterior)
    return Polygon(outer.exterior, [h for h in poly.interiors
                                    if outer.contains(Polygon(h))])


def pad():
    return f.disc((0.0, 0.0), PAD["r"])


def hazard(v, step=2):
    """The moving drive (screw, stops, blocks, plates, hub) in world xy over the sweep."""
    out = []
    n = len(th.mech()["tilt"])
    for i in sorted(set(range(0, n, step)) | {n - 1}):
        for _, body, poly, _ in m.scene_xy(v, i):
            if body in ("nut", "shaft"):
                out.append(poly)
    return unary_union(out)


def _prism(poly, mm, lo, hi):
    """`fork_merged.world_prism` as one (xy polygon, (z0, z1)), whichever form it returns."""
    got = m.world_prism(poly, mm, lo, hi)
    if isinstance(got, tuple):
        return got
    return (unary_union([g for g, _ in got]),
            (min(z[0] for _, z in got), max(z[1] for _, z in got)))


def shoe_world(v):
    for key, _, mm, lo, hi, _, _ in m.pieces(v):
        if key == "shoe":
            return _prism(_profile(v, "shoe").poly, mm, lo, hi)[0]
    raise KeyError("shoe")


def shield(v, old):
    """The shield cut down to the hazard band: x extent and lower edge kept."""
    x0, y0, x1, y1 = old.bounds
    band = hazard(v, SHIELD["step"]).intersection(box(x0, y0, x1, y1 + 500))
    need = unary_union([band.buffer(SHIELD["margin"]),
                        shoe_world(v).buffer(SHIELD["shoe_rim"])])
    cut = old.intersection(unary_union([need, box(x0, y0, x1, y0 + 1)]).convex_hull)
    return th._one(cut)          # new corners are outside corners: no radius needed


def tower(old):
    """The plain tower with the post's free side cut back to x1 between POST['y']."""
    ya, yb = POST["y"]
    cut = old.difference(box(POST["x1"], ya, 1e4, yb))
    return f.orient_polygons(_close(th._one(cut), POST["fillet"]))


# ---- runners -----------------------------------------------------------------------------

def runner_sf(poly, x, sf_w=None):
    """`fork_thin.checks`'s runner row taken at a cut x (half the weight over the span to
    the nearer end; the shape's net width there): its SF."""
    x0, _, x1, _ = poly.bounds
    span = min(x - x0, x1 - x)
    w = float(np.diff(th._sections(poly, "x", x)).sum()) if sf_w is None else sf_w
    if span <= 0:
        return math.inf
    return th.ALLOW["work"]["bend"] / (th.WEIGHT / 2 * span / (w * T**2 / 6))


def runner_keep(v, key):
    """Where a runner keeps its full width: the front span the inherited check reads, the
    bridge crossings (+- keep), and a wall round every slot and head pocket."""
    poly = v.shapes[RUNNERS[key]]
    x0, z0, _, z1 = poly.bounds
    keep = [box(x0 - 1, z0 - 1, x0 + RUNNER["front"][key] + RUNNER["keep"], z1 + 1)]
    for bx in m.BASE["bridge_x"]:
        h = m.BASE["bridge_w"] / 2 + RUNNER["keep"]
        keep.append(box(bx - h, z0 - 1, bx + h, z1 + 1))
    feats = [Polygon(r) for r in poly.interiors]
    feats += [q.poly for q in v.pockets.get(key, [])]
    keep += [g.buffer(RUNNER["wall"]) for g in feats]
    return unary_union(keep)


def runner_least(poly):
    """The least both-ends runner SF over a runner's length (`runner_sf`)."""
    x0, _, x1, _ = poly.bounds
    return min(runner_sf(poly, x) for x in np.arange(x0 + 20, x1 - 20, 5.0))


def runner(v, key):
    """Flat notches in the inner edge (toward the machine's middle) where `runner_keep`
    allows, each as deep as the both-ends runner check allows at RUNNER['sf'] over its
    whole run ("least": the runner's own weakest section before the trim, so no section
    ends up weaker than one that is already there), never under `min_w`."""
    poly = v.shapes[RUNNERS[key]]
    x0, _, x1, _ = poly.bounds
    sf = runner_least(poly) if RUNNER["sf"] == "least" else float(RUNNER["sf"])
    inner_hi = key == "runner-a"            # runner-a: z -212..-106, inner edge z1
    keep = runner_keep(v, key)
    step = RUNNER["step"]
    cols = []                                # (x, local lo, local hi, width kept) or None
    for x in np.arange(x0 + step / 2, x1, step):
        span = min(x - x0, x1 - x) + step / 2          # the column's worst cut
        need = sf * th.WEIGHT / 2 * span * 6 / (T**2 * th.ALLOW["work"]["bend"])
        w = max(need, RUNNER["min_w"])
        segs = th._sections(poly, "x", x)
        col = box(x - step / 2, -1e4, x + step / 2, 1e4)
        if not len(segs) or col.intersects(keep) or len(segs) > 1:
            cols.append(None)
            continue
        lo_l, hi_l = float(segs.min()), float(segs.max())
        cols.append((x, lo_l, hi_l, w) if w < hi_l - lo_l - 1 else None)
    runs, cur = [], []
    for c in [*cols, None]:
        if c is None:
            if len(cur) * step >= 2 * RUNNER["fillet"]:
                runs.append(cur)
            cur = []
        else:
            cur.append(c)
    cuts = []
    for run in runs:
        a, b = run[0][0] - step / 2, run[-1][0] + step / 2
        if inner_hi:
            edge = max(c[1] + c[3] for c in run)      # keep lo..lo+w everywhere
            if edge < max(c[2] for c in run) - 1:
                cuts.append(box(a, edge, b, 1e4))
        else:
            edge = min(c[2] - c[3] for c in run)
            if edge > min(c[1] for c in run) + 1:
                cuts.append(box(a, -1e4, b, edge))
    if not cuts:
        return poly
    out = th._one(poly.difference(unary_union(cuts)))
    return f.orient_polygons(_close(out, RUNNER["fillet"]))


# ---- bridges and feet --------------------------------------------------------------------

def bridge(v, old, ext=(0.0, 0.0)):
    """Full width over the runners (+- keep), `w` elsewhere; the ends grown by ext
    (plain, drive) mm at `w`."""
    x = m.BASE["bridge_x"][1]
    _, bz0, _, bz1 = old.bounds
    keep = []
    for key in RUNNERS.values():
        _, z0, _, z1 = v.shapes[key].bounds
        keep.append(box(x - 100, z0 - BRIDGE["keep"], x + 100, z1 + BRIDGE["keep"]))
    a = BRIDGE["w"] / 2
    strip = box(x - a, bz0 - ext[0], x + a, bz1 + ext[1])
    body = unary_union([old.intersection(unary_union(keep)), strip])
    r = BRIDGE["fillet"]
    body = th._one(body.buffer(r, quad_segs=16).buffer(-r, quad_segs=16))
    body = th._one(body.buffer(-r, quad_segs=16).buffer(r, quad_segs=16))
    return Polygon(body.exterior, list(old.interiors))


def feet_at(v, ext):
    """(x, z0) of each foot, world: both ends of both bridges, grown by ext."""
    z0, z1 = m.BASE["z"]
    z0, z1 = z0 - ext[0], z1 + ext[1]
    return [(x, a) for x in m.BASE["bridge_x"] for a in (z0, z1 - m.BASE["foot"])]


def place_feet(v, ext):
    spots = feet_at(v, ext)
    v.place["bridge-foot"] = lambda _v, s=tuple(spots): [
        ("y", 0.0, T, "frame", "base", m.mat4(None, (x, 0.0, z))) for x, z in s]


# ---- tipping -----------------------------------------------------------------------------

def footprint(v):
    """Floor contacts in plan, world (x0, x1, z0, z1), from the placed runners and feet."""
    out = []
    prof = {p.key: p.poly for p in v.profiles}
    for key, _, mm, lo, hi, _, _ in m.pieces(v):
        if key in RUNNERS or key == "bridge-foot":
            hull, (z0, z1) = _prism(prof[key], mm, lo, hi)
            bx0, _, bx1, _ = hull.bounds
            out.append((bx0, bx1, z0, z1))
    return out


def tipping(v):
    """`fork_merged.tipping` with the floor read from the placed feet."""
    tip = m.tipping(v)
    fp = footprint(v)
    z_lo, z_hi = min(r[2] for r in fp), max(r[3] for r in fp)
    w, cz = tip["empty_N"], tip["cg"][2]
    h = th.LIP_XY[1]
    arms = {"plain": cz - z_lo, "drive": z_hi - cz}
    tip.update(floor_z=(round(z_lo, 1), round(z_hi, 1)),
               arms_mm={k: round(a, 1) for k, a in arms.items()},
               sf={k: round(w * a / (th.LATERAL * h), 3) for k, a in arms.items()},
               lever_needed_mm=round(m.LATERAL_SF * th.LATERAL * h / w, 1))
    return tip


def halves(v, i=50):
    """Each half standing alone on its runner (bridges, pad and the loose crosspieces
    off): CoG z, the runner's z, the margin to its nearer edge, the tilt to tip."""
    prof = {p.key: p.poly for p in v.profiles}
    acc = {"plain": [0.0, np.zeros(3)], "drive": [0.0, np.zeros(3)]}
    for key, _, mm, lo, hi, _, _ in m.pieces(v, i):
        if key in BASE_KEYS or key.startswith(LOOSE):
            continue
        poly = prof[key]
        mass = poly.area * (hi - lo) * m.RHO_PLY
        c = poly.centroid
        wpt = mm[:3, :3] @ np.array([c.x, c.y, (lo + hi) / 2]) + mm[:3, 3]
        side = "drive" if wpt[2] > 0 else "plain"
        acc[side][0] += mass
        acc[side][1] += mass * wpt
    for _, kg, where in m.STEEL:
        if where == "base":
            continue
        p = np.array(m._steel_at(where, i))
        if where in ("seats",):
            continue
        side = "drive" if p[2] > 0 else "plain"
        acc[side][0] += kg
        acc[side][1] += kg * p
    out = {}
    for side, key in (("plain", "Idle runner"), ("drive", "Drive runner")):
        kg, mom = acc[side]
        cg = mom / kg
        _, z0, _, z1 = v.shapes[key].bounds
        edge = min(cg[2] - z0, z1 - cg[2])
        out[side] = {"kg": round(kg, 2), "cg_y": round(float(cg[1]), 1),
                     "cg_z": round(float(cg[2]), 1), "runner_z": (z0, z1),
                     "margin_mm": round(float(edge), 1),
                     "tilt_deg": round(math.degrees(math.atan2(edge, cg[1])), 1)}
    return out


# ---- local rows --------------------------------------------------------------------------

def sway(v):
    return float(th.deflections(v)["plain_tower_sway_mm"])


def rows(v, before=None):
    """What this module checks itself: (name, value, limit, ok). `before`: what `apply`
    recorded of the untrimmed variant (the old shield, the sway, the runners' least SF)."""
    before = before or {}
    out = []
    for key, member in RUNNERS.items():
        poly = v.shapes[member]
        sf = runner_least(poly)
        was = before.get("runner_least", {}).get(key, 1.4)
        lim = was if RUNNER["sf"] == "least" else min(1.4, was)
        out.append((f"{key}: both-ends runner check, least SF over its length",
                    round(sf, 2), round(lim, 2), sf >= lim - 1e-6))
    br = _profile(v, "bridge").poly
    xs = th._sections(br, "y", 0.0)          # mid-span width at z 0 (bridge frame x, z)
    wmid = float(np.diff(xs).sum()) if len(xs) else 0.0
    sig = 80 * 226 / 4 / (wmid * T**2 / 6)
    out.append(("landing bridge: 80 N receiver at mid-span 226 mm, actual width (work)",
                round(th.ALLOW["work"]["bend"] / sig, 2), 1.4,
                th.ALLOW["work"]["bend"] / sig >= 1.4))
    tip = v.dims["tipping"]
    fp = footprint(v)
    _, rb_z1 = v.shapes["Drive runner"].bounds[1::2]
    _, ra_z0 = v.shapes["Idle runner"].bounds[1::2][::-1]
    z_lo, z_hi = tip["floor_z"]
    foot = m.BASE["foot"]
    lever = {"drive": (z_hi - foot / 2) - rb_z1, "plain": ra_z0 - (z_lo + foot / 2)}
    for side, arm in lever.items():
        # tipping imminent: the whole empty weight on that side's two feet
        mom = tip["empty_N"] / 2 * arm
        s = mom * 6 / (BRIDGE["w"] * T**2)
        out.append((f"{side} outrigger: half the empty weight at the foot, bending at the "
                    f"runner edge ({arm:.0f} mm lever), jam rating", round(30.0 / s, 2), 1.4,
                    30.0 / s >= 1.4))
    del fp
    sh = _profile(v, "shield").poly
    sw = shoe_world(v)
    out.append(("shield covers the shoe it is glued to", round(sw.difference(sh).area, 1),
                1.0, sw.difference(sh).area < 1.0))
    if "shield" in before:
        lost = hazard(v, SHIELD["step"]).intersection(before["shield"]).difference(sh).area
        out.append(("shield: moving drive the old shield covered, now uncovered (mm2)",
                    round(lost, 1), 1.0, lost < 1.0))
    if "sway" in before:
        d = sway(v)
        out.append(("plain tower sway under 50 N at the lip (mm)", round(d, 2),
                    round(before["sway"] * SWAY_GROWTH, 2),
                    d <= before["sway"] * SWAY_GROWTH + 1e-9))
    pr = _profile(v, "receiver-pad").poly
    rim = pr.exterior.distance(pr.centroid) - PAD["receiver_r"]
    out.append(("receiver pad rim round the 57 mm base (mm)", round(rim, 1), 12.0, rim >= 12))
    return out


# ---- apply -------------------------------------------------------------------------------

AFFECTED = ("Plain tower", "Plain-side runner", "Drive-side runner", "Landing bridge",
            "Stretcher bridge", "Runner", "Base bridge")


def inherited(v):
    """`fork_onetool.checks` rows of the parts this module touches: {(part, check, case): sf}."""
    return {(r.part, r.check, r.case): round(r.sf, 3) for r in A.checks(v)
            if r.part in AFFECTED}


def _trim(v):
    v.shapes["tower"] = tower(v.shapes["tower"])
    v.ply2["tower"] = th.second_ply("tower", v.shapes["tower"])
    for key, member in RUNNERS.items():
        v.shapes[member] = runner(v, key)
    _set(v, "frame-a", th.frame_tabs(v.shapes["tower"], "tower"))
    _set(v, "frame-a-dbl", v.ply2["tower"])
    for key, member in RUNNERS.items():
        _set(v, key, v.shapes[member])
    _set(v, "receiver-pad", pad())
    _set(v, "shield", shield(v, _profile(v, "shield").poly))


def _grow(v, old_bridge, ext):
    _set(v, "bridge", bridge(v, old_bridge, ext))
    place_feet(v, ext)
    v.dims["tipping"] = tipping(v)
    return v.dims["tipping"]


def apply(v):
    """Trim `v` in place (see the module docstring); returns `v.dims['trim']`."""
    before_area = {p.key: p.poly.area * p.qty for p in v.profiles}
    tip0 = tipping(v)
    halves0 = halves(v)
    rows0 = inherited(v)
    geo0 = set(m.faults(v))
    old_bridge = _profile(v, "bridge").poly
    pre = {"shield": _profile(v, "shield").poly, "sway": sway(v),
           "runner_least": {k: runner_least(v.shapes[s_]) for k, s_ in RUNNERS.items()}}
    _trim(v)
    target = dict(tip0["sf"]) if TIP["target"] == "pre" else \
        {k: float(TIP["target"]) for k in tip0["sf"]}
    ext = [0.0, 0.0]
    tip = _grow(v, old_bridge, ext)
    for _ in range(int(TIP["max"] / TIP["step"]) * 2):
        short = [i for i, side in enumerate(("plain", "drive"))
                 if tip["sf"][side] < target[side] - 1e-9]
        if not short:
            break
        for i in short:
            ext[i] += TIP["step"]
        if max(ext) > TIP["max"]:
            break
        tip = _grow(v, old_bridge, ext)
    v.dims["checks"]["footprint"] = footprint(v)
    v.dims["checks"]["mass"] = {"empty_N": tip["empty_N"], "cg": tip["cg"]}
    after_area = {p.key: p.poly.area * p.qty for p in v.profiles}
    saved = {k: round((before_area[k] - after_area[k]) / 100, 1) for k in before_area
             if abs(before_area[k] - after_area[k]) > 1}
    rows1 = inherited(v)
    v.dims["trim"] = {
        "preset": next((k for k, p in PRESETS.items() if p["POST"].items() <= POST.items()
                        and p["RUNNER"].items() <= RUNNER.items()), "custom"),
        "saved_cm2": saved, "saved_m2": round(sum(saved.values()) / 1e4, 4),
        "area_m2": (round(sum(before_area.values()) / 1e6, 4),
                    round(sum(after_area.values()) / 1e6, 4)),
        "outrigger_ext_mm": {"plain": ext[0], "drive": ext[1]},
        "bridge_z": (m.BASE["z"][0] - ext[0], m.BASE["z"][1] + ext[1]),
        "tipping": {"before": tip0, "after": tip},
        "halves": {"before": halves0, "after": halves(v)},
        "inherited": [{"part": k[0], "check": k[1], "case": k[2], "before": rows0[k],
                       "after": rows1.get(k)} for k in rows0],
        "rows": [list(r) for r in rows(v, pre)],
        "geometry_faults_before": sorted(geo0),
        "params": {"PAD": PAD, "SHIELD": SHIELD, "POST": POST, "RUNNER": RUNNER,
                   "BRIDGE": BRIDGE, "TIP": TIP},
    }
    return v.dims["trim"]


def variant(drive=True):
    """`fork_merged.variant()` with `apply` last (for testing before integration)."""
    v = m.variant(drive=drive)
    apply(v)
    return v


def faults(v):
    """This module's faults: its own rows, an inherited row it lowered under 1.4 (or under
    its gate), and the geometry's faults."""
    out = [f"{name}: {val} (limit {lim})" for name, val, lim, ok in v.dims["trim"]["rows"]
           if not ok]
    for r in v.dims["trim"]["inherited"]:
        a, b = r["before"], r["after"]
        if b is None:
            out.append(f"inherited row gone: {r['part']}: {r['check']}")
        elif b < a - 1e-6 and b < 1.4:
            out.append(f"inherited row {r['part']}: {r['check']} ({r['case']}): {a} -> {b}")
    old = set(v.dims["trim"]["geometry_faults_before"])
    out += [f"geometry (new): {x}" for x in m.faults(v) if x not in old]
    for side, h in v.dims["trim"]["halves"]["after"].items():
        h0 = v.dims["trim"]["halves"]["before"][side]
        if h["margin_mm"] < min(h0["margin_mm"], 0.0) - 1e-6 or \
                (h0["margin_mm"] > 0 and h["margin_mm"] < h0["margin_mm"] - 1e-6
                 and h["tilt_deg"] < 10.0):
            out.append(f"{side} half alone: margin {h0['margin_mm']} -> {h['margin_mm']} mm")
    return out


def report(v):
    return dict(v.dims["trim"], faults=faults(v))


def write(v, folder=OUT, before=None):
    folder.mkdir(parents=True, exist_ok=True)
    changed = set(v.dims["trim"]["saved_cm2"]) | {"bridge-foot"}
    for p in v.profiles:
        if p.key in changed:
            A.dxf(p.poly, v.pockets.get(p.key, []), folder / f"{p.key}.dxf")
    rep = dict(v.dims["trim"], faults=faults(v))
    (folder / "trim.json").write_text(json.dumps(rep, indent=1, default=str))
    if before is not None:
        draw(before, v, folder / "trim.png")
    return rep


def draw(v0, v1, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    keys = list(v1.dims["trim"]["saved_cm2"])
    fig, axs = plt.subplots(1, len(keys), figsize=(4 * len(keys), 7))
    for ax, k in zip(np.atleast_1d(axs), keys, strict=True):
        for v, style in ((v0, {"color": "0.6", "lw": 0.8}), (v1, {"color": "k", "lw": 1.2})):
            p = _profile(v, k).poly
            for ring in (p.exterior, *p.interiors):
                ax.plot(*ring.xy, **style)
        ax.fill(*_profile(v1, k).poly.exterior.xy, alpha=0.25)
        ax.set_title(f"{k}: -{v1.dims['trim']['saved_cm2'][k]:g} cm2", fontsize=9)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--preset", choices=sorted(PRESETS), default="strict")
    ap.add_argument("--nest", action="store_true",
                    help="also nest the trimmed list (fork_merged_nest) into OUT/nest-PRESET")
    a = ap.parse_args(argv)
    use(a.preset)
    v = m.variant()
    before = copy.deepcopy(v)
    apply(v)
    out = a.out / a.preset
    rep = write(v, out, before)
    if a.nest:
        from spiderpig import fork_merged_nest as nest
        st = nest.write(v, out / "nest", image=True)
        (out / "nest.json").write_text(json.dumps(st, indent=1, default=str))
        print(json.dumps(st, indent=1, default=str))
    print(json.dumps({k: rep[k] for k in ("saved_cm2", "saved_m2", "area_m2",
                                          "outrigger_ext_mm", "rows", "faults")},
                     indent=1, default=str))


if __name__ == "__main__":
    main()

