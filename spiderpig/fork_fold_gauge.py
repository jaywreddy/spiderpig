"""Fork fold: what sheet gauge (3, 6 or 12 mm, or a mix) the folded Fork can be cut from.

The folded Fork (`fork_fold_structure.FOLD` over the merged drive, the seats, the plain
controls and the folding feet) is drawn and checked on 12 mm birch. Thinner sheet can only
reach it two ways, and this module scores both on the variant it is given (`evaluate(v,
hardware_usd)`), never on a memorised one:

- **Equivalent stack.** Every 12 mm piece cut from n = ceil(12 / t) thin plies and glued face
  to face. The in-plane geometry and the counted jam rows are the 12 mm ones, but only after a
  re-rating: thickness-carrying rows (bearing, bending, panel and rolling shear, the inherited
  plywood rows) scale with the stack's least thickness against one 12 mm sheet's (EN 315
  sanded tolerance, `fork_merged_checks.T_MIN`'s rule per ply), and every row whose mode
  crosses a ply face (rolling shear, the fork block, bonds) needs a joint review: n - 1 new
  glue lines per piece, none credited in tension. Such a row is reported `needs_review`,
  never as passing.
- **Thin singles.** The piece cut from one sheet of t. Each jam row's demand is scaled by its
  mode's thickness exponent (`EXP`: bearing, in-plane bending and panel shear 1, rolling
  shear and torsion 2, a clamped face or steel 0) at the sheet's least thickness. A part is a
  thin-single candidate only if every one of its rows still clears SF 1.4; the buckling of a
  thin single under the cap's in-plane compression is checked separately (`buckling`).

`mixed` takes, part by part, the thinnest single that passes and otherwise the 12 mm piece.

Cost: Ponoko's client-side law (`ponoko_law.line_price`, 6.2 mm birch, matched to the cent
on its live quote lines; Ponoko's own 795 x 395 bed) where a quote calibrates it, and the
router path's two 24 x 48 in panels by area only: no other gauge is claimed priced.
`python -m spiderpig.fork_fold_gauge` writes build/fork/fold/gauge.json.
"""
from __future__ import annotations

import argparse
import copy
import importlib.util
import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

from spiderpig import fork_fold_structure as drive
from spiderpig import fork_merged_checks as mc

OUT = Path("build/fork/fold")
T_REF = 12.0                       # mm, the sheet every row is drawn and rated on
GAUGES = (3.0, 3.2, 6.0, 12.0)          # mm, thinnest first: the owner's order
SF = mc.SF_MIN["jam"]
LASER_BED = (795.0, 395.0)         # mm, Ponoko's largest bed
ROUTER_PANEL = (1219.2, 609.6)     # mm, 24 x 48 in
ROUTER_PANELS = 2
EDGE = 5.0                         # mm margin to a bed or panel edge
NEST_UTIL = 0.70                   # an achievable nest's area share, for sheet counts only
TAX = 0.07
# Demand ~ t ** -EXP[rating] for a single piece of the mode at thickness t.
EXP = {"bear": 1, "bend": 1, "shear": 1, "rolling": 2, "inherited": 1, "face": 0,
       "stability": 0, "declared preload": 0}
CROSS_PLY = ("rolling", "Fork block", "Bond", "bond", "glue", "Glue", "tenon", "Tenon")
E_PLY = 6000.0                     # MPa, birch ply along the face grain, for buckling only
PONOKO_LAW = Path(os.environ.get(
    "SPIDERPIG_PONOKO_LAW",
    "build/fork/thinquotes/"
    "ponoko_law.py"))

# The profile keys each part name in the ledger belongs to (a row's `part`): a row counts
# against a profile when the part name or key appears in the other.
PART_KEYS = {
    "Rib arm": ("rib-a", "rib-b", "rib-band", "rib-band-a"), "Tray rib": ("rib-a", "rib-b"),
    "Bell arm": ("bell", "bell-outer", "bell-band"), "Lower bell": ("bell", "bell-outer"),
    "Drive frame": ("frame-b", "frame-b-dbl", "post-inner"),
    "Fork block": ("fork-block", "fork-block-tenon"),
    "Column": ("thrust-mount", "tie", "drive-plate", "shoe"),
    "Tie (upper)": ("tie",), "Tie (lower)": ("tie",), "Link": ("link",),
    "Swivel nut": ("swivel-plate",), "Block clamp": ("thrust-plate", "swivel-plate"),
    "Seat tenon": ("saddle-rear-a", "heel-rest", "saddle-neck"),
    "Neck blade": ("saddle-neck",), "Rear saddle": ("saddle-rear-a",),
    "Free wheel": ("drive-wheel",), "Keyed disc": ("hub-disc",), "Shield ear": ("shield",),
    "Plain tower": ("frame-a", "frame-a-dbl"), "X-K link": ("link",),
    "Plain lip journal": ("rib-a", "rib-band-a", "frame-a", "frame-a-dbl"),
    "Driven lip journal": ("rib-b", "rib-band", "frame-b", "frame-b-dbl", "post-inner"),
    "O2 journal": ("frame-b", "frame-b-dbl", "post-inner", "drive-plate", "bell-band"),
    "X journal": ("rib-b", "rib-band", "link"), "K journal": ("link", "bell", "bell-band"),
    "Landing": ("bridge",), "Stretcher": ("bridge",), "Base bridge": ("bridge",),
    "Runner": ("runner-a", "runner-b"), "Drive runner": ("runner-b",),
    "Trunnion seats": ("swivel-plate", "thrust-plate", "cheek", "bell-outer", "thrust-mount"),
}


def t_min(t):
    """Least sanded thickness of one sheet of nominal t (EN 315, as `mc.T_MIN`)."""
    return t - (0.2 + 0.03 * t)


def plies(t):
    return math.ceil(T_REF / t - 1e-9)


def _keys_for(row, keys):
    hit = set(PART_KEYS.get(row.part, ()))
    low = row.part.lower()
    hit |= {k for k in keys if k.replace("-", " ") in low or low in k.replace("-", " ")}
    return hit & set(keys)


def _wood_row(r):
    return not str(r.rating).startswith(("steel", "0.66", "stability", "declared"))


@dataclass
class Gauge:
    """One way to build the variant's wood."""
    name: str
    t_of: dict                    # profile key -> sheet (mm)
    stack: bool                   # True: a 12 mm piece is n thin plies glued
    pieces: int = 0
    glue_lines: int = 0
    min_sf: float = 0.0
    weakest: list = field(default_factory=list)
    needs_review: list = field(default_factory=list)
    fails: list = field(default_factory=list)
    laser: dict = field(default_factory=dict)
    router: dict = field(default_factory=dict)
    cost: dict = field(default_factory=dict)
    link: dict = field(default_factory=dict)


def rescale(rows, t, stack, keys):
    """(row, sf at t) for every jam row whose part is cut at t: see the module docstring."""
    out = []
    for r in rows:
        if r.case not in ("jam", "abuse"):
            continue
        if not _wood_row(r) or not keys:
            out.append((r, r.sf))
            continue
        e = EXP.get(r.rating, 1)
        ratio = (plies(t) if stack else 1) * t_min(t) / mc.T_MIN
        out.append((r, r.sf * ratio ** e))
    return out


def link_column(v, t, stack, cap):
    """X-K pinned column, all three link blanks bonded, fixed journal centres."""
    g = mc.th.mech()
    length = math.dist(g["X"][0], g["K"][0])
    width = min(v.xk[0], 2 * v.xk[1] - 13)
    compression = -float(mc.th.statics("jam")["Q"].min()) * cap / mc.th.F_CASE["jam"]
    blanks = next(p.qty for p in v.profiles if p.key == "link")
    thickness = blanks * (plies(t) if stack else 1) * t_min(t)
    euler = math.pi**2 * mc.E_PLY * width * thickness**3 / (12 * length**2)
    return {"pin_spacing_mm": length, "width_mm": width, "thickness_mm": thickness,
            "compression_N": compression, "euler_N": euler, "sf": euler / compression}


def buckling(v, t, cap):
    """Euler SF of each thin single as a pinned strut of its long side under the cap.
    Conservative for a plate (no side support), so only a screen: SF >= 1.4 clears it."""
    out = {}
    for p in v.profiles:
        rect = p.poly.minimum_rotated_rectangle
        xs = list(rect.exterior.coords)
        a = math.dist(xs[0], xs[1])
        b = math.dist(xs[1], xs[2])
        length, width = max(a, b), max(min(a, b), 1.0)
        i = width * t_min(t) ** 3 / 12.0
        out[p.key] = math.pi ** 2 * E_PLY * i / length ** 2 / cap
    return out


def _fits(p, bed):
    rect = p.poly.minimum_rotated_rectangle
    xs = list(rect.exterior.coords)
    a, b = math.dist(xs[0], xs[1]), math.dist(xs[1], xs[2])
    lo, hi = sorted((a, b))
    return hi <= bed[0] - 2 * EDGE and lo <= bed[1] - 2 * EDGE, (round(hi), round(lo))


def _law():
    if not PONOKO_LAW.exists():
        return None
    spec = importlib.util.spec_from_file_location("ponoko_law", PONOKO_LAW)
    assert spec is not None
    assert spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    cwd = os.getcwd()
    try:
        spec.loader.exec_module(mod)
    finally:
        os.chdir(cwd)
    return mod


def _cut_m(p):
    geoms = getattr(p.poly, "geoms", [p.poly])
    return sum(g.exterior.length + sum(r.length for r in g.interiors) for g in geoms) / 1000


def layout(v, g: Gauge):
    """Pieces, glue lines, laser and router feasibility, and the calibrated cost."""
    law = _law()
    bed_area = (LASER_BED[0] - 2 * EDGE) * (LASER_BED[1] - 2 * EDGE)
    panel_area = (ROUTER_PANEL[0] - 2 * EDGE) * (ROUTER_PANEL[1] - 2 * EDGE)
    by_t: dict[float, float] = {}
    too_big, ponoko, priced = [], 0.0, True
    # Fit to the four whole carts in thinquotes/NOTES.md, separate
    # from the more precise price of one line. Freight is additional.
    minutes, cm2 = 5.95, 0.
    for p in v.profiles:
        t = g.t_of[p.key]
        n = plies(t) if g.stack or t >= T_REF else 1
        n = 1 if t >= T_REF else n
        g.pieces += p.qty * n
        g.glue_lines += p.qty * (n - 1)
        by_t[t] = by_t.get(t, 0.0) + p.poly.area * p.qty * n
        if t < T_REF:
            ok, dims = _fits(p, LASER_BED)
            if not ok:
                too_big.append((p.key, dims))
            minx, miny, maxx, maxy = p.poly.bounds
            if law is not None and abs(t - 6.0) < 0.5:
                qty = p.qty * n
                ponoko += law.line_price(maxx - minx, maxy - miny, _cut_m(p), qty)
                area = (maxx - minx) * (maxy - miny) * qty
                cm2 += area / 100
                minutes += 1.5 + qty * _cut_m(p) * 1000 / 390.6 + 50 * area / 6e7
            else:
                priced = False
    thin_area = sum(a for t, a in by_t.items() if t < T_REF)
    g.laser = {"bed_mm": LASER_BED, "too_big": too_big,
               "beds_at_util": math.ceil(thin_area / (bed_area * NEST_UTIL)) if thin_area
               else 0, "area_m2": {str(t): round(a / 1e6, 4) for t, a in by_t.items()}}
    thick = by_t.get(T_REF, 0.0)
    g.router = {"panels_at_util": math.ceil(thick / (panel_area * NEST_UTIL)) if thick
                else 0, "panels": ROUTER_PANELS,
                "fits_two": thick <= ROUTER_PANELS * panel_area * NEST_UTIL}
    cart = None
    if cm2 > 0 and law is not None and priced:
        machining = law.tier(minutes, law.TIERS) * minutes
        mat = cm2 * 1.5 * law.tier(cm2 * 1.5, law.ppc_tiers())
        cart = round(1.1222 * (machining + mat + 1.50), 2)
    g.cost = {"ponoko_6mm_law_usd": round(ponoko, 2) if cm2 else None,
              "cart_fit_before_shipping": cart,
              "ponoko_calibrated": priced and law is not None and thin_area > 0,
              "note": "Ponoko law is 6.2 mm birch only (to the cent per line, before the "
                      "server's cart discount); 3 mm and router 12 mm are not priced here"}
    return g


def candidates(rows, keys, t):
    """Profile keys whose every jam row clears SF as a thin single at t (and has rows)."""
    bad, seen = set(), set()
    for r, sf in rescale(rows, t, False, True):
        ks = _keys_for(r, keys) if _wood_row(r) else set()
        seen |= ks
        if sf < SF - 1e-9:
            bad |= ks
    return {k for k in keys if k not in bad and k in seen}


def evaluate(v, hardware_usd, cap=None, spec=drive.FOLD, rows=None):
    """Every gauge option for the folded variant `v` (its final profiles; not mutated) with
    the hardware subtotal `hardware_usd` (USD, pre-tax). Returns a dict of `Gauge`s and a
    summary. `rows` (the 12 mm jam ledger) is computed when not given."""
    from spiderpig import fork_fold_strength as fs

    cap = spec.cap if cap is None else float(cap)
    if rows is None:
        with drive.evaluating(spec, cap) as f:
            rows = mc.checks(v) + fs.rows(v, f)
    keys = [p.key for p in v.profiles]
    out = {}
    for t in GAUGES:
        for stack in ((True, False) if t < T_REF else (False,)):
            name = f"{t:g}mm-{'stack' if stack else 'single'}" if t < T_REF else "12mm"
            g = Gauge(name, dict.fromkeys(keys, t), stack)
            out[name] = _score(v, g, rows, cap)
    t_of = dict.fromkeys(keys, T_REF)
    for t in sorted(GAUGES[:-1], reverse=True):
        buck = buckling(v, t, cap)
        for k in candidates(rows, keys, t):
            if buck[k] >= SF:
                t_of[k] = t
    out["mixed"] = _score(v, Gauge("mixed", t_of, False), rows, cap)
    for g in out.values():
        layout(v, g)
        w = g.cost["cart_fit_before_shipping"]
        g.cost["machine_usd_if_priced"] = (round((w + hardware_usd) * (1 + TAX), 2)
                                           if g.cost["ponoko_calibrated"] and w
                                           and 12. not in g.t_of.values() else None)
    return {"options": out, "hardware_usd": hardware_usd, "cap_N": cap,
            "summary": summary(out)}


def _score(v, g: Gauge, rows, cap):
    keys = [k for k, t in g.t_of.items() if t < T_REF]
    sfs = []
    for r in rows:
        if r.case not in ("jam", "abuse"):
            continue
        ks = _keys_for(r, g.t_of) if _wood_row(r) else set()
        thin = sorted({g.t_of[k] for k in ks if g.t_of[k] < T_REF})
        if not thin:
            sfs.append((r.sf, r))
            continue
        t = thin[0]
        (_, sf), = rescale([r], t, g.stack, True)
        sfs.append((sf, r))
        if g.stack and any(w in f"{r.rating} {r.part} {r.check}" for w in CROSS_PLY):
            g.needs_review.append(f"{r.part}: {r.check[:60]} ({plies(t)} plies)")
    if keys and not g.stack and len(keys) < len(g.t_of):
        g.needs_review += [f"{k}: a {g.t_of[k]:g} mm single in a 12 mm z plan: re-plan "
                           "the stack and review its joints before claiming it" for k in keys]
    g.link = link_column(v, g.t_of["link"], g.stack, cap)
    if g.link["sf"] < SF:
        g.fails.append(f'X-K column: SF {g.link["sf"]:.2f}')
    if keys and not g.stack:
        by_t = {t: buckling(v, t, cap) for t in {g.t_of[k] for k in keys}}
        for k in keys:
            s = by_t[g.t_of[k]][k]
            if k != "link" and s < SF:
                g.fails.append(f"buckling {k}: SF {s:.2f}")
    sfs.sort(key=lambda x: x[0])
    g.min_sf = round(sfs[0][0], 3) if sfs else 99.0
    g.weakest = [(round(s, 2), r.part, r.check[:60]) for s, r in sfs[:8]]
    g.fails += [f"SF {s:.2f}: {r.part}: {r.check[:60]}" for s, r in sfs if s < SF - 1e-9]
    g.needs_review = sorted(set(g.needs_review))
    return g


def summary(out):
    return {n: {"pieces": g.pieces, "glue_lines": g.glue_lines, "min_jam_sf": g.min_sf,
                "fails": len(g.fails), "needs_review": len(g.needs_review),
                "thin_parts": sorted(k for k, t in g.t_of.items() if t < T_REF),
                "gauges_mm": {k: t for k, t in g.t_of.items() if t < T_REF},
                "link_column": g.link, "area_m2": g.laser["area_m2"],
                "laser_too_big": [k for k, _ in g.laser["too_big"]],
                "laser_beds": g.laser["beds_at_util"],
                "router_panels": g.router["panels_at_util"],
                "weakest": g.weakest[:2],
                "cart_estimate": g.cost["cart_fit_before_shipping"],
                "machine_before_laser_shipping": g.cost["machine_usd_if_priced"],
                "ponoko_6mm_usd": g.cost["ponoko_6mm_law_usd"]}
            for n, g in out.items()}


def working():
    """The working folded variant: the drive, the seats, the plain controls, the feet."""
    from spiderpig import fork_fold_feet as feet
    from spiderpig import fork_fold_scene as scene
    from spiderpig import fork_fold_seats as seats

    v = copy.deepcopy(drive.variant())
    seats.apply(v)
    scene.controls(v)
    feet.apply(v)
    return v


def main(argv=None):
    assert __doc__ is not None
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--hardware", type=float, default=0.0, help="hardware subtotal, USD")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    v = working()
    hw = a.hardware or sum(float(p) for _, p in v.extra)
    res = evaluate(v, hw)
    a.out.mkdir(parents=True, exist_ok=True)
    full = {"hardware_usd": res["hardware_usd"], "cap_N": res["cap_N"],
            "summary": res["summary"],
            "options": {n: g.__dict__ for n, g in res["options"].items()}}
    (a.out / "gauge.json").write_text(json.dumps(full, indent=1, default=str))
    print(json.dumps(res["summary"], indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
