"""Fork Travel, lean wood list: what the cutting costs and how to cut fewer, bigger parts.

The mechanism, its pivots and the five bottle settings are those of `fork_travel.build`.
Only how the wood is divided changes. Three cutting routes are priced:

- **per profile** (SendCutSend, 9 mm birch only, an 18 mm part two plies in one file):
  `scs_each`, a law fitted to the 2026-12-14 guest quotes (`fit_law`);
- **whole panels** at a sheet-priced CNC shop: sheet + setup per sheet + router time on the
  cut length (`SHOP`, an assumption, no quote);
- **DIY**: the sheets, plus the bought items that replace wood parts (allowances, no quote).

`python -m spiderpig.fork_lean` writes build/fork/lean/: lean.json (drivers, changes,
routes, nesting), parts.csv, sheet-N.dxf (whole nested sheets, mm) and layout.svg.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from ezdxf import filemanagement as ezdxf
from shapely import Polygon, box, normalize, set_precision
from shapely.affinity import translate

from spiderpig import cradle_forms as f
from spiderpig import cradle_forms_stock as stock
from spiderpig import fork_travel as ft

OUT = Path("build/fork/lean")
QUOTES = Path("docs/agentlib/pourer/forms/fork-cutting.csv")

# SendCutSend's quantity discount per piece (median of the 26 wood files' price breaks,
# 2026-12-14; spread 0.72-0.78 at two, 0.45-0.54 at ten). Linear between the tiers.
QTY = ((1, 1.0), (2, 0.75), (10, 0.491), (50, 0.39), (100, 0.345), (1000, 0.279))
FLOOR = 4.00            # the least one-off price of a 9 mm part (F27-F29 at $4.00)
MIN_PART = (25.4, 50.8)  # SendCutSend's least routed part, 1 x 2 in
# `fit_law` on the committed CSV (kept here so a test needs no build/ files): one-off USD
# = 0.834 + 0.0379 x net cm2 + 14.52 x cut m, rms 5.5 %, worst 10.6 % over 26 files.
LAW = (0.834, 0.0379, 14.52)

# A sheet-priced CNC router shop (assumption, not quoted): USD per hour, effective feed
# through 18 mm birch in two passes with plunges and tabs (m/min), load and zero per sheet.
SHOP = {"rate_h": 100.0, "m_min": 2.0, "sheet_setup": 25.0}
HALF = stock.STOCKS[0]
SINGLE = stock.Stock("half1", "1 x 609.6 x 1219.2 birch", 609.6, 1219.2, 1, HALF.price / 2)
BALTIC = stock.STOCKS[1]

# Bought items that replace wood parts: USD allowances, not quotes.
BOUGHT = {
    "dowel": ("5/8 in hardwood dowel, 36 in (four 20 mm key stubs)", 3.00),
    "angle": ("1-1/2 x 1-1/2 x 1/8 in aluminium angle, 36 in, and 12 wood screws", 14.00),
    "standoff": ("two 22 mm nylon standoffs for the clear hood", 3.00),
    "board": ("1 x 8 in poplar board, 6 ft (runners and stretcher)", 20.00),
}


@dataclass
class Part:
    """One physical wood part. `layers` of 18 mm on stock; `scs` its 9 mm plies."""
    name: str
    poly: Polygon                       # the 18 mm cut profile, at the origin
    layers: int = 1
    scs: tuple = ()                     # ((profile, plies), ...); default the poly x 2/layer
    note: str = ""

    def plies(self):
        return self.scs or ((self.poly, 2 * self.layers),)


@dataclass
class Lean:
    parts: list[Part]
    bought: list[str] = field(default_factory=list)
    applied: list[str] = field(default_factory=list)


def _origin(g):
    x, y, *_ = g.bounds
    return translate(g, -x, -y)


def _key(g):
    return normalize(set_precision(_origin(g), 0.05)).wkb


def _part(name, panel):
    """A panel as stock: a turned prism as its board, any other profile as drawn."""
    p = stock.piece_of(name, panel)
    poly = p.poly if p.note.startswith("turned") else _origin(panel.poly)
    return Part(name, poly, p.layers, note=p.note)


def baseline():
    """The current list: `fork_travel.local_stock`'s 49 pieces, ribs as 9 mm inner + outer."""
    m = ft.build(finished=False)
    done = ft.build()
    outer = [p.poly for p in done.panels if p.name == "Rib backing"]
    parts, ribs, seen = [], 0, {}
    total = {p.name: sum(q.name == p.name for q in m.panels) for p in m.panels}
    for p in m.panels:
        seen[p.name] = seen.get(p.name, 0) + 1
        name = p.name if total[p.name] == 1 else f"{p.name} {seen[p.name]}"
        if p.name == "Tray rib":
            face = ft.rib_face(p.poly, 3.35)
            assert isinstance(face, Polygon)
            parts.append(Part(f"Tray rib {'idle' if p.lo < 0 else 'drive'}", _origin(face),
                              scs=((_origin(p.poly), 1), (_origin(outer[ribs]), 1))))
            ribs += 1
        elif p.name == "Neck ear":
            parts.append(Part(name, box(0, 0, 42, 37)))
        else:
            parts.append(_part(name, p))
    return Lean(parts)


# ---- the lean changes, applied in order -----------------------------------------------

def _drop(lean, *names):
    gone = [p for p in lean.parts if p.name in names]
    lean.parts = [p for p in lean.parts if p not in gone]
    return gone


def identical_ribs(lean):
    """Both ribs take the drive rib's profile: the idle rib carries an unused 13 mm hole."""
    drive = next(p for p in lean.parts if p.name == "Tray rib drive")
    for i, p in enumerate(lean.parts):
        if p.name == "Tray rib idle":
            lean.parts[i] = replace(drive, name="Tray rib idle")


def heel_slots():
    return f.join(*ft.heel_slots())


def keys_to_tenons(lean):
    """Heel keys become tenons on the heel rest; front and rear keys 5/8 in dowel stubs."""
    lean.parts = [p for p in lean.parts if " key" not in p.name]
    i = next(i for i, p in enumerate(lean.parts) if p.name == "Heel rest")
    rest = box(-131, -58, 131, 42)
    for s in (-1, 1):
        rest = rest.union(box(min(s*131, s*139), -21, max(s*131, s*139), -9))
    rest = rest.difference(heel_slots())
    assert isinstance(rest, Polygon)
    lean.parts[i] = Part("Heel rest", _origin(rest), 1, note="tenons 8 x 12 at both ends")
    lean.bought.append("dowel")


def shoes_to_angle(lean):
    """Two soles and four haunches become two lengths of aluminium angle."""
    _drop(lean, "Sole 1", "Sole 2", "Haunch 1", "Haunch 2", "Haunch 3", "Inner haunch")
    lean.bought.append("angle")


def cleats_to_standoffs(lean):
    _drop(lean, "Cover cleat 1", "Cover cleat 2")
    lean.bought.append("standoff")


def one_disc(lean):
    """The three bearing lands and the lip bearing: one 62 mm disc, 13 mm bore."""
    ring = f.holes(f.disc((0, 0), 31), (0, 0))
    assert isinstance(ring, Polygon)
    disc = _origin(ring)
    for i, p in enumerate(lean.parts):
        if p.name.startswith(("Bearing land", "Lip bearing")):
            lean.parts[i] = Part(p.name, disc)


def thrust_plates(lean):
    """The two thrust-mount layers and the cap: one plate, bored, three off."""
    cap = next(p for p in lean.parts if p.name == "Thrust cap")
    i = next(i for i, p in enumerate(lean.parts) if p.name == "Thrust mount")
    lean.parts[i:i+1] = [replace(cap, name="Thrust mount 1"),
                         replace(cap, name="Thrust mount 2")]


def handwheel(lean):
    """Two equal 92 mm handwheel discs instead of 72 + 92."""
    big = next(p for p in lean.parts if p.name == "Handwheel 2")
    for i, p in enumerate(lean.parts):
        if p.name == "Handwheel 1":
            lean.parts[i] = replace(big, name="Handwheel 1")


def wide_ears(lean):
    """Neck ears 51 mm wide (inward, away from the drip path): over SendCutSend's 1 x 2 in."""
    for i, p in enumerate(lean.parts):
        if p.name.startswith("Neck ear"):
            lean.parts[i] = Part(p.name, box(0, 0, 51, 37))


CHANGES = [
    ("ribs", identical_ribs, "Left and right tray ribs one profile (drive hole in both)",
     "None structural; one unused 13 mm hole in the idle rib's 56 mm boss."),
    ("keys", keys_to_tenons, "Six keys: heel tenons on the heel rest, four 5/8 in dowel stubs",
     "Rib pockets become 15.9 mm bores (front: a 15.9 mm slot) and an 18.4 x 12.4 heel "
     "pocket; ligament 9 mm, was 9.8. The screw bore leaves 4.6 mm dowel wall. Twist test."),
    ("shoes", shoes_to_angle, "Soles and four haunches: two lengths of aluminium angle",
     "Base moment arm 38 mm, was ~65 mm at the haunch; crank side load ~100 N at 0.3 m "
     "gives ~300 N per screw over 4 screws. Racking test of each side."),
    ("cleats", cleats_to_standoffs, "Two cover cleats: nylon standoffs", "None."),
    ("discs", one_disc, "Three bearing lands and the lip bearing: one 62 mm disc",
     "Lip pad 62 mm, was 70; pin bearing ~0.8 MPa against 40 allowed. Check the driven "
     "land's 3 mm overhang of its boss."),
    ("thrust", thrust_plates, "Thrust mount layers and cap: one bored plate x 3",
     "Inner bore closed by the bow frame face; ring retention as now."),
    ("wheel", handwheel, "Handwheel discs both 92 mm", "None; 4 mm larger hub."),
    ("ears", wide_ears, "Neck ears 51 mm wide, so no part is under 1 x 2 in",
     "Ears reach |z| = 80 mm, 60 mm clear of the neck; drip path unchanged."),
]


def lean():
    out = baseline()
    for key, step, *_ in CHANGES:
        step(out)
        out.applied.append(key)
    return out


def board(lean):
    """Both runners and the stretcher bridge from one bought 1 x 8 in board (19 mm)."""
    _drop(lean, "Idle runner", "Drive runner", "Stretcher bridge")
    lean.bought.append("board")


BOARD = ("board", board, "Runners and stretcher from one 1 x 8 in x 6 ft board; the rest "
         "nests on ONE 24 x 48 panel (actual profiles, CNC)",
         "19 mm, not 18: bridge keepers 1 mm higher. Pays only while the board costs under "
         "half a panel ($31.46); hand cutting still needs two panels.")


def with_board(lean_list):
    out = Lean(list(lean_list.parts), list(lean_list.bought), list(lean_list.applied))
    board(out)
    out.applied.append("board")
    return out


# 12 mm for lightly loaded parts, per-profile route only (no 12 mm on the 18 mm sheet).
# SendCutSend's 12 mm price is unquoted: assume the 9 mm law with its area term x 4/3.
TWELVE = ("Landing bridge", "Stretcher bridge", "Handwheel 1", "Handwheel 2")
TWELVE_AREA = 4 / 3


def twelve_mm(lean_list, law=LAW):
    """USD saved by one 12 mm ply instead of two 9 mm plies on the TWELVE parts.

    Landing bridge: ~20 N of receiver at the middle of its 262 mm bay, M = 1.3 N m on
    220 x 12 mm (S = 5,280 mm3): 0.25 MPa against plywood's 15 sustained. The stretcher and
    handwheel discs carry clamp and hand loads only; plan racking is in the plates' plane."""
    k, a, c = law
    heavy = (k, a * TWELVE_AREA, c)
    groups = {}
    for p in lean_list.parts:
        if p.name in TWELVE:
            groups.setdefault(_key(p.poly), [p.poly, 0])[1] += 1
    return round(sum(scs_file(g, 2 * n, law) - scs_file(g, n, heavy)
                     for g, n in groups.values()), 2)


# ---- prices and counts ----------------------------------------------------------------

def factor(q):
    if q <= 1:
        return 1.0
    for (q0, f0), (q1, f1) in itertools.pairwise(QTY):
        if q <= q1:
            return f0 + (q - q0) / (q1 - q0) * (f1 - f0)
    return QTY[-1][1]


def cut_m(poly):
    return sum(r.length for r in (poly.exterior, *poly.interiors)) / 1000


def one_off(poly, law=LAW):
    k, a, c = law
    return max(FLOOR, k + a * poly.area / 100 + c * cut_m(poly))


def scs_file(poly, q, law=LAW):
    return q * factor(q) * one_off(poly, law)


def routable(poly):
    x0, y0, x1, y1 = poly.bounds
    w, h = sorted((x1 - x0, y1 - y0))
    return w >= MIN_PART[0] and h >= MIN_PART[1]


def scs_files(lean_list, law=LAW):
    """Group the 9 mm plies by identical profile. Unroutable plies go to two local blanks."""
    files, local = {}, 0
    for p in lean_list.parts:
        for poly, n in p.plies():
            if not routable(poly):
                local += n
                continue
            k = _key(poly)
            files.setdefault(k, [p.name, poly, 0])[2] += n
    rows = [(name, q, scs_file(poly, q, law)) for name, poly, q in files.values()]
    if local:
        rows.append(("Small-part blanks (local)", 2, scs_file(box(0, 0, 200, 150), 2, law)))
    return rows, local


def pieces(lean_list):
    return [stock.Piece(p.name if [q.name for q in lean_list.parts].count(p.name) == 1
                        else f"{p.name} {i}", "birch", p.poly, p.layers, 18.0 * p.layers)
            for i, p in enumerate(lean_list.parts, 1)]


def steps(lean_list, route):
    """Handling steps: each part placed, each extra ply bonded, each local cut, each bought
    item cut or placed (counted per piece: 4 stubs, 2 angles, 2 standoffs, 2 boards)."""
    n = 0
    for p in lean_list.parts:
        plies = p.plies() if route == "scs" else ((p.poly, p.layers),)
        total = sum(k for _, k in plies)
        n += 1 + total - 1
        if route == "scs":
            n += sum(k for poly, k in plies if not routable(poly))
        if " key" in p.name:
            n += 1      # planed to 8 mm
    each = {"dowel": 4 * 2, "angle": 2 * 2, "standoff": 2, "board": 3 * 2}
    return n + sum(each[b] for b in lean_list.bought)


def bought_usd(lean_list):
    return sum(BOUGHT[b][1] for b in lean_list.bought)


def pack(lean_list, stk, mode="net", res=2.0, step=90):
    parts = pieces(lean_list)
    lay = stock.pack("fork-lean", parts, stk, mode, res=res, step=step)
    return parts, lay


def shop_usd(parts, lay):
    cut = sum(cut_m(p.poly) * p.layers for p in parts)
    used = lay.sheets_used
    sheet = lay.stock.price / lay.stock.count
    return round(used * (sheet + SHOP["sheet_setup"]) + cut / SHOP["m_min"] / 60
                 * SHOP["rate_h"], 2), round(cut, 1)


def cheapest(lean_list, res=2.0, modes=("blank", "net")):
    """Fewest-dollar stock that holds the list: one half, two halves, the 5 x 5 ft."""
    tried, parts = [], []
    for stk in (SINGLE, HALF, BALTIC):
        for mode in modes:
            parts, lay = pack(lean_list, stk, mode, res)
            tried.append((stk.key, mode, lay.ok, len(lay.unplaced)))
            if lay.ok:
                return parts, lay, tried
    return parts, None, tried


def sheet_usd(lay):
    return round(lay.stock.price / lay.stock.count * lay.sheets_used, 2)


def yield_of(parts, lay):
    net = sum(p.poly.area * p.layers for p in parts)
    return round(net / (lay.sheets_used * lay.stock.width * lay.stock.height), 3)


# ---- the quoted baseline, fitted --------------------------------------------------------

def quote_polys():
    """Each quoted file's profile, as `fork_travel.profiles` drew it, from the model."""
    blanks, done = ft.build(finished=False), ft.build()
    left, out = list(blanks.panels), {}
    for i, (name, _) in enumerate(ft.FILES, start=1):
        p = next(j for j in left if j.name == ("front key" if i == 32 else name))
        left.remove(p)
        if i in (5, 11, 27, 30, 31):
            left.remove(next(j for j in left if j.name == name))
        if i == 6:
            left.remove(next(j for j in left if j.name == "Thrust case"))
        if i == 32:
            left = [j for j in left if not j.name.endswith(" key")]
        out[f"F{i:02}"] = box(0, 0, 42, 37) if i == 31 else stock.piece_of(name, p).poly
    out["F33"] = box(0, 0, 200, 150)
    out |= {"F34": box(0, 0, 473, 184).buffer(-12).buffer(12), "F35": box(0, 0, 471, 94),
            "F36": box(0, 0, 471, 106), "F37": box(0, 0, 117, 180)}
    for i, rib in enumerate((p for p in done.panels if p.name == "Rib backing"), 38):
        out[f"F{i}"] = _origin(rib.poly)
    return out


def quotes():
    with QUOTES.open() as fh:
        return list(csv.DictReader(fh))


def fit_law(rows, polys):
    """Relative least squares of one-off price on (1, net cm2, cut m): each quote's
    subtotal / (qty x factor(qty)), parts at the $4 floor and the acrylic left out."""
    X, y = [], []
    for r in rows:
        if not r["subtotal_USD"] or "acrylic" in r["SendCutSend material"]:
            continue
        q = int(r["qty quoted"])
        p1 = float(r["subtotal_USD"]) / q / factor(q)
        if p1 < FLOOR + 0.6:
            continue
        g = polys[r["profile_id"]]
        X.append([1.0, g.area / 100, cut_m(g)])
        y.append(p1)
    X, y = np.array(X), np.array(y)
    c, *_ = np.linalg.lstsq(X / y[:, None], np.ones_like(y), rcond=None)
    err = X @ c / y - 1
    return tuple(float(v) for v in c), float(np.sqrt((err**2).mean())), float(abs(err).max())


def drivers(rows, polys, law=LAW):
    """Each quoted file: subtotal, its law split and the small-batch premium over 10 off."""
    out = []
    for r in rows:
        q, sub = int(r["qty quoted"]), float(r["subtotal_USD"] or 0)
        g = polys[r["profile_id"]]
        acrylic = "acrylic" in r["SendCutSend material"]
        row = {"file": r["profile_id"], "part": r["part"], "qty": q, "usd": sub,
               "net_cm2": round(g.area / 100, 1), "cut_m": round(cut_m(g), 2)}
        if sub and not acrylic:
            k, a, c = law
            p1 = one_off(g, law)
            scale = q * factor(q)
            row |= {"area_usd": round(scale * a * g.area / 100, 2),
                    "cut_usd": round(scale * c * cut_m(g), 2),
                    "fixed_usd": round(scale * max(k, FLOOR - a * g.area / 100
                                                   - c * cut_m(g)), 2),
                    "premium_usd": round(sub - q * factor(10) * p1, 2),
                    "law_usd": round(scale * p1, 2)}
        out.append(row)
    return out


GROUPS = {
    "Tray ribs (4 plies)": ("F16", "F17", "F38", "F39"),
    "Runners": ("F19", "F20"),
    "Hinge tower + bow frame": ("F03", "F04"),
    "Small parts (<= 110 mm, 13 files)": ("F05", "F06", "F07", "F08", "F09", "F10", "F11",
                                          "F12", "F13", "F27", "F28", "F29", "F33"),
    "Acrylic guard": ("F34", "F35", "F36", "F37"),
    "Bridges": ("F21", "F22"),
    "Tray crosspieces (V, heel, blade)": ("F14", "F15", "F18"),
    "Soles": ("F23", "F24"),
    "Links (X-K, lower bell)": ("F01", "F02"),
}


# ---- outputs ------------------------------------------------------------------------------

def dxf(lay, folder):
    """One file a sheet: the sheet outline on SHEET (not cut), every contour on CUT."""
    paths = []
    for s in range(lay.sheets_used):
        doc = ezdxf.new("R2010", units=4)
        doc.layers.add("SHEET", color=8)
        doc.layers.add("CUT", color=7)
        msp = doc.modelspace()
        msp.add_lwpolyline([(0, 0), (lay.stock.width, 0), (lay.stock.width, lay.stock.height),
                            (0, lay.stock.height)], close=True, dxfattribs={"layer": "SHEET"})
        for p in (q for q in lay.placed if q.sheet == s):
            for ring in (p.poly.exterior, *p.poly.interiors):
                msp.add_lwpolyline(list(ring.coords)[:-1], close=True,
                                   dxfattribs={"layer": "CUT"})
        path = folder / f"sheet-{s+1}.dxf"
        doc.saveas(path)
        paths.append(path)
    return paths


def route_costs(lean_list, res=2.0):
    rows, local = scs_files(lean_list)
    parts, lay, _ = cheapest(lean_list, res)
    assert lay is not None
    shop, cut = shop_usd(parts, lay)
    hand = lay if lay.mode == "blank" else cheapest(lean_list, res, ("blank",))[1]
    return {"scs_usd": round(sum(r[2] for r in rows) + bought_usd(lean_list), 2),
            "scs_files": len(rows),
            "diy_hand_usd": round(sheet_usd(hand) + bought_usd(lean_list), 2),
            "diy_mode": lay.mode,
            "scs_plies": sum(r[1] for r in rows), "local_plies": local,
            "diy_usd": round(sheet_usd(lay) + bought_usd(lean_list), 2),
            "diy_stock": f"{lay.sheets_used} x {lay.stock.label.split(' ', 2)[-1]}",
            "shop_usd": round(shop + bought_usd(lean_list), 2), "cut_m": cut,
            "pieces": sum(p.layers for p in parts), "parts": len(lean_list.parts),
            "profiles": len({_key(p.poly) for p in lean_list.parts}),
            "steps_18": steps(lean_list, "18"), "steps_scs": steps(lean_list, "scs"),
            "bought_usd": bought_usd(lean_list)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--res", type=float, default=2.0)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    rows, polys = quotes(), quote_polys()
    law, rms, worst = fit_law(rows, polys)
    drv = drivers(rows, polys, law)
    groups = {g: round(sum(d["usd"] for d in drv if d["file"] in ids), 2)
              for g, ids in GROUPS.items()}
    # Each change in order, every route priced after it.
    cur, res4 = baseline(), max(a.res, 4.0)
    ladder = [{"change": "baseline", **route_costs(cur, res4)}]
    for key, step, text, risk in CHANGES:
        step(cur)
        cur.applied.append(key)
        ladder.append({"change": key, "what": text, "risk": risk, **route_costs(cur, res4)})
    for prev, row in itertools.pairwise(ladder):
        row["saves"] = {k: round(prev[k] - row[k], 2) for k in
                        ("scs_usd", "shop_usd", "diy_usd", "pieces", "steps_18", "steps_scs")}
    final, boarded = cur, with_board(cur)
    step = {"change": "board", "what": BOARD[2], "risk": BOARD[3],
            **route_costs(boarded, a.res)}
    step["saves"] = {k: round(ladder[-1][k] - step[k], 2) for k in ladder[-1]["saves"]}
    ladder.append(step)
    nests = {}
    for label, lst in (("lean", final), ("lean+board", boarded)):
        for stk in (SINGLE, HALF, BALTIC):
            for mode in ("blank", "net"):
                parts, lay = pack(lst, stk, mode, a.res)
                nests[f"{label}/{stk.key}/{mode}"] = {
                    "ok": lay.ok, "sheets": lay.sheets_used, "unplaced": len(lay.unplaced),
                    **({"yield": yield_of(parts, lay), "sheet_usd": sheet_usd(lay),
                        "errors": len(stock.validate(lay, parts))} if lay.ok else {})}
    # The vendor layout: actual profiles nested, on two half panels and on one 5 x 5 ft.
    files = []
    for lst, stk, sub in ((final, HALF, "half"), (final, BALTIC, "5x5"),
                          (boarded, SINGLE, "one-half")):
        parts, lay = pack(lst, stk, "net", a.res)
        errs = stock.validate(lay, parts)
        if not lay.ok or errs:
            raise SystemExit(f"{stk.key}: {lay.unplaced or errs[:3]}")
        folder = a.out / sub
        folder.mkdir(exist_ok=True)
        files += [str(p) for p in dxf(lay, folder)]
        (folder / "layout.svg").write_text(stock.svg(
            lay, parts, f"18 mm birch, {lay.sheets_used} x {stk.label.split(' ', 2)[-1]}, "
            f"{len(parts)} parts, yield {yield_of(parts, lay):.0%}"))
        files.append(str(folder / "layout.svg"))
    with (a.out / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["part", "layers_18mm", "width_mm", "height_mm", "net_cm2", "cut_m", "note"])
        for p in final.parts:
            x0, y0, x1, y1 = p.poly.bounds
            w.writerow([p.name, p.layers, round(x1-x0, 1), round(y1-y0, 1),
                        round(p.poly.area/100, 1), round(cut_m(p.poly), 3), p.note])
    report = {"law": {"fixed_usd": round(law[0], 3), "usd_cm2": round(law[1], 4),
                      "usd_m_cut": round(law[2], 2), "rms": round(rms, 3),
                      "max_err": round(worst, 3), "qty_factor": QTY, "floor": FLOOR},
              "quoted_usd": round(sum(d["usd"] for d in drv), 2), "groups": groups,
              "drivers": sorted(drv, key=lambda d: -d["usd"]), "ladder": ladder,
              "twelve_mm_scs_saves": twelve_mm(final), "nests": nests, "shop": SHOP,
              "bought": {k: BOUGHT[k] for k in boarded.bought}, "files": files}
    (a.out / "lean.json").write_text(json.dumps(report, indent=1))
    print(json.dumps({k: report[k] for k in ("law", "quoted_usd", "groups")}, indent=1))
    for r in ladder:
        print(r["change"], {k: r[k] for k in ("scs_usd", "scs_files", "scs_plies", "shop_usd",
                                              "diy_usd", "diy_hand_usd", "diy_stock",
                                              "pieces", "profiles", "steps_18", "steps_scs",
                                              "cut_m")}, r.get("saves"))
    print("12 mm saves on the per-profile route", report["twelve_mm_scs_saves"])
    for k, v in nests.items():
        print(k, v)
    print("files:", *files, sep="\n")


if __name__ == "__main__":
    main()
