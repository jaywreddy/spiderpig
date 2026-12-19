"""Cut the pourer studies' wood from 18 mm sheet: which stock holds a design?

Every wood panel of `cradle_forms.build(key)` becomes 18 mm layers. A rectangular
prism is turned so its thinnest side is the stacking direction (a 262 mm cross box
skin 18 mm thick is one 108 x 262 board, not fifteen sheets); any other profile is
cut as drawn and stacked `ceil(t / 18)` deep (a 36 mm rear Lined V is two layers).

Packing is first fit, largest first, over a raster of the sheet: each piece's cells
are those within kerf/2 plus a cell's half diagonal of it, so two disjoint masks keep
the true outlines at least a kerf apart and inside the trimmed edge. `validate`
then checks the placed polygons exactly with shapely. Two shapes per piece:
"blank", its convex hull with its own interior cutouts open to smaller parts (saw
cuts plus a plunge), and "net", the actual profile nested in other parts' bays.

`python -m spiderpig.cradle_forms_stock [keys]` writes build/forms/stock/<key>.svg
and summary.json.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.signal import fftconvolve
from shapely import Polygon, STRtree, box, contains_xy, normalize, set_precision
from shapely.affinity import rotate, scale, translate

from spiderpig import cradle_forms as forms

OUT = forms.OUT / "stock"
LAYER = 18.0
THICK_TOL = 1.0     # a prism this much over n layers still takes n
RECT_FILL = 0.98    # area over its oriented envelope: a rectangular prism


@dataclass(frozen=True)
class Stock:
    key: str
    label: str
    width: float
    height: float
    count: int
    price: float


STOCKS = (
    Stock("half", "2 x 609.6 x 1219.2 birch", 609.6, 1219.2, 2, 62.92),
    Stock("baltic", "1 x 1524 x 1524 Baltic birch", 1524.0, 1524.0, 1, 95.0),
)
MODES = ("blank", "net")


@dataclass(frozen=True)
class Piece:
    name: str
    material: str
    poly: Polygon       # the cut profile, at the origin
    layers: int         # identical copies stacked for the part
    nominal: float      # the model's thickness along the stack
    note: str = ""

    @property
    def built(self):
        return self.layers * LAYER


def _at_origin(g):
    x, y, *_ = g.bounds
    return translate(g, -x, -y)


def _rect_dims(poly):
    env = poly.oriented_envelope
    if poly.area < RECT_FILL * env.area:
        return None
    c = np.array(env.exterior.coords)
    return tuple(float(np.hypot(*(c[i+1] - c[i]))) for i in (0, 1))


def _layers(t):
    return max(1, math.ceil((t - THICK_TOL) / LAYER))


def piece_of(name, panel):
    """One model panel as 18 mm stock: profile, layer count, how it was turned."""
    t = panel.hi - panel.lo
    dims = _rect_dims(panel.poly)
    if dims is None:
        n = _layers(t)
        note = "" if abs(n*LAYER - t) <= THICK_TOL else f"{t:g} mm built {n*LAYER:g}"
        return Piece(name, panel.material, _at_origin(panel.poly), n, t, note)
    sides = [*dims, t]
    i = min(range(3), key=lambda k: (_layers(sides[k]) * math.prod(sides[:k] + sides[k+1:]),
                                     k != 2))
    a, b = sides[:i] + sides[i+1:]
    n = _layers(sides[i])
    note = "" if i == 2 else f"turned: {sides[0]:.0f} x {sides[1]:.0f} x {t:.0f} prism"
    if abs(n*LAYER - sides[i]) > THICK_TOL:
        note = (note + "; " if note else "") + f"{sides[i]:g} mm built {n*LAYER:g}"
    return Piece(name, panel.material, box(0, 0, a, b), n, sides[i], note)


def pieces(model):
    """Every wood panel, numbered when a name repeats."""
    seen: dict[str, int] = {}
    total = {p.name: sum(q.name == p.name for q in model.panels) for p in model.panels}
    out = []
    for p in model.panels:
        seen[p.name] = seen.get(p.name, 0) + 1
        name = p.name if total[p.name] == 1 else f"{p.name} {seen[p.name]}"
        out.append(piece_of(name, p))
    return out


def outline(piece, mode):
    """`blank`: the hull, the part's own cutouts left open; `net`: the profile."""
    if mode == "net":
        return piece.poly
    hull = piece.poly.convex_hull
    return Polygon(hull.exterior.coords, [r.coords for r in piece.poly.interiors])


@dataclass
class Placed:
    name: str
    layer: int
    material: str
    sheet: int
    poly: Polygon


@dataclass
class Layout:
    key: str
    stock: Stock
    mode: str
    kerf: float
    trim: float
    placed: list[Placed] = field(default_factory=list)
    unplaced: list[str] = field(default_factory=list)

    @property
    def ok(self):
        return not self.unplaced

    @property
    def sheets_used(self):
        return len({p.sheet for p in self.placed})

    def usable(self):
        s, e = self.stock, self.trim
        return box(e, e, s.width - e, s.height - e)


class _Sheet:
    """Occupancy raster: a cell is taken if a placed part's kerf/2 zone may touch it."""

    def __init__(self, stock, kerf, trim, res):
        self.res, self.d = res, kerf / 2
        self.x0 = trim - self.d - res
        nx = math.ceil((stock.width - 2*self.x0) / res)
        ny = math.ceil((stock.height - 2*self.x0) / res)
        zone = box(trim, trim, stock.width - trim, stock.height - trim).buffer(self.d)
        gx, gy = np.meshgrid(self.x0 + res*np.arange(nx+1), self.x0 + res*np.arange(ny+1))
        inside = contains_xy(zone.buffer(1e-9), gx, gy)
        corner_ok = inside[:-1, :-1] & inside[1:, :-1] & inside[:-1, 1:] & inside[1:, 1:]
        self.occ = (~corner_ok).astype(np.float32)


def _mask(g, d, res):
    """Cells whose centre is within d + half a diagonal of g; g at the origin."""
    pad = math.ceil((d + res) / res)
    w, h = g.bounds[2], g.bounds[3]
    nx, ny = math.ceil(w / res) + 2*pad, math.ceil(h / res) + 2*pad
    cx = (np.arange(nx) + 0.5 - pad) * res
    cy = (np.arange(ny) + 0.5 - pad) * res
    gx, gy = np.meshgrid(cx, cy)
    return contains_xy(g.buffer(d + res*math.sqrt(0.5), quad_segs=4), gx, gy), pad


def orientations(g, step):
    """Rotations by `step` degrees and their mirror images, duplicates dropped."""
    seen, out = set(), []
    for mirror in (False, True):
        base = scale(g, -1, 1, origin=(0, 0)) if mirror else g
        for deg in np.arange(0, 360, step):
            o = _at_origin(rotate(base, float(deg), origin=(0, 0)))
            k = normalize(set_precision(o, 0.5)).wkb
            if k not in seen:
                seen.add(k)
                out.append(o)
    return out


def pack(key, parts, stock, mode="net", kerf=4.0, trim=6.0, res=2.0, step=90):
    """First fit, largest first; within a sheet the lowest top edge, then leftmost."""
    lay = Layout(key, stock, mode, kerf, trim)
    sheets = [_Sheet(stock, kerf, trim, res) for _ in range(stock.count)]
    jobs = [(p, i) for p in parts for i in range(p.layers)]
    jobs.sort(key=lambda j: -outline(j[0], mode).area)
    cache: dict[str, list] = {}
    for p, layer in jobs:
        if p.name not in cache:
            cache[p.name] = [(o, *_mask(o, kerf/2, res))
                             for o in orientations(outline(p, mode), step)]
        for s, sheet in enumerate(sheets):
            best = None
            for o, m, pad in cache[p.name]:
                if m.shape[0] > sheet.occ.shape[0] or m.shape[1] > sheet.occ.shape[1]:
                    continue
                hit = fftconvolve(sheet.occ, m[::-1, ::-1].astype(np.float32), mode="valid")
                free = np.argwhere(hit < 0.5)
                if not len(free):
                    continue
                tops = free[:, 0] + m.shape[0]
                j = np.lexsort((free[:, 1], tops))[0]
                score = (tops[j], free[j, 1])
                if best is None or score < best[0]:
                    best = (score, o, m, pad, *free[j])
            if best is None:
                continue
            _, o, m, pad, py, px = best
            sheet.occ[py:py+m.shape[0], px:px+m.shape[1]] += m
            at = translate(o, sheet.x0 + (px + pad)*res, sheet.x0 + (py + pad)*res)
            lay.placed.append(Placed(p.name, layer, p.material, s, at))
            break
        else:
            lay.unplaced.append(f"{p.name} [{layer+1}/{p.layers}]")
    return lay


def validate(lay, parts=None):
    """Exact checks: inside the trim, a kerf apart on a sheet, each cut is its piece."""
    errors = []
    usable = lay.usable()
    for p in lay.placed:
        if not p.poly.is_valid:
            errors.append(f"{p.name}: invalid polygon")
        if not usable.covers(p.poly):
            errors.append(f"{p.name}: outside the trimmed sheet {p.sheet}")
        if not 0 <= p.sheet < lay.stock.count:
            errors.append(f"{p.name}: sheet {p.sheet} of {lay.stock.count}")
    for s in {p.sheet for p in lay.placed}:
        on = [p for p in lay.placed if p.sheet == s]
        tree = STRtree([p.poly for p in on])
        a, b = tree.query([p.poly for p in on], predicate="dwithin",
                          distance=lay.kerf - 1e-6)
        for i, j in zip(a, b, strict=True):
            if i < j:
                gap = on[i].poly.distance(on[j].poly)
                errors.append(f"sheet {s}: {on[i].name} and {on[j].name} {gap:.2f} mm apart")
    if parts is not None:
        want = {(p.name, i): outline(p, lay.mode).area for p in parts for i in range(p.layers)}
        got = {(p.name, p.layer): p.poly.area for p in lay.placed}
        missing = set(want) - set(got) - {_unplaced_key(u) for u in lay.unplaced}
        errors += [f"{n} [{i+1}] missing" for n, i in sorted(missing)]
        errors += [f"{k[0]}: area {got[k]:.0f} != {want[k]:.0f}" for k in got
                   if k in want and abs(got[k] - want[k]) > 1e-3 * want[k]]
    return errors


def _unplaced_key(text):
    name, n = text.rsplit(" [", 1)
    return name, int(n.split("/")[0]) - 1


def plan(key, kerf=4.0, trim=6.0, res=2.0, step=90, model=None):
    """The cheapest stock that holds the design, and every layout tried on the way."""
    parts = pieces(model or forms.build(key))
    tried = []
    for stock in STOCKS:
        for mode in MODES:
            lay = pack(key, parts, stock, mode, kerf, trim, res, step)
            tried.append(lay)
            if lay.ok:
                return parts, lay, tried
    return parts, None, tried


COLOURS = {"birch": "#e8cf9f", "walnut": "#9a6a45"}


def svg(lay, parts, label=""):
    s, gap = lay.stock, 60
    width = lay.stock.count * (s.width + gap) - gap
    head = 70
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-20 -{head} {width+40} '
           f'{s.height+head+20}" width="{(width+40)/3:.0f}" '
           f'height="{(s.height+head+20)/3:.0f}" font-family="sans-serif">',
           f'<text x="0" y="-38" font-size="26">{label}</text>']
    layers = {p.name: p.layers for p in parts}
    for k in range(s.count):
        dx = k * (s.width + gap)
        out.append(f'<g transform="translate({dx},0) scale(1,-1) translate(0,{-s.height})">'
                   f'<rect width="{s.width}" height="{s.height}" fill="#faf7f0" stroke="#333"/>'
                   f'<rect x="{lay.trim}" y="{lay.trim}" width="{s.width-2*lay.trim}" '
                   f'height="{s.height-2*lay.trim}" fill="none" stroke="#bbb" '
                   'stroke-dasharray="6 4"/>')
        labels = []
        for p in (q for q in lay.placed if q.sheet == k):
            d = " ".join("M" + " L".join(f"{x:.1f},{y:.1f}" for x, y in r.coords) + "Z"
                         for r in [p.poly.exterior, *p.poly.interiors])
            out.append(f'<path d="{d}" fill="{COLOURS.get(p.material, "#ccc")}" '
                       'fill-rule="evenodd" stroke="#222" stroke-width="1"/>')
            c = p.poly.representative_point()
            tag = p.name + (f" {p.layer+1}/{layers[p.name]}" if layers[p.name] > 1 else "")
            labels.append((c.x, s.height - c.y, tag))
        out.append("</g>")
        out += [f'<text x="{dx+x:.0f}" y="{y:.0f}" font-size="13" text-anchor="middle">'
                f'{t}</text>' for x, y, t in labels]
    out.append("</svg>")
    return "\n".join(out)


def summary(key, parts, lay, tried):
    net = sum(p.poly.area * p.layers for p in parts) / 1e6
    row = {"key": key, "pieces": sum(p.layers for p in parts), "net_m2": round(net, 3),
           "tried": [{"stock": t.stock.key, "mode": t.mode, "ok": t.ok,
                      "unplaced": t.unplaced} for t in tried],
           "turned": {p.name: p.note for p in parts if p.note}}
    if lay:
        area = lay.stock.count * lay.stock.width * lay.stock.height / 1e6
        row |= {"stock": lay.stock.label, "mode": lay.mode, "price": lay.stock.price,
                "sheets_used": lay.sheets_used, "yield": round(net / area, 3)}
    return row


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("keys", nargs="*", default=["crescent", "relay"],
                    help=f"of {', '.join(forms.OPTIONS)}")
    ap.add_argument("--kerf", type=float, default=4.0, help="clear gap between cuts, mm")
    ap.add_argument("--trim", type=float, default=6.0, help="edge trim, mm")
    ap.add_argument("--res", type=float, default=2.0, help="packing raster, mm")
    ap.add_argument("--step", type=float, default=90, help="rotation step, degrees")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    rows = []
    for key in a.keys:
        parts, lay, tried = plan(key, a.kerf, a.trim, a.res, a.step)
        row = summary(key, parts, lay, tried)
        rows.append(row)
        for t in tried:
            errs = validate(t, parts)
            if errs:
                raise SystemExit(f"{key}/{t.stock.key}/{t.mode}: " + "; ".join(errs[:5]))
        show = lay or tried[-1]
        verdict = (f"{show.stock.label}, {show.mode} shapes, {show.sheets_used} used, "
                   f"${show.stock.price:.2f}, yield {row.get('yield', 0):.0%}" if lay
                   else f"does not fit; {len(show.unplaced)} unplaced on {show.stock.label}")
        (a.out / f"{key}.svg").write_text(svg(show, parts, f"{key}: {verdict}"))
        print(f"{key:10} {row['pieces']:3} cuts  {row['net_m2']:.3f} m2 net  {verdict}")
        for t in tried:
            if not t.ok:
                print(f"{'':12}{t.stock.key}/{t.mode}: {len(t.unplaced)} left "
                      f"({', '.join(t.unplaced[:4])}{' ...' if len(t.unplaced) > 4 else ''})")
        for name, note in row["turned"].items():
            print(f"{'':12}{name}: {note}")
    (a.out / "summary.json").write_text(json.dumps(rows, indent=1))
    print(f"wrote {a.out}/")


if __name__ == "__main__":
    main()
