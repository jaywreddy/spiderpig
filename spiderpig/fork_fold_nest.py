"""Fold: pack every copy of a Fork cut list on two 24 x 48 in panels with sparrow.

A stronger search than `fork_merged_nest`'s raster bottom-left fill, under the very same
rules: its `PANEL`, `LADDER` / `FLOOR` (trim, gap), grain locks and turns (`pieces`), and
its `nest_faults` as the only judge. `solve(v)` returns a `fork_merged_nest.Nest`
(mode "sparrow"), so `stats`, `csv_rows`, `panel_svg`, `render` and `write`'s pieces all
take it as they take theirs.

Method:

1. One strip holding every piece and a seam (sparrow, the state-of-the-art strip packer of
   Gardeyn and Wauters, through its Python binding spyrrow). Its `min_items_separation`
   is the gap, held off the strip's edges too, so the strip is the panel's trimmed field
   widened by the gap on every side (`_frame`; both `EPS` over). The seam
   (`_Packer.seam`) is a Z: a bar no piece can pass, an arm along the bottom edge one
   panel long to its left and one along the top edge to its right. The strip can be no
   shorter than two panels, and is exactly that only when the bar stands at one panel's
   length and every piece is within its panel, so sparrow's own objective splits the
   panels. (A plain bar was tried: sparrow parks it at an end. A plain strip cut at one
   panel's length loses the pieces across the cut and re-packs half the list.)
2. The strip is read as the two panels (`_split`, the arm's band taken out); a piece
   outside both, and while a panel runs over its rightmost pieces (it stays packed
   without them), go first into any free room on either panel, holes and concavities
   included (the raster free-position search of `fork_merged_nest`, its exact slides,
   then `_Panel.ok`), else into the other panel, re-packed with them.
3. Time left re-packs the shorter panel alone, kept when shorter: panel 2's offcut, as
   `fork_merged_nest` prefers.

The rung: `rules=None` takes the floor first on half the time; if every piece fits, each
looser rung in turn on half the time left while it still fits, the loosest fit kept (as
`fork_merged_nest` climbs `LADDER`); if not, the floor again from another seed. A
(trim, gap) pins one rung.

Determinism: sparrow is seeded (`SEED`), but a timed search depends on the machine's speed,
so the result is stored, keyed on every outline, quantity, rule and this method
(`store_key`), in `SPIDERPIG_FOLD_NEST_STORE` (default `~/.cache/spiderpig/fork-fold-nest`,
`off` stores nothing); `solve` returns the stored nest while it passes `nest_faults`. Pass
`store=` a folder to keep it with a design (e.g. beside its nest.csv).

Dependency: spyrrow (PyPI, prebuilt Rust wheels; github.com/PaulDL-RS/spyrrow) is needed
only to search, so it is not a project dependency. Run a search with it added for one command:

    uv run --with spyrrow==0.10.0 python -m spiderpig.fork_fold_nest --trial --seconds 120

A stored nest loads without it. `trial(v)` is the development stand-in while Fold's final
parametric geometry is underway: the merged list with slimmer runners, shorter bridges,
smaller posts and shield and no receiver pad (`TRIAL`); never a cutting file.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from types import SimpleNamespace

from shapely import Polygon
from shapely.affinity import rotate, scale, translate

from spiderpig import fork_merged_nest as N

VERSION = 1                      # bump when the method changes (the store key holds it)
SEED = 20261214
SPYRROW = "0.10.0"               # the version the method was measured with
EPS = 0.05                       # mm over the gap: sparrow's f32 placements, ring chords
JOINT_SHARE = 0.55               # of a rung's time: the joint strip
REPAIR_S = 8.0                   # least seconds for a re-pack
OVER = 0.08                      # a re-pack this much over a panel's length is kept
SEAM = "~seam"                   # the Z between the panels in the joint strip
SEAM_T = 1.0                     # its thickness (mm)


@dataclass
class FoldNest(N.Nest):
    """A `fork_merged_nest.Nest` and what the search found: `info` (each rung tried),
    `seconds` (the search's budget), `broken` (`nest_faults` of a rung that broke the
    rules: a bug, never returned)."""
    info: dict = field(default_factory=dict)
    seconds: float = 0.0
    broken: list = field(default_factory=list)


# ---- the trial stand-in ------------------------------------------------------------------

TRIAL = {
    "runner": 0.78,              # runners' width (the short side) scaled
    "bridge": 0.86,              # bridges' length (the long side) scaled
    "post": 0.88,                # post-inner and tower-inner, both sides scaled
    "shield": 0.85,              # the screw shield, both sides scaled
    "receiver_pad": False,       # keep the receiver pad
    "rest": 1.0,                 # every other part, both sides scaled (a benchmark knob)
}


def _scaled(poly, sx, sy):
    """Scaled about its box's centre."""
    x0, y0, x1, y1 = poly.bounds
    return scale(poly, sx, sy, origin=((x0 + x1) / 2, (y0 + y1) / 2))


def trial(v, **over):
    """The merged cut list downsized as `TRIAL` (or `over`) says: a stand-in for Fold's
    final geometry to develop the nest on. Profiles and pockets only."""
    t = {**TRIAL, **over}
    out = []
    for p in N.profiles_of(v):
        if p.key == "receiver-pad" and not t["receiver_pad"]:
            continue
        x0, y0, x1, y1 = p.poly.bounds
        long_x = (x1 - x0) >= (y1 - y0)
        g = p.poly
        if p.key in ("runner-a", "runner-b"):          # the short side
            g = _scaled(g, 1.0, t["runner"]) if long_x else _scaled(g, t["runner"], 1.0)
        elif p.key == "bridge":                         # the long side
            g = _scaled(g, t["bridge"], 1.0) if long_x else _scaled(g, 1.0, t["bridge"])
        elif p.key in ("post-inner", "tower-inner"):
            g = _scaled(g, t["post"], t["post"])
        elif p.key == "shield":
            g = _scaled(g, t["shield"], t["shield"])
        elif t["rest"] != 1.0:
            g = _scaled(g, t["rest"], t["rest"])
        out.append(replace(p, poly=g) if g is not p.poly else p)
    keys = {p.key for p in out}
    pockets = {k: x for k, x in getattr(v, "pockets", {}).items() if k in keys}
    return SimpleNamespace(profiles=out, pockets=pockets, trial=t)


# ---- sparrow -----------------------------------------------------------------------------

def _spyrrow():
    try:
        import spyrrow  # pyright: ignore[reportMissingImports]
    except ImportError as e:                       # pragma: no cover - environment
        raise RuntimeError(
            "fork_fold_nest needs spyrrow to search (no stored nest for these profiles): "
            f"uv run --with spyrrow=={SPYRROW} python ...") from e
    return spyrrow


def _frame(trim, gap):
    """(strip height, one panel's strip length, the strip's origin on the panel, the
    separation). Sparrow keeps `sep` (the gap and `EPS`) between pieces and off the strip's
    edges, which lie a gap outside the trim: every piece is `EPS` inside the trim, the
    margin sparrow's f32 placements need."""
    sep = gap + EPS
    return (N.PANEL[1] - 2 * trim + 2 * gap, N.PANEL[0] - 2 * trim + 2 * gap, trim - gap, sep)


class _Packer:
    """One rung's sparrow runs. Items are profiles (exterior only: sparrow nests nothing
    in a hole) with their allowed turns; placements come back per copy."""

    def __init__(self, polys, turns, trim, gap, workers):
        self.sp = _spyrrow()
        self.polys, self.turns = polys, turns
        self.H, self.L, self.off, self.sep = _frame(trim, gap)
        self.workers = workers
        self.runs = 0

    def _instance(self, counts, name, height):
        items = [self.sp.Item(k, list(Polygon(self.polys[k].exterior).exterior.coords)[:-1],
                              n, list(self.turns[k]))
                 for k, n in sorted(counts.items()) if n]
        return self.sp.StripPackingInstance(name, height, items)

    def seam(self):
        """The Z between the two panels in one strip: a bar as tall as the strip less a gap
        at each end (no piece passes it), an arm along the bottom edge leftwards and one
        along the top edge rightwards, each a panel's length. The strip is then at least
        two panels long, and exactly that only with the bar at one panel's length and every
        piece within its panel: sparrow's own objective splits the panels. The strip is
        the arm's band (`SEAM_T` and a gap) taller; it is taken out again (`_split`)."""
        t, a = SEAM_T, self.L - self.sep
        h = self.H + t + self.sep - 2 * self.sep - 0.02
        self.polys[SEAM] = Polygon([(0, 0), (a + t, 0), (a + t, h - t), (2 * a + t, h - t),
                                    (2 * a + t, h), (a, h), (a, t), (0, t)])
        self.turns[SEAM] = (0.0,)
        return self.H + t + self.sep

    def _config(self, seconds, seed):
        s = max(round(seconds), 1)
        return self.sp.StripPackingConfig(
            early_termination=True, total_computation_time=None,
            exploration_time=max(int(s * 0.8), 1),
            compression_time=max(s - int(s * 0.8), 1), min_items_separation=self.sep,
            num_workers=self.workers, seed=seed)

    def pack(self, counts, seconds, seed, height=None):
        """Sparrow on `counts` ({key: n}): (instance, solution, [(key, turn, dx, dy)])
        with dx, dy in strip coordinates (the turn about the profile's origin first)."""
        inst = self._instance(counts, f"fold{self.runs}", height or self.H)
        sol = inst.solve(self._config(seconds, seed))
        self.runs += 1
        return inst, sol, [(pi.id, self.snap(pi.id, pi.rotation), *pi.translation)
                           for pi in sol.placed_items]

    def snap(self, key, angle):
        a = angle % 360.0
        return min(self.turns[key], key=lambda t: abs((a - t + 180.0) % 360.0 - 180.0))

    def poly(self, key, turn, dx, dy):
        """The piece on the panel."""
        return translate(rotate(self.polys[key], turn, origin=(0, 0)),
                         dx + self.off, dy + self.off)


def _width(places, packer):
    """A panel's strip width as its pieces stand (the far separation included)."""
    return max((packer.poly(*p).bounds[2] - packer.off for p in places), default=0.0) \
        + packer.sep


def _counts(places):
    out: dict[str, int] = {}
    for p in places:
        out[p[0]] = out.get(p[0], 0) + 1
    return out


def _right_first(places, packer):
    return sorted(places, key=lambda p: (-packer.poly(*p).bounds[2], p[0]))


def _inside(p, pk):
    x0, y0, x1, y1 = pk.poly(*p).bounds
    lo, tol = pk.off + pk.sep - 1e-6, 1e-6
    return x0 >= lo and y0 >= lo and x1 <= pk.off + pk.L - pk.sep + tol \
        and y1 <= pk.off + pk.H - pk.sep + tol


def _split(places, pk):
    """The joint strip at its seam (`_Packer.seam`) as the two panels, each in its own
    strip frame: (panel 1, panel 2, the pieces outside either: none when the strip is two
    panels long). Panel 1 loses the bottom arm's band, panel 2 starts past the bar."""
    z = next(p for p in places if p[0] == SEAM)
    zx, zy = z[2], z[3]
    bar = zx + pk.L - pk.sep
    p1, p2, out = [], [], []
    for p in places:
        if p[0] == SEAM:
            continue
        if pk.poly(*p).centroid.x - pk.off < bar:
            q = (p[0], p[1], p[2], p[3] - zy - SEAM_T)
            (p1 if _inside(q, pk) else out).append(q)
        else:
            q = (p[0], p[1], p[2] - bar - SEAM_T, p[3])
            (p2 if _inside(q, pk) else out).append(q)
    return p1, p2, out


# ---- rescue into free room (holes, concavities, gaps) ------------------------------------

def _fill_free(panels, keys, packer, polys, turns, trim, gap):
    """Place each key (in order) into free room on any panel, the raster free-position
    search of fork_merged_nest then its exact slides; (placed [(k, panel_ix, place)], left)."""
    shapes = N._Shapes(polys, gap)
    grids = []
    for places in panels:
        g = N._Panel(trim, gap)
        for p in places:
            g.add(packer.poly(*p))
        grids.append(g)
    done, left = [], []
    for key in keys:
        best = None
        for k, g in enumerate(grids):
            room = g.room()
            for angle in turns[key]:
                g0, ox, oy, pad, mask, cells = shapes.get(key, angle)
                if cells > room:
                    continue
                free = g.free(mask)
                if not len(free):
                    continue
                x0 = (free[:, 1] + pad) * N.RES
                y0 = (free[:, 0] + pad) * N.RES
                j = min(range(len(x0)), key=lambda i: (round(x0[i] + g0.bounds[2], 3), y0[i]))
                score = (round(x0[j] + g0.bounds[2], 3), k, angle)
                if best is None or score < best[0]:
                    best = (score, k, angle, ox + x0[j], oy + y0[j])
        if best is None:
            left.append(key)
            continue
        _, k, angle, dx, dy = best
        g = grids[k]
        poly = translate(rotate(polys[key], angle, origin=(0, 0)), dx, dy)
        for axis in (0, 1, 0):
            poly, t = g.slide(poly, axis)
            dx, dy = (dx - t, dy) if axis == 0 else (dx, dy - t)
        if not g.ok(poly):                        # the raster's promise, checked exactly
            left.append(key)
            continue
        g.add(poly)
        done.append((key, k, (key, angle, dx - packer.off, dy - packer.off)))
    return done, left


# ---- one rung ----------------------------------------------------------------------------

def _rung(v, trim, gap, seconds, workers, seed, log):
    """Pack every piece at one rung: (panels [[(key, turn, dx, dy)] x 2], left [keys],
    the packer)."""
    t0 = time.monotonic()
    profs = N.profiles_of(v)
    polys = {p.key: p.poly for p in profs}
    turns = {pc.key: pc.turns for pc in N.pieces(v)}
    pk = _Packer(dict(polys), dict(turns), trim, gap, workers)

    def left_s():
        return seconds - (time.monotonic() - t0)

    def over(k):
        return _width(panels[k], pk) > pk.L + 1e-6

    # 1. one strip, every piece and the seam, read as the two panels
    counts = {p.key: p.qty for p in profs} | {SEAM: 1}
    _, sol, places = pk.pack(counts, seconds * JOINT_SHARE, seed, pk.seam())
    p1, p2, spans = _split(places, pk)
    panels = [p1, p2]
    log(f"rung {trim}/{gap}: joint strip {sol.width - SEAM_T:.0f} mm of {2 * pk.L:.0f} "
        f"({sol.density:.3f}); panels {_width(p1, pk):.0f} and {_width(p2, pk):.0f} of "
        f"{pk.L:.0f} mm, {len(spans)} outside")
    left: list[str] = []

    def shed(k):
        """Panel k drops its rightmost pieces until it fits; their keys."""
        out = []
        while over(k):
            far = _right_first(panels[k], pk)[0]
            panels[k].remove(far)
            out.append(far[0])
        return out

    def rescue(keys):
        """Keys into free room on either panel; those that find none."""
        done, still = _fill_free(panels, sorted(keys, key=lambda s: -polys[s].area), pk,
                                 polys, turns, trim, gap)
        for _key, j, place in done:
            panels[j].append(place)
        return still

    # 2. pieces outside both, then whatever an over-long panel sheds, go into free room
    # on either panel (holes, concavities, the far ends), else re-pack the other panel with
    # them; a re-pack a little over is kept, and the next round sheds from it
    still = rescue([p[0] for p in spans])
    k = 0 if _width(panels[0], pk) >= _width(panels[1], pk) else 1   # spans: the shorter
    for _ in range(12):
        if still:
            other = 1 - k
            if left_s() < REPAIR_S:
                break
            _, solo, placed = pk.pack(_counts(panels[other] + [(s,) for s in still]),
                                      max(min(left_s() * 0.4, seconds * 0.2), REPAIR_S),
                                      seed + 1 + pk.runs)
            log(f"  panel {other + 1} re-packed with {len(still)}: {solo.width:.0f} mm")
            if solo.width > pk.L * (1 + OVER):
                break
            panels[other], still = placed, []
        bad = [j for j in (0, 1) if over(j)]
        if not bad:
            break
        k = bad[0]
        gone = shed(k)
        still = rescue(gone)
        log(f"  panel {k + 1} sheds {len(gone)}: {len(gone) - len(still)} into free room")
    # what is still over or still homeless is left over
    for j in (0, 1):
        still += rescue(shed(j)) if over(j) else []
    left += still
    # 3. time left: the shorter panel re-packed alone, kept if shorter (the longest offcut)
    if panels[0] and panels[1] and _width(panels[1], pk) > _width(panels[0], pk):
        panels.reverse()
    if not left and panels[1] and left_s() > REPAIR_S:
        _, sol2, placed = pk.pack(_counts(panels[1]), left_s() - 1.0, seed + 99)
        if _width(placed, pk) < _width(panels[1], pk):
            log(f"  panel 2 re-packed: {_width(panels[1], pk):.0f} -> {sol2.width:.0f} mm")
            panels[1] = placed
    return panels, left, pk


def _nest(v, trim, gap, panels, left, pk, runs):
    """The fork_merged_nest.Nest of the panels, copies numbered by panel then x."""
    items = N.pieces(v)
    copies: dict[str, list] = {}
    for pc in items:
        copies.setdefault(pc.key, []).append(pc)
    order = [(k, p) for k, places in enumerate(panels, 1)
             for p in sorted(places, key=lambda q: (*pk.poly(*q).bounds[:2], q[0]))]
    out = []
    for seq, (k, (key, turn, dx, dy)) in enumerate(order):
        pc = copies[key].pop(0)
        out.append(N.Place(pc, k, turn, dx + pk.off, dy + pk.off,
                           pk.poly(key, turn, dx, dy), seq))
    unplaced = [copies[key].pop(0) for key in left]
    unplaced += [pc for rest in copies.values() for pc in rest]
    return FoldNest(trim, gap, out, unplaced, "sparrow",
                    [(p.piece.key, p.piece.copy) for p in out], runs)


# ---- the store ---------------------------------------------------------------------------

def _store_dir(store):
    if store is not None:
        return Path(store)
    root = os.environ.get("SPIDERPIG_FOLD_NEST_STORE", "")
    if root == "off":
        return None
    return Path(root) if root else Path.home() / ".cache" / "spiderpig" / "fork-fold-nest"


def store_key(v, rules=None):
    h = hashlib.sha256(json.dumps([VERSION, SEED, EPS, SEAM_T, OVER, JOINT_SHARE, N.PANEL,
                                   N.PANELS, N.LADDER, N.GRAIN, N.FREE_TURNS,
                                   rules]).encode())
    for p in N.profiles_of(v):
        h.update(f"{p.key}|{p.qty}|{N._digest(p.poly)}".encode())
    return h.hexdigest()[:24]


def _record(n, seconds, info):
    return {"version": VERSION, "trim": n.trim, "gap": n.gap, "seconds": seconds,
            "places": [(p.piece.key, p.piece.copy, p.panel, p.angle, p.dx, p.dy)
                       for p in n.places],
            "unplaced": [(pc.key, pc.copy) for pc in n.unplaced], "info": info}


def load(v, rules=None, store=None):
    """The stored nest of `v` when there is one and it passes `nest_faults` (bar its own
    left-over pieces), else None."""
    d = _store_dir(store)
    path = d / f"{store_key(v, rules)}.json" if d is not None else None
    if path is None or not path.exists():
        return None
    rec = json.loads(path.read_text())
    items = N.pieces(v)
    polys = {p.key: p.poly for p in N.profiles_of(v)}
    index = {(pc.key, pc.copy): pc for pc in items}
    try:
        places = [N.Place(index[(k, c)], panel, a, dx, dy,
                          translate(rotate(polys[k], a, origin=(0, 0)), dx, dy), s)
                  for s, (k, c, panel, a, dx, dy) in enumerate(rec["places"])]
    except KeyError:
        return None
    done = {(p.piece.key, p.piece.copy) for p in places}
    n = FoldNest(rec["trim"], rec["gap"], places,
                 [pc for pc in items if (pc.key, pc.copy) not in done], "sparrow",
                 [(p.piece.key, p.piece.copy) for p in places], 0, cached=True,
                 info=rec.get("info", {}), seconds=rec.get("seconds", 0))
    return n if len(N.nest_faults(n, items)) == len(n.unplaced) else None


# ---- the entry point ---------------------------------------------------------------------

def solve(v, seconds=120, rules=None, store=None, workers=None, seed=SEED, force=False,
          log=None) -> FoldNest:
    """Every copy of `v.profiles` on two 24 x 48 panels: a `fork_merged_nest.Nest`.

    `rules`: None for the loosest `LADDER` rung that holds every piece, or (trim, gap).
    The stored nest (see the module's docstring) is returned when it holds every piece,
    or when it was searched at least as long; `force` searches anyway. `workers`: sparrow's
    threads (default: up to 8). The nest's `info` says what each rung found."""
    log = log or (lambda s: None)
    if not force:
        n = load(v, rules, store)
        if n is not None and (not n.unplaced or n.seconds >= seconds):
            return n
    workers = workers or min(8, os.cpu_count() or 2)
    t0 = time.monotonic()
    info: list[dict] = []

    def left_s():
        return seconds - (time.monotonic() - t0)

    def attempt(trim, gap, share, s):
        panels, left, pk = _rung(v, trim, gap, share, workers, s, log)
        n = _nest(v, trim, gap, panels, left, pk, pk.runs)
        faults = N.nest_faults(n, N.pieces(v))
        info.append({"trim": trim, "gap": gap, "seed": s, "seconds": round(share, 1),
                     "unplaced": len(n.unplaced), "faults": len(faults) - len(n.unplaced),
                     "widths_mm": [round(_width(p, pk) - 2 * pk.sep, 1) for p in panels]})
        log(f"rung {trim}/{gap}: {len(n.unplaced)} left, {info[-1]['faults']} faults")
        if len(faults) != len(n.unplaced):        # a bug, never a nest: kept out, said
            info[-1]["fault_list"] = faults[:8]
            n.broken = faults
        return n

    def worse(n):
        if n.broken:
            return (math.inf, math.inf)
        return (len(n.unplaced), sum(pc.area for pc in n.unplaced))

    if rules is not None:
        best = attempt(rules[0], rules[1], seconds, seed)
    else:
        # The floor first (the likeliest fit) on half the time; if it fits, each looser
        # rung in turn on half the time left while it still fits (as fork_merged_nest
        # climbs), the loosest fit kept; if not, the floor again from another seed.
        best = attempt(N.FLOOR[0], N.FLOOR[1], seconds / 2, seed)
        if worse(best)[0]:
            best = min(best, attempt(N.FLOOR[0], N.FLOOR[1], left_s(), seed + 1000), key=worse)
        else:
            for trim, gap in N.LADDER[-2::-1]:
                if left_s() / 2 < 2 * REPAIR_S:
                    break
                n = attempt(trim, gap, left_s() / 2, seed)
                if worse(n)[0]:
                    break
                best = n
    if best.broken:
        raise RuntimeError(f"the sparrow nest breaks the rules: {info}")
    best.info = {"rungs": info, "spyrrow": _spyrrow_version(), "seed": seed,
                 "workers": workers, "seconds": seconds}
    best.seconds = seconds
    d = _store_dir(store)
    if d is not None:
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{store_key(v, rules)}.json").write_text(
            json.dumps(_record(best, seconds, best.info)))
    return best


def _spyrrow_version():
    from importlib.metadata import version
    return version("spyrrow")


def summary(v, n):
    st = N.stats(v, n)
    return {k: st[k] for k in ("rule_trim_mm", "rule_gap_mm", "trim_mm", "gap_mm", "pieces",
                               "unplaced", "area_bound")} | {
        "panels": [{k: p[k] for k in ("pieces", "yield_pct", "used_length_mm")}
                   for p in st["panels"]],
        "faults": N.nest_faults(n, N.pieces(v))}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--variant", default="fork_merged")
    ap.add_argument("--trial", action="store_true", help="the TRIAL downsized stand-in")
    ap.add_argument("--set", nargs="*", default=[], metavar="NAME=X",
                    help="override TRIAL entries, e.g. rest=0.9 receiver_pad=1")
    ap.add_argument("--seconds", type=float, default=120)
    ap.add_argument("--rules", type=float, nargs=2, default=None, metavar=("TRIM", "GAP"))
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--store", type=Path, default=None)
    ap.add_argument("--out", type=Path, default=None,
                    help="also write the panels' SVGs and nest.csv here (fork_merged_nest)")
    a = ap.parse_args(argv)
    v = N._variant(a.variant)
    if a.trial:
        v = trial(v, **{k: float(x) if k != "receiver_pad" else bool(int(x))
                         for k, x in (s.split("=") for s in a.set)})
    t = time.monotonic()
    n = solve(v, a.seconds, tuple(a.rules) if a.rules else None, a.store, a.workers,
              force=a.force, log=lambda s: print(s, flush=True))
    out = summary(v, n) | {"wall_s": round(time.monotonic() - t, 1),
                           "info": getattr(n, "info", {}), "cached": n.cached}
    print(json.dumps(out, indent=1, default=str))
    if a.out:
        _write(v, n, a.out)


def _write(v, n, folder):
    import csv
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    st = N.stats(v, n)
    for k in range(1, N.PANELS + 1):
        (folder / f"panel_24x48_{k}.svg").write_text(N.panel_svg(v, n, k, st))
    with (folder / "nest.csv").open("w", newline="") as fh:
        wr = csv.DictWriter(fh, N.CSV_FIELDS, lineterminator="\n")
        wr.writeheader()
        wr.writerows(N.csv_rows(v, n))


if __name__ == "__main__":
    main()
