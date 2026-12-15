"""Fork fold: the merged Fork's drive, re-sized for a capped jam.

The merged design (`fork_merged`) carries an uncapped 2.0 kN internal jam at SF 1.4 with no
clutch credit. Here a fail-safe limiter (someone else's: a fuse or a bounded wheel) caps the
screw force at `Spec.cap` (provisional 1000 N, configurable) and the drive is re-sized for it.
Nothing is credited to friction or a clutch; the working 415 N and the 496 N screen keep their
sustained ratings; every row is recomputed over `fork_thin.statics`' 81 poses in both senses
(sockets, column, posts, ties, fork block, journals, pins), with the provisional rolling shear
at the reduced 1.64 MPa (2.22 x 7/9.5) on every rolling row, plus two rows the merged ledger
left open (`fork_fold_strength`): the frame's local bending between the O2 washer and the
column, and the trunnion pins at both ends of their end float.

What changes (`Spec`; `MERGED` reproduces the merged geometry exactly):

- **Steel.** No Grade 8: the lip, X, K and plain lip bolts and the O2 bolt take the lowest
  grade that passes (`grades`).
- **Arms.** The bell band and the rib band's neck narrowed to what the capped twist needs
  (`bell_half`, `rib_top`); the r36 eyes and the 36 mm three-ply journals stay.
- **Column.** The mount, cap, plate, shoe and frame column narrowed (`column_x`), the ties'
  bodies with it (`tie_body`); the two shouldered, through-tenoned ties stay 165 mm apart.
- **Fork block.** Fewer tenoned plies (`fork_tenon_plies`) and a narrower block
  (`fork_broad`).
- **Post.** The third post ply (z 170-182) starts just below O2 (`post_inner_from`), so the
  O2 nut washer keeps its face; the frame and doubler stay two plies foot to lip across O2.
- **Guard.** The shield's upper edge trimmed to the screw's full swing plus a margin
  (`guard_margin`), and its pawl ear and the pawl removed (`drop_pawl`): an independent rib
  hold replaces it (another worker's).

z planes and the linkage are unchanged, so the viewer's poses still hold. The geometry is
`fork_merged`'s, built with its module dicts patched for the duration of one call
(`geometry`), so the merged defaults never change outside it.

`variant(spec)`, `parts(spec)` (the cut list), `checks(cap, spec)` (the rows), `faults`,
`report`; `python -m spiderpig.fork_fold_structure` writes build/fork/fold/structure.json.
Interface and decisions: build/fork/fold/structure.md.
"""
from __future__ import annotations

import argparse
import json
import math
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np
from shapely import Polygon, box
from shapely.ops import unary_union

from spiderpig import fork_merged as M
from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_sockets as sockets
from spiderpig import fork_onetool as A
from spiderpig import fork_thin as th

OUT = Path("build/fork/fold")
CAP = 1000.0                   # N, provisional: the limiter's design cap (configurable)
ROLLING = 1.64                 # MPa: Koskisen 2.22 x the panel-shear reduction 7 / 9.5
GRADES = ("G2", "G5", "G8")    # lowest first
PIVOTS = ("lip", "plain_lip", "X", "K", "O2")
SHIELD_FACE = (-128.0, 76.0, 250.0, 220.0)      # fork_onetool_layout.shield's face


@dataclass(frozen=True)
class Spec:
    """Every knob; the defaults are the merged design's (`MERGED`)."""
    cap: float = mc.CASES["jam"]
    rolling: float = mc.RATING["rolling"]
    grades: tuple = (("lip", "G8"), ("plain_lip", "G8"), ("X", "G8"), ("K", "G8"),
                     ("O2", "G8"))
    bell_half: float = M.BANDS["bell_half"]
    rib_top: float = M.BANDS["rib_top"]
    column_x: tuple = M.COLUMN["x"]
    tie_body: tuple = M.TIE["body"]
    fork_tenon_plies: tuple = M.FORK["tenon_plies"]
    fork_broad: float = M.FORK["broad"]
    post_inner_from: float = M.POST["inner_from"]
    guard_margin: float | None = None      # mm above the swing; None keeps the shield
    drop_pawl: bool = False
    note: str = field(default="", compare=False)

    def grade(self, pivot):
        return dict(self.grades)[pivot]


MERGED = Spec(note="the merged design, 2.0 kN uncapped")
# The capped design: every value chosen by `size` at CAP and ROLLING (see structure.md).
FOLD = Spec(cap=CAP, rolling=ROLLING,
            grades=(("lip", "G2"), ("plain_lip", "G2"), ("X", "G2"), ("K", "G2"),
                    ("O2", "G5")),
            bell_half=25.0, rib_top=54.0, column_x=(208.0, 282.0), tie_body=(205.0, 285.0),
            fork_tenon_plies=(0, 1, 4, 5), fork_broad=72.0, post_inner_from=222.0,
            guard_margin=12.0, drop_pawl=True, note="capped jam, re-sized")


# ---- geometry ------------------------------------------------------------------------------

_MISSING = object()


@contextmanager
def geometry(spec: Spec):
    """`fork_merged`'s (and the sockets') module dicts set to the spec for the block."""
    saved: list[tuple[dict, str, Any]] = []

    def put(d, **kw):
        for k, val in kw.items():
            saved.append((d, k, d.get(k, _MISSING)))
            d[k] = val

    put(M.BANDS, bell_half=spec.bell_half, rib_top=spec.rib_top)
    put(M.COLUMN, x=tuple(spec.column_x))
    put(M.TIE, body=tuple(spec.tie_body))
    put(M.FORK, tenon_plies=tuple(spec.fork_tenon_plies), broad=spec.fork_broad)
    put(M.POST, inner_from=spec.post_inner_from)
    put(sockets.O2_BOLT, grade=spec.grade("O2"),
        spec=f"1/2-13 {_grade_name(spec.grade('O2'))} (tensile stress area 0.1419 in2)")
    try:
        yield spec
    finally:
        for d, k, old in reversed(saved):
            if old is _MISSING:
                d.pop(k, None)
            else:
                d[k] = old


def _grade_name(g):
    return {"G2": "Grade 2", "G5": "Grade 5", "G8": "Grade 8"}[g]


def swing_envelope(hub=False):
    """The screw, its blocks and stop pairs swept over the 81 poses, world xy."""
    polys = []
    for i in range(len(th.mech()["tilt"])):
        b = M.bodies(i)
        for body, poly, _ in M._rod_parts(i, hub):
            m = b[body]
            xy = np.asarray(poly.exterior.coords) @ m[:2, :2].T + m[:2, 3]
            polys.append(Polygon(xy))
    return unary_union(polys)


def guard_top(margin):
    """The shield's upper edge: the swing's highest point inside the shield's x range plus
    the margin, never above A's edge."""
    x0, _, x1, y1 = SHIELD_FACE
    reach = swing_envelope().intersection(box(x0, -1e4, x1, 1e4))
    return min(y1, math.ceil(reach.bounds[3] + margin))


def shield(spec: Spec):
    """A's shield face, its top at `guard_top` (rounded as A's)."""
    x0, y0, x1, y1 = SHIELD_FACE
    top = y1 if spec.guard_margin is None else guard_top(spec.guard_margin)
    return box(x0, y0, x1, top).buffer(-12).buffer(12)


PAWL_LINES = ("pawl", "Pawl", "plunger", "Plunger", "spring", "Spring")


def _edit(v, spec: Spec):
    """The edits `fork_merged.variant` can't make from its dicts: grades, the guard, the
    pawl, then the tipping estimate on the edited parts."""
    piv = v.dims["checks"]["pivots"]
    for name in PIVOTS:
        piv[name]["grade"] = spec.grade(name)
    by = {p.key: p for p in v.profiles}
    if spec.drop_pawl and "shield" in by:
        by["shield"].poly = A.finish(shield(spec))
        by["shield"].part = "Stationary screw shield, outer face (no pawl ear)"
        v.extra[:] = [(line, price) for line, price in v.extra
                      if not any(w in str(line) for w in PAWL_LINES)]
    elif spec.guard_margin is not None and "shield" in by:
        trim = box(-1e4, -1e4, 1e4, guard_top(spec.guard_margin))
        by["shield"].poly = A.finish(th._one(by["shield"].poly.intersection(trim)))
    tip = M.tipping(v)
    v.dims["checks"]["mass"] = {"empty_N": tip["empty_N"], "cg": tip["cg"]}
    v.dims["tipping"] = tip
    v.dims["fold"] = asdict(spec)
    return v


_VARIANTS: dict[Spec, Any] = {}


def variant(spec: Spec = FOLD):
    """The merged variant built under the spec (memoised per spec)."""
    hit = _VARIANTS.get(spec)
    if hit is None:
        with geometry(spec):
            hit = _edit(M.variant(), spec)
        _VARIANTS[spec] = hit
    return hit


def parts(spec: Spec = FOLD) -> list[th.Profile]:
    """The cut list (`fork_thin.Profile`s) of the spec's variant."""
    return list(variant(spec).profiles)


# ---- checks --------------------------------------------------------------------------------

@contextmanager
def evaluating(spec: Spec, cap=None):
    """Geometry and loads of a spec (cap overrides the spec's) for the block."""
    cap = spec.cap if cap is None else float(cap)
    with geometry(spec), mc.loading({"jam": cap}, {"rolling": spec.rolling}):
        yield cap


def checks(cap=None, spec: Spec = FOLD) -> list[mc.Row]:
    """Every counted row at the cap (N, the jam case; default the spec's): the merged
    ledger recomputed under the spec's geometry and loads, plus `fork_fold_strength`."""
    from spiderpig import fork_fold_strength as fs

    v = variant(spec)
    with evaluating(spec, cap) as f:
        return mc.checks(v) + fs.rows(v, f)


def evaluate(cap=None, spec: Spec = FOLD):
    """The merged `evaluate` result (rules, superseded, stale) under the spec."""
    v = variant(spec)
    with evaluating(spec, cap):
        return mc.evaluate(v)


def min_sf(rows, case="jam"):
    out: dict[str, float] = {}
    for r in rows:
        if r.case == case:
            out[r.part] = min(out.get(r.part, 99.0), r.sf)
    return out


def faults(cap=None, spec: Spec = FOLD):
    """Every failing row and rule: [] when the spec passes at the cap."""
    from spiderpig import fork_fold_strength as fs

    v = variant(spec)
    with evaluating(spec, cap) as f:
        out = mc.faults(v)
        out += [f"{r.case} SF {r.sf:.3f} < {mc.SF_MIN[r.case]}: {r.part}: {r.check}"
                for r in fs.rows(v, f) if r.sf < mc.SF_MIN[r.case] - 1e-9]
    return out


def area_m2(spec: Spec = FOLD):
    return sum(p.poly.area * p.qty for p in parts(spec)) / 1e6


def cut_m(spec: Spec = FOLD):
    """Through-cut length (m): every outline and hole, times the quantity."""
    total = 0.0
    for p in parts(spec):
        geoms = getattr(p.poly, "geoms", [p.poly])
        total += p.qty * sum(g.exterior.length + sum(r.length for r in g.interiors)
                             for g in geoms)
    return total / 1000


def compare(spec: Spec = FOLD, base: Spec = MERGED):
    """Per-profile area and outline changes against the base spec."""
    a = {p.key: p for p in parts(base)}
    b = {p.key: p for p in parts(spec)}
    out = []
    for key in sorted(set(a) | set(b)):
        pa, pb = a.get(key), b.get(key)
        da = pa.poly.area * pa.qty if pa else 0.0
        db = pb.poly.area * pb.qty if pb else 0.0
        if abs(da - db) > 1.0 or (pa is None) != (pb is None):
            out.append({"key": key, "qty": (pa.qty if pa else 0, pb.qty if pb else 0),
                        "area_mm2": (round(da), round(db)), "saved_mm2": round(da - db)})
    return out


def report(cap=None, spec: Spec = FOLD):
    rows = checks(cap, spec)
    sf = min_sf(rows)
    v = variant(spec)
    return {
        "spec": asdict(spec),
        "cap_N": spec.cap if cap is None else float(cap),
        "min_jam_sf": round(min(sf.values()), 3),
        "weakest_jam": sorted((round(x, 3), k) for k, x in sf.items())[:15],
        "min_sf_by_case": {c: round(min((r.sf for r in rows if r.case == c), default=99.0),
                                    3) for c in mc.CASES},
        "faults": faults(cap, spec),
        "area_m2": round(area_m2(spec), 4), "area_m2_merged": round(area_m2(MERGED), 4),
        "cut_m": round(cut_m(spec), 2), "cut_m_merged": round(cut_m(MERGED), 2),
        "changed_profiles": compare(spec),
        "tipping": {k: v.dims["tipping"][k] for k in ("empty_N", "cg")
                    if k in v.dims["tipping"]},
        "grades": dict(spec.grades),
        "rows": [r.__dict__ | {"sf": round(r.sf, 3)} for r in rows],
    }


STEEL_PARTS = {"lip": ("Driven lip pin",), "plain_lip": ("Plain lip pin",), "X": ("X pin",),
               "K": ("K pin",), "O2": ("O2 pin", "O2 bolt")}


def size(spec: Spec = FOLD, cap=None, sf=mc.SF_MIN["jam"]):
    """The lowest grade of each pivot whose steel rows all pass at the cap (a new spec):
    a grade changes only the steel allowable, so one evaluation sizes every pivot."""
    rows = checks(cap, spec)
    grades = dict(spec.grades)
    for name, part_names in STEEL_PARTS.items():
        need = max((r.demand * (sf if r.case == "jam" else mc.SF_MIN[r.case]) for r in rows
                    if r.part in part_names and r.rating.startswith("steel")), default=0.0)
        grades[name] = next((g for g in GRADES if mc.STEEL[g] >= need - 1e-9), GRADES[-1])
    return replace(spec, grades=tuple(grades.items()))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fork fold: the capped-jam structure report")
    ap.add_argument("--cap", type=float, default=None, help="jam cap, N (default the spec's)")
    ap.add_argument("--merged", action="store_true", help="the merged spec instead")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    spec = MERGED if a.merged else FOLD
    rep = report(a.cap, spec)
    a.out.mkdir(parents=True, exist_ok=True)
    path = a.out / ("structure-merged.json" if a.merged else "structure.json")
    path.write_text(json.dumps(rep, indent=1, default=str))
    print(json.dumps({k: rep[k] for k in ("cap_N", "min_jam_sf", "weakest_jam",
                                          "min_sf_by_case", "faults", "area_m2",
                                          "area_m2_merged", "cut_m", "cut_m_merged")},
                     indent=1, default=str))
    return 1 if rep["faults"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
