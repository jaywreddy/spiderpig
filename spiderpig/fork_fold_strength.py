"""Fork fold: the two drive checks the merged ledger left open, for `fork_fold_structure`.

- **Local O2** (`local_o2_rows`): the O2 bolt's tension pulls the post stack toward the
  drive plate at O2, and the frame carries it to the column (the mount stack and the column
  bolts) as a plate strip. The merged ledger checks the washer's face and the post's
  bending to the foot; here the whole pull goes the other way, to the column (an upper
  bound on that path): circles about O2 from the washer's rim to the column's nearest
  corner, each carrying the whole pull times its distance to that corner on the material
  its arc crosses (frame, doubler; the post's third ply is not bonded and gets no credit),
  bending at uniform curvature and the transverse shear as rolling shear. The pull: the
  larger of the outer plate's free-body bolt force (`fork_merged_checks.outer_plane`) plus
  the link's side thrust at O2, and the O2 bolt's force in the column's governing plastic
  lower-bound state (`fork_merged_sockets.column_state`), the state the column rows use.
- **Trunnion end float** (`float_rows`): each trunnion pin is checked seated (the merged
  rows) and here moved by its end play away from its stop: the seat at the pin's tip
  shortens by the play, the other seat gets no credit for what it gains.

Both run under `fork_merged_checks.loading` (the caller's cap and ratings).
"""
from __future__ import annotations

import math

import numpy as np
import shapely

from spiderpig import fork_merged as M
from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_sockets as sockets
from spiderpig import fork_onetool as A
from spiderpig import fork_thin as th

WASHER_OD = 1.0625 * 25.4        # 1/2 SAE flat washer under the O2 nut (mm)
STEP = 4.0                       # mm between the strip's cuts
SAMPLE = 0.5                     # mm between points along a cut
FLOAT = {"swivel-in": A.END_PLAY, "swivel-out": A.END_PLAY, "thrust-in": A.END_PLAY,
         "thrust-out": M.THRUST_OUT_PLAY}


def _op_by(v, case, d):
    s_by, op_by = {}, {}
    for label, h in mc.SPLITS.items():
        s = mc.solve_path(v, case, h, "tray", 0.5, d)
        for placement in (0, 1):
            key = f"{label} p{placement}"
            s_by[key] = s
            op_by[key] = mc.outer_plane(v, case, s, d, placement)
    return s_by, op_by


def o2_pull(v, case, d):
    """(pull N toward the drive plate at O2, where it comes from)."""
    s_by, op_by = _op_by(v, case, d)
    free = 0.0
    for key, op in op_by.items():
        z = s_by[key]["Z"]
        free = max(free, mc._peak(np.maximum(op["bolt"], 0.0) + np.where(z > 0, z, 0.0)))
    st = sockets.column_state(v, case, d, op_by)
    nb, npd, _ = st["sizes"]
    lp = float(st["x"][nb + npd]) if st.get("x") is not None else 0.0
    return (free, "outer plate free body") if free >= lp else (lp, "column lower bound")


def _plies(v, d):
    """The bonded post plies at O2: [(poly, (z0, z1))] (frame, doubler)."""
    z = d["z"]
    out = [(v.shapes["frame"], z["frame"])]
    dbl = v.ply2.get("frame")
    if dbl is not None and not dbl.is_empty:
        out.append((dbl, z["doubler"]))
    return out


def strip(v, d):
    """Circles about O2 from the washer's rim to the column's nearest corner: [(r, I mm4,
    A mm2, c mm)], the plies inside each circle's arc (frame, doubler where it covers)."""
    g = th.mech()
    o2 = np.asarray(g["O2"], float)
    x0, y0, x1, y1 = M.column(notched=False).bounds
    corner = np.array([min(max(o2[0], x0), x1), min(max(o2[1], y0), y1)])
    length = float(np.linalg.norm(corner - o2))
    plies = _plies(v, d)
    out = []
    for r in np.arange(WASHER_OD / 2, length + 1e-9, STEP):
        n = max(int(2 * math.pi * r / SAMPLE), 16)
        ang = (np.arange(n) + 0.5) * 2 * math.pi / n
        xy = o2 + r * np.stack([np.cos(ang), np.sin(ang)], -1)
        t = np.zeros(n)
        for poly, (za, zb) in plies:
            t += shapely.contains_xy(poly, xy[:, 0], xy[:, 1]) * (zb - za)
        if not t.any():
            continue
        w = 2 * math.pi * r / n
        out.append((float(r), float(np.sum(t**3) / 12 * w), float(np.sum(t) * w),
                    float(t.max() / 2)))
    return out, length


def local_o2_rows(v, case, d):
    pull, src = o2_pull(v, case, d)
    cuts, length = strip(v, d)
    bend = max((pull * (length - r) * c / i for r, i, _, c in cuts), default=math.inf)
    shear = max((1.5 * pull / a for _, _, a, _ in cuts), default=math.inf)
    note = (f"pull {pull:.0f} N ({src}); O2 to the column {length:.0f} mm, the whole "
            "moment on each circle's material; no post credit")
    return [mc._row("Local O2", "frame and doubler from the O2 washer to the column, "
                    "bending on circles about O2 (MPa)", case, bend, "bend", note,
                    "fold:strength"),
            mc._row("Local O2", "frame and doubler from the O2 washer to the column, "
                    "transverse shear as rolling shear (MPa)", case, shear, "rolling", note,
                    "fold:strength")]


def _floated(spec, name, play):
    """A trunnion's dims with the pin moved `play` away from its stop."""
    lv = spec["lever"]
    # an "in" pin's tip sits on a floor at the lever seat's low end, an "out" pin's at its
    # high end (a blind floor or the shoe's keeper)
    lever = (lv[0] + play, lv[1]) if name.endswith("-in") else (lv[0], lv[1] - play)
    return {**spec, "lever": lever}


def float_rows(v, case, d):
    out = []
    for name, play in FLOAT.items():
        trun = {**d["trunnions"], name: _floated(d["trunnions"][name], name, play)}
        for r in mc.trunnion_rows(v, case, {**d, "trunnions": trun}):
            if r.part.startswith("Block clamp") or not r.check.startswith(name):
                continue
            r.check = f"{r.check} [end float {play:.2f} mm off the stop]"
            r.source = "fold:strength"
            out.append(r)
    return out


def rows(v, cap=None):
    """Every row here, each case (call under `fork_merged_checks.loading`)."""
    d = mc.dims(v)[0]
    out = []
    for case in mc.CASES:
        out += local_o2_rows(v, case, d) + float_rows(v, case, d)
    return out
