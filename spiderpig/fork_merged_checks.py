"""Fork merged: an independent engineering model of the drive's load path, with checks.

Independent of the arms' own screens (`fork_onetool`, `fork_onetool_layout`), which it
re-runs and classifies (`inherited`): every inherited row is either counted or superseded
by a named row here, with the reason; none is dropped silently.

The model (the structural council's, `build/fork/arms/council/structure.md`):

- **Loads.** `fork_thin.statics` (81 poses, both senses), scaled to three screw forces:
  `work` 415 N and `screen` 496 N on the sustained ratings, `jam` 2000 N on the short-term
  ones. The full 2 kN; no clutch or limiter is credited.
- **Out of plane.** Every pivot is a pair of bonded journals on one pin. A pin carries the
  link force Q between two journal centres, so each pair carries a couple F x span, split
  between its two journals (`SPLITS`: equal, 30/70 toward the link, the link takes all; and
  for the journals' plastic capacity, either side takes all). The link's line of action then
  leans across the frame: the washer side thrust Z. The rib's out-of-plane equilibrium fixes
  the couple at the drive lip (no moment through the tray to the plain side, conservative
  for the drive side; the plain lip is checked for the opposite extreme). The bell is a
  rigid body on its two O2 bores; the O2 axle a beam on the frame and the outer drive plate;
  the outer drive plate a free body on its ties (a stiffness solve: each tie a fixed-guided
  portal leg, twist about its own span).
- **Members.** Arms (lip to X, O2 to K) swept cut by cut, the twist taken by orthotropic
  Saint-Venant torsion (`torsion`): panel shear on the faces, rolling shear on the edges,
  at G panel / G planar 620/207 and 620/170 (Koskisen). The drive post swept by horizontal
  cuts with every out-of-plane load above the cut on its composite ply section.
- **Joints.** Journal edge bearing elastic (equal and 30/70) and plastic (the extremes);
  ties and the fork block by tenon edge bearing (a ply-edge bond carries nothing); bonded
  blocks that end at a glue line (the lip ring, the mount stack, the cheek) checked for
  rigid-block peel, which has no rating (allow 0: any peel fails).

Ratings: `fork_thin.ALLOW` (bend 30 / bear 40 / shear 7, sustained scaled as there), the
clamped face 5 MPa (`PLASTIC_RATING`), provisional rolling (planar) shear 2.22 MPa
(Koskisen handbook, 12 mm birch, across the grain). Face tension receives no credit.
Steel at 0.66 of proof.
"""
from __future__ import annotations

import math
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
from functools import cache
from typing import Any

import numpy as np
import shapely
from shapely import LineString, Point, Polygon, box
from shapely.affinity import rotate

from spiderpig import fork_onetool as one
from spiderpig import fork_onetool_layout as lay
from spiderpig import fork_thin as th

# ---- loads and ratings -------------------------------------------------------------------

CASES = {"work": 415.0, "screen": 496.0, "jam": 2000.0}   # N axial in the screw
SF_MIN = {"work": 1.0, "screen": 1.0, "jam": 1.4}
RATING = {"bend": 30.0, "bear": 40.0, "shear": 7.0, "face": 5.0, "rolling": 2.22,
          "face_tension": 0.0, "bond_tension": 0.0}
SUSTAIN = {"bend": th.ALLOW["work"]["bend"] / th.ALLOW["jam"]["bend"],
           "bear": th.ALLOW["work"]["bear"] / th.ALLOW["jam"]["bear"],
           "shear": th.ALLOW["work"]["shear"] / th.ALLOW["jam"]["shear"],
           "face": 1.0,                           # PLASTIC_RATING: "under a clamp that stays"
           "rolling": th.ALLOW["work"]["shear"] / th.ALLOW["jam"]["shear"],
           "face_tension": th.ALLOW["work"]["bend"] / th.ALLOW["jam"]["bend"],
           "bond_tension": 0.0}
PROVISIONAL = {"rolling": "Koskisen Handbook of Plywood table 3-5: 12 mm birch planar shear "
                          "2.22 MPa across the grain (2.78 along); not in PLASTIC_RATING",
               "face_tension": "no measured value for this panel",
               "bond_tension": "no glue line is rated in tension (council req. 9; manager)"}
G_PANEL = 620.0                          # MPa, Koskisen
G_PLANAR = (207.0, 170.0)                # MPa, along / across: ratios 3.0 and 3.65
E_PLY = th.E
PROOF = {"G8": 827.4, "G5": 586.1, "G2": 379.2}           # SAE J429, 120 / 85 / 55 ksi
STEEL = {**{k: 0.66 * p for k, p in PROOF.items()}, "dowel": 250.0}
T_NOM = 12.0
T_MIN = T_NOM - (0.2 + 0.03 * T_NOM)    # EN 315 sanded tolerance, recalled: 11.44 mm
D_PIN = 12.3                             # gauged Grade 8 body (fork_onetool_layout)
D_DOWEL = 12.7
WASHER = 2.46                            # 1/2 in SAE flat washer, nominal
LATERAL = th.LATERAL                     # N at the lip, sideways
SPLITS = {"eq": 0.5, "30/70": 0.3, "link": 0.0}           # host's share of a pair's couple
EXTREMES = {"link": 0.0, "host": 1.0}


# A load and rating override for a study (`loading`); none for the merged design.
_LOAD: ContextVar[tuple] = ContextVar("fork_merged_checks_load", default=())


def force(case):
    """The case's screw force (N): `CASES`, or the active `loading` override."""
    return dict(_LOAD.get()).get(("case", case), CASES[case])


def rating(kind):
    """The short-term rating (MPa): `RATING`, or the active `loading` override."""
    return dict(_LOAD.get()).get(("rating", kind), RATING[kind])


@contextmanager
def loading(cases=None, ratings=None):
    """Evaluate under other case forces ({case: N}) and ratings ({kind: MPa}), e.g. a
    capped jam: `with loading({"jam": 1000.0}, {"rolling": 1.64}): checks(v)`. The defaults
    are unchanged outside the block; the memo and the scaled statics key on the override."""
    unknown = set(cases or {}) - set(CASES) | set(ratings or {}) - set(RATING)
    if unknown:
        raise KeyError(f"no such case or rating: {sorted(unknown)}")
    over = tuple(sorted([(("case", k), float(x)) for k, x in (cases or {}).items()]
                        + [(("rating", k), float(x)) for k, x in (ratings or {}).items()]))
    token = _LOAD.set(over)
    try:
        yield over
    finally:
        _LOAD.reset(token)


def allow(case, kind):
    return rating(kind) * (1.0 if case == "jam" else SUSTAIN[kind])


@dataclass
class Row(th.Check):
    """A `fork_thin.Check` (part, check, case, demand, allow, .sf) with its provenance."""
    source: str = "merged"
    rating: str = ""
    provisional: bool = False
    note: str = ""


def _row(part, check, case, demand, kind, note="", source="merged"):
    return Row(part, check, case, float(demand), allow(case, kind), source, kind,
               kind in PROVISIONAL, note)


def _steel(part, check, case, demand, grade, note=""):
    return Row(part, check, case, float(demand), STEEL[grade], "merged", f"steel {grade}",
               grade == "dowel", note)


def statics(case):
    """`fork_thin.statics` scaled to the case's screw force (linear in it)."""
    return _statics(case, force(case))


@cache
def _statics(case, f_case):
    base = "jam" if case == "jam" else "work"
    st = th.statics(base)
    k = f_case / th.F_CASE[base]
    return {key: (val * k if key not in ("lever", "tilt") else val)
            for key, val in st.items()}


def _peak(a):
    return float(np.max(np.abs(a)))


def _norm(a):
    return np.linalg.norm(a, axis=-1)


def _mid(r):
    return 0.5 * (r[0] + r[1])


def _ez(c):
    """ez x C for in-plane vectors (..., 2)."""
    return np.stack([-c[..., 1], c[..., 0]], -1)


# ---- dimensions --------------------------------------------------------------------------

REQUIRED = ("ties",)


def _a_defaults(v):
    """Arm A's numbers for everything the merged geometry may set (fork_onetool)."""
    g = th.mech()
    a = g["A"]
    z = {"rib": (131.0, 167.0), "rib_ply": (131.0, 143.0), "link": (171.2, 207.2),
         "bell": (210.0, 246.0), "post_lip": (170.0, 206.0), "frame_o2": (194.0, 206.0),
         "outer_bell_o2": (322.0, 334.0), "plate_o2": (338.0, 350.0),
         "plain_rib": (-143.0, -131.0), "plain_post": (-186.0, -174.0),
         "post": (182.0, 206.0), "frame": one.Z["frame"], "doubler": (182.0, 194.0),
         "mount": one.Z["mount"], "cap": one.Z["cap"], "plate": one.Z["plate"],
         "cheek": one.Z["cheek"], "outer_bell": one.Z["outer_bell"]}
    trun = {}
    for name in one.PINS:
        block, side, _, stop_z, _ = one.PINS[name]
        st = one.pin_stack(name)
        b = one.BLOCKS[block]
        edge = one.SCREW + (b["z"][0] if side == "in" else b["z"][1])
        lever = {"swivel-in": one.Z["cheek"], "swivel-out": (one.Z["outer_bell"][0], stop_z),
                 "thrust-in": one.Z["mount"], "thrust-out": one.Z["cap"]}[name]
        seat = (edge, st["hi"]) if side == "in" else (st["lo"], edge)
        trun[name] = {"lever": tuple(map(float, lever)), "block": tuple(map(float, seat)),
                      "d": one.PIN_D, "len": st["length"]}
    rib_band, bell_band = lay.bands()
    ring = Point(0, 0).buffer(36).difference(Point(0, 0).buffer(6.5))
    for angle in (0, -50):
        ring = ring.difference(rotate(Point(0, -27).buffer(3.4), angle, origin=(0, 0)))
    d = th.LEAN_DIMS
    return {
        "z": z,
        "trunnions": trun,
        "rib_band": rib_band, "bell_band": bell_band,
        "arm_plies": {"rib": 3, "bell": 3},
        "fork_block": {"poly": lay.pad(box(-lay.PAD_W / 2, -lay.PAD_T / 2, lay.PAD_W / 2,
                                           lay.PAD_T / 2)),
                       "z": (one.Z["cheek"][1], one.Z["outer_bell"][0]), "plies": "edge",
                       "stack_angle": lay.PAD_ANGLE, "tenons": []},
        "ties": [{"name": "thrust bridge", "at": (float(a[0]) + d["tab_dx"],
                                                  _mid(d["bridge_y"])),
                  "angle": 0.0, "w": d["tab"], "t": 12.0,
                  "z": (one.Z["mount"][1], one.Z["cap"][0]), "root": "mount",
                  "tenon": None}],
        "pivots": {"lip": {"len_in": 4.5, "head_z": 131.0 - WASHER, "dir": 1, "grade": "G8"},
                   "X": {"len_in": 4.5, "head_z": 131.0 - WASHER, "dir": 1, "grade": "G8"},
                   "K": {"len_in": 4.5, "head_z": 246.0 + WASHER, "dir": -1, "grade": "G8"},
                   "O2": {"len_in": 8.0, "head_z": 350.0 + WASHER, "dir": -1, "grade": "G8"}},
        "lip_play": 1.0,
        "rings": [{"name": "lip ring", "pivot": "lip", "z": (170.0, 182.0), "bond": 182.0,
                   "poly": ring}],
        "mount_poly": _profile_poly(v, "thrust-mount") or th.mount_layer(True),
        "cap_poly": _profile_poly(v, "thrust-mount") or th.mount_layer(True),
        "plate_poly": _profile_poly(v, "drive-plate") or one.drive_plate(),
        "clamp_preload": one.FINGER_PRELOAD["seat"],
        "clamp_washer": (18.3, 7.1),          # 1/4 in SAE washer OD, ID (mm)
        "footprint": [(-172.0, 492.0, -212.0, -106.0), (-172.0, 492.0, 120.0, 230.0)],
        "mass": None,
    }


def dims(v):
    """(dims, [keys defaulted from arm A]); `v.dims["checks"]` overrides A's values."""
    mine = dict(getattr(v, "dims", {}).get("checks", {}))
    base = _a_defaults(v)
    defaulted = sorted(k for k in base if k not in mine)
    out = {**base, **mine}
    if "z" in mine:
        out["z"] = {**base["z"], **mine["z"]}
        defaulted += [f"z.{k}" for k in base["z"] if k not in mine["z"]]
    return out, defaulted


# ---- section mechanics -------------------------------------------------------------------

def _rect_iso(b, h, n=400):
    """Isotropic Saint-Venant rectangle, b along y by h along z: (J, face, edge), the
    stresses per unit torque at the mid-points of the z faces (along y) and of the y
    edges (along z)."""
    ns = np.arange(1, 2 * n, 2, dtype=float)
    x = ns * np.pi * b / (2 * h)
    sech = 2 * np.exp(-x) / (1 + np.exp(-2 * x))
    j = h**3 * b * (1 / 3 - 64 * h / (np.pi**5 * b) * np.sum(np.tanh(x) / ns**5))
    face = h * (1 - 8 / np.pi**2 * np.sum(sech / ns**2))
    sign = np.where(((ns - 1) / 2) % 2 == 0, 1.0, -1.0)
    edge = 8 * h / np.pi**2 * np.sum(sign * np.tanh(x) / ns**2)
    return j, face / j, edge / j


@cache
def torsion(b, t, ratio):
    """A ply strip b wide (in the panel) by t thick, twisted about its length, orthotropic
    (G panel / G planar = ratio): (GJ per G panel, panel stress on the faces per unit
    torque, rolling stress on the edges per unit torque)."""
    a = math.sqrt(ratio)
    j, face, edge = _rect_iso(b / a, t)
    return a * j, face / a, edge / a**2


RATIOS = tuple(G_PANEL / g for g in G_PLANAR)


def twist(segs, t, torque):
    """Share a torque (array) between strips of widths `segs` by stiffness: the worst
    (panel, rolling) stress, each at the worse modulus ratio."""
    segs = [s for s in segs if s > 0.5]
    if not segs:
        return np.full_like(np.asarray(torque, float), np.inf), \
            np.full_like(np.asarray(torque, float), np.inf)
    panel = rolling = 0.0
    for r in RATIOS:
        props = [torsion(round(s, 2), round(t, 3), r) for s in segs]
        k = sum(p[0] for p in props)
        pf = max(p[0] / k * p[1] for p in props)
        pr = max(p[0] / k * p[2] for p in props)
        panel, rolling = max(panel, pf), max(rolling, pr)
    tq = np.abs(np.asarray(torque, float))
    return tq * panel, tq * rolling


def edge_bearing(force, couple, d, w):
    """Elastic edge pressure (MPa) of a journal w long on a pin d: force (.., 2) N and its
    couple C (.., 2) N mm about the journal centre (moment = ez x C)."""
    f = force / w
    c = 6 * couple / w**2
    return np.maximum(_norm(f + c), _norm(f - c)) / d


def plastic_bearing(force, couple, d, w):
    """The uniform pressure (MPa) a rigid-plastic journal needs for force and couple."""
    f, m = _norm(force), _norm(couple)
    return (2 * m + np.sqrt(4 * m**2 + w**2 * f**2)) / (d * w**2)


def _poly_moments(poly, step=1.0):
    """Area, centroid, (Ixx, Iyy, Ixy) about it and the hull vertices relative to it."""
    x0, y0, x1, y1 = poly.bounds
    xs, ys = np.meshgrid(np.arange(x0 + step / 2, x1, step), np.arange(y0 + step / 2, y1,
                                                                        step))
    inside = shapely.contains_xy(poly, xs.ravel(), ys.ravel())
    px, py = xs.ravel()[inside], ys.ravel()[inside]
    a = step**2 * len(px)
    cx, cy = px.mean(), py.mean()
    dx, dy = px - cx, py - cy
    ixx = step**2 * float((dy**2).sum())
    iyy = step**2 * float((dx**2).sum())
    ixy = step**2 * float((dx * dy).sum())
    hull = np.array(poly.convex_hull.exterior.coords)[:-1] - (cx, cy)
    return a, (cx, cy), (ixx, iyy, ixy), hull


def peel(poly, couple, normal=0.0):
    """Peak tension (MPa) on a bonded face under a couple C (.., 2) N mm (moment = ez x C)
    about its centroid and a normal force (+ pulls the bond open), rigid block."""
    a, _, (ixx, iyy, ixy), hull = _poly_moments(poly)
    m = _ez(np.asarray(couple, float))
    # sigma = p x + q y with  m_x = p Ixy + q Iyy,  m_y = -(p Ixx + q Ixy)
    det = ixy * ixy - iyy * ixx
    p = (m[..., 0] * ixy + m[..., 1] * iyy) / det
    q = (-m[..., 1] * ixy - m[..., 0] * ixx) / det
    sig = p[..., None] * hull[:, 0] + q[..., None] * hull[:, 1]
    return np.max(sig, axis=-1) + np.maximum(np.asarray(normal, float), 0.0) / a


# ---- the three-dimensional pivot model ---------------------------------------------------

def solve(v, case, h=0.5, d=None):
    """Every out-of-plane load for host share h at X and K (see `SPLITS`)."""
    return _solve(v, d if d is not None else dims(v)[0], case, float(h))


def _thrust_seats(d, placement):
    """(z of the inner and outer thrust pin resultants, outer share) for a placement of
    the inner resultant: 0 low in its seat, 1 high (half a ply in from each end)."""
    lo, hi = d["trunnions"]["thrust-in"]["lever"]
    zi = lo + 6.0 + placement * max(hi - lo - 12.0, 0.0)
    zo = _mid(d["trunnions"]["thrust-out"]["lever"])
    return zi, zo, (one.SCREW - zi) / (zo - zi)


def _solve(v, d, case, h):
    g, st = th.mech(), statics(case)
    z = d["z"]
    zr, zl, zb, zp = (_mid(z[k]) for k in ("rib", "link", "bell", "post_lip"))
    zrp = _mid(z["rib_ply"])
    X, K, lip, o2 = g["X"], g["K"], g["LIP"], g["O2"]
    q = st["Q"]
    fK, fX, fN = st["fK"], st["fX"], st["fN"]
    F_LX, F_LK = fK, -fK                     # on the link, in plane
    # pair couples (C form: moment = ez x C), host share h
    C_rX = h * F_LX * (zr - zl)
    C_lX = (1 - h) * F_LX * (zr - zl)
    C_bK = h * F_LK * (zb - zl)
    C_lK = (1 - h) * F_LK * (zb - zl)
    kx = K - X                                # (n, 2)
    L2 = np.sum(kx * kx, -1)
    Z = np.sum((C_lX + C_lK) * kx[None], -1) / L2[None]   # z force on the link at K
    # rib: +Z at X, P/2 at the rib ply, lip reaction lip_drive (+ couple C_rL)
    half_p = st["P"] / 2
    C_rL = -C_rX + (X - lip)[None] * Z[..., None] - (zrp - zr) * half_p
    F_P = -st["lip_drive"]                    # on the post at the lip
    C_pL = F_P * (zr - zp) - C_rL
    # bell: fK at zb with C_bK, -Z at K, fN on the swivel seats; O2 bores R_i, R_o
    sw_i = _mid(d["trunnions"]["swivel-in"]["lever"])
    sw_o = _mid(d["trunnions"]["swivel-out"]["lever"])
    s_in = (sw_o - one.SCREW) / (sw_o - sw_i)
    zbi, zbo = zb, _mid(z["outer_bell_o2"])
    W = fK * zb + C_bK + fN * (s_in * sw_i + (1 - s_in) * sw_o) + \
        (K - o2)[None] * Z[..., None]
    fO2 = st["fO2"]
    R_o = -(W + zbi * fO2) / (zbo - zbi)
    R_i = fO2 - R_o
    # O2 axle on the frame bore and the plate bore
    zf, zpl = _mid(z["frame_o2"]), _mid(z["plate_o2"])
    S_p = (R_i * (zbi - zf) + R_o * (zbo - zf)) / (zpl - zf)
    S_f = R_i + R_o - S_p
    return {"Z": Z, "q": q, "C_rX": C_rX, "C_lX": C_lX, "C_bK": C_bK, "C_lK": C_lK,
            "C_rL": C_rL, "C_pL": C_pL, "F_LX": F_LX, "F_LK": F_LK, "F_P": F_P,
            "fX": fX, "fK": fK, "R_i": R_i, "R_o": R_o, "S_f": S_f, "S_p": S_p,
            "s_in": s_in, "z": {"rib": zr, "link": zl, "bell": zb, "post": zp,
                                "rib_ply": zrp, "bi": zbi, "bo": zbo, "f": zf, "p": zpl,
                                "sw_i": sw_i, "sw_o": sw_o}}


def solve_path(v, case, h=0.5, path="tray", h_lip=0.5, d=None):
    """`solve` with the rib's residual couple routed: "tray" through the tray to the plain
    lip as a force pair (the drive lip journals at the pair split h_lip), "drive" through
    the drive lip journals (the rib's equilibrium couple, no help from the tray)."""
    d = d if d is not None else dims(v)[0]
    s = dict(solve(v, case, h, d))
    zr, zp = s["z"]["rib"], s["z"]["post"]
    zpl = _mid(d["z"]["plain_rib"]), _mid(d["z"]["plain_post"])
    s["path"], s["dF"] = path, np.zeros_like(s["F_P"])
    if path == "tray":
        # The rib needs C_rL (its equilibrium); the lip pair gives it its split share of
        # the pin's couple and the tray the rest, as a force pair dF at the two lips' centres
        # of pressure. The rib receives lip_drive = -F_P: C_rib + C_post = F_P (z_r - z_p).
        need = s["C_rL"]
        lever = (zr + h_lip * (zp - zr)) - _mid(zpl)
        f_p = s["F_P"]
        share, df = h_lip * f_p * (zr - zp), np.zeros_like(f_p)
        for _ in range(3):                    # the pair's own force joins the lip force
            share = h_lip * f_p * (zr - zp)
            df = (need - share) / lever
            f_p = s["F_P"] - df
        s["dF"], s["C_rL"] = df, share
        s["C_pL"] = f_p * (zr - zp) - share
        s["F_P"] = f_p
    return s


# ---- journals and pins -------------------------------------------------------------------

def _pairs(s, d):
    """Each pivot's two journals: (name, width, centre, force on it, its couple C)."""
    z = d["z"]
    w = {k: z[k][1] - z[k][0] for k in ("rib", "link", "bell", "post_lip")}
    zz = s["z"]
    return {
        "X": [("rib", w["rib"], zz["rib"], -s["F_LX"], s["C_rX"]),
              ("link", w["link"], zz["link"], s["F_LX"], s["C_lX"])],
        "K": [("bell", w["bell"], zz["bell"], -s["F_LK"], s["C_bK"]),
              ("link", w["link"], zz["link"], s["F_LK"], s["C_lK"])],
        "Driven lip": [("rib", w["rib"], zz["rib"], -s["F_P"], s["C_rL"]),
                       ("post", w["post_lip"], zz["post"], s["F_P"], s["C_pL"])],
    }


def _pin_moment(journals, d=D_PIN, n=240):
    """Peak combined (von Mises) stress in a pin carrying linear journal pressures."""
    lo = min(c - w / 2 for _, w, c, _, _ in journals)
    hi = max(c + w / 2 for _, w, c, _, _ in journals)
    zs = np.linspace(lo, hi, n)
    dz = zs[1] - zs[0]
    load = 0.0
    for _, w, c, f, cc in journals:          # on the pin: minus the journal's
        inside = (np.abs(zs - c) <= w / 2 + 1e-9)
        dist = -(f[..., None, :] / w + 12 * cc[..., None, :] * (zs - c)[:, None] / w**3)
        load = load + dist * inside[:, None]
    shear = np.cumsum(load, axis=-2) * dz
    moment = np.cumsum(shear, axis=-2) * dz
    sig = 32 * _norm(moment) / (math.pi * d**3)
    tau = 4 * _norm(shear) / (3 * math.pi * d**2 / 4)
    return np.sqrt(sig**2 + 3 * tau**2).max(axis=-1)


def journal_rows(v, case, d):
    out = []

    def bearing(pivot, side, w, f, c, kind, mode):
        measure = plastic_bearing if kind == "plastic" else edge_bearing
        diameter = D_PIN
        insert = d.get("lip_sleeve") if pivot == "Driven lip" and side == "post" else None
        if insert:
            diameter = insert["od"]
            w = min(w, insert["width"])
            # At the sleeve ID the pin contact remains 12.3 mm. Screen even
            # the extreme splits elastically. Tube stock yield must be verified.
            out.append(Row("Driven lip sleeve", f"pin on sleeve ID, {mode} (MPa)", case,
                           _peak(edge_bearing(f, c, D_PIN, w)), 0.66 * 240,
                           "AS75-22-88 / 6061-T6", "0.66 of 240 MPa yield", True,
                           "Projected compression. Confirm actual fit, fretting and ovalisation."))
        what = "elastic edge" if kind == "elastic" else "plastic"
        out.append(_row(f"{pivot} journal", f"{side} {w:.1f} mm, {what} bearing, {mode} (MPa)",
                        case, _peak(measure(f, c, diameter, w)), "bear"))

    for label, h in SPLITS.items():
        if label == "link":
            continue
        s = solve_path(v, case, h, "tray", 0.5, d)
        for pivot, js in _pairs(s, d).items():
            for side, w, _, f, c in js:
                for tag, ww in (("", w), (" @tol", w * T_MIN / T_NOM)):
                    bearing(pivot, side, ww, f, c, "elastic", f"split {label}{tag}")
    for label, h in EXTREMES.items():
        for path, hl in (("tray", 0.0), ("tray", 1.0), ("drive", 0.5)):
            s = solve_path(v, case, h, path, hl, d)
            for pivot, js in _pairs(s, d).items():
                for side, w, _, f, c in js:
                    bearing(pivot, side, w, f, c, "plastic",
                            f"{label} takes all, lip {path} {hl:g}")
    # O2: the bell's two bores, the frame and the plate on the axle.
    z = d["z"]
    for label, h in SPLITS.items():
        s = solve_path(v, case, h, "tray", 0.5, d)
        for name, force, key in (("Lower bell", s["R_i"], "bell"),
                                 ("Outer bell plate", s["R_o"], "outer_bell_o2"),
                                 ("Drive frame", s["S_f"], "frame_o2"),
                                 ("Drive plate", s["S_p"], "plate_o2")):
            w = z[key][1] - z[key][0]
            out.append(_row(name, f"O2 bore bearing, {w:.0f} mm, axle beam, split {label} "
                            "(MPa)", case, _peak(_norm(force)) / (D_PIN * w), "bear"))
    return out


def pin_rows(v, case, d):
    out = []
    piv = d["pivots"]
    for label, h in SPLITS.items():
        s = solve_path(v, case, h, "tray", 0.5, d)
        for pivot, js in _pairs(s, d).items():
            grade = piv.get("lip" if pivot == "Driven lip" else pivot, {}).get("grade", "G8")
            out.append(_steel(f"{pivot} pin", f"bending and shear, journal pressures, split "
                              f"{label} (MPa)", case, _peak(_pin_moment(js)), grade))
        # O2 axle: simple beam on the frame and plate bores
        zz = s["z"]
        mf = _norm(s["S_f"]) * abs(zz["bi"] - zz["f"])
        mp = _norm(s["S_p"]) * abs(zz["p"] - zz["bo"])
        shear = np.maximum.reduce([_norm(s["S_f"]), _norm(s["S_p"]),
                                   _norm(s["S_f"] - s["R_i"])])
        axle = piv.get("O2", {})
        # Use the smaller of the gauged acceptance limit and the specified body.
        # Ungauged variants retain the 12.3 mm minimum used in the council audit.
        dia = min(axle.get("gauge_min", D_PIN), axle.get("shank_d", D_PIN))
        sig = 32 * np.maximum(mf, mp) / (math.pi * dia**3)
        tau = 4 * shear / (3 * math.pi * dia**2 / 4)
        out.append(_steel("O2 pin", f"beam on frame and plate, both bell reactions, split "
                          f"{label} (MPa)", case, _peak(np.sqrt(sig**2 + 3 * tau**2)),
                          piv.get("O2", {}).get("grade", "G8")))
    return out


# ---- arms and the link -------------------------------------------------------------------

def _segments(poly, c, n, reach=400.0):
    """Material segments of a straight cut through c along n: [(s0, s1)] along n."""
    line = LineString([tuple(c - reach * n), tuple(c + reach * n)])
    inter = poly.intersection(line)
    out = []
    for gg in getattr(inter, "geoms", [inter]):
        if gg.length > 0.5:
            a, b = (np.array(gg.coords[0]) - c) @ n, (np.array(gg.coords[-1]) - c) @ n
            out.append(tuple(sorted((float(a), float(b)))))
    return out


def arm_sweep(section, end, force, zf, couple, t, step=2.0, clear=7.0):
    """Cuts across an arm from the loaded eye at `end` toward the origin: every load is at
    `end` on the section's mid-plane. Returns {stress: (peak, s, width)}."""
    end = np.asarray(end, float)
    length = float(np.linalg.norm(end))
    u = -end / length
    n = np.array([-u[1], u[0]])
    best = {"normal": (0.0, 0.0, 0.0), "panel": (0.0, 0.0, 0.0),
            "rolling": (0.0, 0.0, 0.0)}
    for s in np.arange(clear, length - clear + 1e-9, step):
        c = end + s * u
        segs = _segments(section, c, n)
        if not segs:
            continue
        widths = [b - a for a, b in segs]
        area = sum(widths) * t
        yc = sum((a + b) / 2 * (b - a) for a, b in segs) / sum(widths)
        cc = c + yc * n
        i_n = sum(widths) * t**3 / 12
        i_z = sum(w_ * (w_**2 / 12 + ((a + b) / 2 - yc) ** 2) * t
                  for (a, b), w_ in zip(segs, widths, strict=True))
        reach = max(max(abs(a - yc), abs(b - yc)) for a, b in segs)
        r = end - cc
        mx = r[1] * zf - couple[..., 1]
        my = -r[0] * zf + couple[..., 0]
        mz = r[0] * force[..., 1] - r[1] * force[..., 0]
        tq = mx * u[0] + my * u[1]
        mn = mx * n[0] + my * n[1]
        fu, fn = force @ u, force @ n
        # In-plane bending belongs to the whole host plate (its cut sweep, `in_plane`):
        # the band's share of it is added there, not here.
        normal = np.abs(fu) / area + np.abs(mn) * (t / 2) / i_n
        del mz, reach, i_z
        tp, tr = twist(widths, t, tq)
        panel = tp + 1.5 * np.abs(fn) / area
        rolling = tr + 1.5 * np.abs(zf) / area
        for key, val in (("normal", normal), ("panel", panel), ("rolling", rolling)):
            pk = _peak(val)
            if pk > best[key][0]:
                best[key] = (pk, float(s), float(sum(widths)))
    return best


def _arm_section(host, band):
    return host.intersection(band) if host is not None else band


def arm_rows(v, case, d, in_plane=None):
    """Arms lip-X and O2-K; `in_plane` {part: peak in-plane cut sweep stress} adds the host
    plate's in-plane peak to the weak-axis peak (as `fork_onetool_layout.host_checks`)."""
    out = []
    g = th.mech()
    tilt = g["tilt"]
    k_loc = np.asarray(g["K_loc"], float)
    t_rib = d["arm_plies"]["rib"] * v.t
    t_bell = d["arm_plies"]["bell"] * v.t
    rib = _arm_section(v.shapes.get("rib"), d["rib_band"])
    bell = _arm_section(v.shapes.get("bell"), d["bell_band"])
    for label, h in SPLITS.items():
        s = solve_path(v, case, h, "tray", 0.5, d)
        for part, sec, t, f, zf, c in (
                ("Rib arm", rib, t_rib, th.to_local(s["fX"], tilt), s["Z"],
                 th.to_local(s["C_rX"], tilt)),
                ("Bell arm", bell, t_bell, th.to_local(s["fK"], tilt), -s["Z"],
                 th.to_local(s["C_bK"], tilt))):
            for tag, tt in (("", t), (" @tol", t * T_MIN / T_NOM)):
                b = arm_sweep(sec, k_loc, f, zf, c, tt)
                where = "lip-X" if part == "Rib arm" else "O2-K"
                for key, kind in (("normal", "bend"), ("panel", "shear"),
                                  ("rolling", "rolling")):
                    pk, at, wd = b[key]
                    what = {"normal": "axial, weak and in-plane bending",
                            "panel": "twist, panel shear on the faces, plus shear",
                            "rolling": "twist, rolling shear on the edges, plus side thrust"}[key]
                    out.append(_row(part, f"{where} {what}, split {label}{tag} (MPa)", case,
                                    pk, kind, note=f"worst cut {at:.0f} mm from the eye, "
                                    f"{wd:.1f} mm wide, {tt:.1f} thick"))
                    host = {"Rib arm": "Tray rib", "Bell arm": "Lower bell"}[part]
                    if key == "normal" and in_plane and host in in_plane and not tag:
                        out.append(_row(part, f"{where} weak-axis peak plus the {host.lower()}"
                                        f"'s in-plane sweep peak, split {label} (MPa)", case,
                                        pk + in_plane[host], "bend"))
    return out


def link_rows(v, case, d):
    out = []
    g = th.mech()
    z = d["z"]
    t = z["link"][1] - z["link"][0]
    w = min(v.xk[0], 2 * v.xk[1] - 13)
    length = float(np.linalg.norm(g["X"][0] - g["K"][0]))
    euler = math.pi**2 * E_PLY * w * t**3 / 12 / length**2
    washer = math.pi * ((1.055 * 25.4) ** 2 - (0.546 * 25.4) ** 2) / 4
    for label, h in SPLITS.items():
        s = solve_path(v, case, h, "tray", 0.5, d)
        q = s["q"]
        m = np.maximum(_norm(s["C_lX"]), _norm(s["C_lK"]))
        comp = np.maximum(-q, 0.0)
        amp = 1 / np.clip(1 - comp / euler, 1e-3, None)
        sig = np.abs(q) / (w * t) + 6 * m / (w * t**2) * amp
        out.append(_row("X-K link", f"axial plus end couples, weak axis, Euler, split {label}"
                        " (MPa)", case, _peak(sig), "bend"))
        out.append(_row("X-K link", f"side thrust on a 1/2 in SAE washer, split {label} "
                        "(MPa)", case, _peak(s["Z"]) / washer, "face"))
    return out


# ---- the outer drive plane, its ties and the drive frame ---------------------------------

def twist_multi(runs, torque):
    """`twist` over strips of their own thickness [(b, t)]: worst (panel, rolling)."""
    runs = [(b, t) for b, t in runs if b > 0.5 and t > 0.5]
    tq = np.abs(np.asarray(torque, float))
    if not runs:
        return np.full_like(tq, np.inf), np.full_like(tq, np.inf)
    panel = rolling = 0.0
    for r in RATIOS:
        props = [torsion(round(max(b, t), 2), round(min(b, t), 3), r) if b >= t else
                 torsion(round(b, 2), round(t, 3), r) for b, t in runs]
        k = sum(p[0] for p in props)
        panel = max(panel, max(p[0] / k * p[1] for p in props))
        rolling = max(rolling, max(p[0] / k * p[2] for p in props))
    return tq * panel, tq * rolling


def _tie_stiffness(tie):
    w, t = tie["w"], tie["t"]
    span = tie["z"][1] - tie["z"][0]
    kappa = 5 / 6
    ke = 1 / (span**3 / (12 * E_PLY * t * w**3 / 12) + span / (kappa * G_PANEL * w * t))
    kn = 1 / (span**3 / (12 * E_PLY * w * t**3 / 12) + span / (kappa * min(G_PLANAR) * w * t))
    kt = G_PANEL * min(torsion(round(w, 2), round(t, 3), r)[0] for r in RATIOS) / span
    a = math.radians(tie.get("angle", 0.0))
    e, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    return ke * np.outer(e, e) + kn * np.outer(n, n), kt, e, n, span


def _keeper(worst):
    """keep(key, value): the running peak of each named stress in `worst`."""
    def keep(key, val):
        worst[key] = max(worst.get(key, 0.0), _peak(val))
    return keep


def _profile_poly(v, key):
    return next((p.poly for p in v.profiles if p.key == key), None)


def outer_plane(v, case, s, d, placement):
    """The outer drive plate (cap and plate) as a free body on its ties and the O2 bolt.
    Returns its loads, each tie's force (on the tie from the plate), twist, axial force,
    residual couple, the bolt's axial force and the frame's share of the thrust."""
    g = th.mech()
    st = statics(case)
    a_pt, o2 = np.asarray(g["A"], float), np.asarray(g["O2"], float)
    zi, zo, s_out = _thrust_seats(d, placement)
    fA = -st["fN"]
    f_out, f_in = fA * s_out, fA * (1 - s_out)
    zp2 = s["z"]["p"]
    ext = f_out - s["S_p"]
    mom = th.cross(o2 - a_pt, -s["S_p"])
    ties = d["ties"]
    k3 = np.zeros((3, 3))
    parts = []
    for tie in ties:
        kk, kt, e, n, span = _tie_stiffness(tie)
        r = np.asarray(tie["at"], float) - a_pt
        b = np.array([[1.0, 0.0, -r[1]], [0.0, 1.0, r[0]]])
        k3 += b.T @ kk @ b
        k3[2, 2] += kt
        parts.append((kk, kt, b, e, n, span))
    rhs = np.concatenate([ext, mom[..., None]], -1)
    u = np.linalg.solve(k3, rhs[..., None])[..., 0]
    forces, twists = [], []
    for kk, kt, b, *_ in parts:
        forces.append(np.einsum("ij,jk,...k->...i", kk, b, u))
        twists.append(kt * u[..., 2])
    # out of plane: in-plane forces at their z, the ties' at mid-span; the plate's z load
    zm = [(_mid(t_["z"])) for t_ in ties]
    zref = _mid(d["z"]["plate_o2"])
    c_known = (zo - zref) * f_out + (zp2 - zref) * (-s["S_p"])
    for f_, z_ in zip(forces, zm, strict=True):
        c_known = c_known + (z_ - zref) * (-f_)
    fz_p = np.where(s["Z"] < 0, -s["Z"], 0.0)
    c_known = c_known - (o2 - a_pt) * fz_p[..., None]
    # supports in z: each tie (force on the plate -N_i at its point) and the O2 bolt (B)
    pts = [np.asarray(t_["at"], float) - a_pt for t_ in ties] + [o2 - a_pt]
    # equations: sum(-N_i) - B + fz_p = 0 ;  c_known + sum(p_i * N_i) + p_b * B = 0
    amat = np.zeros((3, len(pts)))
    for j, p in enumerate(pts):
        amat[0, j] = -1.0
        amat[1:, j] = p
    rhs_z = np.stack([-fz_p, -c_known[..., 0], -c_known[..., 1]], -1)
    weight = np.diag([1e4, 1.0, 1.0])         # the z force exactly, the couples by least sq.
    sol = np.einsum("ij,...j->...i", np.linalg.pinv(weight @ amat) @ weight, rhs_z)
    resid = rhs_z - np.einsum("ij,...j->...i", amat, sol)
    c_res = resid[..., 1:]
    return {"f_out": f_out, "f_in": f_in, "z_in": zi, "z_out": zo, "s_out": s_out,
            "forces": forces, "twists": twists, "axial": [sol[..., j] for j in
                                                          range(len(ties))],
            "bolt": sol[..., -1], "c_res": c_res, "parts": parts, "z_mid": zm,
            "fz_p": fz_p}


def tie_rows(v, case, d, op_by):
    """Each tie: body and both tenoned ends (or its butt bonds), from `outer_plane`."""
    out = []
    for i, tie in enumerate(d["ties"]):
        name = f"Tie ({tie['name']})"
        w, t = tie["w"], tie["t"]
        area = w * t
        worst: dict[str, float] = {}
        keep = _keeper(worst)
        for op in op_by.values():
            f = op["forces"][i]
            _, _, _, e, n, span = op["parts"][i]
            ve, vn = f @ e, f @ n
            tq = op["twists"][i]
            ax = op["axial"][i]
            mres = _ez(op["c_res"]) / max(len(d["ties"]), 1)
            ms = np.abs(ve) * span / 2 + np.abs(mres @ n)
            mw = np.abs(vn) * span / 2 + np.abs(mres @ e)
            tp, tr = twist([w], t, tq)
            keep("normal", np.abs(ax) / area + 6 * ms / (t * w**2) + 6 * mw / (w * t**2))
            keep("panel", 1.5 * np.abs(ve) / area + tp)
            keep("rolling", 1.5 * np.abs(vn) / area + tr)
            ten = tie.get("tenon")
            if not ten:
                keep("bond", np.abs(ax) / area + 6 * ms / (t * w**2) + 6 * mw / (w * t**2))
                continue
            wt = ten["w"]
            for end, key in (("inner", "len_inner"), ("outer", "len_outer")):
                tr_ = ten.get(key, ten.get("len"))
                keep(f"end {end}", np.abs(ve) / (t * tr_) + 6 * ms / (t * tr_**2))
                keep(f"side {end}", np.abs(vn) / (wt * tr_) + 6 * mw / (wt * tr_**2)
                     + 6 * np.abs(tq) / (tr_ * wt**2))
                if ten.get("shoulder"):
                    shoulder = area - wt * t
                    keep("shoulder", np.maximum(-ax, 0.0) / max(shoulder, 1.0))
            if not ten.get("keeper"):
                keep("withdrawal", np.maximum(ax, 0.0) / (2 * (wt + t) * ten.get(
                    "len_inner", ten.get("len", t))))
        span = tie["z"][1] - tie["z"][0]
        out.append(_row(name, f"{w:g} x {t:g} body, {span:g} span: axial and both-axis "
                        "sway bending (MPa)", case, worst["normal"], "bend"))
        out.append(_row(name, "shear along its width plus twist, panel (MPa)", case,
                        worst["panel"], "shear"))
        out.append(_row(name, "shear across its thickness plus twist, rolling (MPa)", case,
                        worst["rolling"], "rolling"))
        if "bond" in worst:
            out.append(_row(name, "butt-bonded ends: ply-edge bond stress (MPa)", case,
                            worst["bond"], "bond_tension",
                            note="no tenon: the joint is a ply-edge bond, unrated"))
            continue
        for end in ("inner", "outer"):
            out.append(_row(name, f"{end} tenon end walls: shear and sway couple, "
                            "elastic (MPa)", case, worst[f"end {end}"], "bear"))
            out.append(_row(name, f"{end} tenon side walls: shear, sway couple and twist, "
                            "elastic (MPa)", case, worst[f"side {end}"], "bear"))
        if "shoulder" in worst:
            out.append(_row(name, "shoulders on the plate faces, compression (MPa)", case,
                            worst["shoulder"], "face"))
        if "withdrawal" in worst:
            out.append(_row(name, "tenon withdrawal in tension, no keeper (MPa)", case,
                            worst["withdrawal"], "bond_tension",
                            note="only a ply-edge bond resists withdrawal: unrated"))
    return out


def plate_rows(v, case, d, op_by, s_by):
    """The outer plate's in-plane sweep on its real loads, the O2 bolt's axial load."""
    out = []
    g = th.mech()
    plate = d.get("plate_poly") or _profile_poly(v, "drive-plate") or one.drive_plate()
    cap = d.get("cap_poly")
    if cap is not None:                     # the cap and the plate act as one body
        plate = th._one(plate.union(cap).buffer(0.01).buffer(-0.01))
    off = [t_["name"] for t_ in d["ties"] if not plate.buffer(1.0).contains(
        Point(*t_["at"]))]
    a_pt, o2 = tuple(map(float, g["A"])), tuple(map(float, g["O2"]))
    worst, bolt = 0.0, 0.0
    for label, op in op_by.items():
        s = s_by[label]
        loads = [th.Load(a_pt, op["f_out"]), th.Load(o2, -s["S_p"])]
        for tie, f, tq, part in zip(d["ties"], op["forces"], op["twists"], op["parts"],
                                    strict=True):
            at = np.asarray(tie["at"], float)
            loads.append(th.Load(tuple(at), -f))
            e, n = part[3], part[4]           # the tie's twist on the plate as a force pair
            arm = tie["w"] / 2
            pair = (-tq / arm)[..., None] * n
            loads += [th.Load(tuple(at + e * arm / 2), pair),
                      th.Load(tuple(at - e * arm / 2), -pair)]
        sig, _ = th.cut_stress(plate, loads, 12.0, None,
                               thick=cap if cap is not None else None)
        worst = max(worst, _peak(sig))
        bolt = max(bolt, _peak(op["bolt"]))
    out.append(_row("Drive plate", "in-plane cut sweep on the thrust, O2 and tie forces "
                    "(MPa)", case, worst, "bend",
                    note=("ties off the plate outline: " + ", ".join(off)) if off else ""))
    washer = math.pi / 4 * (27.0**2 - 13.5**2)
    out.append(_row("Drive plate", "O2 bolt head washer on the plate face, out-of-plane "
                    "balance (MPa)", case, bolt / washer, "face"))
    return out


def _frame_layers(v, d):
    z = d["z"]
    layers = [(v.shapes["frame"], z["frame"])]
    if v.ply2.get("frame") is not None and not v.ply2["frame"].is_empty:
        layers.append((v.ply2["frame"], z["doubler"]))
    inner = _profile_poly(v, "post-inner")
    if inner is not None and d.get("post_inner"):
        layers.append((inner, d["post_inner"]["z"]))
    mount = d.get("mount_poly")
    prof = _profile_poly(v, "thrust-mount")
    if prof is not None and prof.bounds[0] > 100:
        mount = prof
    if mount is not None:
        layers.append((mount, z["mount"]))
    return layers


def _frame_section(layers, y, step=0.5):
    """Composite section of a horizontal cut at y: sample x points with their z stacks."""
    base = layers[0][0]
    segs = th._sections(base, "y", y)
    if not len(segs):
        return None
    xs = np.concatenate([np.arange(a + step / 2, b, step) for a, b in segs])
    stacks = np.zeros((len(xs), len(layers)), bool)
    for j, (poly, _) in enumerate(layers):
        stacks[:, j] = shapely.contains_xy(poly, xs, np.full_like(xs, y)) if j else True
    zs = np.array([_mid(zr) for _, zr in layers])
    ts = np.array([zr[1] - zr[0] for _, zr in layers])
    tt = stacks @ ts
    area = step * tt.sum()
    zbar = step * (stacks @ (ts * zs)).sum() / area
    xbar = step * (tt * xs).sum() / area
    i_out = step * float(np.sum(stacks * (ts**3 / 12 + ts * (zs - zbar) ** 2)))
    i_in = step * float(np.sum(tt * (xs - xbar) ** 2))
    zlo = np.where(stacks, np.array([zr[0] for _, zr in layers]), np.inf).min(1)
    zhi = np.where(stacks, np.array([zr[1] for _, zr in layers]), -np.inf).max(1)
    c_out = float(max(np.max(zhi - zbar), np.max(zbar - zlo)))
    c_in = float(np.max(np.abs(xs - xbar)))
    runs, start = [], 0
    for k in range(1, len(xs) + 1):
        if k == len(xs) or tt[k] != tt[start] or xs[k] - xs[k - 1] > step * 1.5:
            runs.append((step * (k - start), float(tt[start])))
            start = k
    return {"area": area, "zbar": zbar, "xbar": xbar, "i_out": i_out, "i_in": i_in,
            "c_out": c_out, "c_in": c_in, "runs": runs}


def frame_loads(v, case, s, op, d):
    """Every load on the drive frame body (frame, doubler, mounts), world, as
    (xy, z, in-plane force, z force, couple C)."""
    g = th.mech()
    zero2, zero = np.zeros_like(s["F_P"]), np.zeros_like(s["Z"])
    lip_z = s["Z"] if d.get("lip_play") is not None and d["lip_play"] <= 0.5 else zero
    loads = [(np.asarray(g["LIP"], float), s["z"]["post"], s["F_P"], lip_z, s["C_pL"]),
             (np.asarray(g["O2"], float), s["z"]["f"], -s["S_f"],
              np.where(s["Z"] > 0, -s["Z"], 0.0) + op["bolt"], zero2),
             (np.asarray(g["A"], float), op["z_in"], op["f_in"], zero, zero2)]
    for tie, f, ax, zm in zip(d["ties"], op["forces"], op["axial"], op["z_mid"],
                              strict=True):
        loads.append((np.asarray(tie["at"], float), zm, f, ax, zero2))
    return loads


def mortise_rows(v, case, d, op_by):
    """The material beside each tie's inner tenon: the end wall the tenon pushes, as a
    block on its root below the mortise, shear and the tie force's out-of-plane lever."""
    out = []
    mount = _frame_layers(v, d)[-1][0]
    z = d["z"]
    for i, tie in enumerate(d["ties"]):
        ten = tie.get("tenon")
        if not ten:
            continue
        x, y = tie["at"]
        x = ten.get("x", x)  # The shoulders need not have the same width.
        segs = th._sections(mount, "y", float(y))
        wt = ten["w"]
        lo, hi = x - wt / 2, x + wt / 2
        left = [b - a for a, b in segs if b <= lo + 1.0]
        right = [b - a for a, b in segs if a >= hi - 1.0]
        walls = [max(left, default=0.0), max(right, default=0.0)]
        depth = ten.get("len_inner", ten.get("len"))
        zc = z["mount"][1] - depth / 2
        worst = 0.0
        for op in op_by.values():
            f = op["forces"][i]
            ve = np.abs(f @ op["parts"][i][3])
            lever = op["z_mid"][i] - zc
            for w in walls:
                if w <= 0:
                    worst = np.inf
                    continue
                worst = max(worst, _peak(ve / (w * depth) * 1.5)
                            + _peak(6 * ve * lever / (w * depth**2)))
        out.append(_row("Drive frame", f"end walls beside the {tie['name']} tie's inner "
                        f"tenon ({walls[0]:.1f} / {walls[1]:.1f} mm): shear and lever "
                        "bending at the root (MPa)", case, worst, "bend"))
    return out


def frame_rows(v, case, d, op_by, s_by):
    """Horizontal cuts of the drive frame from the foot to the lip, every load above the
    cut, on the composite section (frame, doubler where it covers, mounts at A)."""
    layers = _frame_layers(v, d)
    g = th.mech()
    y0 = max(v.shapes["frame"].bounds[1], 0.0) + 3
    y1 = float(g["LIP"][1]) - 40
    worst = {"normal": (0.0, 0.0), "panel": (0.0, 0.0), "rolling": (0.0, 0.0)}
    sections = {}
    bands = [(t_["at"][1] - t_["t"] / 2 - 1.0, t_["at"][1] + t_["t"] / 2 + 1.0)
             for t_ in d["ties"] if t_.get("tenon")]
    for y in np.arange(y0, y1, 4.0):
        if any(a <= y <= b for a, b in bands):
            continue                         # inside a tie mortise: `mortise_rows`
        sec = _frame_section(layers, float(y))
        if sec is not None:
            sections[float(y)] = sec
    tq_all = []
    for label, op in op_by.items():
        s = s_by[label]
        loads = frame_loads(v, case, s, op, d)
        for y, sec in sections.items():
            fx = fy = fz = 0.0
            mx = my = mz = 0.0
            for xy, zz, f, fzz, c in loads:
                if xy[1] <= y:
                    continue
                rx, ry, rz = xy[0] - sec["xbar"], xy[1] - y, zz - sec["zbar"]
                fx, fy, fz = fx + f[..., 0], fy + f[..., 1], fz + fzz
                mx = mx + ry * fzz - rz * f[..., 1] - c[..., 1]
                my = my + rz * f[..., 0] - rx * fzz + c[..., 0]
                mz = mz + rx * f[..., 1] - ry * f[..., 0]
            for t_, tw in zip(d["ties"], op["twists"], strict=True):
                if t_["at"][1] > y:
                    mz = mz + tw
            if isinstance(fy, float):
                continue
            normal = (np.abs(fy) / sec["area"] + np.abs(mx) * sec["c_out"] / sec["i_out"]
                      + np.abs(mz) * sec["c_in"] / sec["i_in"])
            tp, tr = twist_multi(sec["runs"], my)
            panel = tp + 1.5 * np.abs(fx) / sec["area"]
            rolling = tr + 1.5 * np.abs(fz) / sec["area"]
            for key, val in (("normal", normal), ("panel", panel), ("rolling", rolling)):
                pk = _peak(val)
                if pk > worst[key][0]:
                    worst[key] = (pk, y)
            if y == min(sections):
                tq_all.append((mx, my, fz))
    out = []
    for key, kind, what in (("normal", "bend", "axial, out-of-plane and in-plane bending"),
                            ("panel", "shear", "twist on the faces plus in-plane shear"),
                            ("rolling", "rolling", "twist on the edges plus side shear")):
        pk, y = worst[key]
        out.append(_row("Drive frame", f"horizontal cuts foot to lip, {what} (MPa)", case,
                        pk, kind, note=f"worst at y {y:.0f} mm; torsion on each run of "
                        "plies alone (no portal credit between the legs)"))
    # what reaches the runner: the net couple at the foot, on the frame's tabs
    tabs = sorted(d.get("frame_tabs", th.LEAN_DIMS["frame_tabs"]["frame"]))
    length = sum(b - a for a, b in tabs)
    # Only the two outside tabs are credited for the lateral force couple.
    lever = abs(_mid(tabs[-1]) - _mid(tabs[0]))
    if tq_all:
        mx = max(_peak(m[0]) for m in tq_all)
        my = max(_peak(m[1]) for m in tq_all)
        out.append(_row("Drive frame", "net drive couple at the runner tabs: edge bearing "
                        "and tab couple (MPa)", case,
                        6 * mx / (length * v.t**2) + my / lever / (tabs[0][1] - tabs[0][0])
                        / v.t, "bear"))
    return out


# ---- the fork block (the bell pair's box) ------------------------------------------------

def _rigid_share(tenons, ew, es, force, torque):
    """Distribute an in-plane force and torque over tenons [(point, k along ew, k along es)]
    (points relative to the centre), the block rigid: forces (.., j, 2)."""
    k3 = np.zeros((3, 3))
    parts = []
    for p, kw, ks in tenons:
        kk = kw * np.outer(ew, ew) + ks * np.outer(es, es)
        b = np.array([[1.0, 0.0, -p[1]], [0.0, 1.0, p[0]]])
        k3 += b.T @ kk @ b
        parts.append((kk, b))
    rhs = np.concatenate([force, np.asarray(torque, float)[..., None]], -1)
    u = np.linalg.solve(k3, rhs[..., None])[..., 0]
    return np.stack([np.einsum("ij,jk,...k->...i", kk, b, u) for kk, b in parts], -2)


def _fork_tenons(fb, t_ply):
    """Every tenon of the fork block: [(offset along the stack, width, thickness, inner
    and outer through-lengths)], from either form of the geometry's spec."""
    out = []
    for ten in fb.get("tenons") or []:
        offs = ten.get("ply_offsets") or [ten.get("offset", 0.0)]
        out.extend((float(o_), float(ten["w"]), float(ten.get("t", t_ply)),
                    float(ten.get("len_inner", ten.get("len"))),
                    float(ten.get("len_outer", ten.get("len")))) for o_ in offs)
    return out


def fork_block_rows(v, case, d):
    """The bonded block between the bell plates: body shear and twist, its tenons in
    bearing (a ply-edge bond carries nothing)."""
    out = []
    g = th.mech()
    tilt = g["tilt"]
    fb = d["fork_block"]
    poly = fb["poly"]
    ang = math.radians(fb.get("stack_angle", lay.PAD_ANGLE))
    ew = np.array([math.cos(ang), math.sin(ang)])        # along a ply's broad face
    es = np.array([-math.sin(ang), math.cos(ang)])       # the stacking direction
    c = np.array(poly.centroid.coords[0])
    pts = np.array(poly.exterior.coords) - c
    bw = float(np.ptp(pts @ ew))
    bs = float(np.ptp(pts @ es))
    span = fb["z"][1] - fb["z"][0]
    area = bw * bs
    n_loc = np.asarray(g["N_loc"], float)
    worst: dict[str, float] = {}

    def keep(key, val):
        worst[key] = max(worst.get(key, 0.0), _peak(val))

    for h in SPLITS.values():
        s = solve_path(v, case, h, "tray", 0.5, d)
        st = statics(case)
        r_o = th.to_local(s["R_o"], tilt)
        f_so = th.to_local(st["fN"] * (1 - s["s_in"]), tilt)
        force = -(r_o + f_so)
        torque = -(th.cross(-c, r_o) + th.cross(n_loc - c, f_so))
        fw, fs = force @ ew, force @ es
        tp, tr = twist([bw], bs, torque)
        keep("panel", tp + 1.5 * np.abs(fw) / area)
        keep("rolling", tr + 1.5 * np.abs(fs) / area)
        keep("normal", 6 * np.abs(fw) * span / 2 / (bs * bw**2)
             + 6 * np.abs(fs) * span / 2 / (bw * bs**2))
        tenons = _fork_tenons(fb, v.t)
        if not tenons:
            keep("bond", 1.5 * _norm(force) / area + tp)
            continue
        if len(tenons) < 2:
            keep("end inner", np.inf)
            continue
        for end, k in (("inner", 3), ("outer", 4)):
            spec = [(o_ * es, tt * ten[k], wt * ten[k]) for ten in tenons
                    for o_, wt, tt in [ten[:3]]]
            f_b = _rigid_share(spec, ew, es, force, np.zeros_like(torque))
            f_t = _rigid_share(spec, ew, es, np.zeros_like(force), torque)
            tot = f_b + f_t
            for j, (_, wt, tt, *lens) in enumerate(tenons):
                tr_ = lens[k - 3]
                keep(f"end {end}", np.abs(tot[..., j, :] @ ew) / (tt * tr_)
                     + 6 * np.abs(f_b[..., j, :] @ ew) * span / 2 / (tt * tr_**2))
                keep(f"side {end}", np.abs(tot[..., j, :] @ es) / (wt * tr_)
                     + 6 * np.abs(f_b[..., j, :] @ es) * span / 2 / (wt * tr_**2))
    out.append(_row("Fork block", f"{bw:.0f} x {bs:.0f} section: twist and shear along the "
                    "plies, panel (MPa)", case, worst["panel"], "shear"))
    out.append(_row("Fork block", "twist and shear across the plies, rolling (MPa)", case,
                    worst["rolling"], "rolling"))
    out.append(_row("Fork block", f"sway bending over the {span:g} mm gap (MPa)", case,
                    worst["normal"], "bend"))
    if "bond" in worst:
        out.append(_row("Fork block", "edge-glued to the bell plates, no tenon (MPa)", case,
                        worst["bond"], "bond_tension",
                        note="ply edges bonded to plate faces carry nothing (unrated)"))
    for end in ("inner", "outer"):
        if f"end {end}" in worst:
            out.append(_row("Fork block", f"{end} tenons on the mortise end walls: torque, "
                            "shear and sway couple, elastic (MPa)", case,
                            worst[f"end {end}"], "bear"))
            out.append(_row("Fork block", f"{end} tenons on the mortise side walls, elastic "
                            "(MPa)", case, worst[f"side {end}"], "bear"))
    return out


# ---- bonded blocks that end at a glue line -----------------------------------------------

def _journal_slice(force, couple, w, zc, z0, z1, zb, n=48):
    """The share of a journal's linear pressure on z0..z1: (force, couple C about zb)."""
    zs = np.linspace(z0, z1, n)
    dz = (z1 - z0) / (n - 1)
    wt = np.full(n, dz)
    wt[[0, -1]] = dz / 2
    dist = force[..., None, :] / w + 12 * couple[..., None, :] * (zs - zc)[:, None] / w**3
    f = np.einsum("...ki,k->...i", dist, wt)
    c = np.einsum("...ki,k->...i", dist, wt * (zs - zb))
    return f, c


def bond_rows(v, case, d):
    """Rings, the mount stack and the cheek: each loaded at a pin and held to its host only
    by a face bond. Peel has no rating (any peel fails); bond shear on the veneer's rolling
    shear."""
    out = []
    g = th.mech()
    tilt = g["tilt"]
    z = d["z"]
    peak = {}

    def keep(name, kind, val, note=""):
        cur = peak.get((name, kind), (0.0, note))
        if _peak(val) >= cur[0]:
            peak[(name, kind)] = (_peak(val), note)

    for h in SPLITS.values():
        s = solve_path(v, case, h, "tray", 0.5, d)
        for ring in d.get("rings") or []:
            w = z["post_lip"][1] - z["post_lip"][0]
            r0, r1 = ring["z"]
            f, c = _journal_slice(s["F_P"], s["C_pL"], w, s["z"]["post"], r0, r1,
                                  ring["bond"])
            a = ring["poly"].area
            keep(ring["name"], "peel", peel(ring["poly"], c))
            keep(ring["name"], "shear", _norm(f) / a)
        for placement in (0, 1):
            op = outer_plane(v, case, s, d, placement)
            mount = _frame_layers(v, d)[-1][0]
            zb = z["mount"][0]
            cc = op["f_in"] * (op["z_in"] - zb)
            ff = op["f_in"]
            through = all((t_.get("tenon") or {}).get("len_inner", 0.0) >= z["mount"][1]
                          - z["frame"][0] - 1e-6 for t_ in d["ties"])
            if not through:
                for f_, zm in zip(op["forces"], op["z_mid"], strict=True):
                    cc, ff = cc + f_ * (zm - zb), ff + f_
            m_a, (mx, my), (ixx, iyy, _), hull = _poly_moments(mount)
            r_max = float(np.max(np.hypot(hull[:, 0], hull[:, 1])))
            a_pt = np.asarray(g["A"], float)
            tq = th.cross(a_pt - (mx, my), op["f_in"])
            keep("Mount stack", "peel", peel(mount, cc), "inner thrust pin bears in the "
                 "mounts only" + ("" if through else "; ties rooted on the mounts"))
            keep("Mount stack", "shear", _norm(ff) / m_a + np.abs(tq) * r_max / (ixx + iyy))
        cheek = v.shapes.get("cheek")
        if cheek is not None:
            f_si = th.to_local(statics(case)["fN"] * s["s_in"], tilt)
            cc = f_si * (s["z"]["sw_i"] - z["cheek"][0])
            keep("Nut cheek", "peel", peel(cheek, cc), "inner swivel pin bears in the cheek "
                 "only")
            keep("Nut cheek", "shear", _norm(f_si) / cheek.area)
    for (name, kind), (val, note) in peak.items():
        if kind == "peel":
            out.append(_row(f"Bond: {name}", "rigid-block peel on its face bond (MPa)", case,
                            val, "bond_tension", note=note or "a pin load offset from the "
                            "glue line; no glue line is rated in tension"))
        else:
            out.append(_row(f"Bond: {name}", "face-bond shear on the veneer (MPa)", case,
                            val, "rolling"))
    return out


# ---- trunnion pins and the split blocks --------------------------------------------------

def seat_pair_plastic(f, span, d, w1, w2):
    """The uniform pressure (MPa) at which two rigid-plastic seats carry a pin's force f and
    its couple f x span between them, the couple shared as plasticity allows (lower bound:
    M1(p) + M2(p) >= f span with Mi = p d wi^2 / 4 - f^2 / (4 p d))."""
    lo, hi = f / (d * min(w1, w2)), 1e4
    for _ in range(80):
        p = 0.5 * (lo + hi)
        cap = sum(max(p * d * w * w / 4 - f * f / (4 * p * d), 0.0) if p * d * w >= f
                  else -1e12 for w in (w1, w2))
        lo, hi = (p, hi) if cap < f * span else (lo, p)
    return hi


def _half_centroid(face):
    half = face.intersection(box(-100, 0, 100, 100))
    return half.centroid.y if not half.is_empty else 0.0


def trunnion_rows(v, case, d):
    out = []
    F = force(case)
    trun = d["trunnions"]
    s = solve(v, case, 0.5, d)
    shares = {"swivel-in": [s["s_in"]], "swivel-out": [1 - s["s_in"]]}
    outs = [_thrust_seats(d, p)[2] for p in (0, 1)]
    shares["thrust-out"] = outs
    shares["thrust-in"] = [1 - x for x in outs]
    for name, spec in trun.items():
        dd = spec.get("d", D_DOWEL)
        lv, bl = spec["lever"], spec["block"]
        wl, wb = lv[1] - lv[0], bl[1] - bl[0]
        span = abs(_mid(lv) - _mid(bl))
        f = F * max(shares[name])
        for tag, wl_ in (("", wl), (" @tol", wl * T_MIN / T_NOM)):
            rl = wl_**3 / (wl_**3 + wb**3)
            cl, cb = f * span * rl, f * span * (1 - rl)
            out.append(_row("Trunnion seats", f"{name} lever seat {wl_:.1f} mm, elastic edge "
                            f"bearing, stiffness split{tag} (MPa)", case,
                            f / (dd * wl_) + 6 * cl / (dd * wl_**2), "bear"))
            out.append(_row("Trunnion seats", f"{name} block seat {wb:.1f} mm, elastic edge "
                            f"bearing, stiffness split{tag} (MPa)", case,
                            f / (dd * wb) + 6 * cb / (dd * wb**2), "bear"))
        out.append(_row("Trunnion seats", f"{name} both seats plastic, the couple "
                        "redistributed (MPa)", case, seat_pair_plastic(f, span, dd, wl, wb),
                        "bear"))
        rl = wl**3 / (wl**3 + wb**3)
        sgn = 1.0 if _mid(lv) > _mid(bl) else -1.0
        js = [("lever", wl, _mid(lv), np.array([[[f, 0.0]]]),
               np.array([[[sgn * f * span * rl, 0.0]]]) * -1.0),
              ("block", wb, _mid(bl), np.array([[[-f, 0.0]]]),
               np.array([[[sgn * f * span * (1 - rl), 0.0]]]) * -1.0)]
        out.append(_steel("Trunnion pins", f"{name} bending and shear, stiffness split "
                          "(MPa)", case, _peak(_pin_moment(js, dd)), "dowel",
                          note=spec.get("spec", "1/2 in steel dowel")))
        out.append(_row("Trunnion seats", f"{name} block channel floors in tension across "
                        "the channel (2 x 5 mm) (MPa)", case,
                        f / (2 * (T_NOM - one.POCKET) * wb), "bend"))
    # clamp bolts: each plate's nut (or collar) push sits off the seam; the pins react on
    # it, so each plate turns about the trunnion axis and a clamp bolt holds the seam
    nut_face = Point(0, 0).buffer(one.NUT["af"] / 2).intersection(
        box(-one.WINDOW[1] / 2, -12, one.WINDOW[1] / 2, 12)).difference(
        box(-one.CHANNEL["rod"] / 2, -one.POCKET, one.CHANNEL["rod"] / 2, one.POCKET))
    collar = Point(0, 0).buffer(25.4).difference(Point(0, 0).buffer(6.75)).intersection(
        box(-30, -12, 30, 12)).difference(box(-one.CHANNEL["rod"] / 2, -one.POCKET,
                                              one.CHANNEL["rod"] / 2, one.POCKET))
    pre = d.get("clamp_preload", one.FINGER_PRELOAD["seat"])
    for kind, face in (("swivel", nut_face), ("thrust", collar)):
        b = one.BLOCKS[kind]
        lever = b["holes"][0] + b["s"]
        pry = F / 2 * _half_centroid(face) / lever
        out.append(Row(f"Block clamp ({kind})", "clamp preload against the plates' prying "
                       "(N)", case, pry, float(pre), "merged", "declared preload", True,
                       "preload is an assumption until torqued and measured"))
    od, idia = d.get("clamp_washer", (18.3, 7.1))
    out.append(_row("Block clamp", f"washer ({od:g} mm) on the plate face at the declared "
                    f"{pre:g} N preload (MPa)", case, pre / (math.pi / 4 * (od**2 - idia**2)),
                    "face"))
    return out


# ---- the plain side ----------------------------------------------------------------------

def plain_rows(v, case, d, inherited):
    """The plain lip with the tray's couple pair, and the link's side thrust crossing the
    tray when the drive lip is not shimmed."""
    out = []
    z = d["z"]
    wr, wp = z["plain_rib"][1] - z["plain_rib"][0], z["plain_post"][1] - z["plain_post"][0]
    span = abs(_mid(z["plain_rib"]) - _mid(z["plain_post"]))
    worst_e, worst_p, worst_pin = 0.0, 0.0, 0.0
    zmax = 0.0
    for h in SPLITS.values():
        s = solve_path(v, case, h, "tray", 0.5, d)
        st = statics(case)
        f = -st["lip_idle"] + s["dF"]                  # on the tower
        c = 0.5 * f * span
        worst_e = max(worst_e, _peak(edge_bearing(f, c, D_PIN, min(wr, wp))))
        worst_p = max(worst_p, _peak(plastic_bearing(f, 2 * c, D_PIN, min(wr, wp))))
        js = [("rib", wr, _mid(z["plain_rib"]), -f, -c), ("tower", wp, _mid(z["plain_post"]),
                                                          f, -c)]
        worst_pin = max(worst_pin, _peak(_pin_moment(js)))
        zmax = max(zmax, _peak(s["Z"]))
    out.append(_row("Plain lip journal", "with the tray's couple pair, equal split, elastic "
                    "(MPa)", case, worst_e, "bear"))
    out.append(_row("Plain lip journal", "with the tray's couple pair, one side takes all, "
                    "plastic (MPa)", case, worst_p, "bear"))
    grade = d["pivots"].get("plain_lip", {}).get("grade", "G8")
    out.append(_steel("Plain lip pin", "bending and shear with the tray's couple pair (MPa)",
                      case, worst_pin, grade))
    play = d.get("lip_play")
    if play is None or play > 0.5:
        out.extend(_row("Plain tower", f"link side thrust {zmax:.0f} N crosses the tray "
                        f"(drive lip play {play} mm): {r.check}", case,
                        r.demand * zmax / LATERAL, "bend")
                   for r in inherited if r.part == "Plain tower" and r.case == "jam" and (
                       r.check.startswith("sway") or "sway moment" in r.check))
    return out


# ---- stability ---------------------------------------------------------------------------

def tipping_rows(v, d):
    """Empty machine, 50 N sideways at the lip: overturning about each floor edge."""
    mass = d.get("mass")
    if not mass:
        return []
    fp = d["footprint"]
    z_lo, z_hi = min(r[2] for r in fp), max(r[3] for r in fp)
    w = float(mass["empty_N"])
    cz = float(mass["cg"][2])
    h = float(th.LIP_XY[1])
    out = []
    for side, arm in (("plain", cz - z_lo), ("drive", z_hi - cz)):
        out.append(Row("Machine", f"tipping toward the {side} side, empty, {LATERAL:g} N "
                       "sideways at the lip (N mm)", "jam", LATERAL * h, w * arm, "merged",
                       "stability", False, f"weight {w:.0f} N, CoG z {cz:.1f}, edge "
                       f"{z_lo if side == 'plain' else z_hi:.0f} mm; geometry's estimate"))
    return out


# ---- geometry rules (case-free) ----------------------------------------------------------

def _thread_free(spec, journals):
    """Whether a pivot bolt's threads stay out of every journal: (ok, plain end z)."""
    length = spec["len_in"] * 25.4
    thread = (2 * 0.5 + (0.25 if spec["len_in"] <= 6 else 0.5)) * 25.4   # ASME B18.2.1
    plain = length - thread
    z0 = spec["head_z"]                      # the head's bearing face (washer beyond it)
    z_end = z0 + spec.get("dir", 1) * plain
    lo, hi = sorted((z0, z_end))
    bad = [j for j in journals if j[0] < lo - 1e-6 or j[1] > hi + 1e-6]
    return not bad, z_end, bad


def rules(v, d):
    """[(rule, value, limit, ok)] the council asks of the geometry."""
    z = d["z"]
    out = []
    w = {k: z[k][1] - z[k][0] for k in ("rib", "link", "bell", "post_lip")}
    pairs = {"X": ("rib", "link"), "K": ("link", "bell"), "lip": ("rib", "post_lip")}
    for name, (a, b) in pairs.items():
        span = abs(_mid(z[b]) - _mid(z[a]))
        lo, hi = sorted((z[a], z[b]))
        gap = hi[0] - lo[1]
        out.append((f"{name} journal span (centres, mm)", round(span, 2), 40.0, span <= 40.0
                    + 1e-6))
        out.append((f"{name} journal gap (mm)", round(gap, 2), 4.0, gap <= 4.0 + 1e-6))
    eq = max(w.values()) - min(w.values())
    out.append(("journals of equal thickness (spread, mm)", round(eq, 2), 0.5, eq <= 0.5))
    out.append(("journal thickness (mm)", min(w.values()), 36.0,
                min(w.values()) >= 36.0 - 1e-6))
    cop = abs(_mid((_mid(z["rib"]), _mid(z["post_lip"]))) - _mid((_mid(z["rib"]),
                                                                   _mid(z["link"]))))
    out.append(("lip and X centres of pressure apart at equal split (mm)", round(cop, 2), 5.0,
                cop <= 5.0))
    play = d.get("lip_play")
    out.append(("drive lip axial play after shimming (mm)", play, 0.5,
                play is not None and play <= 0.5))
    seat = d["trunnions"]["thrust-out"]["lever"]
    out.append(("outer thrust pin seat (mm)", seat[1] - seat[0], 24.0,
                seat[1] - seat[0] >= 24.0 - 1e-6))
    ties = d["ties"]
    spacing = 0.0
    if len(ties) >= 2:
        pts = np.array([t_["at"] for t_ in ties], float)
        spacing = max(float(np.linalg.norm(a - b)) for a in pts for b in pts)
    out.append(("outer drive plane ties (count)", len(ties), 2, len(ties) >= 2))
    out.append(("tie spacing (mm)", round(spacing, 1), 140.0, spacing >= 140.0))
    tenoned = all((t_.get("tenon") or {}).get("shoulder") for t_ in ties)
    out.append(("ties tenoned and shouldered both ends", tenoned, True, tenoned))
    for j, bolt in enumerate(d.get("column_bolts", []), 1):
        lo, hi = bolt["z"]
        stack = (hi - lo - bolt["recess"] + bolt["head_washer"][2]
                 + bolt["nut_washer_t"] + bolt["nut_height"])
        past = bolt["min_length_mm"] - stack
        out.append((f"column bolt {j} projection beyond lock nut (mm)", round(past, 3),
                    25.4 / 20, past >= 25.4 / 20))
    fb = bool(d["fork_block"].get("tenons"))
    out.append(("fork block tenoned into both bell plates", fb, True, fb))
    # threads out of the journals
    js = {"lip": [z["rib"], z["post_lip"]], "X": [z["rib"], z["link"]],
          "K": [z["link"], z["bell"]],
          "O2": [z["frame_o2"], z["bell"], z["outer_bell_o2"], z["plate_o2"]],
          "plain_lip": [z["plain_rib"], z["plain_post"]]}
    for name, spec in d["pivots"].items():
        if name not in js:
            continue
        ok, z_end, bad = _thread_free(spec, js[name])
        out.append((f"{name} bolt {spec['len_in']:g} in: threads clear of the journals (plain "
                    f"to z {z_end:.1f})", [list(b) for b in bad], [], ok))
    # the drive post: two plies foot to lip, the doubler bearing on the O2 axle
    dbl = v.ply2.get("frame")
    g = th.mech()
    o2 = Point(*map(float, g["O2"]))
    if dbl is None or dbl.is_empty:
        out.append(("drive post doubler", "none", "foot to lip", False))
    else:
        y0 = max(v.shapes["frame"].bounds[1], dbl.bounds[1]) + 2
        gaps = [float(y) for y in np.arange(y0, th.LIP_XY[1] - 40, 5)
                if not len(th._sections(dbl, "y", float(y)))]
        out.append(("drive post two plies foot to lip (y with one ply)", gaps[:5], [],
                    not gaps))
        hole = min((Polygon(r) for r in dbl.interiors if Polygon(r).contains(o2)),
                   key=lambda p: p.area, default=None)
        r = math.sqrt(hole.area / math.pi) if hole is not None else None
        out.append(("doubler bored at O2 (bore radius, mm)", None if r is None else round(r, 2),
                    7.0, r is not None and r <= 7.0))
    out.append(("tipping: measured empty mass and CoG given", bool(d.get("mass")), True,
                bool(d.get("mass"))))
    return out


# ---- inherited checks: kept or superseded, never silently dropped ------------------------

# (source, part, check prefix) -> (reason, replacing part, replacing check prefix)
SUPERSEDE = [
    (("thin", "Fork tie", ""), "T12L's bolt-and-sleeve tie: not in this design",
     ("Fork block", "")),
    (("thin", "Outer bell plate", "N stub bore"), "T12L's drilled stub: the swivel's outer "
     "dowel sits in a blind pocket", ("Outer bell plate", "N pin in its 7 mm blind pocket")),
    (("thin", "Swivel nut", ""), "T12L's laminated swivel: replaced by the split plates",
     ("Swivel nut", "nuts on the window end walls")),
    (("thin", "Thrust case", ""), "T12L's laminated thrust case: replaced by the split "
     "plates", ("Thrust case", "fender washer")),
    (("thin", "Thrust cap", ""), "T12L's U-slotted cap and edge stub", ("Thrust cap",
                                                                         "outer pin bearing")),
    (("thin", "Thrust mount", ""), "T12L's U-slotted mounts", ("Thrust mount",
                                                               "inner pin bearing")),
    (("thin", "Thrust bridge", ""), "a single bridge checked as a force only; the outer "
     "plane's couple needs two tenoned ties (council item 1)", ("Tie", "")),
    (("onetool", "Swivel nut", "swivel-in edge bearing with couple"), "couple apportioned "
     "to equal peak stress (favourable); here a stiffness split and both extremes",
     ("Trunnion seats", "swivel-in")),
    (("onetool", "Swivel nut", "swivel-out edge bearing with couple"), "as above",
     ("Trunnion seats", "swivel-out")),
    (("onetool", "Thrust case", "thrust-in edge bearing with couple"), "as above",
     ("Trunnion seats", "thrust-in")),
    (("onetool", "Thrust case", "thrust-out edge bearing with couple"), "as above (council: "
     "1.37 on a stiffness split)", ("Trunnion seats", "thrust-out")),
    (("onetool", "Trunnion pins", ""), "end moments at equal peak stress; here the "
     "stiffness split", ("Trunnion pins", "")),
    (("onetool", "Thrust bridge", ""), "one bridge, force only, end bonds on 5 MPa "
     "(a compression figure) in tension", ("Tie", "")),
    (("onetool", "Thrust cap", "neck bending"), "the cap's share through a single bridge; "
     "the plate's real loads are swept", ("Drive plate", "in-plane cut sweep on the thrust")),
    (("layout:bearing", "Driven lip journal", "edge bearing"), "equal split of F x offset "
     "only; here the rib's equilibrium couple, splits and extremes", ("Driven lip journal",
                                                                      "")),
    (("layout:bearing", "X journal", "edge bearing"), "equal split only", ("X journal", "")),
    (("layout:bearing", "K journal", "edge bearing"), "equal split only", ("K journal", "")),
    (("layout:bearing", "", "bond normal stress"), "bond tension rated on the 5 MPa clamped "
     "face (a compression figure): no glue line is rated in tension; a continuous band "
     "carries the couple in shear (arm rolling rows), a ring is checked for peel",
     ("Bond", "")),
    (("layout:bearing", "", "bond shear"), "face-bond shear on 7 MPa panel shear: the "
     "veneer's rolling shear governs", ("Bond", "face-bond shear")),
    (("layout:pin", "", "combined bending and shear"), "steel at full proof (827); 0.66 of "
     "proof here, journal pressures", ("", "bending and shear")),
    (("layout:host", "K arm", ""), "twist on a 0.20 rectangle against 7 MPa misses rolling "
     "shear; weak bending at equal split only", ("Bell arm", "")),
    (("layout:host", "X arm", ""), "as above", ("Rib arm", "")),
    (("layout:host", "X-K link", ""), "equal split only", ("X-K link", "")),
    (("layout:host", "Drive frame", "side thrust bending"), "side thrust alone; the lip "
     "couple, thrust offsets and ties are in the frame cuts", ("Drive frame",
                                                               "horizontal cuts")),
    (("layout:host", "", "O2 bore with cross-plane reactions"), "A's z stack and equal split",
     ("", "O2 bore bearing")),
    (("layout:host", "O2 pin", ""), "steel at full proof", ("O2 pin", "")),
    (("layout:host", "Fork bridge", ""), "torque on glued ply edges (5 MPa in tension); here "
     "the tenons in bearing", ("Fork block", "")),
]
OWNED_ELSEWHERE = {("layout:wheel", "Handwheel"): "the drive worker owns the wheel, hold and "
                   "interlock checks"}


def _rule_hits(rule, src, row):
    (s_, part, pre) = rule
    return s_ == src and (not part or row.part == part) and (
        row.check.startswith(pre) if pre and not pre.startswith(("bond", "combined", "O2 "))
        else pre in row.check)


def inherited(v):
    """Every inherited row with its source: [(source, Row)] (work 496 N is the screen)."""
    base_all = th.checks(v)
    drop = [c for c in base_all if not any(c.part == p and c.check.startswith(k)
                                           for p, k in one.DROP)]
    groups = [("thin", base_all), ("onetool", one.onetool_checks(v)),
              ("layout:bearing", lay.bearing_checks(v)), ("layout:pin", lay.pin_checks()),
              ("layout:host", lay.host_checks(v, drop)),
              ("layout:wheel", [lay.wheel_check()])]
    out = []
    for src, rows in groups:
        for c in rows:
            case = "screen" if c.case == "work" else c.case
            out.append((src, Row(c.part, c.check, case, c.demand, c.allow, f"inherited:{src}",
                                 "inherited", False, "")))
    return out


def classify(v, rows=None):
    """(kept rows, superseded [{row, reason, by}], stale rules)."""
    rows = rows if rows is not None else inherited(v)
    kept, sup = [], []
    used = set()
    for src, r in rows:
        hit = next((i for i, (rule, *_) in enumerate(SUPERSEDE) if _rule_hits(rule, src, r)),
                   None)
        if hit is None:
            owner = OWNED_ELSEWHERE.get((src, r.part))
            if owner:
                r.note = owner
            kept.append(r)
            continue
        used.add(hit)
        _, reason, by = SUPERSEDE[hit]
        sup.append({"row": r, "reason": reason, "by": by})
    stale = [SUPERSEDE[i][0] for i in range(len(SUPERSEDE)) if i not in used]
    return kept, sup, stale


# ---- the public surface ------------------------------------------------------------------

_MEMO: dict[tuple, tuple[Any, dict]] = {}


def _retention(v, mine, sup, stale, supports):
    """Keep the no-credit failure until an entire mechanical path is present and passes."""
    from spiderpig import fork_merged_sockets as sockets

    for rule in sockets.replacements(v, supports):
        if rule["old"] is None:
            continue
        name, prefix = rule["old"]
        found = [r for r in mine if r.part == name and r.check.startswith(prefix)]
        if {r.case for r in found} != set(CASES):
            stale.append(rule["old"])
            continue
        if not rule["backed"]:
            continue
        for row in found:
            mine.remove(row)
            sup.append({"row": row, "by": rule["by"][0], "reason": rule["reason"]})
    mine.extend(supports)


def evaluate(v):
    """Everything, once per variant object: rows, superseded, rules, dims."""
    hit = _MEMO.get((id(v), _LOAD.get()))
    if hit is not None and hit[0] is v:
        return hit[1]
    d, defaulted = dims(v)
    inh = inherited(v)
    kept, sup, stale = classify(v, inh)
    in_plane = {}
    for r in kept:
        if r.case == "jam" and r.check.startswith("in-plane cut sweep") and r.part in (
                "Tray rib", "Lower bell"):
            in_plane[r.part] = max(in_plane.get(r.part, 0.0), r.demand)
    mine: list[Row] = []
    supports = []
    for case in CASES:
        s_by, op_by = {}, {}
        for label, h in SPLITS.items():
            s = solve_path(v, case, h, "tray", 0.5, d)
            for placement in (0, 1):
                key = f"{label} p{placement}"
                s_by[key] = s
                op_by[key] = outer_plane(v, case, s, d, placement)
        ip = {k: x * (force(case) / CASES["jam"]) for k, x in in_plane.items()}
        mine += journal_rows(v, case, d) + pin_rows(v, case, d)
        mine += arm_rows(v, case, d, ip if case == "jam" else None) + link_rows(v, case, d)
        mine += tie_rows(v, case, d, op_by) + plate_rows(v, case, d, op_by, s_by)
        mine += frame_rows(v, case, d, op_by, s_by) + mortise_rows(v, case, d, op_by)
        mine += fork_block_rows(v, case, d)
        mine += bond_rows(v, case, d) + trunnion_rows(v, case, d)
        mine += plain_rows(v, case, d, kept)
        if d.get("column_bolts"):
            from spiderpig import fork_merged_sockets as sockets

            supports += sockets.rows(v, case, d, op_by)
    if supports:
        _retention(v, mine, sup, stale, supports)
    mine += tipping_rows(v, d)
    res = {"rows": kept + mine, "mine": mine, "kept": kept, "superseded": sup,
           "stale": stale, "rules": rules(v, d), "dims": d, "defaulted": defaulted}
    _MEMO.clear()
    _MEMO[(id(v), _LOAD.get())] = (v, res)
    return res


def checks(v):
    """Every counted row (A-compatible `fork_thin.Check`s)."""
    return list(evaluate(v)["rows"])


def min_sf(v, case="jam"):
    out: dict[str, float] = {}
    for c in checks(v):
        if c.case == case:
            out[c.part] = min(out.get(c.part, 99.0), c.sf)
    return out


def superseded(v):
    return [{"part": x["row"].part, "check": x["row"].check, "case": x["row"].case,
             "sf": round(x["row"].sf, 3), "source": x["row"].source, "reason": x["reason"],
             "replaced_by": " / ".join(p for p in x["by"] if p)}
            for x in evaluate(v)["superseded"]]


def faults(v):
    """Every failure, loudly: [] only when everything passes."""
    res = evaluate(v)
    out = [f"{r.case} SF {r.sf:.3f} < {SF_MIN[r.case]}: {r.part}: {r.check}"
           + (f" [{r.note}]" if r.note else "")
           for r in res["rows"] if r.sf < SF_MIN[r.case] - 1e-9]
    for name, value, limit, ok in res["rules"]:
        if not ok:
            out.append(f"rule: {name}: {value} (limit {limit})")
    out.extend(f"dimension {key!r} not given by the geometry (arm A's used)"
               for key in REQUIRED if key in res["defaulted"])
    out.extend(f"supersede rule matched nothing (stale): {rule}" for rule in res["stale"])
    names = {(r.part, r.check) for r in res["mine"]} | {(r.part, r.check)
                                                         for r in res["kept"]}
    for x in res["superseded"]:
        part, pre = x["by"]
        if not any((not part or p.startswith(part)) and pre in c for p, c in names):
            out.append(f"superseded {x['row'].part}: {x['row'].check} names a replacement "
                       f"that does not exist: {x['by']}")
    return out


def assumptions(v):
    res = evaluate(v)
    out = [
        f"Cases: work {force('work'):g} N and screen {force('screen'):g} N on sustained "
        f"ratings, jam {force('jam'):g} N on short-term ratings; 81 poses, both senses; no "
        "clutch or limiter credited.",
        "Inherited rows at 496 N are reported as the screen case; the 415 N working load is "
        "covered by them on the same ratings, and checked directly by this model.",
        f"Rolling (planar) shear {rating('rolling')} MPa: {PROVISIONAL['rolling']}.",
        f"G panel {G_PANEL:g} MPa, G planar {G_PLANAR[0]:g} / {G_PLANAR[1]:g} MPa (Koskisen); "
        "every torsion check takes the worse of the two ratios.",
        f"Face tension {RATING['face_tension']} MPa: {PROVISIONAL['face_tension']} (no row "
        "uses it: every face pull is on a glue line, which has no rating).",
        "Glue lines: none rated in tension (allow 0); face-bond shear on the rolling figure.",
        "Steel at 0.66 x proof: Grade 8 546, Grade 5 387, Grade 2 250 MPa; hardened dowels "
        "at 250 MPa (arm A's figure; no source for more).",
        f"Sheet tolerance rows (@tol) at {T_MIN:.2f} mm a ply (EN 315 sanded, recalled); pins "
        f"gauged at {D_PIN} mm.",
        "Pin couples: members at equal, 30/70 toward the link and link-takes-all; journals "
        "elastic at equal and 30/70, plastic with either side taking all. A stiffness "
        "estimate (arm twist far softer than link bending) puts the couple mostly on the "
        "link, inside the checked range.",
        "The rib's out-of-plane balance: the side thrust times the arm and any couple left "
        "after the lip pair's equal split go through the tray to the plain lip as a force "
        "pair (counted), or through the drive lip journals (counted as a plastic extreme).",
        "The bell is rigid on its two O2 bores; the O2 axle a simple beam on the frame and "
        "the drive plate (no bore fixity).",
        "Outer drive plate: ties are fixed-guided legs (E 6.8 GPa, shear on G panel / G "
        "planar), twist stiffness orthotropic; the out-of-plane balance on the ties' axial "
        "forces and the O2 bolt; a tie in tension needs a keeper (none credited).",
        "Drive frame cuts: torsion on each run of plies alone, no portal action between the "
        "legs (conservative).",
        "Bonded blocks: rigid-block peel on the bonded face (an upper bound; no laminate "
        "bending credit).",
        "Block clamp preload is a declared figure, not measured.",
        "Tipping: the geometry's mass and CoG estimate (fork_merged.tipping), not a weighing.",
    ]
    out.extend(f"dimension {key!r} taken from arm A (the merged geometry did not set it)"
               for key in res["defaulted"])
    return out


def report(v):
    res = evaluate(v)
    sf = min_sf(v, "jam")
    rows = res["rows"]
    return {
        "min_jam_sf": round(min(sf.values()), 3),
        "weakest_jam": sorted((round(x, 3), k) for k, x in sf.items())[:12],
        "min_sf_by_case": {c: round(min((r.sf for r in rows if r.case == c), default=99.0),
                                    3) for c in CASES},
        "faults": faults(v),
        "rules": [{"rule": n, "value": val, "limit": lim, "ok": ok}
                  for n, val, lim, ok in res["rules"]],
        "superseded": superseded(v),
        "counted_rows": len(rows), "merged_rows": len(res["mine"]),
        "inherited_kept": len(res["kept"]), "inherited_superseded": len(res["superseded"]),
        "assumptions": assumptions(v),
        "rows": [r.__dict__ | {"sf": round(r.sf, 3)} for r in rows],
    }
