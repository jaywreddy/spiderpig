"""Fork's bottle mounting over the full swing: a standalone screening study.

Fork Travel (``fork_travel.build(size)``) holds each of the five bottles on a
shallow neck V (``cradle_fittings.fittings("neck", size)``), a body V, two body
straps and a padded heel rest, each fitting held by flush 1/4-20 locks in the side
ribs. This module checks, for every bottle and every whole degree of the real
RCM motion (-50 deg rest, neck up, to +30 deg pouring):

* the gravity split between the two V's with the wine's free surface (every fill
  the bottle can still hold at that tilt), so a negative (lifting) reaction shows;
* the axial load: into the heel at rest, out through the mouth when pouring, and
  how much of that wet liner friction can carry;
* each V's real contact (line, flank, taper over the seat) and the heel
  pad's overlap with the standing ring;
* the 1/4-20 lock positions, their shear, the rib ligament around them;
* a positive shoulder restraint (a padded split collar with a two-leg webbing
  bridle to cam buckles behind the heel rest), its exact target geometry, and its
  gaps to the front V, straps, rear V, heel rest, side lands, receiver, funnel and
  the drip paths;
* the mouth's offset from the remote centre if liners or the neck index are wrong;
* tip margin on the twin runners (twin runners replace the plinth, the receiver
  bridge is removable and given no credit; the lip stays at y = 550).

Frames: tray ``u`` from the mouth toward the heel, ``v`` up from the axis, ``z``
across; world ``x`` toward the heel, ``y`` up, the lip at (0, 550, 0). Forces N.

A screen of the outlines and assumptions listed in :data:`ASSUMPTIONS`, not a
strength, safety or food-contact rating. ``python -m spiderpig.fork_mounts``
prints the JSON (``--summary`` a short table).
"""

from __future__ import annotations

import argparse
import json
import math
from functools import cache
from itertools import pairwise
from typing import Any

import numpy as np
from shapely import LineString, MultiPoint, Point, Polygon, box

from spiderpig import cradle_budget as budget
from spiderpig import cradle_budget_clearance as bc
from spiderpig import cradle_fittings as cf
from spiderpig import cradle_forms as forms
from spiderpig import cradle_forms_drip as drip

KEY = "fork"
G = 9.81
SIN60, COS30 = math.sin(math.radians(60)), math.cos(math.radians(30))

GLASS_KG = {"standard": 0.9, "magnum": 1.8, "jeroboam": 3.2, "imperial": 4.0,
            "methuselah": 5.1}
"""Empty glass (kg), toward the heavy end of each format (sparkling glass)."""
WINE_L = {"standard": 0.75, "magnum": 1.5, "jeroboam": 3.0, "imperial": 6.0,
          "methuselah": 6.0}
RHO_WINE = 0.995e-6          # kg/mm^3
RHO_GLASS = 2.5e-6           # kg/mm^3
BASE_SHARE = 0.15            # of the glass mass, in a thickened base at length - 8
BORE = 0.62                  # mouth bore / lip radius (cradle_forms.bottle_mesh)
MU_WET = 0.3                 # liner on wet glass, a low assumed value
HANDLING = 3.0               # sizing target over the static demand (bumps, hands)
LINER_SET = 0.5              # mm the 2 mm liner can take up before an edge bears
RING = (0.70, 0.95)          # standing ring, fraction of the base radius
LOCK_D, RIB_T = 6.35, 18.0
FILLS = tuple(round(i/20, 3) for i in range(21))

# The shoulder restraint.
COLLAR_GAP = 6.0             # aft of the neck V's rear face
COLLAR_LAND = 12.0           # radial rise of shoulder the liner bears on
COLLAR_MIN_L = 14.0
COLLAR_PAD, COLLAR_SHELL, COLLAR_EAR = 3.0, 9.0, 10.0
WEB_W, WEB_T = 20.0, 1.5     # polyester webbing, low stretch
ANCHOR_RADIUS = 97.0           # anchor slot outside the glass near the heel
HEEL_TOP_EDGE = 8.0          # heel rest wood kept above the slot (rest top v = 42)
STRAP_T = 3.0
TAIL_TOP = -6.0              # strap tails run v = -33 .. -6 to the ribs
LAND_Z = 113.0               # inner face of the side bearing lands
RIB_Z = 131.0

ASSUMPTIONS = [
    "Bottles are cradle_budget_clearance.BOTTLES outlines; standing ring, punt and "
    "glass tolerance are not traced except as stated.",
    "Glass mass GLASS_KG, a uniform wall computed from it plus 15% in the base; "
    "wine 0.995 kg/L at the nominal volume, capped at what the bottle holds at "
    "each tilt below the lip's lower bore edge.",
    "The modelled interior has no punt and exceeds a brimful bottle, so the wine "
    "sits slightly further aft than in a real bottle.",
    "Quasi-static: the screw drive's angular acceleration is negligible; HANDLING "
    "(3x static) is a sizing target for the restraint, not a rating.",
    "V reactions act through the bottle axis (line contact on each 30 deg flank); "
    "heel and restraint act on the axis; friction only where stated (mu 0.3, wet).",
    "Gaps to receiver and funnel are side projections of the whole width, as "
    "cradle_fittings.clearance: conservative, every piece counted at every z.",
    "The two runner contact outlines give the support polygon; "
    "wood and bottle masses included, drive steel, empty receiver and hardware omitted.",
    "The travel model includes the collar envelope and straps. Buckles and ears use outlines.",
]

FAILURE_MODES = [
    "Collar seated on the neck cylinder instead of the shoulder slides forward "
    "with the bottle: the contoured liner must bear on the stated shoulder band.",
    "Unequal leg adjustment puts the whole forward load on one leg and cocks the "
    "collar; the yaw it puts on the neck V is reported (one_leg_*).",
    "Wet glass or a wet label lowers liner friction: without the restraint the "
    "bottle relies on friction and strap preload at full tilt (see slide_*).",
    "Neck V left at another bottle's index moves the mouth off the remote centre "
    "(mouth.*); the lip then wanders on an arc through the swing.",
    "A saddle taper beyond the liner's take-up bears on one edge of a V.",
    "Deep champagne punts and large bases meet the 93 x 178 mm heel pad only on "
    "part of the standing ring (heel.ring_covered).",
    "Webbing stretch or creep lets the bottle move forward until the collar "
    "bears; use low-stretch polyester and re-snug at each loading.",
    "Strap omission leaves only gravity holding the neck in a 24 mm deep V; "
    "lateral knocks are reported as the g to start climbing out.",
    "Drips and runback that reach the collar wet its liner (drip.* distances).",
]


def _r(x, nd=1):
    return None if x is None else round(float(x), nd)


def _bottle(key):
    return cf.BOTTLE[key]


def _world(u, v, tilt):
    t = math.radians(tilt)
    return (u*math.cos(t) - v*math.sin(t), 550 + u*math.sin(t) + v*math.cos(t))


# --- Mass, wine and load split ---------------------------------------------

@cache
def _glass(key) -> dict[str, Any]:
    b = _bottle(key)
    us = np.arange(0.0, b.length + 0.5, 1.0)
    rs = np.array([b.radius_at(u) for u in us])
    ds = np.hypot(np.diff(us), np.diff(rs))
    rm = (rs[1:] + rs[:-1])/2
    um = (us[1:] + us[:-1])/2
    da = 2*math.pi*rm*ds
    area = float(da.sum() + math.pi*rs[-1]**2)
    wall = (1-BASE_SHARE)*GLASS_KG[key]/(RHO_GLASS*area)
    shell_u = float((da*um).sum() + math.pi*rs[-1]**2*b.length)/area
    com = (1-BASE_SHARE)*shell_u + BASE_SHARE*(b.length-8)
    return {"kg": GLASS_KG[key], "wall_mm": wall, "com_u": com}


@cache
def _interior(key):
    """Cells (u, v) with their volume (mm^3): the axisymmetric bore integrated in z."""
    b = _bottle(key)
    wall = _glass(key)["wall_mm"]
    du, dv = 2.0, 1.0
    u = np.arange(du/2, b.length, du)
    ri = np.maximum(np.array([b.radius_at(x) for x in u]) - wall, 0)
    v = np.arange(-ri.max() + dv/2, ri.max(), dv)
    half = np.sqrt(np.clip(ri[:, None]**2 - v[None, :]**2, 0, None))
    vol = 2*half*du*dv
    uu, vv = np.meshgrid(u, v, indexing="ij")
    keep = vol > 0
    return uu[keep], vv[keep], vol[keep]


@cache
def _wine(key, tilt):
    """Retained litres and (litres, u, v) of the wine's centroid for every fill."""
    u, v, vol = _interior(key)
    t = math.radians(tilt)
    h = u*math.sin(t) + v*math.cos(t)
    spill = -BORE*_bottle(key).profile()[0][1]*math.cos(t)
    order = np.argsort(h)
    hs, vs = h[order], vol[order]
    cum = np.cumsum(vs)
    kept = float(cum[np.searchsorted(hs, spill)-1]) if np.any(hs < spill) else 0.0
    cu, cv = np.cumsum(vs*u[order]), np.cumsum(vs*v[order])
    out = []
    for f in FILLS:
        want = min(f*WINE_L[key]*1e6, kept)
        if want <= 0:
            out.append((0.0, 0.0, 0.0))
            continue
        i = min(int(np.searchsorted(cum, want)), len(cum)-1)
        out.append((float(cum[i])/1e6, float(cu[i]/cum[i]), float(cv[i]/cum[i])))
    return kept/1e6, out


def split(key, tilt, litres, wine_u, wine_v) -> dict[str, Any]:
    """Static reactions in the tray frame: V normals (+v pushes the bottle up) and
    the axial load (+ into the heel, - out through the mouth)."""
    f = cf.fittings("neck", key)
    gl = _glass(key)
    m = gl["kg"] + litres*RHO_WINE*1e6
    uc = (gl["kg"]*gl["com_u"] + (m-gl["kg"])*wine_u)/m
    vc = (m-gl["kg"])*wine_v/m
    w = m*G
    t = math.radians(tilt)
    uf, ur = 61.0, f["rear_u"]
    rear = w*((uc-uf)*math.cos(t) - vc*math.sin(t))/(ur-uf)
    front = w*math.cos(t) - rear
    return {"weight_n": w, "com_u": uc, "com_v": vc, "front_n": front, "rear_n": rear,
            "axial_n": -w*math.sin(t)}


@cache
def loads(key) -> dict[str, Any]:
    rows = []
    for tilt in range(-50, 31):
        kept, fills = _wine(key, tilt)
        for f, (litres, wu, wv) in zip(FILLS, fills, strict=True):
            rows.append({"tilt": tilt, "fill": f, "litres": litres, "kept_l": kept,
                         **split(key, tilt, litres, wu, wv)})
    front = min(rows, key=lambda r: r["front_n"])
    rear = min(rows, key=lambda r: r["rear_n"])
    heel = max(rows, key=lambda r: r["axial_n"])
    fwd = min(rows, key=lambda r: r["axial_n"])
    fmax = max(r["front_n"] for r in rows)
    rmax = max(r["rear_n"] for r in rows)
    # Friction the V liners can carry against the forward pull, unrestrained.
    worst = min(rows, key=lambda r: MU_WET*(r["front_n"]+r["rear_n"])/COS30 + r["axial_n"])
    cap = MU_WET*(worst["front_n"]+worst["rear_n"])/COS30
    need = max(0.0, HANDLING*-worst["axial_n"]*COS30/MU_WET - (worst["front_n"]+worst["rear_n"]))
    full = split(key, -50, *_wine(key, -50)[1][-1])
    return {
        "glass_kg": GLASS_KG[key], "wall_mm": _r(_glass(key)["wall_mm"], 2),
        "glass_com_u": _r(_glass(key)["com_u"]),
        "wine_kept_at_rest_l": _r(_wine(key, -50)[0], 2),
        "wine_kept_at_30_l": _r(_wine(key, 30)[0], 2),
        "full_weight_n": _r(full["weight_n"]), "full_com_u": _r(full["com_u"]),
        "front_share_at_rest": _r(full["front_n"]/(full["weight_n"]*math.cos(math.radians(50))), 3),
        "front_min_n": _r(front["front_n"]), "front_min_at": [front["tilt"], front["fill"]],
        "rear_min_n": _r(rear["rear_n"]), "rear_min_at": [rear["tilt"], rear["fill"]],
        "front_max_n": _r(fmax), "rear_max_n": _r(rmax),
        "negative_lift": front["front_n"] < 0 or rear["rear_n"] < 0,
        "heel_max_n": _r(heel["axial_n"]), "heel_max_at": [heel["tilt"], heel["fill"]],
        "forward_max_n": _r(-fwd["axial_n"]), "forward_max_at": [fwd["tilt"], fwd["fill"]],
        "slide_friction_n": _r(cap), "slide_demand_n": _r(-worst["axial_n"]),
        "slide_at": [worst["tilt"], worst["fill"]],
        "slides_unrestrained": cap < -worst["axial_n"],
        "strap_downforce_needed_n": _r(need),
        "_rows": rows,
    }


# --- Seats, heel, straps -----------------------------------------------------

def _v_seat(key, end) -> dict[str, Any]:
    f = cf.fittings("neck", key)
    u, width = (61.0, 18.0) if end == "front" else (f["rear_u"], 36.0)
    r0, r1 = cf.radii(key, u-width/2, u+width/2)
    rise = max(v for _, v in f[end+"_profile"]) - f[end+"_v"]
    z_top = rise*math.tan(math.radians(cf.HALF_ANGLE))
    rc = r1 + cf.LINER
    z_c = rc*math.sin(math.radians(30))
    v_c = f[end+"_v"] + z_c*math.tan(math.radians(30))
    along = (z_top - z_c)/COS30
    lam = loads(key)[end+"_max_n"]
    n = lam/(2*COS30)
    us = np.linspace(u-width/2, u+width/2, 37)
    big = us[int(np.argmax([_bottle(key).radius_at(x) for x in us]))]
    return {
        "u": u, "span_u": [u-width/2, u+width/2], "apex_v": _r(f[end+"_v"], 2),
        "peg_v": _r(f[end+"_peg_v"], 2), "glass_r": [_r(r0, 2), _r(r1, 2)],
        "contact_z": _r(z_c, 2), "contact_v": _r(v_c, 2),
        "flank_top_z": _r(z_top, 2), "flank_left_mm": _r(z_top - z_c, 2),
        "glass_over_apex_mm": _r(-f[end+"_v"] - r1, 2),
        "taper_mm": _r(r1 - r0, 2), "edge_bearing": (r1 - r0) > LINER_SET,
        "bears_at_u": _r(big) if (r1 - r0) > LINER_SET else None,
        "flank_n_max": _r(n), "line_load_n_per_mm": _r(n/width, 2),
        "lift_to_unseat_mm": _r(along*math.sin(math.radians(30))),
        "lateral_g_to_climb": _r(math.tan(math.radians(30) + math.atan(MU_WET)), 2),
        "lateral_g_to_climb_dry_free": _r(math.tan(math.radians(30)), 2),
    }


def _heel(key) -> dict[str, Any]:
    f = cf.fittings("neck", key)
    b = _bottle(key)
    rb = b.radius_at(b.length)
    ring = Point(0, 0).buffer(RING[1]*rb, 64).difference(Point(0, 0).buffer(RING[0]*rb, 64))
    pad = box(-89, -55, 89, 38)          # (z, v): Heel pad in fit_tray
    on = ring.intersection(pad)
    pts = np.array(on.representative_point().coords) if not on.is_empty else None
    h = loads(key)["heel_max_n"]
    return {"face_u": _r(f["heel_u"]), "rest_u": [_r(f["heel_u"]), _r(f["heel_u"]+cf.HEEL_T)],
            "base_r": _r(rb), "ring_r": [_r(RING[0]*rb), _r(RING[1]*rb)],
            "ring_covered": _r(on.area/ring.area, 3),
            "contact_mm2": _r(on.area, 0),
            "pad_pressure_kpa": _r(h/on.area*1e3 if on.area else None),
            "contact_example_zv": None if pts is None else [_r(pts[0][0]), _r(pts[0][1])],
            "load_n": h}


def _straps(key):
    f = cf.fittings("neck", key)
    b = _bottle(key)
    out = []
    blocks = [(52, 70), (f["rear_u"]-cf.BODY_W/2, f["rear_u"]+cf.BODY_W/2)]
    blocks.append((f["heel_u"], f["heel_u"]+cf.HEEL_T))
    for u in f["straps"]:
        a, z = u - cf.STRAP_W/2, u + cf.STRAP_W/2
        gap = min(max(lo - z, a - hi) for lo, hi in blocks)
        out.append({"u": _r(u), "span_u": [_r(a), _r(z)],
                    "band_r": _r(cf.radii(key, a, z)[1] + STRAP_T),
                    "on_body": a > b.shoulder, "behind_shoulder_mm": _r(a - b.shoulder),
                    "gap_to_fitting_mm": _r(gap), "tails_v": [-33, -6],
                    "tails_z": [_r(b.radius_at(u)+1), RIB_Z]})
    return out


# --- Locks -------------------------------------------------------------------

@cache
def _model(key):
    from spiderpig import fork_travel

    return fork_travel.build(key)


def _locks(key) -> dict[str, Any]:
    m = _model(key)
    f = cf.fittings("neck", key)
    rib = next(p.poly for p in m.panels if p.name == "Tray rib")
    ld = loads(key)
    shear = {"front": ld["front_max_n"]/2, "rear": ld["rear_max_n"]/2,
             "heel": max(ld["heel_max_n"], ld["forward_max_n"])/2}
    out = []
    for name, (u, v) in zip(("front", "rear", "heel"), forms._mounts(f), strict=True):
        hole = forms.mortise(u, v, 0.2)
        rest, tilt = _world(u, v, -50), _world(u, v, 30)
        out.append({"fitting": name, "u": _r(u), "v": _r(v, 2), "z": [-140, 140],
                    "world_rest": [_r(rest[0]), _r(rest[1])],
                    "world_full_tilt": [_r(tilt[0]), _r(tilt[1])],
                    "rib_ligament_mm": _r(rib.exterior.distance(hole), 2),
                    "shear_each_n": _r(shear[name]),
                    "shear_each_target_n": _r(HANDLING*shear[name]),
                    "bearing_mpa": _r(shear[name]/(LOCK_D*RIB_T), 3)})
    vs = [cf.fittings("neck", k)["front_peg_v"] for k in cf.SIZES]
    return {"locks": out, "neck_slot_v": [_r(min(vs), 2), _r(max(vs), 2)],
            "neck_slot_len_mm": _r(max(vs)-min(vs), 2)}


# --- Shoulder restraint ------------------------------------------------------

def _upper_hull(pts):
    hull = []
    for p in pts:
        while len(hull) >= 2:
            (x1, y1), (x2, y2) = hull[-2], hull[-1]
            if (x2-x1)*(p[1]-y1) - (y2-y1)*(p[0]-x1) >= 0:
                hull.pop()
            else:
                break
        hull.append(p)
    return hull


@cache
def _collar(key) -> dict[str, Any]:
    b = _bottle(key)
    f = cf.fittings("neck", key)
    v_aft = f["front_u"] + cf.BODY_W/2
    r = b.radius_at
    junction = next(u for u in np.arange(v_aft, b.length, 0.5) if r(u+2) - r(u) > 0.2)
    # The steepest band of shoulder that rises COLLAR_LAND in at least COLLAR_MIN_L.
    best = None
    for ua in np.arange(max(v_aft + COLLAR_GAP, junction - 6), b.shoulder, 0.5):
        ra = r(ua)
        ub = next((u for u in np.arange(ua + COLLAR_MIN_L, b.length, 0.5)
                   if r(u) - ra >= COLLAR_LAND), None)
        if ub is None:
            break
        a = math.atan2(r(ub) - ra, ub - ua)
        if best is None or a > best[0] + 1e-9:
            best = (a, float(ua), float(ub), ra)
    if best is None:
        raise ValueError(f"{key}: no shoulder band rises {COLLAR_LAND} mm")
    _, ua, ub, ra = best
    rb = r(ub)
    us = np.arange(ua, ub + 0.01, 0.5)
    slope = [math.degrees(math.atan2(r(x+0.5)-r(x-0.5), 1.0)) for x in us]
    alpha = math.degrees(math.atan2(rb - ra, ub - ua))
    return {"ua": float(ua), "ub": float(ub), "ra": ra, "rb": rb, "alpha": alpha,
            "slope_max": max(slope), "outer": rb + COLLAR_PAD + COLLAR_SHELL}


def _leg_path(key, c):
    """Taut leg in a meridian plane from the collar lug to the heel rest slot."""
    b = _bottle(key)
    f = cf.fittings("neck", key)
    straps = [(u - cf.STRAP_W/2, u + cf.STRAP_W/2) for u in f["straps"]]
    anchor_r = ANCHOR_RADIUS  # a single pair of bridle slots for every size
    pts = [(c["ub"], c["outer"])]
    for u in np.arange(math.ceil(c["ub"]) + 1, f["heel_u"], 1.0):
        rr = b.radius_at(u) + WEB_T/2
        if any(a <= u <= z for a, z in straps):
            rr += STRAP_T
        pts.append((float(u), rr))
    pts.append((f["heel_u"], anchor_r))
    hull = _upper_hull(pts)
    return hull, anchor_r


@cache
def _phi():
    """One leg elevation for every size: over the strap tails, under the heel rest's top."""
    best = None
    for phi in np.arange(0, 30.01, 0.25):
        t = math.radians(phi)
        worst = math.inf
        for key in cf.SIZES:
            hull, ra = _leg_path(key, _collar(key))
            f = cf.fittings("neck", key)
            for u in f["straps"]:
                rho = _interp(hull, u)
                worst = min(worst, rho*math.sin(t) - WEB_W/2*math.cos(t) - (TAIL_TOP + 3))
            top = ra*math.sin(t) + (WEB_W/2 + 1)*math.cos(t)
            worst = min(worst, 42 - HEEL_TOP_EDGE - top)
        if best is None or worst > best[1]:
            best = (float(phi), worst)
    assert best is not None
    return best


def _interp(path, u):
    for (u0, r0), (u1, r1) in pairwise(path):
        if u0 <= u <= u1:
            return r0 + (r1-r0)*(u-u0)/(u1-u0) if u1 > u0 else max(r0, r1)
    return path[-1][1]


def restraint(key) -> dict[str, Any]:
    b = _bottle(key)
    f = cf.fittings("neck", key)
    c = _collar(key)
    hull, anchor_r = _leg_path(key, c)
    phi, phi_margin = _phi()
    t = math.radians(phi)
    first = math.atan2(hull[1][1]-hull[0][1], hull[1][0]-hull[0][0])
    last = math.atan2(hull[-1][1]-hull[-2][1], hull[-1][0]-hull[-2][0])
    length = sum(math.dist(p, q) for p, q in pairwise(hull))
    contact = [(p[0], p[1]) for p in hull[1:-1]]
    ld = loads(key)
    static = ld["forward_max_n"]
    target = HANDLING*static
    leg_t = target/(2*math.cos(last))
    collar_axial = 2*leg_t*math.cos(first)
    area = math.pi*(c["rb"]**2 - c["ra"]**2)
    hoop = collar_axial/(2*math.pi*math.tan(math.radians(c["alpha"])))
    # One leg carrying everything: its pull, off-axis at the lug, yaws the neck.
    lug_z = c["outer"]*math.cos(t)
    yaw = target*lug_z
    one_leg_lateral = yaw/(f["rear_u"] - 61.0)

    def xyz(u, rho, s):
        return [_r(u), _r(rho*math.sin(t)), _r(s*rho*math.cos(t))]

    gaps = {
        "collar_to_neck_v_mm": _r(c["ua"] - (f["front_u"] + cf.BODY_W/2)),
        "collar_to_strap_mm": _r(f["straps"][0] - cf.STRAP_W/2 - c["ub"]),
        "collar_aft_of_drip_band_mm": _r(c["ua"] - drip.BAND),
        "leg_over_strap_tails_mm": _r(min(
            _interp(hull, u)*math.sin(t) - WEB_W/2*math.cos(t) - TAIL_TOP
            for u in f["straps"])),
        "leg_over_rear_v_mm": _r(min(_interp(hull, u)*math.sin(t) - WEB_W/2*math.cos(t)
                                     for u in (f["rear_u"]-18, f["rear_u"]+18))
                                 - max(v for _, v in f["rear_profile"])),
        "slot_under_heel_top_mm": _r(42 - anchor_r*math.sin(t) - (WEB_W/2+1)*math.cos(t)),
        "slot_outside_base_mm": _r(anchor_r - b.radius_at(b.length) - WEB_W/2*math.sin(t)),
        "leg_to_side_land_z_mm": _r(LAND_Z - max(
            _interp(hull, u)*math.cos(t) + WEB_W/2*math.sin(t)
            for u in np.arange(c["ub"], min(f["heel_u"], 200), 1.0))
            if c["ub"] < 200 else RIB_Z - c["outer"]),
        "leg_to_rib_z_mm": _r(RIB_Z - max(r*math.cos(t) + WEB_W/2*math.sin(t) for _, r in hull)),
        "collar_ear_to_rib_z_mm": _r(LAND_Z - c["outer"]),
    }
    return {
        "collar": {
            "kind": "padded split collar, contoured liner, halves split top and bottom",
            "front_face_u": _r(c["ua"]), "aft_face_u": _r(c["ub"]),
            "length_mm": _r(c["ub"]-c["ua"]),
            "liner_bears_r": [_r(c["ra"], 2), _r(c["rb"], 2)],
            "bore_r_at_front": _r(c["ra"] + COLLAR_PAD, 2),
            "outer_r": _r(c["outer"], 2), "ear_r": _r(c["outer"] + COLLAR_EAR, 2),
            "split_screws_uvz": [[_r((c["ua"] + c["ub"])/2), _r(s*(c["outer"] + COLLAR_EAR/2)),
                                  0] for s in (1, -1)],
            "lugs_uvz": [xyz(c["ub"], c["outer"], s) for s in (1, -1)],
            "shoulder_mean_deg": _r(c["alpha"]), "shoulder_max_deg": _r(c["slope_max"]),
            "bearing_area_mm2": _r(area, 0),
            "bearing_kpa_at_target": _r(collar_axial/area*1e3),
            "split_screw_tension_n": _r(hoop),
            "wedging": c["alpha"] < 20,
        },
        "legs": {
            "elevation_deg": phi, "elevation_margin_mm": _r(phi_margin),
            "webbing": f"{WEB_W:g} x {WEB_T:g} mm low-stretch polyester, two legs",
            "path_u_rho": [[_r(u), _r(rho)] for u, rho in hull],
            "wraps_glass_u": [_r(contact[0][0]), _r(contact[-1][0])] if contact else None,
            "length_mm": _r(length),
            "first_deg": _r(math.degrees(first)), "last_deg": _r(math.degrees(last)),
            "slots_uvz": [xyz(f["heel_u"], anchor_r, s) for s in (1, -1)],
            "slot_through_rest_u": [_r(f["heel_u"]), _r(f["heel_u"] + cf.HEEL_T)],
            "heel_pad_notch": anchor_r*math.cos(t) - WEB_W/2*math.sin(t) < 89 + 2,
            "buckles_uvz": [xyz(f["heel_u"] + cf.HEEL_T + 6, anchor_r, s) for s in (1, -1)],
        },
        "loads": {
            "forward_static_n": static, "target_n": _r(target),
            "leg_tension_n": _r(leg_t), "collar_axial_n": _r(collar_axial),
            "wrap_axial_n": _r(target - collar_axial),
            "heel_locks_net_n": _r(target),
            "one_leg_yaw_nmm": _r(yaw, 0), "one_leg_neck_lateral_n": _r(one_leg_lateral),
            "preload_note": "snug 20-40 N per leg; the loop closes through the heel rest, "
                            "so preload adds nothing to the locks",
        },
        "gaps": gaps,
        "_side": _restraint_side(key, c, hull, anchor_r, t),
    }


def _restraint_side(key, c, hull, anchor_r, t) -> dict[str, Any]:
    """Side-view outlines (u, v) of the restraint's parts for the sweep checks."""
    f = cf.fittings("neck", key)
    e = c["outer"] + COLLAR_EAR
    up = [(u, r*math.sin(t) + WEB_W/2*math.cos(t)) for u, r in hull]
    lo = [(u, r*math.sin(t) - WEB_W/2*math.cos(t)) for u, r in hull]
    a = f["heel_u"] + cf.HEEL_T
    va = anchor_r*math.sin(t)
    return {"collar": bc._rect(c["ua"], c["ub"], -e, e), "legs": up + lo[::-1],
            "buckles": bc._rect(a, a + 14, va - 16, va + 16)}


# --- Sweeps: receiver, funnel, drips -----------------------------------------

def sweep_gaps(key, parts=None) -> dict[str, Any]:
    if parts is None:
        parts = restraint(key)["_side"]
    cx, lip, inside = drip.WIDE_RIM
    pivot = budget.LAYOUT.pivot
    out = {"existing": cf.clearance("neck", key, wide=True)}
    for name, diameter, height in (("receiver", 240, lip-75), ("funnel", 2*inside+6, lip)):
        rec = bc._rect(cx-diameter/2, cx+diameter/2, 18, height)
        gaps = []
        for part, shape in parts.items():
            gap, ang = bc._worst(
                lambda th, p=shape, g=rec: bc.vertical_gap(bc.place(p, th, pivot), g)[0],
                budget.LAYOUT)
            if gap is not None:
                gaps.append((gap, part, ang))
        gap, part, ang = min(gaps) if gaps else (None, None, None)
        out["restraint_"+name] = {"mm": _r(gap, 2), "part": part, "tilt": ang}
    return out


def drips(key) -> dict[str, Any]:
    """Distances from the drop and jet paths to the collar (side view)."""
    b = _bottle(key)
    collar = Polygon(restraint(key)["_side"]["collar"])
    out = {}
    cases = [("lip", 0, 0.0, b.profile()[0][1]),
             ("runback", drip.BAND, 0.0, b.radius_at(drip.BAND) + 2)]
    cases += [("jet", 0, s, min(12.0, b.r_neck - 3)) for s in (0.5, 0.8)]
    for kind, u, speed, r in cases:
        start = -10 if kind == "jet" else -50
        d = min(collar.distance(LineString(drip.trace(deg, speed, u, r, drip.HEIGHT)[1]))
                for deg in range(start, 31))
        out[f"{kind}_{speed:g}" if kind == "jet" else kind] = _r(d, 2)
    return out


# --- Mouth, tip --------------------------------------------------------------

def _line_at_mouth(uf, df, ur, dr):
    return df + (dr - df)*(0 - uf)/(ur - uf)


def pour_paths(key) -> list[dict]:
    """At z=0 the narrower blade has a 4 mm recess under the theoretical V apex."""
    setting = cf.fittings("neck", key)
    v = setting["front_v"]
    h = setting["heel_u"]
    rear = setting["rear_u"]
    wood = box(52, v-13, 70, v-4).union(box(h, -58, h+18, 42)).union(
        box(rear-18, min(y for _, y in setting["rear_profile"]), rear+18, setting["rear_v"]))
    return drip.assess(setting, _bottle(key), wide=True, wood=wood)


def mouth(key) -> dict[str, Any]:
    f = cf.fittings("neck", key)
    uf, ur = 61.0, f["rear_u"]
    drop = cf.LINER/SIN60
    rows = {
        "no_liners_mm": _line_at_mouth(uf, -drop, ur, -drop),
        "front_liner_missing_mm": _line_at_mouth(uf, -drop, ur, 0),
        "rear_liner_missing_mm": _line_at_mouth(uf, 0, ur, -drop),
        "liners_set_0p5_mm": _line_at_mouth(uf, -LINER_SET/SIN60, ur, -LINER_SET/SIN60),
    }
    # Glass tolerance, RSS: neck radius +-0.4, body radius +-0.75 %; liners +-0.3.
    b = _bottle(key)
    df = math.hypot(0.4, 0.3)/SIN60
    dr = math.hypot(0.0075*b.r, 0.3)/SIN60
    rows["tolerance_rss_mm"] = math.hypot(_line_at_mouth(uf, df, ur, 0),
                                          _line_at_mouth(uf, 0, ur, dr))
    wrong: dict[str, float] = {}
    for other in cf.SIZES:
        if other == key:
            continue
        dv = cf.fittings("neck", other)["front_v"] - f["front_v"]
        wrong[other] = round(_line_at_mouth(uf, dv, ur, 0), 1)
    out: dict[str, Any] = {k: round(v, 2) for k, v in rows.items()}
    out["neck_index_wrong_mm"] = wrong
    worst = max(abs(v) for v in wrong.values())
    # The offset mouth swings on an arc about the remote centre over the 80 deg tilt.
    out["wrong_index_lip_wander_mm"] = round(2*worst*math.sin(math.radians(40)), 1)
    rims = pour_paths(key)
    margin = min(t["rim_margin_mm"] for t in rims if t["release"] == "lip")
    out["funnel_lip_margin_mm"] = margin
    out["no_liners_within_margin"] = abs(out["no_liners_mm"]) < margin
    out["wrong_index_within_margin"] = worst < margin
    return out


def tip(key) -> dict[str, Any]:
    """Two-runner support margin with the estimated liquid and glass mass."""
    m = _model(key)
    pts = [xy for p in m.panels if p.name.endswith("runner") for xy in p.poly.exterior.coords]
    support = MultiPoint(pts).convex_hull
    wood = []
    for p in m.panels:
        a, b = p.poly.centroid.coords[0]
        z = (p.lo + p.hi)/2
        local = {"z": (a, b, z), "y": (a, z, b), "x": (z, b, a)}[p.axis]
        wood.append((p.litres*0.70, local, p.path))
    ld = loads(key)
    worst = None
    xs, zs = [], []
    by_tilt = {}
    for r in ld["_rows"]:
        by_tilt.setdefault(r["tilt"], []).append(r)
    for i, row in enumerate(m.rows):
        tilt = round(row["tilt"])
        base = [(kg, forms.world(v, path[i]) if path else v) for kg, v, path in wood]
        for r in by_tilt[tilt]:
            mass = r["weight_n"]/G
            pos = forms.world((r["com_u"], r["com_v"], 0), (*forms.LIP, 0, row["tilt"]))
            items = [*base, (mass, pos)]
            w = sum(k for k, _ in items)
            cx = sum(k*v[0] for k, v in items)/w
            cz = sum(k*v[2] for k, v in items)/w
            xs.append(cx)
            zs.append(cz)
            pt = Point(cx, cz)
            d = pt.distance(support.boundary)*(1 if support.contains(pt) else -1)
            if worst is None or d < worst[0]:
                worst = (d, tilt, r["fill"], w, cx)
    assert worst is not None
    x0, z0, x1, z1 = support.bounds
    return {"support_x": [_r(x0), _r(x1)], "support_z": [_r(z0), _r(z1)],
            "min_edge_mm": _r(worst[0]), "at": [worst[1], worst[2]],
            "total_kg": _r(worst[3], 2), "com_x": _r(worst[4]),
            "com_x_range": [_r(min(xs)), _r(max(xs))], "com_z_range": [_r(min(zs)), _r(max(zs))],
            "tip_force_at_530mm_n": _r(worst[0]*worst[3]*G/530)}


# --- Report ------------------------------------------------------------------

def size_report(key) -> dict[str, Any]:
    """Everything for one bottle; :func:`report` cleans it to plain JSON."""
    ld = {k: v for k, v in loads(key).items() if not k.startswith("_")}
    rs = restraint(key)
    rs.pop("_side")
    flags = []
    if ld["negative_lift"]:
        end = "front" if ld["front_min_n"] < 0 else "rear"
        flags.append(f"{end} V reaction reaches {ld[end + '_min_n']} N at "
                     f"{ld[end + '_min_at']} (tilt, fill): held there only by straps/collar")
    if ld["wine_kept_at_rest_l"] < WINE_L[key]:
        flags.append(f"outline holds only {ld['wine_kept_at_rest_l']} L at rest below the lip "
                     f"(nominal {WINE_L[key]:g}): fill capped, real loads somewhat higher")
    if ld["slides_unrestrained"]:
        flags.append(f"slides forward without the restraint at {ld['slide_at']}")
    for end in ("front", "rear"):
        s = _v_seat(key, end)
        if s["edge_bearing"]:
            flags.append(f"{end} V taper {s['taper_mm']} mm bears on one edge")
        if s["flank_left_mm"] < 0:
            flags.append(f"{end} V contact above the flank")
    heel = _heel(key)
    if heel["ring_covered"] < 0.5:
        flags.append(f"heel pad covers {heel['ring_covered']:.0%} of the standing ring")
    if rs["collar"]["wedging"]:
        flags.append("collar on a shoulder under 20 deg: wedging, high split load")
    gaps = sweep_gaps(key)
    rim = budget.LAYOUT.rim_gap
    flags += [f"{k} gap {gaps[k]['mm']} mm < {rim:g}" for k in ("restraint_receiver",
              "restraint_funnel") if gaps[k]["mm"] is not None and gaps[k]["mm"] < rim]
    flags += [f"restraint {k} {v} mm" for k, v in rs["gaps"].items() if v is not None and v < 3]
    for k, v in drips(key).items():
        if v < 10:
            flags.append(f"{k} drip path passes {v} mm from the collar")
    mo = mouth(key)
    if not mo["wrong_index_within_margin"]:
        flags.append("a wrong neck index moves the mouth past the funnel margin")
    return {
        "bottle": {"key": key, "label": forms.SIZE_LABELS[key],
                   "length": _bottle(key).length, "r": _bottle(key).r},
        "loads": ld,
        "seats": {"front": _v_seat(key, "front"), "rear": _v_seat(key, "rear")},
        "heel": {k: v for k, v in heel.items() if k != "load_n"},
        "straps": _straps(key),
        **_locks(key),
        "restraint": rs,
        "sweep": gaps,
        "drip_to_collar_mm": drips(key), "pour_paths": pour_paths(key),
        "mouth": mo,
        "tip_feet_only": tip(key),
        "flags": flags,
    }


def _clean(x: Any) -> Any:
    """Plain JSON types (numpy scalars and tuples out)."""
    if isinstance(x, dict):
        return {str(k): _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if isinstance(x, np.generic):
        return x.item()
    return x


def report() -> dict:
    sizes = {k: _clean(size_report(k)) for k in cf.SIZES}
    return {
        "study": "Fork bottle mounting screen; mechanisms remain studies, no safety rating",
        "frame": "tray u aft from the mouth, v up, z across; world x aft, y up, lip (0,550,0)",
        "tilts_deg": [-50, 30], "fills": "0..100 % of nominal in 5 % steps, capped",
        "assumptions": ASSUMPTIONS, "failure_modes": FAILURE_MODES,
        "constants": {"mu_wet": MU_WET, "handling": HANDLING, "liner_set_mm": LINER_SET,
                      "glass_kg": GLASS_KG, "wine_l": WINE_L},
        "sizes": sizes,
        "summary": {k: {"negative_lift": s["loads"]["negative_lift"],
                        "heel_max_n": s["loads"]["heel_max_n"],
                        "forward_max_n": s["loads"]["forward_max_n"],
                        "slides_unrestrained": s["loads"]["slides_unrestrained"],
                        "collar_u": [s["restraint"]["collar"]["front_face_u"],
                                     s["restraint"]["collar"]["aft_face_u"]],
                        "restraint_receiver_mm": s["sweep"]["restraint_receiver"]["mm"],
                        "restraint_funnel_mm": s["sweep"]["restraint_funnel"]["mm"],
                        "tip_min_edge_mm": s["tip_feet_only"]["min_edge_mm"],
                        "flags": s["flags"]} for k, s in sizes.items()},
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--summary", action="store_true", help="a short table, not the JSON")
    args = ap.parse_args(argv)
    rep = report()
    if not args.summary:
        print(json.dumps(rep, indent=1))
        return 0
    for k, s in rep["summary"].items():
        print(f"{k:11s} heel {s['heel_max_n']:6.1f} N  fwd {s['forward_max_n']:6.1f} N  "
              f"collar u {s['collar_u']}  rcv {s['restraint_receiver_mm']}  "
              f"funnel {s['restraint_funnel_mm']}  tip {s['tip_min_edge_mm']} mm")
        for f in s["flags"]:
            print("   -", f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
