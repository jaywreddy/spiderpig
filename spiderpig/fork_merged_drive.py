"""Fork merged drive: the handwheel as a positive hold disc, a frame-fixed spring pawl,
two axial fuse washers and no LEVEL pins, applied to an A-compatible variant in place.

Reworked by hand from B's `fork_cassette_wheel` (keyed index disc over the outer thrust
nut, spring pawl, the hold screen) without its slip clutch, on arm A's geometry
(`fork_onetool`: split thrust case, collars, shield) as `fork_merged` grows it.

- **Handwheel = hold disc.** One 12 mm wheel keyed over the outer nut of the outer thrust
  jam pair, ten radial rim notches, a spinner on a carriage bolt with a routed knob.
- **Pawl.** A 1/2-13 hex bolt through an ear grown on A's shield, along z (the trunnion
  direction), its tip in a rim notch at the wheel's top; its plain shank rides in the ear.
  A nylon lock nut is the spring seat. Dead-man: pull the head to crank, let go to hold.
  The screw only swivels while it turns, so a frame-fixed pawl sees the swivel as a small
  rotation (`swivel_offset`), which the notch width and the ten notches absorb.
- **Fuse washers.** Every screw force passes one thrust collar. Each collar gets a ply
  washer whose recessed plug hangs on four bridges; they fail in rolling (planar) shear in
  `fuse_band`, the plug moves `FUSE_STROKE` onto the fender washer and the load path stays
  closed. The stroke is short so the pawl still engages the wheel after a trip. HOLD: the
  band is not tested, and cranking on after the stroke loads the structure again.
  A torque fuse cannot work here: 2 kN is 1-2 N m at the wheel and the screen needs 1.25.
- **LEVEL.** No pins, so nothing can be cranked against: the screw and pawl hold the drive
  rib, the crosspieces' tenons align the plain rib as the halves join. A ply key was
  tried and dropped: cantilevered across the 31 mm rib-tower gap it crushes its 12 mm
  seat (about its strength x width / 12) before it breaks, so it is no clean fuse.

`apply(v)` edits the variant; `checks(v)`, `faults(v)`, `places(v)`, `hardware()` and
`report(v)` describe it. `python -m spiderpig.fork_merged_drive` writes
build/fork/merged/drive/ (the part DXFs and drive.json) for the merged variant (A's if
`fork_merged` is absent).
"""
from __future__ import annotations

import argparse
import importlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from shapely import Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_onetool as ot
from spiderpig import fork_thin as th

OUT = Path("build/fork/merged/drive")

# ---- screw, friction, loads ----------------------------------------------------------------
LEAD = 25.4 / 13
PITCH_D = 12.7 - 0.649519 * LEAD
# Thread mu, collar mu x radius (mm). B's bench limits, A's nylon washers at the collars.
FRICTION = {"low": (0.055, 0.04 * 9), "high": (0.15, 0.12 * 10)}
HAND_ON_PAWL = 8.0           # N m, momentary: a hand forcing the wheel (jam case only; the
                             # work case uses the screen torque at high friction)
ROLLING = 2.22               # MPa birch ply planar shear across grain (Koskisen, manager.md)

# ---- stack along the screw (mm from A, + toward the wheel) -----------------------------------
CASE_HALF = float(ot.BLOCKS["thrust"]["s"])
FENDER_T, FUSE_T, SAE_T, NYLON_T, NUT_T = 2.9, 12.0, 2.46, 1.6, ot.NUT["t"]
LOCK = {"t": 15.1, "af": 19.05, "corner": 22.0}       # 1/2-13 nylon insert lock nut
SPACERS = 2                  # 1/2 SAE washers inside the outer jam pair: the wheel and the
                             # pawl clear the drive plate's column
WASHER_14_T = 1.6            # 1/4 SAE
HEX_ARM = 4.0                # mm, a flat's contact strip off the nut's centre line

# ---- wheel, spinner, pawl -------------------------------------------------------------------
WHEEL_R = 41.5
NOTCH = {"n": 10, "w": 15.6, "depth": 6.8}
SPINNER_R = 26.0
KNOB_R = 13.0
HOLE_14 = 7.0                # 1/4-20 clearance and square neck
SHIELD_Z = (362.0, 374.0)    # A's shield plane (fork_onetool_layout.shoe_position)
CARRIAGE = {"length": 38.1, "dome_d": 15.9, "dome_h": 3.6, "shank": 6.35, "thread": 19.05}
PAWL = {"d": 12.7, "root": 10.2, "length": 50.8, "thread": 31.75, "head_h": 7.9,
        "shim": 6.35, "washers": 3,
        "hole": 13.5}        # 1/2-13 x 2 in hex bolt, plain shank in the ear
NUT_GAP = 1.0                # pawl nut above the rim's top
SPRING = {"id_min": 13.2, "free": (16.0, 22.0), "solid_max": 5.0}
LIFT_CLEAR = 0.5             # tip above the rim when lifted
EAR_W = 28.0

# ---- fuse washer ----------------------------------------------------------------------------
FUSE = {"r_out": 26.6, "r_ring": 21.6, "r_plug": 15.0, "bore": 13.5, "bridges": 4,
        "bridge_w": 8.8, "recess": 3.0}
TAU_BAND = (ROLLING, 4.0)    # MPa rolling shear at break: characteristic, upper (recalled)
SAE_12 = (27.0, 13.5)        # 1/2 SAE washer OD, ID
FENDER_12 = (50.8, 14.0)
FUSE_STROKE = FUSE["recess"]
FACE = 5.0                   # MPa, ply face under a washer (PLASTIC_RATING clamped face)

DROP_PROFILES = ("wheel-small", "wheel-large")
ADDED = ("drive-wheel", "spinner-knob", "fuse-washer")


# ---- geometry helpers -----------------------------------------------------------------------

def torque_per_n(mu, collar_mm):
    """N m per N of screw force: a 60 deg thread raising a load plus a sliding collar."""
    slope = LEAD / (math.pi * PITCH_D)
    fr = mu / math.cos(math.pi / 6)
    return (PITCH_D / 2 * (fr + slope) / (1 - fr * slope) + collar_mm) / 1000


OUTER = (("fender", FENDER_T), ("fuse", FUSE_T), ("sae", SAE_T), ("nylon", NYLON_T),
         ("collar_nut", NUT_T), ("spacer", SPACERS * SAE_T), ("keyed_nut", NUT_T))
INNER = (("fender", FENDER_T), ("fuse", FUSE_T), ("sae", SAE_T), ("nylon", NYLON_T),
         ("collar_nut", NUT_T), ("jam_nut", NUT_T))


def stack():
    """{name: (s0, s1)} along the screw from A; `inner_*` on the far side of the case."""
    out, s = {}, CASE_HALF
    for name, t in OUTER:
        out[name] = (s, s + t)
        s += t
    w0 = out["keyed_nut"][0]                        # the wheel rests on the spacer washers
    out["wheel"] = (w0, w0 + th.SHEET["T12"])
    out["wheel_washer"] = (out["wheel"][1], out["wheel"][1] + SAE_T)
    out["wheel_nut"] = (out["wheel_washer"][1], out["wheel_washer"][1] + LOCK["t"])
    k0 = out["wheel"][1] + 2 * WASHER_14_T
    out["knob"] = (k0, k0 + th.SHEET["T12"])
    out["spinner_dome"] = (w0 - CARRIAGE["dome_h"], w0)
    s = CASE_HALF
    for name, t in INNER:
        out["inner_" + name] = (-(s + t), -s)
        s += t
    return out


def growth():
    """How far each collar stack grows over A's (fender + nylon 4.5, jam pair): outer, inner."""
    st, a = stack(), CASE_HALF + 4.5 + 2 * NUT_T
    return st["keyed_nut"][1] - a, -st["inner_jam_nut"][0] - a


def rod_angles():
    g = th.mech()
    d = g["A"] - g["N"]
    return np.degrees(np.arctan2(d[:, 1], d[:, 0]))


def pawl_point():
    """World (x, y) of the pawl axis: over the wheel's mid-plane at the mid swivel angle."""
    g = th.mech()
    ang = rod_angles()
    mid = math.radians((ang.min() + ang.max()) / 2)
    s = sum(stack()["wheel"]) / 2
    return (float(g["A"][0] + s * math.cos(mid)), float(g["A"][1] + s * math.sin(mid)))


def swivel_offset():
    """Largest tangential offset (mm) of the wheel's top notch from the pawl axis."""
    ang = rod_angles()
    half = math.radians((ang.max() - ang.min()) / 2)
    return sum(stack()["wheel"]) / 2 * math.sin(half)


def pawl():
    """The pawl's z levels and the derived lengths (engaged, then lifted)."""
    rim = th.SCREW_Z + WHEEL_R
    # Select the three washer thicknesses against the measured bolt length.
    # A 1-3/4 inch bolt from this supplier is fully threaded through the ear.
    head = SHIELD_Z[1] + PAWL["shim"]
    tip = head - PAWL["length"]
    engage = rim - tip
    nut0 = rim + NUT_GAP
    nut1 = nut0 + LOCK["t"]
    spring = SHIELD_Z[0] - nut1
    lift = engage + LIFT_CLEAR
    contact = rim - engage / 2
    return {"rim_z": rim, "tip_z": tip, "engage": engage, "nut_z": (nut0, nut1),
            "spring_engaged": spring, "spring_lifted": spring - lift, "lift": lift,
            "contact_r": contact - th.SCREW_Z, "lever": SHIELD_Z[0] - contact,
            "thread_top_z": tip + PAWL["thread"], "head_base_z": head,
            "head_top_z": head + PAWL["head_h"]}


def notch_width_needed():
    """The shank enters up to `swivel_offset` off the notch's radial line."""
    lean = math.asin(swivel_offset() / WHEEL_R)
    return PAWL["d"] + 2 * pawl()["engage"] * math.tan(lean)


def trip_overlap():
    """mm of the pawl's shank (centred on the wheel) still over the 12 mm wheel after a
    fuse trip moves the screw by the stroke."""
    half_w, half_p = th.SHEET["T12"] / 2, PAWL["d"] / 2
    lo, hi = max(-half_w + FUSE_STROKE, -half_p), min(half_w + FUSE_STROKE, half_p)
    return max(0.0, hi - lo)


# ---- parts ----------------------------------------------------------------------------------

def spinner_xy():
    """The spinner's centre in the wheel's sketch (between two notches)."""
    a = math.radians(90 + 180 / NOTCH["n"])
    return SPINNER_R * math.cos(a), SPINNER_R * math.sin(a)


def wheel():
    """The handwheel in its own sketch (shaft frame z, y): hex pocket for the keyed 1/2-13
    nut, the rim notches, the spinner's square-neck hole."""
    disc = Point(0, 0).buffer(WHEEL_R, quad_segs=64).difference(th.hex_pocket(19.55))
    w, n = NOTCH["w"], NOTCH["n"]
    # The pawl enters end-first. A semicircular floor clashes with its flat end.
    bottom = WHEEL_R - NOTCH["depth"] + 3.2
    notch = box(-w / 2 + 3.2, bottom, w / 2 - 3.2, WHEEL_R + 10).buffer(3.2, quad_segs=32)
    cuts: list[BaseGeometry] = [rotate(notch, 360 * k / n, origin=(0, 0)) for k in range(n)]
    sq = rotate(th.dog_rect(0, 0, HOLE_14, HOLE_14, r=ot.R_BONE), 180 / n, origin=(0, 0))
    cuts.append(translate(sq, *spinner_xy()))
    return ot.finish(f.orient_polygons(disc.difference(unary_union(cuts))))


def knob():
    return ot.finish(f.holes(f.disc((0, 0), KNOB_R), (0, 0), r=HOLE_14 / 2))


def fuse_washer():
    """(profile, [Pocket]): ring, four bridges, the plug; the recess faces the case."""
    ro, rr, rp = FUSE["r_out"], FUSE["r_ring"], FUSE["r_plug"]
    disc = Point(0, 0).buffer(ro, quad_segs=64)
    annulus = Point(0, 0).buffer(rr, quad_segs=64).difference(
        Point(0, 0).buffer(rp, quad_segs=64))
    half = FUSE["bridge_w"] / 2
    bridges = unary_union([rotate(box(0, -half, ro + 5, half), 360 * k / FUSE["bridges"] + 45,
                                  origin=(0, 0)) for k in range(FUSE["bridges"])])
    poly = disc.difference(annulus.difference(bridges)).difference(
        Point(0, 0).buffer(FUSE["bore"] / 2))
    poly = ot.finish(f.orient_polygons(poly))
    pocket = ot.Pocket(Point(0, 0).buffer(rr, quad_segs=64), FUSE["recess"], "case side",
                       "recess under the plug and bridges (the fuse stroke)")
    return poly, [pocket]


def _is_pin_hole(ring, lip):
    """A 6.8 mm (A) or 8.2 mm (T12L) LEVEL/park pin hole within 35 mm of the lip."""
    h = Polygon(ring)
    d = 2 * math.sqrt(h.area / math.pi)
    round_ = 4 * math.pi * h.area / h.exterior.length**2 > 0.95
    return round_ and 6.0 < d < 9.0 and Point(lip).distance(h.centroid) < 35


def _drop_pin_holes(poly, lip):
    keep = [r for r in poly.interiors if not _is_pin_hole(r, lip)]
    return f.orient_polygons(Polygon(poly.exterior, keep))


LIPS = {"frame-a": th.LIP_XY, "frame-b": th.LIP_XY, "rib-a": (0.0, 0.0), "rib-b": (0.0, 0.0),
        "lip-ring": (0.0, 0.0)}


def ear(shield):
    """A's shield grown over the wheel: an arm to the pawl point with its 13.5 mm hole."""
    px, py = pawl_point()
    x0 = shield.bounds[2] - 14.0
    arm = f.capsule((x0, py), (px, py), EAR_W / 2)
    out = f.join(shield, arm, fillet=6).buffer(-6).buffer(6)
    out = Polygon(Polygon(out).exterior, list(shield.interiors))
    return ot.finish(f.holes(out, (px, py), r=PAWL["hole"] / 2))


def ear_length():
    return pawl_point()[0] - (250.0 - 14.0)


# ---- apply ----------------------------------------------------------------------------------

def drive_profiles():
    fuse, _ = fuse_washer()
    return [
        th.Profile("drive-wheel", "Handwheel and hold disc: keyed over the outer thrust nut, "
                   "10 rim notches, spinner square", wheel(), 1),
        th.Profile("spinner-knob", "Spinner knob, spins on its carriage bolt", knob(), 1),
        th.Profile("fuse-washer", "Thrust collar fuse washer (plug on four bridges), one "
                   "per collar", fuse, 2),
    ]


def _knob_place(v):
    """`fork_merged_scene_parts` form: on the shaft, offset to the spinner in the wheel's
    sketch (axis "x": sketch a -> shaft z, b -> shaft y)."""
    a, b = spinner_xy()
    pre = np.eye(4)
    pre[1, 3], pre[2, 3] = b, a
    k0, k1 = stack()["knob"]
    return [("x", k0, k1, "shaft", "drive", pre)]


def apply(v):
    """Make `v` the merged drive in place. Idempotent and order-tolerant: what exists is
    edited (shapes, profiles, pockets, placements, hardware lines, steps); call it again
    after the profiles exist if it first ran before them. Returns v."""
    state = v.__dict__.setdefault("drive_state", set())
    shapes = v.shapes
    if "shapes" not in state:
        for name, lip in (("frame", th.LIP_XY), ("tower", th.LIP_XY), ("rib", (0.0, 0.0))):
            if name in shapes:
                shapes[name] = _drop_pin_holes(shapes[name], lip)
        state.add("shapes")
    v.__dict__.setdefault("drive_profiles", drive_profiles())
    profiles = getattr(v, "profiles", None)
    if profiles:
        by = {p.key: p for p in profiles}
        if "profiles" not in state:
            for key, lip in LIPS.items():
                if key in by:
                    by[key].poly = ot.finish(_drop_pin_holes(by[key].poly, lip))
                    by[key].part = by[key].part.replace(", level and park bores", "")
            profiles[:] = [p for p in profiles if p.key not in DROP_PROFILES]
            profiles.extend(p for p in v.drive_profiles if p.key not in by)
            state.add("profiles")
        if "shield" in by and "ear" not in state:
            by["shield"].poly = ear(by["shield"].poly)
            by["shield"].part = "Stationary screw shield with the hold pawl ear"
            state.add("ear")
    if hasattr(v, "pockets"):
        v.pockets["fuse-washer"] = fuse_washer()[1]
    place = getattr(v, "place", None)
    if isinstance(place, dict):
        place["spinner-knob"] = _knob_place
    if "extra" not in state:
        v.extra.extend((line, 0.0) for line in hardware_lines())
        v.steps.extend(STEPS)
        state.add("extra")
    return v


STEPS = [
    "+ key the handwheel over the outer thrust nut (two SAE washers inside the jam pair); "
    "washer and 1/2 nylon lock nut, snug",
    "+ spinner: carriage bolt through the wheel's square, two washers, knob, lock nut",
    "+ pawl: 1/2-13 bolt through the shield ear, spring, nylon lock nut set to the gauge",
    "+ a fuse washer in each thrust collar (recess toward the case, SAE washer on the plug)",
    "- steel LEVEL/park pins, their wing nuts and the pin moves at setup and packing",
    "- A's spinner sleeve and long bolt; the second wheel disc",
]


def installed():
    """Every drive item installed, with its count (the collars, wheel, spinner, pawl)."""
    return [
        {"item": "1/2 x 2 in fender washer", "qty": 2, "use": "one per collar, on the case"},
        {"item": "1/2 in SAE flat washer", "qty": 2 + SPACERS + 1 + PAWL["washers"],
         "use": "one per collar on the fuse plug, two inside the outer jam pair, one under "
                "the wheel nut, three under the pawl head"},
        {"item": "1/2 in nylon washer", "qty": 2, "use": "one per collar under the nut"},
        {"item": "1/2-13 hex nut", "qty": 4, "use": "the two collar jam pairs"},
        {"item": "1/2-13 nylon lock nut", "qty": 3,
         "use": "wheel keeper, pawl spring seat and rod tip"},
        {"item": "1/2-13 x 2 in hex bolt, zinc", "qty": 1, "use": "pawl"},
        {"item": "Compression spring, ID >= 13.2 mm, free 16-22 mm, solid <= 5 mm",
         "qty": 1, "use": "pawl"},
        {"item": "1/4-20 x 1-1/2 in carriage bolt", "qty": 1, "use": "spinner"},
        {"item": "1/4 in SAE washer", "qty": 2, "use": "between wheel and knob"},
        {"item": "1/4-20 nylon lock nut", "qty": 1, "use": "knob keeper"},
    ]


def hardware():
    """Deltas against A's hardware.csv (the manager prices and owns the BOM)."""
    return [
        {"item": "1/2 in SAE flat washer", "qty": 2 + SPACERS + 1 + PAWL["washers"],
         "sku": "existing"},
        {"item": "1/2-13 nylon lock nut", "qty": 3, "sku": "existing"},
        {"item": "1/2-13 x 2 in hex bolt, zinc", "qty": 1, "sku": "new"},
        {"item": "Compression spring, ID >= 13.2 mm, free 16-22 mm, solid <= 5 mm",
         "qty": 1, "sku": "existing assortment (the only spring now)"},
        {"item": "1/4-20 x 1-1/2 in carriage bolt", "qty": 1, "sku": "existing"},
        {"item": "1/4 in SAE washer", "qty": 2, "sku": "existing"},
        {"item": "1/4-20 nylon lock nut", "qty": 1, "sku": "existing"},
        {"item": "1/4-20 x 4-1/2 in hex bolt", "qty": -2, "sku": "removed (steel pins)"},
        {"item": "1/4-20 wing nut", "qty": -2, "sku": "existing (pin keepers)"},
        {"item": "1/4-20 x 2-1/2 in hex bolt", "qty": -1, "sku": "removed (A's spinner)"},
        {"item": "1/4 ID x 1/2 OD x 1-1/2 in aluminium spacer", "qty": -1,
         "sku": "removed (A's spinner sleeve)"},
        {"item": "1/4-20 x 1-1/2 in hex bolt (A's pawl allowance)", "qty": -1,
         "sku": "existing"},
    ]


def hardware_lines():
    return [f"Drive {'+' if h['qty'] > 0 else ''}{h['qty']} x {h['item']}" for h in hardware()]


# ---- loads and checks -----------------------------------------------------------------------

def fuse_area():
    return FUSE["bridges"] * FUSE["bridge_w"] * (FUSE_T - FUSE["recess"])


def fuse_band():
    """(low, high) N at which the bridges shear (rolling shear on their side faces)."""
    a = fuse_area()
    return a * TAU_BAND[0], a * TAU_BAND[1]


def _ring(ro, ri):
    return math.pi * (ro**2 - ri**2)


def checks(v=None):
    """`fork_thin.Check`s for the drive (both load cases). The fuse washers are meant to
    fail at the jam: their band is in `faults`, their screen shear is checked here."""
    out = []
    pw = pawl()
    k_high = torque_per_n(*FRICTION["high"])
    zroot = math.pi * PAWL["root"]**3 / 32
    zspin = math.pi * CARRIAGE["shank"]**3 / 32   # plain shank at the wheel face
    land = 2 * math.pi * (WHEEL_R - NOTCH["depth"]) / NOTCH["n"] - NOTCH["w"]
    hi = fuse_band()[1]

    def add(part, what, case, demand, allow):
        out.append(th.Check(part, what, case, float(demand), float(allow)))

    for case, load in th.F_CASE.items():
        al = th.ALLOW[case]
        back = load * LEAD / (2 * math.pi) / 1000          # frictionless back-drive, N m
        hand = HAND_ON_PAWL if case == "jam" else load * k_high
        fp = (back + hand) * 1000 / pw["contact_r"]
        lever = pw["lever"]
        add("Hold pawl", f"1/2-13 root bending {lever:.1f} mm below the ear (MPa)", case,
            fp * lever / zroot, 250.0)
        add("Hold pawl", "plain shank edge bearing in the 12 mm ear, with overhang", case,
            fp / (12.3 * 12) * (1 + 6 * lever / 12), al["bear"])
        add("Shield ear", f"pawl couple and {ear_length():.0f} mm arm at the root", case,
            fp * (lever + 6) / (EAR_W * 12**2 / 6) + fp * ear_length() / (12 * EAR_W**2 / 6),
            al["bend"])
        add("Drive wheel", f"pawl threads on the notch wall ({pw['engage']:.1f} mm)", case,
            fp / (PAWL["root"] * pw["engage"]), al["bear"])
        add("Drive wheel", "notch land shear at the root", case, fp / (12 * land), al["shear"])
        torque = max(load * k_high, hand) * 1000            # hand N mm on the wheel
        add("Drive wheel", f"keyed nut on 3 flats, 3 mm strips, {HEX_ARM:g} mm arm", case,
            torque / (3 * 3 * NUT_T * HEX_ARM), al["bear"])
        web = WHEEL_R - NOTCH["depth"] - SPINNER_R - HOLE_14 / 2
        fs = torque / SPINNER_R
        add("Drive wheel", f"spinner shear-out to the notch root ({web:.1f} mm)", case,
            fs / (2 * 12 * web), al["shear"])
        add("Spinner", "1/4 carriage bolt, plain shank at the wheel face (MPa)", case,
            fs * (2 * WASHER_14_T + 6) / zspin, 250.0)
        if case == "work":
            add("Fuse washer", f"bridges at the {load:g} N screen, rolling shear", case,
                load / fuse_area(), ROLLING)
        else:
            add("Fuse washer", "plug face under the 1/2 SAE washer at the high band", case,
                hi / _ring(SAE_12[0] / 2, SAE_12[1] / 2), FACE)
            add("Fuse washer", "ring on the fender washer (r 21.6-25.4) at the high band",
                case, hi / _ring(FENDER_12[0] / 2, FUSE["r_ring"]), FACE)
    return out


# ---- clearances, fabrication, faults --------------------------------------------------------

def discs():
    """(name, s0, s1, radius) of everything that spins on the screw outboard of the case."""
    st = stack()
    r_sp = math.hypot(*spinner_xy())
    return [("fender", *st["fender"], FENDER_12[0] / 2), ("fuse", *st["fuse"], FUSE["r_out"]),
            ("jam pair", st["collar_nut"][0], st["keyed_nut"][1], LOCK["corner"] / 2),
            ("wheel", *st["wheel"], WHEEL_R),
            ("spinner dome", *st["spinner_dome"], r_sp + CARRIAGE["dome_d"] / 2),
            ("knob", st["wheel"][1], st["knob"][1], r_sp + KNOB_R),
            ("knob nut", st["knob"][1], st["knob"][1] + 8.3, r_sp + 6.4),
            ("wheel nut", *st["wheel_nut"], LOCK["corner"] / 2),
            ("inner fuse", *st["inner_fuse"], FUSE["r_out"]),
            ("inner fender", *st["inner_fender"], FENDER_12[0] / 2)]


def obstacles(v=None):
    """(name, xy polygon, z0, z1) of the fixed parts near the drive."""
    by = {p.key: p.poly for p in getattr(v, "profiles", []) or []}
    mount = by.get("thrust-mount", th.mount_layer(True))
    plate = by.get("drive-plate", ot.drive_plate())
    out = [("mounts", mount, ot.Z["mount"][0], ot.Z["mount"][1]),
           ("cap", mount, ot.Z["cap"][0], ot.Z["cap"][1]),
           ("drive plate", plate, ot.Z["plate"][0], ot.Z["plate"][1])]
    try:
        m = importlib.import_module("spiderpig.fork_merged")
    except ModuleNotFoundError:
        return out
    x0, x1 = m.TIE["body"]
    z0, z1 = m.TIE["span"]
    out += [(f"tie y{y0:g}", box(x0, y0, x1, y1), z0, z1) for y0, y1 in m.TIE["y"]]
    return out


def sweep_gaps(v=None):
    """{(disc, obstacle): least gap mm} over the sweep: each disc's slice at the obstacle's
    nearest z is a rectangle in the screw's plane, swept with the rod angle about A."""
    a_pt = th.mech()["A"]
    ang = rod_angles()
    out = {}
    for name, s0, s1, r in discs():
        for oname, poly, z0, z1 in obstacles(v):
            d = 0.0 if z0 <= th.SCREW_Z <= z1 else min(abs(z0 - th.SCREW_Z),
                                                       abs(z1 - th.SCREW_Z))
            if d >= r:
                continue
            half = math.sqrt(r * r - d * d)
            env = unary_union([translate(rotate(box(s0, -half, s1, half), q, origin=(0, 0)),
                                         *a_pt) for q in ang])
            out[(name, oname)] = float(env.distance(poly))
    return out


def clearances(v=None):
    """Least gaps (mm) for what the drive adds or moves."""
    st = stack()
    pw = pawl()
    gaps = sweep_gaps(v)
    px, py = pawl_point()
    pawl_xy = {}
    for oname, poly, z0, z1 in obstacles(v):
        for part, (za, zb), r in (("nut", pw["nut_z"], LOCK["corner"] / 2),
                                  ("shank", (pw["tip_z"], SHIELD_Z[0]), PAWL["d"] / 2)):
            if za < z1 and zb > z0:
                pawl_xy[f"pawl_{part}_to_{oname}"] = Point(px, py).distance(poly) - r
    mid = sum(st["wheel"]) / 2
    knob_top = th.SCREW_Z + math.hypot(*spinner_xy()) + KNOB_R
    near = ot.rod_clearance(th.mech())["near_stop_pair_to_collar"] - growth()[1]
    rows = {
        "sweep_least": min(gaps.values()),
        **pawl_xy,
        "near_stop_pair_to_collar": near,
        "pawl_nut_to_rim": NUT_GAP,
        "pawl_nut_over_knob_sweep": pw["nut_z"][0] - knob_top
        if st["knob"][0] < mid + LOCK["corner"] / 2 + 0.2 else 99.0,
        "pawl_spring_lifted_over_solid": pw["spring_lifted"] - SPRING["solid_max"],
        "pawl_nut_below_thread_end": pw["thread_top_z"] - pw["nut_z"][1],
        "pawl_thread_below_ear": SHIELD_Z[0] - pw["thread_top_z"],
        "notch_width_margin": NOTCH["w"] - notch_width_needed(),
        "pawl_overlap_after_trip": trip_overlap(),
        "rod_end_past_wheel_nut": 199.6 - st["wheel_nut"][1],
    }
    return {k: round(float(x), 2) for k, x in rows.items()}


CLEAR_MIN = {"pawl_nut_to_rim": 0.8, "pawl_spring_lifted_over_solid": 0.5,
             "notch_width_margin": 0.1, "pawl_nut_below_thread_end": 1.0,
             "pawl_thread_below_ear": 0.0, "pawl_overlap_after_trip": 8.0}
INFO_ONLY = ("rod_end_past_wheel_nut",)


def fabrication_faults(v=None):
    out = {}
    pockets = {"fuse-washer": fuse_washer()[1]}
    for p in drive_profiles():
        fl = th.router_faults(p.poly) + ot.pocket_faults(p.poly, pockets.get(p.key, []))
        if fl:
            out[p.key] = fl
    for p in getattr(v, "profiles", []) or []:
        if p.key in ("shield", *LIPS):
            fl = th.router_faults(p.poly)
            if fl:
                out[p.key] = fl
    return out


def fit_faults(v=None):
    """Does what goes in fit: the spinner's square neck, the spring over the pawl shank, the
    SAE washer inside the fuse plug, the fuse ring on the fender."""
    out = []
    neck = rotate(box(-3.175, -3.175, 3.175, 3.175), 180 / NOTCH["n"], origin=(0, 0))
    if wheel().intersects(translate(neck, *spinner_xy()).buffer(-0.05)):
        out.append("spinner square neck does not fit the wheel's square")
    if SPRING["id_min"] < PAWL["d"] + 0.4:
        out.append("spring ID too small for the 1/2 shank")
    if SAE_12[0] / 2 > FUSE["r_plug"]:
        out.append("the 1/2 SAE washer overhangs the fuse plug (it would bypass the fuse)")
    if FENDER_12[0] / 2 <= FUSE["r_ring"] + 3:
        out.append("the fender washer barely reaches the fuse ring")
    return out


def faults(v=None):
    """Everything that fails, as text: every drive check under SF 1.4, the fuse band
    outside its window, clearances, router rules, fits and integration."""
    out = [f"{c.part}: {c.check} ({c.case}) SF {c.sf:.2f}" for c in checks(v) if c.sf < 1.4]
    lo, hi = fuse_band()
    if hi > th.F_CASE["jam"]:
        out.append(f"Fuse washer: high band {hi:.0f} N over the {th.F_CASE['jam']:.0f} N jam")
    if lo < 1.4 * th.F_CASE["work"]:
        out.append(f"Fuse washer: low band {lo:.0f} N under 1.4 x the screen")
    for k, x in clearances(v).items():
        if k not in INFO_ONLY and x < CLEAR_MIN.get(k, 2.0):
            out.append(f"clearance {k}: {x:.2f} mm")
    for key, fl in fabrication_faults(v).items():
        out.extend(f"{key}: {x}" for x in fl)
    out.extend(fit_faults(v))
    if v is not None:
        out.extend(f"{p.key}: a LEVEL/park pin hole is left"
                   for p in getattr(v, "profiles", []) if p.key in LIPS
                   and any(_is_pin_hole(r, LIPS[p.key]) for r in p.poly.interiors))
        state = getattr(v, "drive_state", set())
        if "profiles" not in state:
            out.append("drive.apply(v) has not edited the profiles yet")
        keys = {p.key for p in getattr(v, "profiles", [])}
        if keys & set(DROP_PROFILES):
            out.append("A's wheel discs are still in the cutting list")
        if keys and not set(ADDED) <= keys:
            out.append("drive parts missing from the cutting list")
    return out


def holds():
    """Open items the drive cannot close on paper."""
    lo, hi = fuse_band()
    return [
        f"Fuse washers: band {lo:.0f}-{hi:.0f} N rests on rolling shear 2.22 (characteristic) "
        "to 4.0 (recalled) and short-bridge bending; break coupons from the job's sheet, both "
        "faces, before quoting any limit.",
        f"Fuse stroke {FUSE_STROKE:g} mm ({FUSE_STROKE / LEAD:.1f} turns) then the plug lands "
        "on the fender: a user who cranks on loads the structure again (no disconnect).",
        "Pawl: gauge the plain grip to reach the inside face of the ear. Select three "
        "washers for 44.45 mm projection from the outer ear face. Reject threaded contact. "
        "Return spring chosen from the assortment by fit; bench the dead-man drop at every "
        "swivel angle and 8 N m against the engaged pawl.",
        "Rod end: the uncut 24 in rod runs ~110 mm past the wheel nut with an end nut. "
        "Check for snag and pinch hazards.",
    ]


# ---- placements and report ------------------------------------------------------------------

def places(v=None):
    """Viewer placements. Frames: `screw` (origin A, z 293, s along unit(A - N) per motion
    row, + toward the wheel; the part spins with the screw; `at_r`: offset to the spinner),
    `world` (fixed). Wood keys match the profiles; `hw:` keys are hardware."""
    st = stack()
    px, py = pawl_point()
    pw = pawl()
    out: dict[str, list[dict[str, Any]]] = {
        "drive-wheel": [{"frame": "screw", "s": st["wheel"], "radius": WHEEL_R}],
        "spinner-knob": [{"frame": "screw", "s": st["knob"], "radius": KNOB_R,
                          "at_r": SPINNER_R, "sketch_xy": spinner_xy()}],
        "fuse-washer": [{"frame": "screw", "s": st["fuse"]},
                        {"frame": "screw", "s": st["inner_fuse"]}],
        "hw:pawl": [{"frame": "world", "xy": (px, py), "z": (pw["tip_z"], pw["head_top_z"]),
                     "lift": pw["lift"], "item": "1/2-13 x 2 in hex bolt, head +z"}],
        "hw:pawl_nut": [{"frame": "world", "xy": (px, py), "z": pw["nut_z"]}],
        "hw:pawl_spring": [{"frame": "world", "xy": (px, py), "z": (pw["nut_z"][1],
                                                                    SHIELD_Z[0])}],
    }
    for name in ("fender", "sae", "nylon", "collar_nut", "spacer", "keyed_nut", "jam_nut",
                 "wheel_washer", "wheel_nut"):
        spots = [{"frame": "screw", "s": st[k]} for k in (name, "inner_" + name) if k in st]
        out[f"hw:{name}"] = spots
    return out


def report(v=None):
    lo, hi = fuse_band()
    ks = (torque_per_n(*FRICTION["low"]), torque_per_n(*FRICTION["high"]))
    sf: dict[str, float] = {}
    for c in checks(v):
        key = f"{c.part} ({c.case})"
        sf[key] = min(sf.get(key, 99.0), c.sf)
    return {
        "stack_mm": {k: tuple(round(x, 2) for x in s) for k, s in stack().items()},
        "collar_growth_mm": tuple(round(x, 2) for x in growth()),
        "pawl_xy": tuple(round(x, 1) for x in pawl_point()),
        "pawl": {k: (tuple(round(x, 2) for x in y) if isinstance(y, tuple) else round(y, 2))
                 for k, y in pawl().items()},
        "swivel_offset_mm": round(swivel_offset(), 2),
        "fuse_band_N": (round(lo), round(hi)), "fuse_area_mm2": round(fuse_area(), 1),
        "fuse_stroke_mm": FUSE_STROKE, "fuse_stroke_turns": round(FUSE_STROKE / LEAD, 1),
        "wheel_torque_Nm_at": {
            "2kN_low_friction": round(2000 * ks[0], 2),
            "496N_high_friction": round(496 * ks[1], 2),
            "fuse_high_band_high_friction": round(hi * ks[1], 2)},
        "min_sf": dict(sorted((k, round(x, 2)) for k, x in sf.items())),
        "clearances_mm": clearances(v),
        "sweep_gaps_mm": {f"{a} / {b}": round(x, 1) for (a, b), x in
                          sorted(sweep_gaps(v).items(), key=lambda kv: kv[1])[:8]},
        "faults": faults(v),
        "holds": holds(),
        "installed": installed(),
        "hardware_deltas": hardware(),
    }


def merged_or_a():
    """The merged variant (drive applied) when `fork_merged` exists, else A's with it."""
    try:
        m = importlib.import_module("spiderpig.fork_merged")
    except ModuleNotFoundError:
        return apply(ot.variant())
    return m.variant()


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    v = merged_or_a()
    a.out.mkdir(parents=True, exist_ok=True)
    pockets = {"fuse-washer": fuse_washer()[1]}
    for p in drive_profiles() + [p for p in v.profiles if p.key == "shield"]:
        ot.dxf(p.poly, pockets.get(p.key, []), a.out / f"{p.key}.dxf")
    rep = report(v)
    (a.out / "drive.json").write_text(json.dumps(rep, indent=1, default=float))
    print(json.dumps({k: rep[k] for k in ("fuse_band_N", "pawl", "clearances_mm",
                                          "sweep_gaps_mm", "faults", "min_sf")},
                     indent=1, default=float))


if __name__ == "__main__":
    main()
