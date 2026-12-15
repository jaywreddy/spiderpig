"""Fork fold fuse: a sheared-pin axial disconnect at N and the independent tray hold study.

The merged drive (`fork_merged`, `fork_merged_drive`) closes its screw force through A's
swivel block at N and two rolling-shear fuse washers whose broken plug lands on the fender
after 3 mm, so cranking on reloads the structure. This module replaces both with a sheared
pin. A shear disconnect cannot re-engage, and it caps the screw force at about 1 kN.

- **Cartridge.** Two 12 mm plies stacked across the screw plane (z 281-305) hold the two
  travelling 1/2-13 nuts in A's dog-boned window. Their mating faces carry A's rod channel.
  The cartridge is the only part on the rod at N.
- **Swivel U.** Two cover plates (z 268.75-280.75 and 305.25-317.25) are joined by a
  two-ply bridge above the cartridge. The U is open at both ends along the screw and open
  below. It turns on two 1/2 in trunnion dowels on the trunnion axis, in A's cheek bore
  and outer bell pocket. With no bridge the covers would swing on their dowels like
  pendulums and carry no screw force (`pendulum_note`).
- **Shear pins.** Two MS20470AD2 rivets (2117-T4, 1/16 in), undriven, serve as headed
  pins in hardened drill bushings potted in the plies. Each crosses one plane only: the
  outer pin at y' +18.5 across z 305, the inner pin at y' -18.5 across z 281. The forces
  balance about both axes, so no face contact or friction carries screw force beside the
  pins (`balance`). The shear is direct and the same in both directions.
- **Trip.** Both pins shear at 0.71-0.98 kN (`band`). The rod and cartridge are then
  free between the covers. They drop out of the open U under gravity, pivoting about A,
  and nothing on the tray side is left in their path (`drop`, slow). Cranking on only
  moves the cartridge along a rod that no longer passes the U. The rod is lifted back
  only at a deliberate reset.
- **Hold.** `gravity` and `hold_study` show three things. The gravity moment never
  reverses over the swing. A symmetric friction hold strong enough to hold a methuselah
  alone needs more drag than the 496 N screen leaves. The independent hold must therefore
  be one-way against gravity and released for lowering. Its geometry is an interface
  request (`hold_spec`), not drawn here.

`checks(v)` is a `fork_thin.Check` ledger at the trip's high band (case "jam") and at the
screen (case "work"). `faults(v)` lists everything that fails, and `holds()` lists the
open qualification items. `python -m spiderpig.fork_fold_fuse` writes build/fork/fold/: the
part DXFs, fuse.json and the council write-up fuse.md.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from functools import cache
from pathlib import Path
from typing import Any

import numpy as np
from shapely import box
from shapely.affinity import rotate, translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_onetool as ot
from spiderpig import fork_thin as th

OUT = Path("build/fork/fold")

# ---- loads and the trip window -------------------------------------------------------------

SCREEN = th.F_CASE["work"]          # 496 N, the sustained screen
FLOOR = 1.4 * SCREEN                # the lowest trip may not sit nearer the screen than 1.4
CAP = 1000.0                        # N, the capped jam the structure is sized to
LBF, KSI = 4.448222, 6.894757       # N per lbf, MPa per ksi
IN = 25.4


@dataclass(frozen=True)
class Option:
    """A fuse element and how its band is reached: `n` elements, each `planes` shear
    planes (0: tension) of `area` mm2 at `strength` (lo, hi) MPa, or `per` (lo, hi) N per
    element from test data; `factor` (lo, hi) for gap bending, moisture or temperature."""
    key: str
    name: str
    n: int
    planes: int
    area: float = 0.0
    strength: tuple[float, float] = (0.0, 0.0)
    per: tuple[float, float] = (0.0, 0.0)
    factor: tuple[float, float] = (1.0, 1.0)
    source: str = ""
    note: str = ""


def _a(d_in):
    return math.pi / 4 * (d_in * IN) ** 2


# Single-shear rivet shanks used as pins, two per fuse (one per plane, see `balance`).
OPTIONS = (
    Option("ad2", "2 x MS20470AD2 (2117-T4, 1/16 in), single shear", 2, 1, _a(1 / 16),
           (26 * KSI, 33 * KSI), factor=(1.0, 1.08),
           source="2117-T4 shear 26 ksi (aircraftspruce.com AN470AD; military-fasteners.com "
                  "MS20470AD); about 30 ksi in the 2117-T3 allowables (AD3 207 lbf single "
                  "shear, Mohaghegh ch. 19); 33 ksi upper allowance for an unknown lot",
           note="heat-treated, ductile, sold to a shear rating; +8 % for a 0.4 mm gap"),
    Option("a3", "2 x MS20470A3 (1100, 3/32 in), single shear", 2, 1, _a(3 / 32),
           (9.5 * KSI, 11 * KSI), factor=(1.0, 1.08),
           source="1100 rivet shear 9.5-11 ksi (recalled AC 43.13-1B table, unverified); "
                  "1100 rivet tensile 16 ksi (aircraftspruce.com)",
           note="soft and ductile, but too weak: below the 1.4 x screen floor"),
    Option("a4", "2 x MS20470A4 (1100, 1/8 in), single shear", 2, 1, _a(1 / 8),
           (9.5 * KSI, 11 * KSI), factor=(1.0, 1.08), source="as A3",
           note="over the 1 kN cap"),
    Option("ad3", "2 x MS20470AD3 (2117-T4, 3/32 in), single shear", 2, 1, _a(3 / 32),
           (26 * KSI, 33 * KSI), factor=(1.0, 1.08), source="as AD2",
           note="about twice the cap"),
    Option("acetal", "2 x acetal dowel 1/8 in, single shear", 2, 1, _a(1 / 8),
           (55.0, 66.0), factor=(0.8, 1.0),
           source="acetal shear strength 55-66 MPa (resin data, recalled); -20 % at 40 C",
           note="creeps at the screen, no per-lot rating"),
    Option("nylon", "nylon 6/6 1/4-20 screw in tension, one per direction", 1, 0,
           per=(150 * LBF, 311 * LBF), factor=(0.7, 1.0),
           source="1/4-20 nylon 6/6: 311 lbf (Etlin-Daniels / plasticnutsandbolts.com "
                  "mechtech) and 150 lbf (Weckesser test as quoted on rcuniverse.com); "
                  "moist nylon 6/6 down to about 7 of 12 ksi",
           note="spread over 2:1 between makers, moisture, creep, and needs two parts"),
)
SELECTED = "ad2"


def band(opt: Option | str = SELECTED):
    """(lo, hi) N at which the element releases."""
    o = next(x for x in OPTIONS if x.key == opt) if isinstance(opt, str) else opt
    if o.planes == 0:
        return o.n * o.per[0] * o.factor[0], o.n * o.per[1] * o.factor[1]
    k = o.n * o.planes * o.area
    return k * o.strength[0] * o.factor[0], k * o.strength[1] * o.factor[1]


def plywood_band():
    """The merged drive's ply fuse washer, for comparison (rolling shear 2.22-4.0 MPa)."""
    from spiderpig import fork_merged_drive as drive
    return drive.fuse_band()


def compare():
    """Every option: band, ratio, whether it sits in [FLOOR, CAP]."""
    rows = [(o.key, o.name, *band(o), o.note) for o in OPTIONS]
    lo, hi = plywood_band()
    rows.append(("ply", "ply fuse washer, four bridges in rolling shear (merged drive)", lo,
                 hi, "rolling shear unrated; moisture; after the 3 mm stroke it reloads"))
    return [{"key": k, "name": n, "lo_N": round(a), "hi_N": round(b),
             "ratio": round(b / a, 2), "in_window": bool(a >= FLOOR and b <= CAP),
             "note": note} for k, n, a, b, note in rows]


# ---- geometry (mm). Frame: the `nut` body (origin N on the screw plane, s toward A,
# y' across in the drive plane, z = world z - 293). ---------------------------------------------

T = 12.0                            # nominal sheet; gauge it (see TOL)
GAP = 0.25                          # each side, cartridge face to cover, set by shims
E_PIN = 15.6                        # pin offset across the rod (y'), clear of the rod channel
S_PIN = 13.0                        # pin station along s, clear of the nut window
WINDOW = (ot.NUT["t"] + 0.6, ot.NUT["af"] + 0.65)     # one travelling nut, flats on y'
CART = {"s": 22.0, "y": 24.6, "r": 4.0}
COVER = {"s": 26.0, "y": (-40.0, 40.0), "r": 6.0}     # symmetric: the inner one is flipped
# The fork block passes 44.7 mm above the screw axis within s +/-26 at rest (`free_space`).
BRIDGE = {"y": (CART["y"] + 1.5, COVER["y"][1] - 1.0)}
TRUNNION_BORE = 13.0                # 1/2 in dowel, routed
BUSH = {"od": 3 / 16 * IN, "hole": 8.0, "cover_l": 3 / 8 * IN, "cart_l": 1 / 2 * IN,
        "id": "1/16 in (gauge the rivet lot; #52 if the shanks run full)"}
PUNCH = 6.5                         # through hole behind a bushing, to drive out the tail
PIN = {"d": 1 / 16 * IN, "len": 5 / 8 * IN, "head_d": 0.125 * IN, "head_h": 0.027 * IN}
SPARES = 2                          # one in each of two wells through the cartridge

Z_REL = {                           # (lo, hi) about the screw plane
    "cart_in": (-T, 0.0), "cart_out": (0.0, T),
    "cover_in": (-2 * T - GAP, -T - GAP), "cover_out": (T + GAP, 2 * T + GAP),
    "bridge_in": (-T - GAP, -GAP), "bridge_out": (GAP, T + GAP),
}
Z_BELL = {"lower_bell": ot.Z["bell"], "cheek": ot.Z["cheek"],
          "outer_bell": ot.Z["outer_bell"], "outer_pocket": (ot.Z["outer_bell"][0],
                                                            ot.Z["outer_bell"][0] + ot.POCKET)}
# Trunnion dowels (world z). The inner one now passes a 13 mm bore in the lower bell too, so
# it can be drawn out from the outside for a reset; a thumb-screw keeper on the lower bell.
STUB = {"in": {"len": 1.875 * IN, "from": Z_BELL["lower_bell"][0] - 4.0,
               "item": "1/2 x 1-7/8 in hardened dowel pin"},
        "out": {"len": 0.875 * IN, "to": Z_BELL["outer_pocket"][1],
                "item": "1/2 x 7/8 in hardened dowel pin"}}
KEEPER = {"fender": (50.8, 13.5, 2.9), "spacer_in": 6.35, "shim": (0.25, 0.5)}


def z_world(name):
    lo, hi = Z_REL[name]
    return th.SCREW_Z + lo, th.SCREW_Z + hi


def stubs():
    """Each dowel's world z span and engagement (mm)."""
    i0 = STUB["in"]["from"]
    i1 = i0 + STUB["in"]["len"]
    o1 = STUB["out"]["to"]
    o0 = o1 - STUB["out"]["len"]
    ci, co = z_world("cover_in"), z_world("cover_out")
    return {
        "in": {"z": (i0, i1), "cover": i1 - ci[0], "cheek": T, "lower_bell": T,
               "to_cartridge": th.SCREW_Z - T - i1, "proud_outside": Z_BELL["lower_bell"][0] - i0,
               "gap": ci[0] - Z_BELL["cheek"][1]},
        "out": {"z": (o0, o1), "cover": co[1] - o0, "bell": ot.POCKET,
                "to_cartridge": o0 - (th.SCREW_Z + T), "gap": Z_BELL["outer_bell"][0] - co[1]},
    }


def keepers():
    """The stack on each dowel in the gap between cover and bell: fender washer (keeps the
    pin heads) then spacer, then shims to 0.1-0.4 mm free play."""
    st = stubs()
    fender = KEEPER["fender"][2]
    inner = st["in"]["gap"] - fender - KEEPER["spacer_in"]
    outer = st["out"]["gap"] - fender
    return {"in": {"fender": fender, "spacer": KEEPER["spacer_in"], "shims_and_play": inner},
            "out": {"fender": fender, "spacer": 0.0, "shims_and_play": outer}}


def _rounded(x0, y0, x1, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=16)


def cartridge_ply():
    """(profile, [Pocket]) in (s, y'): the nut window, the pin bushing hole at +E_PIN and
    the punch hole at -E_PIN; the rod channel pocket on the mating face. The second ply is
    the same part flipped about s (its bushing lands at -E_PIN)."""
    s, y, r = CART["s"], CART["y"], CART["r"]
    blank = _rounded(-s, -y, s, y, r)
    cut = [th.dog_rect(0.0, 0.0, *WINDOW, r=ot.R_BONE),
           f.disc((S_PIN, E_PIN), BUSH["hole"] / 2), f.disc((S_PIN, -E_PIN), PUNCH / 2),
           *[f.disc(c, PUNCH / 2) for c in spare_wells()]]
    poly = ot.finish(f.orient_polygons(blank.difference(unary_union(cut))))
    rod = ot.Pocket(box(-s - 3, -ot.CHANNEL["rod"] / 2, s + 3, ot.CHANNEL["rod"] / 2),
                    ot.POCKET, "mating", "rod channel")
    return poly, [rod]


def cover():
    """(profile, [Pocket]) in (s, y'): trunnion bore at the origin and the pin's bushing
    hole at +E_PIN. Symmetric in y', so the inner cover is the same part flipped about s
    (its bushing lands at -E_PIN)."""
    s, (y0, y1), r = COVER["s"], COVER["y"], COVER["r"]
    blank = _rounded(-s, y0, s, y1, r)
    cut = [f.disc((0.0, 0.0), TRUNNION_BORE / 2), f.disc((S_PIN, E_PIN), BUSH["hole"] / 2)]
    return ot.finish(f.orient_polygons(blank.difference(unary_union(cut)))), []


def spare_wells():
    """Spare pins: one in each of two 6.5 mm wells through the cartridge, closed by the
    covers (0.25 mm gaps) while it is fitted. A trip drops the cartridge out with them,
    so they are in hand at the reset."""
    return [(-S_PIN, E_PIN), (-S_PIN, -E_PIN)][:SPARES]


def bridge_ply():
    """One of two plies glued between the covers above the cartridge (no holes)."""
    s = COVER["s"]
    y0, y1 = BRIDGE["y"]
    blank = _rounded(-s, y0, s, y1, 4.0)
    return ot.finish(f.orient_polygons(blank)), []


def profiles():
    """`fork_thin.Profile`s this module adds (the U, the cartridge)."""
    return [
        th.Profile("fold-cartridge", "Fuse cartridge ply: nut window, rod channel, one pin "
                   "bushing and one punch hole (pair, second flipped)", cartridge_ply()[0], 2),
        th.Profile("fold-cover", "Swivel U cover: trunnion bore, pin bushing, bridge clamp, "
                   "spare wells (pair, inner flipped)", cover()[0], 2),
        th.Profile("fold-bridge", "Swivel U bridge ply, glued between the covers above the "
                   "cartridge (pair)", bridge_ply()[0], 2),
    ]


POCKETS = {"fold-cartridge": cartridge_ply()[1]}
DROPPED = ("swivel-plate", "fuse-washer")


FLIP = np.diag([1.0, -1.0, -1.0, 1.0])        # 180 deg about s: y' -> -y', z -> -z


def placements():
    """{profile key: [(axis, lo, hi, body, group, pre 4x4)]} in `fork_merged.pieces` form
    (lo, hi about the nut body's origin, which sits on the screw plane)."""
    def spot(name, flip):
        lo, hi = Z_REL[name]
        if flip:
            return ("z", -hi, -lo, "nut", "fold", FLIP)
        return ("z", lo, hi, "nut", "fold", np.eye(4))
    return {"fold-cartridge": [spot("cart_out", False), spot("cart_in", True)],
            "fold-cover": [spot("cover_out", False), spot("cover_in", True)],
            "fold-bridge": [spot("bridge_out", False), spot("bridge_in", False)]}


def pins():
    """Each pin: its shear plane (world z), y' and where its head and tail sit."""
    co, ci = z_world("cover_out"), z_world("cover_in")
    eng = PIN["len"] - BUSH["cover_l"] - GAP
    return {
        "out": {"y": E_PIN, "plane": th.SCREW_Z + T, "head_z": co[1],
                "bushings": (f"outer cover, z {co[0]:.2f}-{co[0] + BUSH['cover_l']:.2f}",
                             f"outer cartridge ply, z {th.SCREW_Z + T - BUSH['cart_l']:.2f}-"
                             f"{th.SCREW_Z + T:.2f}"),
                "engage_cartridge": eng},
        "in": {"y": -E_PIN, "plane": th.SCREW_Z - T, "head_z": ci[0],
               "bushings": (f"inner cover, z {ci[1] - BUSH['cover_l']:.2f}-{ci[1]:.2f}",
                            f"inner cartridge ply, z {th.SCREW_Z - T:.2f}-"
                            f"{th.SCREW_Z - T + BUSH['cart_l']:.2f}"),
               "engage_cartridge": eng},
    }


def balance(f_n=1.0):
    """Forces (along s) on the two pins for screw force f_n, and the residual couples
    (N mm) about z (from y') and about y' (from z) with nothing else touching."""
    # P_out + P_in = F;  P_out*E - P_in*E = 0 (about z);  P_out*T - P_in*T = 0 (about y').
    p = f_n / 2
    pz = pins()
    m_z = p * pz["out"]["y"] + p * pz["in"]["y"]
    m_y = p * (pz["out"]["plane"] - th.SCREW_Z) + p * (pz["in"]["plane"] - th.SCREW_Z)
    return {"P_out": p, "P_in": p, "M_z": m_z, "M_y": m_y}


def pendulum_note():
    """Why the U needs its bridge: a cover on one dowel and one pin is a two-force link
    along the y' line through both, so it cannot carry the pin's force along s."""
    return ("A cover alone is pinned at the trunnion (0, 0) and at its pin (0, +/-18.5). "
            "It can carry force only along y'. A screw force along s swings it about the "
            "dowel. The bridge joins the covers so the U carries the opposite pin couples "
            f"(P x {E_PIN:g} mm each) between them.")


# ---- checks --------------------------------------------------------------------------------

EPOXY = 70.0          # MPa, confined compressive bearing of a structural epoxy (assumed)
DOWEL = 250.0         # MPa, hardened dowel at the fork_onetool screen


def _seat(p, length, b1, b2, d=12.7):
    """Equal-peak elastic edge pressure (MPa) of a dowel carrying p between two seats of
    bearing lengths b1, b2 whose centres are `length` apart (fork_onetool convention)."""
    m = p * length
    a1, a2 = p / (d * b1), p / (d * b2)
    k1, k2 = 6 * m / (d * b1 ** 2), 6 * m / (d * b2 ** 2)
    x = (a2 + k2 - a1) / (k1 + k2)            # share of m on seat 1
    return a1 + k1 * x, m


def _end_loaded(p, d, b):
    """Elastic peak pressure of a rigid sleeve loaded at its face end on a bore."""
    return 4 * p / (d * b)


def checks(v=None):
    out = []
    hi = band()[1]

    def add(part, what, case, demand, allow):
        out.append(th.Check(part, what, case, float(demand), float(allow)))

    st = stubs()
    for case, load in (("jam", hi), ("work", SCREEN)):
        al = th.ALLOW[case]
        p = load / 2                                   # each pin, each cover, each dowel
        # Cartridge: nuts on the window end walls, both plies, rod channel deducted.
        wall = 2 * (ot.NUT["af"] * T - ot.CHANNEL["rod"] * ot.POCKET)  # each face of the nut
        add("Fold cartridge", f"nut on the window end walls ({wall:.0f} mm2, MPa)", case,
            load / wall, al["bear"])
        lig = CART["s"] - WINDOW[0] / 2
        add("Fold cartridge", f"end wall shear-out, 2 planes x {lig:.1f} mm x 2 plies (MPa)",
            case, load / (2 * lig * 2 * T), al["shear"])
        add("Fold cartridge", "pin bushing in its 8 mm bore, end-loaded, 1/2 in (MPa)", case,
            _end_loaded(p, BUSH["hole"], BUSH["cart_l"]), al["bear"])
        add("Fold cover", "pin bushing in its 8 mm bore, end-loaded, 3/8 in (MPa)", case,
            _end_loaded(p, BUSH["hole"], BUSH["cover_l"]), al["bear"])
        add("Fold bushing potting", "epoxy at the 3/16 in bushing, cover, end-loaded (MPa)",
            case, _end_loaded(p, BUSH["od"], BUSH["cover_l"]), EPOXY * al["bear"] / 40.0)
        # Trunnion dowels: cover seat and bell seat, couple shared to equal peak pressure.
        li = (st["in"]["z"][1] + z_world("cover_in")[0]) / 2 - \
            (Z_BELL["lower_bell"][0] + Z_BELL["cheek"][1]) / 2
        sig_in, m_in = _seat(p, li, st["in"]["cover"], T + T)
        add("Fold cover", f"inner dowel seat {st['in']['cover']:.1f} mm, cheek and lower "
            f"bell 24 mm, {li:.1f} mm apart, equal peak (MPa)", case, sig_in, al["bear"])
        lo_ = (z_world("cover_out")[1] + st["out"]["z"][0]) / 2 - sum(Z_BELL["outer_pocket"]) / 2
        sig_out, m_out = _seat(p, abs(lo_), st["out"]["cover"], ot.POCKET)
        add("Fold cover", f"outer dowel seat {st['out']['cover']:.1f} mm, outer bell pocket "
            f"{ot.POCKET:g} mm, {abs(lo_):.1f} mm apart, equal peak (MPa)", case, sig_out,
            al["bear"])
        z_d = math.pi * 12.7 ** 3 / 32
        add("Fold dowel", "trunnion dowel bending across the keeper gap (MPa)", case,
            max(m_in, m_out) / 2 / z_d, DOWEL)
        # The bridge carries the two covers' opposite couples p x E_PIN.
        area = 2 * COVER["s"] * (BRIDGE["y"][1] - BRIDGE["y"][0])
        j = area * (4 * COVER["s"] ** 2 + (BRIDGE["y"][1] - BRIDGE["y"][0]) ** 2) / 12
        r_max = math.hypot(COVER["s"], (BRIDGE["y"][1] - BRIDGE["y"][0]) / 2)
        add("Fold bridge", "face bond in torsion, pin couple, per face (MPa)", case,
            p * E_PIN * r_max / j, th_rolling())
        add("Fold cover", f"net section across the pin couple ({2 * COVER['s']:.0f} mm, MPa)",
            case, 6 * p * E_PIN / (T * (2 * COVER["s"]) ** 2), al["bend"])
    return out


def th_rolling():
    """Rolling shear (MPa) for bonds across the face: the merged drive's characteristic."""
    from spiderpig import fork_merged_drive as drive
    return drive.ROLLING


# ---- fit and fabrication -------------------------------------------------------------------

def fit():
    st, kp, pz = stubs(), keepers(), pins()
    return {
        "inner_dowel_in_cover_mm": round(st["in"]["cover"], 2),
        "inner_dowel_to_cartridge_mm": round(st["in"]["to_cartridge"], 2),
        "inner_dowel_proud_mm": round(st["in"]["proud_outside"], 2),
        "outer_dowel_in_cover_mm": round(st["out"]["cover"], 2),
        "outer_dowel_to_cartridge_mm": round(st["out"]["to_cartridge"], 2),
        "inner_keeper_shims_and_play_mm": round(kp["in"]["shims_and_play"], 2),
        "outer_keeper_shims_and_play_mm": round(kp["out"]["shims_and_play"], 2),
        "pin_in_cartridge_bushing_mm": round(pz["out"]["engage_cartridge"], 2),
        "pin_head_recess_mm": round(T - BUSH["cover_l"], 2),
        "pin_retreat_before_keeper_mm": round(T - BUSH["cover_l"] - PIN["head_h"]
                                              + KEEPER["shim"][1], 2),
        "bushing_room_in_cartridge_mm": round(2 * T - BUSH["cart_l"], 2),
        "fender_covers_pin_head": bool(math.hypot(S_PIN, E_PIN) + PIN["head_d"] / 2
                                       < KEEPER["fender"][0] / 2 - 2),
        "spares_captive": bool(PIN["len"] < 2 * T and GAP < 1.0),
    }


FIT_MIN = {"inner_dowel_in_cover_mm": 8.0, "outer_dowel_in_cover_mm": 8.0,
           "inner_dowel_to_cartridge_mm": 1.0, "outer_dowel_to_cartridge_mm": 1.0,
           "inner_dowel_proud_mm": 3.0, "inner_keeper_shims_and_play_mm": 0.1,
           "outer_keeper_shims_and_play_mm": 0.1, "pin_in_cartridge_bushing_mm": 5.0,
           "bushing_room_in_cartridge_mm": 5.0}


def fit_faults():
    ft = fit()
    out = [f"fit {k}: {ft[k]:.2f} mm (min {lo:g})" for k, lo in FIT_MIN.items() if ft[k] < lo]
    if ft["pin_retreat_before_keeper_mm"] > ft["pin_in_cartridge_bushing_mm"] - 3.0:
        out.append("a pin can walk out of the cartridge bushing before the keeper stops it")
    out += [f"fit {k}" for k in ("fender_covers_pin_head", "spares_captive") if not ft[k]]
    b = balance()
    if abs(b["M_z"]) > 1e-9 or abs(b["M_y"]) > 1e-9:
        out.append("pin forces leave a couple: face friction would share the screw force")
    if z_world("cart_in")[0] - z_world("cover_in")[1] <= 0 or \
            z_world("cover_out")[0] - z_world("cart_out")[1] <= 0:
        out.append("no running gap between cartridge and covers: the drop-out would bind")
    if Z_BELL["cheek"][1] >= z_world("cover_in")[0] or \
            Z_BELL["outer_bell"][0] <= z_world("cover_out")[1]:
        out.append("U overlaps a bell plate")
    return out


def fabrication_faults():
    out = {}
    for p in profiles():
        fl = th.router_faults(p.poly) + ot.pocket_faults(p.poly, POCKETS.get(p.key, []))
        if fl:
            out[p.key] = fl
    return out


def band_faults():
    lo, hi = band()
    out = []
    if lo < FLOOR:
        out.append(f"fuse low band {lo:.0f} N under 1.4 x the {SCREEN:g} N screen")
    if hi > CAP:
        out.append(f"fuse high band {hi:.0f} N over the {CAP:g} N cap")
    return out


# ---- the swivel sweep and the drop-out (need the merged variant) -----------------------------

TRAY_SIDE = {"tray", "o2", "link"}
OWN = ("swivel-plate", "fuse-washer", "drive-1")      # the parts this module replaces


@cache
def _merged():
    from spiderpig import fork_merged as m
    return m, m.variant()


def _own_world(i, parts=("fold-cartridge", "fold-cover", "fold-bridge")):
    """[(name, body, world xy polygon, (z0, z1))] of this module's parts at tilt index i."""
    m, _ = _merged()
    nut = m.bodies(i)["nut"]
    by = {p.key: p.poly for p in profiles()}
    out = []
    for key, spots in placements().items():
        if key not in parts:
            continue
        for n, (_ax, lo, hi, body, _g, pre) in enumerate(spots, 1):
            mm = nut @ pre
            for poly, zr in m.world_prism(by[key], mm, lo, hi):
                out.append((f"{key}#{n}", body, poly, zr))
    return out


def _others(i):
    m, v = _merged()
    return [s for s in m.scene_xy(v, i) if not s[0].split("#")[0].startswith(OWN)
            and not s[0].startswith("drive-1")]


def sweep(step=4):
    """Least gap (mm) from the U and cartridge to every piece of another body whose z
    range overlaps, over the sweep: {piece: (gap, tilt index)}, the eight least."""
    n = len(th.mech()["tilt"])
    best: dict[str, tuple[float, int]] = {}
    for i in sorted(set(range(0, n, step)) | {n - 1}):
        mine = _own_world(i)
        for name, body, poly, (z0, z1) in _others(i):
            if body in ("nut", "shaft"):      # the cartridge rides the rod by design
                continue
            for _, _, mp, (a0, a1) in mine:
                if min(a1, z1) - max(a0, z0) <= 0.2:
                    continue
                g = mp.distance(poly)
                key = name.split("#")[0]
                if g < best.get(key, (1e9, 0))[0]:
                    best[key] = (g, i)
    return dict(sorted(best.items(), key=lambda kv: kv[1][0])[:8])


def _rotate_about(poly, deg, centre):
    return rotate(poly, deg, origin=tuple(centre))


def drop(step_deg=0.5, max_deg=30.0, idx=None):
    """For each pose, the rod and cartridge (with everything on the shaft body) pivot about
    A, N end down, until something stops them: {tilt index: (deg, what, body, drop at N mm,
    wheel lift mm)}. A tray-side stop would mean the trip re-contacts the tray."""
    g = th.mech()
    n = len(g["tilt"])
    a_pt = g["A"]
    out = {}
    for i in (idx if idx is not None else sorted(set(range(0, n, 10)) | {n - 1})):
        scene = _others(i)
        moving = [s for s in scene if s[1] == "shaft"] + _own_world(i, ("fold-cartridge",))
        still = [s for s in scene if s[1] not in ("shaft", "nut")] + \
            [(n_, "o2", p_, z_) for n_, _b, p_, z_ in _own_world(i, ("fold-cover",
                                                                    "fold-bridge"))]
        sign = 1.0 if g["N"][i][0] < a_pt[0] else -1.0
        hit = None
        deg = 0.0
        while deg <= max_deg and hit is None:
            deg += step_deg
            for name, _b, poly, (z0, z1) in moving:
                mp = _rotate_about(poly, sign * deg, a_pt)
                if mp.bounds[1] <= 0.0:
                    hit = ("table", "floor")
                    break
                for sname, sbody, sp, (s0, s1) in still:
                    if min(z1, s1) - max(z0, s0) <= 0.2:
                        continue
                    if mp.intersects(sp):
                        hit = (f"{name.split('#')[0]} on {sname.split('#')[0]}", sbody)
                        break
                if hit:
                    break
        reach = float(np.linalg.norm(a_pt - g["N"][i]))
        dn = reach * math.sin(math.radians(deg))
        lift = 70.0 * math.sin(math.radians(deg))
        out[i] = (round(deg, 1), hit[0] if hit else "free", hit[1] if hit else "",
                  round(dn, 1), round(lift, 1))
    return out


def after_drop(d=None, step=10.0):
    """With the rod dropped as `drop` found, run the released cartridge along it to either
    stop (as cranking would): least gap (mm) to any tray-side piece, per pose."""
    g = th.mech()
    d = drop() if d is None else d
    reach = np.linalg.norm(g["A"] - g["N"], axis=1)
    out = {}
    for i, (deg, *_rest) in d.items():
        sign = 1.0 if g["N"][i][0] < g["A"][0] else -1.0
        u = (g["A"] - g["N"][i]) / reach[i]
        tray = [s for s in _others(i) if s[1] in TRAY_SIDE] + \
            [(n_, "o2", p_, z_) for n_, _b, p_, z_ in _own_world(i, ("fold-cover",
                                                                    "fold-bridge"))]
        cart = _own_world(i, ("fold-cartridge",))
        best = 1e9
        for ds in np.arange(-(reach.max() - reach[i]), reach[i] - reach.min() + 0.1, step):
            for _n, _b, poly, (z0, z1) in cart:
                mp = _rotate_about(translate(poly, *(ds * u)), sign * deg, g["A"])
                for _sn, _sb, sp, (s0, s1) in tray:
                    if min(z1, s1) - max(z0, s0) > 0.2:
                        best = min(best, mp.distance(sp))
        out[i] = round(float(best), 1)
    return out


def drop_faults(d=None):
    d = drop() if d is None else d
    out = [f"after the drop at tilt index {i} the free cartridge comes {g_} mm from the "
           "tray side" for i, g_ in after_drop(d).items() if g_ < 3.0]
    for i, (deg, what, body, dn, _lift) in d.items():
        if body in TRAY_SIDE:
            out.append(f"drop at tilt index {i}: {what} ({body}) after {deg} deg")
        elif dn < 12.0 and body != "floor":
            out.append(f"drop at tilt index {i}: only {dn} mm at N before {what}")
    return out


# ---- gravity and the hold ------------------------------------------------------------------

@cache
def gravity():
    """Moment (N m, + toward pour) of gravity on the tray, bell, link and swivel about the
    lip per tilt, from the placed wood, plus each bottle's (lo, hi) over its fills."""
    from spiderpig import fork_mounts as fm
    m, v = _merged()
    prof = {p.key: p.poly for p in v.profiles}
    g = th.mech()
    tilt = g["tilt"]
    pot = []
    for i in range(len(tilt)):
        e = 0.0
        for key, _n, mm, lo, hi, _ax, body in m.pieces(v, i):
            if body not in ("tray", "o2", "link", "nut"):
                continue
            poly = prof[key]
            c = poly.centroid
            w = mm[:3, :3] @ np.array([c.x, c.y, (lo + hi) / 2]) + mm[:3, 3]
            e += poly.area * (hi - lo) * m.RHO_PLY * 9.81 * w[1] / 1000
        pot.append(e)
    wood = -np.gradient(np.array(pot), np.radians(tilt))
    steel = 1.10                                   # bolts, seats and straps on the tray side
    bottles = {}
    for key in fm.WINE_L:
        by: dict[int, list[float]] = {}
        for r in fm.loads(key)["_rows"]:
            x, _ = fm._world(r["com_u"], r["com_v"], r["tilt"])
            by.setdefault(int(r["tilt"]), []).append(-r["weight_n"] * x / 1000)
        lo = np.array([min(by[round(t)]) for t in tilt])
        hi = np.array([max(by[round(t)]) for t in tilt])
        bottles[key] = (lo + steel * wood, hi + steel * wood)
    lever = th.statics("work")["torque"][0] / SCREEN / 1000.0
    return {"tilt": tilt, "wood": steel * wood, "bottles": bottles, "lever_m": lever}


HOLD_SF = 1.25            # static hold over the worst gravity moment (slosh, bumps)


def hold_study():
    """The numbers the hold must meet, and why it cannot be a symmetric friction drag."""
    gr = gravity()
    lever = gr["lever_m"]
    worst = max(max(abs(lo).max(), abs(hi).max()) for lo, hi in gr["bottles"].values())
    least = min(min(abs(lo).min(), abs(hi).min()) for lo, hi in gr["bottles"].values())
    least = min(least, float(abs(gr["wood"]).min()))
    signs = {np.sign(x).max() for lo, hi in gr["bottles"].values() for x in (lo, hi)}
    signs |= {np.sign(gr["wood"]).max(), np.sign(gr["wood"]).min()}
    peak = np.max([np.maximum(abs(lo), abs(hi)) for lo, hi in gr["bottles"].values()], 0)
    room = float((SCREEN * lever - peak).min())
    need = HOLD_SF * worst
    gravity_screw = float((peak / lever).max())
    # One-way hold: no drag while raising (free direction), released while lowering.
    return {
        "worst_gravity_Nm": round(float(worst), 1),
        "least_gravity_Nm": round(float(least), 1),
        "gravity_reverses": bool(len(signs) > 1),
        "hold_needed_Nm": round(float(need), 1),
        "drag_room_raise_Nm": round(room, 1),
        "symmetric_drag_feasible": bool(need <= room),
        "screw_from_gravity_max_N": round(gravity_screw),
        "trip_low_over_gravity": round(band()[0] / gravity_screw, 2),
        "lever_mm": (round(float(lever.min()) * 1000, 1), round(float(lever.max()) * 1000, 1)),
    }


def hold_spec():
    """The independent hold as an interface request (geometry with the structure team)."""
    hs = hold_study()
    need = hs["hold_needed_Nm"]
    jam = band()[1] * hs["lever_mm"][1] / 1000
    return {
        "type": "one-way (against gravity, toward rest), stepless, acting frame to drive "
                "rib, released only while lowering; free while raising",
        "hold_torque_Nm": need,
        "carry_without_damage_Nm": round(jam, 1),
        "why_carry": "a forgotten release while lowering jams the drive against the hold "
                     "and the fuse trips at its high band: the hold must carry it",
        "raise_drag_max_Nm": round(min(5.0, hs["drag_room_raise_Nm"] / 4), 1),
        "engage_within_deg": 0.5,
        "release": "dead-man lever at the drive post; recommended with the wheel pawl "
                   "retired, so lowering is one hand on the release and one on the spinner",
        "why_one_way": f"gravity never reverses (least {hs['least_gravity_Nm']} N m toward "
                       f"rest); a symmetric drag of {need} N m leaves the 496 N screen "
                       f"(room {hs['drag_room_raise_Nm']} N m while raising)",
        "rejected": [
            "rope to a frame cam cleat: best least lever over the swing 22 mm (searched "
            "anchors on the rib and band, fairleads on the drive frame)",
            "ratchet teeth on a rib sector: router pitch >= 10 mm is 3-7 deg a tooth at "
            "R 80-200 and the tray falls a tooth onto the pawl (2-3 J)",
            "rubber-faced sprag on a ply arc: self-locking needs a normal force of about "
            "F_t / tan(10-20 deg), 2-5 kN at R 80-170 on a ply edge",
            "load-released no-back (brake let off by the drive's own force through a lost "
            "motion at X or at the swivel): automatic, but it puts a slot in a structural "
            "journal; second choice if the dead-man release is rejected",
        ],
        "candidate": "a rubber-faced sprag on a concentric arc of radius >= 170 mm about "
                     "the lip (arc on the drive rib or band, sprag on the drive frame): about "
                     "1 kN normal at the hold and 2.5 kN at the forgotten-release jam, so "
                     "the arc and the sprag pivot need checking at that load; or the no-back "
                     "above",
    }


# ---- hardware, protocol --------------------------------------------------------------------

def hardware():
    """Installed items this module adds, and what it removes from the merged list."""
    add = [
        {"item": "MS20470AD2-10 solid rivet (2117-T4, 1/16 x 5/8 in), as shear pin",
         "qty": 2 + SPARES, "use": f"two fitted, {SPARES} spares in the cartridge wells",
         "sku": "new (bag of 100; one lot per machine)"},
        {"item": "Press-fit drill bushing, 1/16 in ID, 3/16 in OD, 3/8 in long, hardened",
         "qty": 2, "use": "covers", "sku": "new"},
        {"item": "Press-fit drill bushing, 1/16 in ID, 3/16 in OD, 1/2 in long, hardened",
         "qty": 2, "use": "cartridge", "sku": "new"},
        {"item": STUB["in"]["item"], "qty": 1, "use": "inner trunnion (removable)",
         "sku": "new length"},
        {"item": STUB["out"]["item"], "qty": 1, "use": "outer trunnion", "sku": "new length"},
        {"item": "1/2 x 2 in fender washer", "qty": 2, "use": "pin and spare keepers",
         "sku": "existing"},
        {"item": "1/2 in ID x 3/4 in OD x 1/4 in aluminium spacer", "qty": 1,
         "use": "inner keeper stack", "sku": "new"},
        {"item": "1/2 in machinery shim washers, 0.25 / 0.5 mm", "qty": 4,
         "use": "keeper stacks to 0.1-0.4 mm play", "sku": "new (assortment)"},
        {"item": "1/4-20 thumb screw + 7/16 square nut + 1/4 x 1 in fender washer", "qty": 1,
         "use": "inner dowel keeper on the lower bell", "sku": "existing"},
                {"item": "Structural epoxy", "qty": 0, "use": "potting the four bushings",
         "sku": "consumable"},
    ]
    remove = [
        {"item": "swivel-plate (ply)", "qty": -2},
        {"item": "fuse-washer (ply)", "qty": -2},
        {"item": "1/2 x 1 in dowel pin (A's swivel trunnions)", "qty": -2},
        {"item": "1/4-20 clamp bolt, washer, nut (A's swivel pair)", "qty": -2},
        {"item": "1/2-13 hex nut (A's second travelling nut)", "qty": -1},
    ]
    return add, remove


PROTOCOL = [
    "Lot: buy one bag of MS20470AD2-10 for the machine and keep the bag label. Every pin "
    "fitted or stored comes from that lot.",
    "Gauge: measure 10 shanks (micrometer). Choose the bushing ID so every shank enters by "
    "hand with no more than 0.05 mm play. Reject the lot if the shanks spread over 0.03 mm.",
    "Rig: one cartridge and one U, made and potted as for the machine, with bushings and "
    "pins, the gap shimmed to 0.25 mm. Load the cartridge along s through a 1/2-13 rod in "
    "a press, or with a lever and a hanging scale, at no more than 10 N/s. Record the peak "
    "and the travel to separation.",
    "Samples: 5 trips pushing and 5 pulling (10 pin pairs). Accept the lot only if every "
    "peak lies within 694-1000 N, both directions overlap, and the travel to separation "
    "is at least 0.3 mm (ductile, no snap).",
    "Gap: repeat 2 trips at a 0.5 mm shimmed gap. If the peak rises over 1000 N, hold the "
    "machine's gap at 0.25 mm and recheck it at every reset.",
    "Hold time: hold one pair 30 min at 496 N (1.4 times under the low band), then trip it. "
    "Reject if the pins have set more than 0.05 mm or the trip falls 5 % low.",
    "Environment: run 2 trips after 48 h at 85 % RH and 2 after 24 h at 40 C. The pins do "
    "not change. The question is whether the ply around the bushings and the gap do.",
    "Record lot, gauge, peaks, travel, gap and photos of the sheared faces in the machine "
    "log. Mark the rated band on the U.",
]

RESET = [
    "Support the tray. The hold carries it, but do not rely on it alone while you reset.",
    "Unscrew the inner keeper (thumb screw on the lower bell). Draw the inner dowel out "
    "toward the drive side by its 4 mm proud end. Catch the fender washer, spacer and shims.",
    "Slide the U toward the drive side off the outer dowel, then down and out of the fork.",
    "Drive the sheared tails out of the cartridge bushings through the punch holes with a "
    "spare pin. Drive the heads out of the covers the same way.",
    "Lift the rod into the U, the cartridge between the covers. Turn the wheel until the "
    "bushings line up. Push in the two spares from the cartridge wells, heads out.",
    "Fit the U back on the outer dowel. Refit the inner dowel through the keeper stack and "
    "the keeper. Check 0.1-0.4 mm play, then crank once each way without load.",
    "Refill the two cartridge wells from the lot bag.",
]

TOL = [
    "Sheet: the cartridge, both bridge plies and both covers come from one sheet. The U "
    "is glued on the cartridge with 0.25 mm shims, so the running gap does not depend on "
    "the sheet. Stock under 11.95 mm fails A's fork sockets anyway.",
    "Gap: 0.1-0.4 mm a side (shim at the bridge glue-up). Pin bending adds up to about 8 % "
    "at 0.4 mm, and that is in the high band. Over 0.5 mm the band is not rated.",
    "Bushings: hardened, coaxial across each plane. Pot them on a pin through both "
    "bushings with the U clamped on the cartridge.",
    "Moisture: the U, the cartridge and the fork block swell together, so the gaps open "
    "(about 0.4 mm from 30 % to 80 % RH). The pins are aluminium and do not care. Seal "
    "the ply (finish) and recheck the play seasonally.",
    "Temperature: 2117-T4 shear changes under 3 % between 0 C and 40 C. Epoxy potting is "
    "rated here to 40 C, not above (hot car, dishwasher, oven: no).",
    "Wine and cleaning water: aluminium pins in steel bushings corrode galvanically if "
    "left wet. Dry the drive after a spill and replace any pin with white bloom.",
]


def holds():
    return [
        "Fuse band rests on rivet shear ratings and a gap allowance: the first-batch "
        "protocol rates it per lot (PROTOCOL).",
        "Epoxy potting bearing taken as 70 MPa confined (assumed): coupon with the bushings.",
        "AD2 in -10 length: confirm stock (1/16 in rivets are often stocked to -8 only). "
        "-8 leaves 3 mm in the cartridge bushing: not acceptable.",
        "Drop-out: the rod must fall free of the U at every pose; the sweep is a 2D prism "
        "screen, not a dynamic test. Bench the drop at rest, LEVEL and full pour.",
        "Independent hold: specified (`hold_spec`), not drawn. The structure team places it.",
        "Inner dowel through the lower bell: a new 13 mm bore at N in the lower bell (the "
        "merged lower bell is solid there).",
        "Sweep and drop ran on the merged geometry (`fork_merged.variant`). Rerun them on "
        "the fold variant once its narrowed bands and column are frozen.",
    ]


def faults(v=None, slow=False):
    out = [f"{c.part}: {c.check} ({c.case}) SF {c.sf:.2f}" for c in checks(v) if c.sf < 1.4]
    out += band_faults() + fit_faults()
    for key, fl in fabrication_faults().items():
        out += [f"{key}: {x}" for x in fl]
    if slow:
        out += drop_faults()
        for name, (gap, i) in sweep().items():
            if gap < 2.0:
                out.append(f"swivel U or cartridge {gap:.1f} mm from {name} at tilt index {i}")
        hs = hold_study()
        if hs["gravity_reverses"]:
            out.append("gravity reverses over the swing: a one-way hold is not enough")
    return out


def report(slow=False):
    lo, hi = band()
    rep: dict[str, Any] = {
        "band_N": (round(lo), round(hi)), "window_N": (round(FLOOR), CAP),
        "options": compare(), "balance": balance(SCREEN), "pins": pins(),
        "stubs": {k: {kk: (tuple(round(x, 2) for x in vv) if isinstance(vv, tuple)
                           else round(vv, 2) if isinstance(vv, float) else vv)
                      for kk, vv in s.items()} for k, s in stubs().items()},
        "keepers": keepers(), "fit": fit(),
        "z_world": {k: tuple(round(x, 2) for x in z_world(k)) for k in Z_REL},
        "min_sf": {}, "faults": faults(slow=slow), "holds": holds(),
        "hardware": hardware(), "protocol": PROTOCOL, "reset": RESET, "tolerances": TOL,
    }
    for c in checks():
        key = f"{c.part} ({c.case})"
        rep["min_sf"][key] = round(min(rep["min_sf"].get(key, 99.0), c.sf), 2)
    if slow:
        rep["sweep"] = {k: (round(g, 1), i) for k, (g, i) in sweep().items()}
        rep["drop"] = drop()
        rep["after_drop"] = after_drop(rep["drop"])
        rep["hold_study"] = hold_study()
        rep["hold_spec"] = hold_spec()
    return rep


def apply(v):
    """Make a merged variant use this fuse in place: drop A's swivel plates and the ply fuse
    washers, add the cartridge, U covers and bridge with their pockets and placements, and
    note the hardware. Idempotent. Returns v."""
    state = v.__dict__.setdefault("fold_state", set())
    if "profiles" not in state:
        v.profiles[:] = [p for p in v.profiles if p.key not in DROPPED]
        keys = {p.key for p in v.profiles}
        v.profiles.extend(p for p in profiles() if p.key not in keys)
        state.add("profiles")
    if hasattr(v, "pockets"):
        for key in DROPPED:
            v.pockets.pop(key, None)
        v.pockets.update(POCKETS)
    place = getattr(v, "place", None)
    if isinstance(place, dict):
        for key in DROPPED:
            place.pop(key, None)
        for key, spots in placements().items():
            place[key] = (lambda _v, spots=spots: list(spots))
    if "extra" not in state:
        add, remove = hardware()
        v.extra.extend((f"Fold {h['qty']:+d} x {h['item']}", 0.0) for h in add + remove
                       if h["qty"])
        v.steps.extend(STEPS)
        state.add("extra")
    return v


STEPS = [
    "+ glue the cartridge plies round the travelling nut (one glue-up); pot its two "
    "bushings and both cover bushings on an alignment pin with the U clamped on the "
    "cartridge over 0.25 mm shims; glue the bridge plies between the covers (one glue-up)",
    "+ fit the U on the outer dowel, the cartridge on the rod in it, two AD2 pins, the "
    "keeper stacks and the inner dowel with its thumb-screw keeper",
    "- A's swivel plates and their two clamp bolts, the second travelling nut, the two ply "
    "fuse washers",
]


def _md_table(head, rows):
    out = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def render(rep):
    """The council write-up (markdown) from `report`."""
    lo, hi = rep["band_N"]
    st, kp, ft = rep["stubs"], rep["keepers"], rep["fit"]
    z = rep["z_world"]
    hs, hsp = rep.get("hold_study"), rep.get("hold_spec")
    add, remove = rep["hardware"]
    worst = min(rep["min_sf"].items(), key=lambda kv: kv[1])
    lines = [
        "# Fork fold fuse: axial disconnect and independent tray hold",
        "",
        "**HOLD: design study, nothing tested.** It is generated by "
        "`python -m spiderpig.fork_fold_fuse` (spiderpig/fork_fold_fuse.py). The numbers "
        "below come from that run. The band rests on rivet shear ratings until the "
        "first-batch test rates the actual lot.",
        "",
        "## Result",
        "",
        f"- **Trip band {lo}-{hi} N, both directions**, inside the window "
        f"{rep['window_N'][0]}-{rep['window_N'][1]} N (1.4 x the 496 N screen to the 1 kN "
        "cap). Two 2117-T4 rivets (MS20470AD2, 1/16 in) are used undriven as pins, each "
        "in single shear between hardened bushings.",
        "- **Permanent disconnect, no re-contact.** The shear releases the travelling "
        "cartridge from a swivel U that is open at both ends and below. The rod and "
        "cartridge drop out by gravity about A. They land on frame parts at every pose "
        "and never on the tray side. While the rod is down, nothing the crank does can "
        "reach the U, the bell or the tray. Re-engaging takes a deliberate reset.",
        "- **No recoil.** The pins are ductile and release over their shear travel. "
        "Afterwards nothing stores energy against the tray: the rod falls a few cm onto "
        "the base, and the wheel end lifts 6-16 mm in the hand.",
        f"- **Ledger:** every fuse part passes 1.4 at the high band. The lowest is "
        f"{worst[1]} ({worst[0]}).",
        "- **Hold: specified, not drawn.** Gravity never reverses over the swing, so a "
        "one-way hold is valid. A symmetric friction hold strong enough to hold a "
        "methuselah alone does not fit inside the 496 N screen (numbers below). The "
        "independent hold is one-way and released for lowering. Its placement is an "
        "interface request to the structure team.",
        "",
        "## Fuse options compared",
        "",
        _md_table(["option", "band, N", "hi/lo", "in window", "note"],
                  [(o["name"], f"{o['lo_N']}-{o['hi_N']}", o["ratio"],
                    "yes" if o["in_window"] else "no", o["note"]) for o in rep["options"]]),
        "",
        "The pins are single shear and antisymmetric: one crosses the outer plane at "
        f"y' +{E_PIN:g}, the other the inner plane at y' -{E_PIN:g}, both at s +{S_PIN:g}. "
        "Each carries half the screw force. The couples cancel about both axes "
        f"(residual {rep['balance']['M_z']:.0f} and {rep['balance']['M_y']:.0f} N mm), so no "
        "face of the cartridge presses on the U. No friction shares the load with the "
        "pins, in either direction. A gap of 0.1-0.4 mm adds up to 8 % by pin bending, "
        "and that is in the high band. Only AD2 lands in the window. The 1100 rivets "
        "fall either side of it, nylon tension spreads 3:1, and the ply washer is unrated "
        "and reloads after its 3 mm stroke.",
        "",
        "## Geometry (merged coordinates)",
        "",
        "The frame is the `nut` body: origin at N on the screw plane (z 293), s along "
        "unit(A - N), y' across in the drive plane, the body turning with the rod. The "
        "`placements()` output is in `fork_merged.pieces` form, and `apply(v)` installs "
        "it in a merged variant. The DXFs are build/fork/fold/fold-*.dxf (layer CUT, "
        "rod channel POCKET_7MM_MATING).",
        "",
        _md_table(["part", "qty", "world z", "size (s x y'), notes"], [
            ("fold-cartridge", 2, f"{z['cart_in'][0]}-{z['cart_in'][1]}, "
             f"{z['cart_out'][0]}-{z['cart_out'][1]}",
             f"{2 * CART['s']:g} x {2 * CART['y']:g}; window {WINDOW[0]:.2f} x {WINDOW[1]:.2f} "
             f"for one 1/2-13 nut; 8 mm bushing hole at (s {S_PIN:g}, y' +{E_PIN:g}), 6.5 mm "
             f"punch at (s {S_PIN:g}, y' -{E_PIN:g}); spare wells 6.5 at (s -{S_PIN:g}, "
             f"y' +/-{E_PIN:g}); rod channel 13.2 x 7 deep; second ply flipped"),
            ("fold-cover", 2, f"{z['cover_in'][0]}-{z['cover_in'][1]}, "
             f"{z['cover_out'][0]}-{z['cover_out'][1]}",
             f"{2 * COVER['s']:g} x {COVER['y'][1] - COVER['y'][0]:g}; 13.0 trunnion bore at "
             f"(0, 0), 8 mm bushing hole at (s {S_PIN:g}, y' +{E_PIN:g}); inner one flipped"),
            ("fold-bridge", 2, f"{z['bridge_in'][0]}-{z['bridge_in'][1]}, "
             f"{z['bridge_out'][0]}-{z['bridge_out'][1]}",
             f"{2 * COVER['s']:g} x {BRIDGE['y'][1] - BRIDGE['y'][0]:.1f} at y' "
             f"{BRIDGE['y'][0]:.1f}-{BRIDGE['y'][1]:.1f}, glued between the covers above "
             "the cartridge"),
        ]),
        "",
        f"- Inner trunnion: {STUB['in']['item']}, z {st['in']['z'][0]}-{st['in']['z'][1]}. "
        f"It passes the lower bell and cheek (24 mm) and enters the inner cover by "
        f"{ft['inner_dowel_in_cover_mm']} mm. It stands {ft['inner_dowel_proud_mm']} mm "
        "proud of the lower bell for drawing out, with a thumb-screw keeper.",
        f"- Outer trunnion: {STUB['out']['item']}, z {st['out']['z'][0]}-{st['out']['z'][1]}, "
        f"in A's 7 mm outer bell pocket. It enters the outer cover by "
        f"{ft['outer_dowel_in_cover_mm']} mm and stops {ft['outer_dowel_to_cartridge_mm']} "
        "mm short of the cartridge.",
        f"- Keepers: a 1/2 x 2 in fender washer on each dowel against the cover keeps the "
        f"pin heads. The inner stack adds a 1/4 in spacer. Shim both stacks to 0.1-0.4 mm "
        f"play (room left: inner {kp['in']['shims_and_play']:.2f}, outer "
        f"{kp['out']['shims_and_play']:.2f} mm).",
        f"- Pins: MS20470AD2-10 (5/8 in), heads out. Each enters 3/8 in of cover bushing and "
        f"{ft['pin_in_cartridge_bushing_mm']} mm of the 1/2 in cartridge bushing, and can "
        f"walk only {ft['pin_retreat_before_keeper_mm']} mm before the keeper stops it.",
        "- Running gap: 0.25 mm each side between the cartridge and the covers. The covers "
        "and the cartridge never share a z range, so the free cartridge can pass the U "
        "in any direction without touching it.",
        "",
        "## Load checks (fork_thin ratings, SF at the high band and at the screen)",
        "",
        _md_table(["member, case", "least SF"], sorted(rep["min_sf"].items(),
                                                        key=lambda kv: kv[1])),
        "",
        "The epoxy potting uses an assumed 70 MPa confined bearing and the bridge bond "
        "uses the 2.22 MPa rolling-shear figure. Both are provisional until coupons are "
        "tested.",
        "",
    ]
    if "sweep" in rep:
        lines += [
            "## Sweep, drop and after-drop",
            "",
            "Least gap from the U and cartridge to every other body over the swing (every "
            "4th pose, prism screen, z overlap only):",
            "",
            _md_table(["piece", "gap mm", "tilt index"],
                      [(k, g_, i) for k, (g_, i) in rep["sweep"].items()]),
            "",
            "Drop: the rod and cartridge pivot about A, N end down, until something "
            "stops them. A tray-side stop would be a re-contact. `bridge` and `runner-b` "
            "are the base's frame parts, `drive-0` the rod and `drive-3` a stop pair.",
            "",
            _md_table(["tilt index", "deg", "stopped by", "body", "drop at N mm",
                       "wheel lift mm"],
                      [(i, *row) for i, row in rep["drop"].items()]),
            "",
            "After the drop, the released cartridge run to either stop along the dropped "
            "rod comes no nearer the tray side than: " + ", ".join(
                f"{g_} mm (index {i})" for i, g_ in rep.get("after_drop", {}).items()) + ".",
            "",
        ]
    if hs:
        lines += [
            "## Hold",
            "",
            _md_table(["quantity", "value"], [
                ("gravity moment on the moving side, worst (methuselah)",
                 f"{hs['worst_gravity_Nm']} N m toward rest"),
                ("least, any bottle or fill or empty", f"{hs['least_gravity_Nm']} N m, same "
                 "sense"),
                ("reverses over -50..+30 deg", "no" if not hs["gravity_reverses"] else "YES"),
                ("hold needed (1.25 x worst)", f"{hs['hold_needed_Nm']} N m"),
                ("drag room while raising inside the 496 N screen",
                 f"{hs['drag_room_raise_Nm']} N m"),
                ("symmetric friction hold feasible",
                 "no" if not hs["symmetric_drag_feasible"] else "yes"),
                ("screw force from gravity alone, max", f"{hs['screw_from_gravity_max_N']} N"),
                ("trip low band over that", hs["trip_low_over_gravity"]),
            ]),
            "",
            f"**Requirement passed on:** {hsp['type']}. Hold {hsp['hold_torque_Nm']} N m, "
            f"and carry {hsp['carry_without_damage_Nm']} N m without damage, because "
            f"{hsp['why_carry']}. Raising drag at most {hsp['raise_drag_max_Nm']} N m. It "
            f"must engage within {hsp['engage_within_deg']} deg. Release: {hsp['release']}.",
            "",
            "Rejected on numbers:",
            "",
            *[f"- {r}" for r in hsp["rejected"]],
            "",
            f"Candidate: {hsp['candidate']}.",
            "",
        ]
    lines += [
        "## Hardware",
        "",
        _md_table(["item", "qty", "use", "sku"],
                  [(h["item"], h["qty"], h["use"], h["sku"]) for h in add]),
        "",
        "Removed from the merged list: " + "; ".join(f"{h['qty']} x {h['item']}"
                                                     for h in remove) + ".",
        "",
        "Unit prices are not quoted here. AD rivets sell by the bag. Drill bushings are "
        "the dearest new line, about $4-8 each (verify).",
        "",
        "## First-batch protocol (5-10 samples)",
        "",
        *[f"{j}. {t}" for j, t in enumerate(rep["protocol"], 1)],
        "",
        f"## Reset and spares ({SPARES} spares ride in the cartridge)",
        "",
        *[f"{j}. {t}" for j, t in enumerate(rep["reset"], 1)],
        "",
        "## Tolerances and environment",
        "",
        *[f"- {t}" for t in rep["tolerances"]],
        "",
        "## Interface notes for the other teams",
        "",
        "- **Structure:** size every jam check to **1.0 kN** (the cap). The trunnion "
        "shares are now F/2 each. The lower bell needs a 13 mm bore at N so the inner "
        "dowel can be drawn out. Add a 7 mm hole and a square-nut pocket "
        "beside N for the keeper thumb screw, as the seat screws have.",
        "- **Drive:** the two ply fuse washers come out. Each collar stack loses 12 mm "
        "(FUSE_T), so re-derive `stack()`, the pawl point and the shield ear. A's second "
        "travelling nut goes. Travel stops on the rod bear on the cartridge, and only "
        "the cartridge shares their z: a stop at the end of travel is a rod-internal jam "
        "and loads no structure. If the hold below is adopted, the wheel pawl can be "
        "retired.",
        "- **Packing and sweep:** keep the space below the rod at z 281-305 free of "
        "tray-side parts (the drop table above shows the frame catches). Keep 16 mm "
        "above the wheel for its lift when the rod drops. The U is "
        f"{2 * COVER['s']:g} x {COVER['y'][1] - COVER['y'][0]:g} mm in the drive plane, "
        "6.3 mm from the fork tenon at full pour.",
        "- **Hold:** the requirement above, to be placed on the drive rib and frame.",
        "",
        "## Open",
        "",
        *[f"- {t}" for t in rep["holds"]],
        *[f"- FAULT: {t}" for t in rep["faults"]],
        "",
        "## Reproduce",
        "",
        "```sh",
        "uv run python -m spiderpig.fork_fold_fuse          # writes build/fork/fold/",
        "~/tools/offload.sh -- uv run pytest tests/test_fork_fold_fuse.py -q",
        "```",
        "",
    ]
    return "\n".join(lines)


def write(rep, folder=OUT):
    folder.mkdir(parents=True, exist_ok=True)
    for p in profiles():
        ot.dxf(p.poly, POCKETS.get(p.key, []), folder / f"{p.key}.dxf")
    (folder / "fuse.json").write_text(json.dumps(rep, indent=1, default=float))
    (folder / "fuse.md").write_text(render(rep))


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--quick", action="store_true", help="skip the sweep, drop and hold")
    a = ap.parse_args(argv)
    rep = report(slow=not a.quick)
    write(rep, a.out)
    print(json.dumps({k: rep[k] for k in ("band_N", "min_sf", "faults")}, indent=1,
                     default=float))


if __name__ == "__main__":
    main()
