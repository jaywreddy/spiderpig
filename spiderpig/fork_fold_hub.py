"""Pre-council 1 kN hub experiment. For the assembled 1.5 kN release see
fork_fold_release and fork_fold_torque. Never use this experiment as a shop schedule.

The Fork's shear-pin handwheel hub: a free wheel on a ball bearing, coupled to a disc keyed
over the outer thrust nut by stock polymer pins in single shear on two bolt circles.

The pins break at an installed dynamic torque of 1.10..1.34 N m in both senses, which with
Astra's qualified screw factor K 1.40..1.84 mm (screw force = torque / K) caps the screw at
1000 N. After a trip the wheel spins on its bearing and passes only bearing and smear drag.

API: `fork_fold_scene.controls(v)` -> `apply(v)` -> `fork_fold_scene.common(v, spec)` ->
`update(v, model)`; `supplies()` the purchases; `checks(v)` the `fork_thin.Check` rows.
The written study is build/fork/fold/hub.md (`report()`).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from shapely import Point, Polygon
from shapely.ops import unary_union

from spiderpig import fork_fold_basket as basket
from spiderpig import fork_merged_drive as wheel
from spiderpig import fork_merged_scene_parts as sp
from spiderpig import fork_thin as th

INCH = 25.4
T = th.SHEET["T12"]                 # 12 mm ply, disc and wheel
R = wheel.WHEEL_R                   # 41.5, both parts: the old wheel's swept radius
HEX = 19.55                         # the old wheel's keyed-nut pocket
ROUTER = {"hole": 6.5, "wall": 5.0}

BEARING = {"d": 0.5 * INCH, "D": 1.125 * INCH, "B": 0.3125 * INCH, "bore": 28.6,
           "race_od": 17.0, "drag": (0.005, 0.03)}       # R8ZZ, N m drag shielded, light load
SHIM = {"id": 0.5 * INCH, "od": 0.75 * INCH, "t": 0.020 * INCH}
GAP = SHIM["t"]                     # disc face to wheel face: the shear gap
SLEEVE = {"od": 0.375 * INCH, "hole": 9.6, "len": 0.375 * INCH, "bore": 1.70}
BOLT = {"inner": 24.5, "outer": 31.5}

# ---- the pin candidates (single shear at the interface) ----------------------------------
# tau: raw shear band MPa (catalog/literature spread across lots, untested); humidity: the
# multiplier at 20..80 % RH relative to the lot test's conditioning.
PINS = {
    "ptfe16": {"item": "1/16 in PTFE rod, 1 ft", "d": INCH / 16, "d_tol": 0.05,
               "tau": (10.0, 17.0), "humidity": (0.99, 1.01), "ductile": True},
    "trimmer065": {"item": "0.065 in round nylon trimmer line", "d": 0.065 * INCH,
                   "d_tol": 0.03, "tau": (40.0, 60.0), "humidity": (0.75, 1.05),
                   "ductile": True},
}
PIN = "ptfe16"
BAND = (1.10, 1.34)                 # N m, installed dynamic, both senses
K = (1.40, 1.84)                    # mm per N: screw force = wheel torque / K (Astra)
CAP = 1000.0                        # N, design cap
SCREEN, WORKING = 496.0, 415.0      # N

# Use-condition factors on the lot test's installed dynamic torque (the test measures sharing,
# bolt-circle error, sleeve fit and bearing drag directly, in the installed hub).
USE = {"temperature 18..28 C vs test 23 C": (0.975, 1.025),
       "crank rate 0.3..2 rev/s vs test 1 rev/s": (0.97, 1.03),
       "scale and lever reading": (0.99, 1.01)}
SLEEVES_RENEWED = True              # a sleeve pair is a consumable with its pin: no edge wear

# Normal two-sided tolerance factors, 90 % coverage at 90 % confidence, by sample count.
K2 = {5: 3.494, 6: 3.131, 7: 2.902, 8: 2.743, 9: 2.626, 10: 2.535}

OLD = wheel.stack()
DISC_S = OLD["wheel"]                                         # 60.01..72.01
WHEEL_S = (DISC_S[1] + GAP, DISC_S[1] + GAP + T)
SAE_S = OLD["wheel_washer"]                                   # stays, inside the wheel bore
SHIM1_S = (SAE_S[1], SAE_S[1] + SHIM["t"])
BEAR_S = (SHIM1_S[1], SHIM1_S[1] + BEARING["B"])
SHIM2_S = (BEAR_S[1], BEAR_S[1] + SHIM["t"])
NUT_S = (SHIM2_S[1], SHIM2_S[1] + wheel.LOCK["t"])
SHIFT = WHEEL_S[0] - OLD["wheel"][0]                          # spinner and knob
NUT_SHIFT = NUT_S[0] - OLD["wheel_nut"][0]
SPINNER_WHERE = ("handwheel spinner", "spinner, wheel to knob", "spinner knob keeper")


# ---- geometry -------------------------------------------------------------------------------

def _spinner():
    """The spinner's square hole in the wheel sketch (the old wheel's smallest interior)."""
    holes = sorted((Polygon(r) for r in wheel.wheel().interiors), key=lambda h: h.area)
    return holes[0]


def _hole(r, ang):
    a = math.radians(ang)
    return Point(r * math.cos(a), r * math.sin(a)).buffer(SLEEVE["hole"] / 2, quad_segs=32)


@dataclass(frozen=True)
class Station:
    circle: str
    r: float
    ang: float

    @property
    def poly(self):
        return _hole(self.r, self.ang)


def stations():
    """Pin positions that keep 5 mm walls to every other hole, the bearing bore, the hex
    pocket, the spinner square and the rim: inner every 60 deg, outer offset 30 deg."""
    keep = [Point(0, 0).buffer(BEARING["bore"] / 2), _spinner(), th.hex_pocket(HEX)]
    rim = Point(0, 0).buffer(R - ROUTER["wall"], quad_segs=64)
    out = []
    for circle, r, a0 in (("inner", BOLT["inner"], 0.0), ("outer", BOLT["outer"], 30.0)):
        for k in range(6):
            s = Station(circle, r, a0 + 60.0 * k)
            p = s.poly
            if not rim.contains(p) or any(p.distance(o) < ROUTER["wall"] for o in keep):
                continue
            if any(p.distance(q.poly) < ROUTER["wall"] for q in out):
                continue
            out.append(s)
    return out


def _holes():
    return unary_union([s.poly for s in stations()])


def disc():
    """The keyed disc: hex pocket over the outer thrust nut, the pin sleeve holes."""
    base = Point(0, 0).buffer(R, quad_segs=64).difference(th.hex_pocket(HEX))
    return wheel.ot.finish(wheel.f.orient_polygons(base.difference(_holes())))


def free_wheel():
    """The free handwheel: bearing bore, spinner square, the same pin holes."""
    base = Point(0, 0).buffer(R, quad_segs=64).difference(
        Point(0, 0).buffer(BEARING["bore"] / 2, quad_segs=64))
    cuts = unary_union([_spinner(), _holes()])
    return wheel.ot.finish(wheel.f.orient_polygons(base.difference(cuts)))


def _wall(poly):
    """Least web between any two interiors, or an interior and the rim (mm)."""
    rings = [Polygon(r) for r in poly.interiors]
    rim = Polygon(poly.exterior).exterior
    best = min(h.exterior.distance(rim) for h in rings)
    for i, a in enumerate(rings):
        for b in rings[i + 1:]:
            best = min(best, a.distance(b))
    return best


# ---- the release torque --------------------------------------------------------------------

def pin_force(pin=PIN):
    """(low, high) N per pin in single shear, raw lot-to-lot spread and diameter tolerance."""
    p = PINS[pin]
    a_lo = math.pi / 4 * (p["d"] - p["d_tol"]) ** 2
    a_hi = math.pi / 4 * (p["d"] + p["d_tol"]) ** 2
    return a_lo * p["tau"][0], a_hi * p["tau"][1]


def torque(pattern, pin=PIN, factor=(1.0, 1.0)):
    """(low, high) N m: pattern (n_inner, n_outer), equal sharing (ductile pins), times
    `factor`; the bearing drag adds in series with the pins."""
    lever = pattern[0] * BOLT["inner"] + pattern[1] * BOLT["outer"]
    f_lo, f_hi = pin_force(pin)
    return (f_lo * lever / 1000 * factor[0] + BEARING["drag"][0],
            f_hi * lever / 1000 * factor[1] + BEARING["drag"][1])


def use_factor(pin=PIN):
    lo, hi = PINS[pin]["humidity"]
    for a, b in USE.values():
        lo, hi = lo * a, hi * b
    return lo, hi


def lot_window(pin=PIN):
    """(low, high) N m the lot's installed dynamic torque at the test condition must hold so
    the use band stays in BAND; None when the use factors alone span more than BAND."""
    lo, hi = use_factor(pin)
    w = (BAND[0] / lo, BAND[1] / hi)
    return w if w[0] < w[1] else None


def max_spread(n, pin=PIN):
    """The largest sample standard deviation (N m) a lot of n installed tests may show and
    still be accepted, mean at the window's centre."""
    w = lot_window(pin)
    return 0.0 if w is None else (w[1] - w[0]) / 2 / K2[n]


def accept(samples, pin=PIN):
    """A screened lot: the samples' 90/90 tolerance interval inside the test window."""
    n = len(samples)
    if n not in K2:
        raise ValueError("screen 5..10 samples")
    mean = float(np.mean(samples))
    s = float(np.std(samples, ddof=1))
    w = lot_window(pin)
    lo, hi = mean - K2[n] * s, mean + K2[n] * s
    return w is not None and w[0] <= lo and hi <= w[1], (lo, hi)


def patterns():
    """Every (n_inner, n_outer) the stations allow, with its raw (unscreened) torque."""
    n_in = sum(s.circle == "inner" for s in stations())
    n_out = sum(s.circle == "outer" for s in stations())
    return {(a, b): torque((a, b)) for a in range(n_in + 1) for b in range(n_out + 1)
            if a + b >= 2}


def pattern_for(per_pin_nmm):
    """The pattern whose nominal torque is nearest the window's centre, given a lot's
    screened single-pin force times one millimetre lever (N mm per mm == N)."""
    w = lot_window()
    assert w is not None
    mid = (w[0] + w[1]) / 2
    return min(patterns(), key=lambda p: abs(per_pin_nmm * (p[0] * BOLT["inner"]
                                                            + p[1] * BOLT["outer"]) / 1000
                                             - mid))


def coverage():
    """Largest ratio between consecutive pattern levers: below the window ratio, any lot's
    pin force finds a pattern (with the spread left over)."""
    levers = sorted({a * BOLT["inner"] + b * BOLT["outer"] for a, b in patterns()})
    return max(b / a for a, b in pairwise(levers))


def single_pin_min(pin):
    """N m: the weakest one-pin torque at the smallest radius the router rules allow."""
    return pin_force(pin)[0] * BOLT["inner"] / 1000


# ---- scene -------------------------------------------------------------------------------

def _wheel_place(_v):
    return [("x", *WHEEL_S, "shaft", "drive", None)]


def _disc_place(_v):
    return [("x", *DISC_S, "shaft", "drive", None)]


def _knob_place(v):
    a, b = wheel.spinner_xy()
    pre = np.eye(4)
    pre[1, 3], pre[2, 3] = b, a
    k0, k1 = OLD["knob"]
    return [("x", k0 + SHIFT, k1 + SHIFT, "shaft", "drive", pre)]


def apply(v):
    """After `fork_fold_scene.controls`: the wheel becomes the free wheel, the keyed disc
    joins it, both placed on the screw; idempotent."""
    by = {p.key: p for p in v.profiles}
    w = by["drive-wheel"]
    w.poly = free_wheel()
    w.part = "Free handwheel on its R8 bearing, spinner square, shear-pin sleeves"
    if "hub-disc" not in by:
        v.profiles.append(th.Profile("hub-disc", "Hub disc keyed over the outer thrust nut, "
                                     "shear-pin sleeves", disc(), 1))
    else:
        by["hub-disc"].poly = disc()
    if isinstance(getattr(v, "place", None), dict):
        v.place["drive-wheel"] = _wheel_place
        v.place["hub-disc"] = _disc_place
        v.place["spinner-knob"] = _knob_place
    return v


def _shift(s, dx):
    s.place = np.array(s.place, float)
    s.place[0, 3] += dx


def _part(key, label, prisms, span, where, *, xy=(0.0, 0.0), material="steel",
          finish="zinc", n=1):
    return sp.Solid(f"h:{key}#{n}", label, label, "hardware", key, "drive", "screw",
                    material, finish, "drive", prisms,
                    sp.along("x", (span[0], *xy)), item=key, where=where)


def hardware_solids(pattern=(2, 0)):
    """The hub's bought parts in the screw frame: bearing, two shims, sleeves and pins at
    the first stations of `pattern`."""
    out = [
        _part(ITEMS["bearing"], "R8ZZ bearing", [sp.Prism(sp.ring(BEARING["D"] / 2,
              BEARING["d"] / 2), 0.0, BEARING["B"])], BEAR_S, "hub, bearing in the wheel"),
    ]
    for j, span in enumerate((SHIM1_S, SHIM2_S), 1):
        out.append(_part(ITEMS["shim"], "bearing shim", [sp.Prism(sp.ring(
            SHIM["od"] / 2, SHIM["id"] / 2), 0.0, SHIM["t"])], span,
            "hub, inner race shim", n=j))
    chosen = ([s for s in stations() if s.circle == "inner"][:pattern[0]]
              + [s for s in stations() if s.circle == "outer"][:pattern[1]])
    n = 0
    for s in chosen:
        a = math.radians(s.ang)
        xy = (s.r * math.cos(a), s.r * math.sin(a))   # sketch (a, b) -> shaft (z, y)
        yz = (xy[1], xy[0])
        for face, span in (("disc", (DISC_S[1] - SLEEVE["len"], DISC_S[1])),
                           ("wheel", (WHEEL_S[0], WHEEL_S[0] + SLEEVE["len"]))):
            n += 1
            out.append(_part(ITEMS["sleeve"], "pin sleeve", [sp.Prism(sp.ring(
                SLEEVE["od"] / 2, SLEEVE["bore"] / 2), 0.0, SLEEVE["len"])], span,
                f"hub, {face} sleeve, {s.circle} r {s.r:g}", xy=yz, material="clear",
                finish="nylon", n=n))
        length = 2 * SLEEVE["len"] + GAP
        out.append(_part(ITEMS["pin"], "shear pin", [sp.Prism(sp.disc(PINS[PIN]["d"] / 2),
                   0.0, length)], (DISC_S[1] - SLEEVE["len"], 0.0),
                   f"hub, shear pin, {s.circle} r {s.r:g}", xy=yz, material="clear",
                   finish="ptfe", n=len(out)))
    return out


def update(v, model, pattern=(2, 0)):
    """After `fork_fold_scene.common`: move the spinner hardware and the wheel nut outboard
    and add the hub's parts."""
    for s in model.hardware:
        if s.where in SPINNER_WHERE:
            _shift(s, SHIFT)
        elif s.where == "thrust outer collar, wheel nut":
            _shift(s, NUT_SHIFT)
    model.hardware.extend(hardware_solids(pattern))
    return model


# ---- purchases -----------------------------------------------------------------------------

ITEMS = {"bearing": "R8ZZ ball bearing 1/2 x 1-1/8 x 5/16 in",
         "shim": "1/2 ID x 3/4 OD x 0.020 in steel shim",
         "sleeve": "Nylon spacer 3/8 in OD x 3/8 in, bore 1.7-1.8 mm",
         "pin": PINS["ptfe16"]["item"]}
SPARE_SLEEVES = 8


def supplies():
    """`fork_fold_basket.supply` rows; prices are unverified estimates (no catalog page read
    in this study), marked so."""
    est = "estimate, unverified"
    return [
        basket.supply(ITEMS["bearing"], "3.50", "bearing distributor", "R8ZZ", "",
                      "Free handwheel, pressed and glued in the routed 28.6 bore",
                      evidence=est),
        basket.supply(ITEMS["shim"], "1.20", "McMaster-Carr", "precision shim", "",
                      "Bearing inner race, both sides (touches the inner race only)",
                      evidence=est),
        basket.supply(ITEMS["sleeve"], "0.45", "McMaster-Carr", "nylon unthreaded spacer", "",
                      f"Shear-pin sleeves, a pair per pin, {SPARE_SLEEVES} spare. Bore "
                      "unconfirmed: HOLD until a catalog page shows 1.7-1.8 mm",
                      evidence="unconfirmed", buys=4 + SPARE_SLEEVES),
        basket.supply(ITEMS["pin"], "3.00", "McMaster-Carr", "PTFE rod", "",
                      "Shear pins cut 19.6 mm in the routed gauge: 15 per foot, the lot "
                      "screened 5-10 pins", evidence=est),
        basket.supply("Luggage scale with peak hold, 5 g", "9.00", "hardware store", "", "",
                      "Lot screening: 300 mm lever on the wheel", evidence=est,
                      category="shop"),
    ]


# ---- checks ---------------------------------------------------------------------------------

def checks(v=None):
    """`fork_thin.Check` rows: SF >= 1 passes. Allow/demand ratios, one row per fact."""
    c = th.Check
    rows = []
    w = lot_window()
    lo, hi = use_factor()
    # the cap: the band's top through the lowest K
    rows.append(c("Shear hub", "screw force at release, top of band / K low (N)", "jam",
                  BAND[1] / K[0] * 1000, CAP))
    rows.append(c("Shear hub", "no nuisance trip: bottom of band / K high vs screen (N)",
                  "work", SCREEN, BAND[0] / K[1] * 1000))
    rows.append(c("Shear hub", "use factors leave a test window (ratio)", "work",
                  hi / lo, BAND[1] / BAND[0]))
    rows.append(c("Shear hub", "pattern levers step under the window ratio", "work",
                  coverage(), w[1] / w[0] if w else 1.0))
    after = BEARING["drag"][1] + 0.02                 # bearing + PTFE smear, N m
    rows.append(c("Shear hub", "after release: residual drag force on the screw (N)", "jam",
                  after / K[0] * 1000, WORKING))
    rows.append(c("Shear hub", "before release: bearing drag share of the band bottom",
                  "work", BEARING["drag"][1], 0.05 * BAND[0]))
    for name, poly in (("Hub disc", disc()), ("Free wheel", free_wheel())):
        rows.append(c(name, "router: least web (mm)", "fab", ROUTER["wall"], _wall(poly)))
        holes = [Polygon(r) for r in poly.interiors]
        rows.append(c(name, "router: least hole width (mm)", "fab", ROUTER["hole"],
                      min(2 * math.sqrt(h.area / math.pi) for h in holes)))
    sq = _spinner().area
    rows.append(c("Free wheel", "spinner square stays the smallest hole (mm2)", "fab",
                  sq, math.pi / 4 * SLEEVE["hole"] ** 2))
    rows.append(c("Free wheel", "bearing within the wheel (mm)", "fab", BEARING["B"],
                  WHEEL_S[1] - BEAR_S[0]))
    rows.append(c("Free wheel", "SAE washer clears the bearing bore (mm)", "fab",
                  wheel.SAE_12[0], BEARING["bore"]))
    rows.append(c("Shear hub", "sleeve fits in the ply (mm)", "fab", SLEEVE["len"], T))
    rows.append(c("Shear hub", "pin length fills both sleeves and the gap (mm)", "fab",
                  2 * SLEEVE["len"] + GAP, 2 * SLEEVE["len"] + GAP))
    rows.append(c("Shear hub", "disc radius within the old swept radius (mm)", "fab",
                  R, wheel.WHEEL_R))
    return rows


def report():
    """The hub study's markdown."""
    w = lot_window()
    lo, hi = use_factor()
    tri = single_pin_min("trimmer065")
    pats = sorted(patterns().items(), key=lambda kv: kv[1][0])
    lines = [
        "# Shear-pin handwheel hub (spiderpig/fork_fold_hub.py)",
        "",
        "**HOLD.** Untested study. Pin shear strengths, prices and the sleeve bore are "
        "unverified; the lot screen decides the pattern and accepts or rejects a lot.",
        "",
        "## API",
        "`fork_fold_scene.controls(v)` -> `apply(v)` -> `fork_fold_scene.common(v, spec)` -> "
        "`update(v, model)`; `supplies()`; `checks(v)`.",
        "",
        "## Layout along the screw (s, mm, from the case half)",
        f"- hub disc (keyed over the outer thrust nut, where the old wheel was) "
        f"{DISC_S[0]:.2f}..{DISC_S[1]:.2f}",
        f"- shear gap {GAP:.2f}; free wheel {WHEEL_S[0]:.2f}..{WHEEL_S[1]:.2f} "
        f"(+{SHIFT:.2f} outboard; spinner bolt, 1/4 washers, knob and keeper move with it)",
        f"- SAE washer {SAE_S[0]:.2f}..{SAE_S[1]:.2f} (unchanged, inside the 28.6 bore), "
        f"shim {SHIM1_S[0]:.2f}..{SHIM1_S[1]:.2f}, R8ZZ {BEAR_S[0]:.2f}..{BEAR_S[1]:.2f}, "
        f"shim, wheel lock nut {NUT_S[0]:.2f}..{NUT_S[1]:.2f} (+{NUT_SHIFT:.2f})",
        f"- both parts r {R:g} (the old wheel's swept radius; no larger disc needed). "
        f"Sleeve holes {SLEEVE['hole']:g} on r {BOLT['inner']:g} and r {BOLT['outer']:g}, "
        f"{len(stations())} stations clear of the spinner, bore, pocket and rim by >= 5 mm.",
        "",
        "## Pins",
        f"- primary 1/16 in PTFE rod, single shear: raw {pin_force()[0]:.1f}..{pin_force()[1]:.1f}"
        " N per pin (tau 10..17 MPa, d +-0.05). PTFE absorbs < 0.01 % water: humidity "
        "+-1 %. Ductile (elongation > 200 %): pins yield and share before any one breaks.",
        f"- trimmer line 0.065 in: one pin at r {BOLT['inner']:g} already gives >= {tri:.2f} N m "
        f"(> {BAND[1]}), and nylon loses up to 25 % from dry to wet: **rejected** for this band.",
        "",
        "## Band",
        f"- use factors (humidity, temperature, rate, reading): {lo:.3f}..{hi:.3f}",
        "- lot test window (installed dynamic, 23 C, 1 rev/s): "
        + (f"{w[0]:.3f}..{w[1]:.3f} N m" if w else "none"),
        "- max sample std dev to accept: "
        + ", ".join(f"n={n}: {max_spread(n):.4f}" for n in (5, 8, 10)) + " N m",
        f"- pattern levers step by at most x{coverage():.3f}; raw unscreened torques:",
        "",
        "| pattern (inner, outer) | raw low N m | raw high N m |",
        "|---|---|---|",
        *[f"| {p} | {a:.2f} | {b:.2f} |" for p, (a, b) in pats[:10]],
        "",
        "## Protocol (5-10 samples, scale)",
        "1. Cut 5-10 pins from one rod in the routed gauge; fit one pin, new sleeves, inner r.",
        "2. Machine at its hard stop (disc held), 300 mm lever bolted to the wheel, peak-hold "
        "scale at the end, pull at about 1 rev/s; record peak N, T = F x 0.300. Alternate "
        "senses.",
        "3. Single-pin force F1 = T / r. `pattern_for(F1)` picks the pattern; install it and "
        "repeat 5-10 installed pattern tests (both senses).",
        "4. `accept(samples)`: the 90/90 tolerance interval must sit inside the test window; "
        "otherwise reject the lot (or change the pattern and retest).",
        "5. Store spares: the rest of the screened rod, 8 sleeves, in the kit bag. After a trip, "
        "a new pin pushes out both stubs; renew that pin's two sleeves.",
        "",
        "## Binding and bypass",
        f"- before release only the bearing drag (<= {BEARING['drag'][1]} N m) acts in parallel; "
        "it is inside the installed test. The shims touch only the inner race; the SAE washer "
        "sits 0.8 mm clear inside the bore.",
        "- after release: bearing drag plus PTFE smear (<= 0.05 N m) -> < 40 N on the screw. "
        "Stubs are flush at the interface across a 0.51 mm gap; no re-engagement path.",
        "",
        "## Open (HOLD)",
        "- sleeve SKU with a 1.7-1.8 mm bore in a 3/8 OD is unconfirmed; pin retention is by "
        "the sleeve fit only (no cover on the outer circle).",
        f"- the test window needs a lot spread under {max_spread(10):.3f} N m at n=10 "
        "(~1.3 % CoV): many polymer lots will fail; owner to choose wider band or accept.",
        "- cutting pins to length is hand work; the wheel's extra 12.5 mm outboard must be "
        "checked by the axial and sweep owners.",
    ]
    return "\n".join(lines) + "\n"


def main():
    from pathlib import Path
    Path("build/fork/fold/hub.md").write_text(report())


if __name__ == "__main__":
    main()
