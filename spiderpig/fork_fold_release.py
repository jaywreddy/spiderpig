"""The two-pin wheel. The positive stop engages the disc on the nut side.

Screen on a separate coupon. Cut only the 24.5 mm pair on the finished
parts, leaving solid wood where bolts could otherwise bypass the pins.
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
from shapely import Point, Polygon, box
from shapely.affinity import translate

from spiderpig import fork_fold_basket as basket
from spiderpig import fork_fold_hub as hub
from spiderpig import fork_merged as merged
from spiderpig import fork_merged_checks as mc
from spiderpig import fork_merged_drive as wheel
from spiderpig import fork_merged_scene_parts as sp
from spiderpig import fork_onetool as ot

R = 24.5
PATTERNS = ((R, 0.),)  # no spare through holes after selecting the lot
EXTRA = 3 * hub.SHIM["t"]
GAP = hub.GAP + EXTRA
# Keep the wood faces separated while the two liner mouths support
# the break pin. Qualify the mouth gap under load, including wheel tilt.
SPAN = .55
PROJECTION = (GAP - SPAN) / 2
EMBED = 9.525 - PROJECTION
PIN_LENGTH = 2 * 9.525 + SPAN
WHEEL_S = tuple(a + EXTRA for a in hub.WHEEL_S)
RING_X = 290.
RING_BORE = 52.
KNOB = 28.2
DOME = 4.1
RELIEF = 15.0
LINER = "NY6348-00-0.375 nylon liner"
BARREL = "NY6341-04-0.375 nylon barrel"
CATALOG = "https://www.lyntron.com/spacer?material%5B%5D=nylon"
OFFSET = -1.5


def apply(v):
    hub.apply(v)
    # Notches in the keyed disc only. Remove the spinner square from
    # the old keyed profile, then add two opposed sleeve holes.
    rim = Polygon(wheel.wheel().exterior, [merged_hole()])
    bore = Point(0, 0).buffer(hub.BEARING["bore"] / 2, quad_segs=64)
    a, b = wheel.spinner_xy()
    cx, cy = a * KNOB / wheel.SPINNER_R, b * KNOB / wheel.SPINNER_R
    square = translate(hub._spinner(), cx - a, cy - b)
    free = Point(0, 0).buffer(wheel.WHEEL_R, quad_segs=64).difference(bore.union(square))
    for radius, deg in PATTERNS:
        for sign in (-1, 1):
            t = math.radians(deg)
            hole = Point(sign*radius*math.cos(t), sign*radius*math.sin(t)).buffer(
                3.3, quad_segs=32)
            rim = rim.difference(hole)
            free = free.difference(hole)
    merged._set(v, "hub-disc", "Notched stop disc keyed on the outer nut", rim, 1)
    merged._set(v, "drive-wheel", "Free wheel with spinner head recessed", free, 1)
    v.pockets["drive-wheel"] = [
        ot.Pocket(Point(cx, cy).buffer(8.15, quad_segs=64), DOME, "case side", "spinner dome"),
        ot.Pocket(Point(0., 0.).buffer(RELIEF, quad_segs=64), 1., "case side", "washer clearance")]
    v.place["drive-wheel"] = lambda _: [("x", *WHEEL_S, "screw", "drive", None)]
    v.place["hub-disc"] = lambda _: [("x", *hub.DISC_S, "screw", "drive", None)]
    v.place["spinner-knob"] = lambda _: [
        ("x", *(x + hub.SHIFT + EXTRA for x in hub.OLD["knob"]), "screw", "drive",
         sp.mat4(None, (0., cy, cx)))]
    v.dims["spinner"] = (cy, cx)
    guard = merged._profile(v, "shield")
    assert guard is not None
    # Move the plunger 1.5 mm inboard so the end cannot touch the free
    # wheel. The slot at its actual point is verified at every inclination.
    ear = wheel.ear(guard.poly)
    px, py = wheel.pawl_point()
    old = Point(px, py)
    holes = [r for r in ear.interiors if not Polygon(r).contains(old)]
    poly = Polygon(ear.exterior, holes).difference(Point(px + OFFSET, py).buffer(6.75))
    assert isinstance(poly, Polygon)
    # The stationary split ring covers the keyed rim. Two shoulders meet
    # the guard at z=362, clear of the pawl's nut throughout its stroke.
    head = box(235, py - 39, 317, py + 39).buffer(-6).buffer(6)
    shield = wheel.f.join(Polygon(poly.exterior), head, fillet=6)
    assert isinstance(shield, Polygon)
    shield = Polygon(shield.exterior, list(poly.interiors))
    merged._set(v, "shield", "Shield with keyed disc catch", shield, 1)
    z = wheel.th.SCREW_Z
    outer = Point(z, py).buffer(65, quad_segs=64)
    tab = box(z + 30, py - 35, 362, py + 35)
    cowl = wheel.f.join(outer, tab, fillet=6).difference(
        Point(z, py).buffer(RING_BORE, quad_segs=64).union(box(z+10, py-14, 370, py+14)))
    merged._set(v, "rim-guard", "Stationary guard around the keyed disc", cowl, 2)
    v.place["rim-guard"] = lambda _: [
        ("x", x, x + 12, "frame", "guard", None) for x in (RING_X, RING_X + 12)]


def merged_hole():
    return max(wheel.wheel().interiors, key=lambda h: Polygon(h).area)


def update(v, model):
    for s in model.hardware:
        if s.where in hub.SPINNER_WHERE:
            hub._shift(s, hub.SHIFT + EXTRA + (DOME if s.where == "handwheel spinner" else 0.))
        elif s.where == "thrust outer collar, wheel nut":
            hub._shift(s, hub.NUT_SHIFT + EXTRA)
        elif s.where.startswith("hold pawl"):
            s.place[0, 3] += OFFSET
    for part in hub.hardware_solids((0, 0)):
        hub._shift(part, EXTRA)
        model.hardware.append(part)
    for i in range(3):
        x = hub.SHIM1_S[0] + i*hub.SHIM["t"]
        model.hardware.append(hub._part(
            hub.ITEMS["shim"], "Inner race shim",
            [sp.Prism(sp.ring(9.525, 6.35), 0., hub.SHIM["t"])],
            (x, x + hub.SHIM["t"]), "hub, inner race shim", n=3+i))
    for i, z in enumerate((-R, R)):
        for name, x in (("disc", hub.DISC_S[1] - EMBED),
                        ("wheel", WHEEL_S[0] - PROJECTION)):
            for item, desc, ro, ri in ((BARREL, "outer sleeve", 3.175, 1.5875),
                                       (LINER, "inner liner", 1.5875, .85)):
                model.hardware.append(hub._part(
                    item, desc, [sp.Prism(sp.ring(ro, ri), 0., 9.525)], (x, x + 9.525),
                    f"hub, {name} {desc}", xy=(0., z), material="clear", finish="nylon",
                    n=1 + 2*i + int(name == "wheel")))
        model.hardware.append(hub._part(
            hub.ITEMS["pin"], "PTFE break pin",
            [sp.Prism(sp.disc(25.4 / 32), 0., PIN_LENGTH)],
            (hub.DISC_S[1] - EMBED, 0.), "hub, shear pin", xy=(0., z), material="strap",
            finish="ptfe", n=i + 1))


def supplies():
    rows = [s for s in hub.supplies() if s["item"] in
            (hub.ITEMS["pin"], hub.ITEMS["bearing"], hub.ITEMS["shim"])]
    for row in rows:
        if row["item"] == hub.ITEMS["bearing"]:
            row["application"] = "Gauge 28.6 mm seat. Qualify retention and side load before use."
        if row["item"] == hub.ITEMS["pin"]:
            row["application"] = (f"Shop pre-cuts {PIN_LENGTH:.2f} mm. Two installed, "
                                  "four taped to the plain post.")
    rows.extend(basket.supply(item, "0.45", "Lyn-Tron", item.split()[0], CATALOG,
                    "Gauge both lips 0.741 mm proud. Four installed, eight spares",
                    evidence="catalog size, price allowance", buys=12) for item in (LINER, BARREL))
    rows.append(basket.supply("Polyester retainer tape", "3.00", "Shop", "tape", "",
                              "Pin-end covers and spare packet, keep shear plane open",
                              evidence="allowance", category="supplies"))
    return rows


def checks():
    result = [r for r in wheel.checks() if r.part in ("Hold pawl", "Shield ear") or
              (r.part == "Drive wheel" and r.check.startswith(("pawl", "notch")))]
    # Retain the original direct 8 N m abuse test as an independent gate.
    # The loaded torque case also includes frictionless reverse drive.
    reverse = wheel.LEAD / (2 * math.pi * 1000)
    base = wheel.HAND_ON_PAWL + wheel.th.F_CASE["jam"] * reverse
    active = max(hub.BAND) * 1.045 + mc.force("jam") * reverse
    for row in list(result):
        if row.part == "Drive wheel":
            row.part = "Keyed disc"
        if row.case == "jam":
            result.append(replace(row, case="abuse", check="Direct 8 N m, " + row.check))
            row.demand *= active / base
    for case, torque in (("work", 1.1), ("screen", 1.34), ("jam", 1.34)):
        force = torque * 1000 / min(r for r, _ in PATTERNS)  # no load sharing credit
        # The grip can still see full hand effort with a blocked wheel.
        hand = (wheel.HAND_ON_PAWL if case == "jam" else torque) * 1000 / KNOB
        lever = 2 * wheel.WASHER_14_T + 6
        z = math.pi * wheel.CARRIAGE["shank"]**3 / 32
        result += [mc._steel("Spinner", "plain shank at wheel face, inspect grip", case,
                             hand * lever / z, "G2"),
                   mc._row("Keyed disc", "one barrel bearing", case, force / (6.35*EMBED),
                           "bear", source="fold"),
                   mc._row("Free wheel", "one barrel to bore shear-out", case,
                           force / (2*EMBED*(R - 3.3 - RELIEF)), "shear", source="fold"),
                   mc._row("Free wheel", "recessed spinner to edge", case,
                           hand / (2*(mc.T_MIN - DOME)*(41.5 - KNOB - 8.15)),
                           "shear", source="fold")]
    return result


def clearance():
    """Analytic axial rim overlap at all 81 poses. Catch is parallel to z."""
    x, y = wheel.pawl_point()
    probe = np.array([[x + OFFSET, y, wheel.th.SCREW_Z]])
    local = [sp.apply(probe, np.linalg.inv(sp.bodies(i)["shaft"]))[0] for i in range(81)]
    r = wheel.PAWL["d"] / 2
    # Bound y displacement and the projection of a spinning cylinder in
    # each fixed-x section of the guard, including the most tilted shaft.
    cap = min(RING_BORE - wheel.WHEEL_R / math.cos(math.radians(angle)) -
              abs(wheel.th.mech()["A"][1] + (x0 - wheel.th.mech()["A"][0]) *
                  math.tan(math.radians(angle)) - y)
              for angle in wheel.rod_angles() for x0 in (RING_X, RING_X + 24))
    return {"cowl_clearance": cap, "wheel_clearance": min(WHEEL_S[0] - p[0] - r for p in local),
            "stop_overlap": min(min(hub.DISC_S[1], p[0]+r) -
                                max(hub.DISC_S[0], p[0]-r) for p in local),
            "slot_allowance": min(wheel.NOTCH["w"] - 2*r - 2*wheel.pawl()["engage"] *
                                  math.tan(math.asin(abs(p[1])/wheel.WHEEL_R)) for p in local),
            "dome_gap": GAP + DOME - wheel.CARRIAGE["dome_h"]}


def pin_envelope():
    """Pin bending sensitivity, no capacity credit. The distributed sleeve
    contact could increase the effective span beyond the exposed length.
    """
    pin = hub.PINS[hub.PIN]
    nominal = 1.22 * 1000 / (2 * R)
    high = max(hub.BAND) * 1000 / (2 * min(r for r, _ in PATTERNS))
    z = math.pi * pin["d"]**3 / 32
    zmin = math.pi * (pin["d"] - pin["d_tol"])**3 / 32
    # Symmetric end fixity gives opposing end moments F*span/2.
    return {"exposed_mm": SPAN, "projection_mm": PROJECTION, "pin_mm": PIN_LENGTH,
            "flush_mpa": nominal * GAP / (2 * z), "supported_mpa": nominal * SPAN / (2 * z),
            "upper_mpa_at_0.60_mm": high * .60 / (2 * zmin),
            "tilt_deg_for_0.20_mm": math.degrees(math.atan(.20 / (R + 3.175))),
            "status": "HOLD"}


def lot_screen(kg_forward, kg_reverse, *, knob_forward, knob_reverse, radius=R, arm_mm=300.):
    """Score ten tared pulls per direction and contact, all readings in kg.

    The only positive result is eligibility for instrumented testing. A scale
    trace cannot qualify a dynamic stop, a sleeve, a restraint or a machine.
    """
    if radius not in {r for r, _ in PATTERNS} or not math.isfinite(arm_mm) or arm_mm <= 0:
        raise ValueError("Use the drilled pair and a measured positive lever arm")
    window = hub.lot_window()
    if window is None:
        raise ValueError("Service variation exceeds the allowable torque band")
    lo, hi = window
    trials = {}
    for direction, values, lever in (
        ("forward", kg_forward, arm_mm), ("reverse", kg_reverse, arm_mm),
        ("knob_forward", knob_forward, KNOB), ("knob_reverse", knob_reverse, KNOB),
    ):
        kg = np.asarray(values, dtype=float)
        if kg.shape != (10,) or not np.all(np.isfinite(kg)) or np.any(kg <= 0):
            raise ValueError(f"{direction} requires ten positive finite scale readings in kg")
        nm = kg * (9.80665 * lever / 1000.)
        accepted, interval = hub.accept(nm)
        trials[direction] = {"mean_nm": float(nm.mean()), "range_nm": [min(nm), max(nm)],
                             "interval_nm": interval,
                             "inside": bool(accepted and min(nm) >= lo and max(nm) <= hi)}
    return {"radius_mm": radius, "window_nm": window, "trials": trials,
            "eligible_for_bench": all(t["inside"] for t in trials.values()),
            "release": "HOLD"}
