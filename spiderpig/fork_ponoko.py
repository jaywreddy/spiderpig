"""Fork Travel cut by Ponoko: every wood part laser cut from 3.2 and 6.2 mm birch plywood.

The owner cannot cut or drill wood, so every hole, slot and pocket is a through cut on
Ponoko's laser, and the wood comes in one order with the 3 mm clear acrylic guard. The
mechanism, every pivot position, the five bottle settings and the -50..+30 degree sweep
are those of `fork_travel` (checked through `fork_thin.mech`); only how the wood is made
changes. `python -m spiderpig.fork_ponoko` builds the part list, checks every part with
`fork_thin`'s loads (2.0 kN screw jam, 496 N working), nests the parts into Ponoko bed
files (795 x 395 mm, one material per file), prices them on Ponoko's own pricing model and
writes build/fork/ponoko/: bed-NN.dxf and .svg, parts.csv, beds.csv, checks.json.

Constructions: the drive frame and the plain tower are spaced pairs of skins (6.2 mm and
3.2 mm) with tab-and-slot shear webs and spacer bolts, sway taken by the spacing; the
lip pin's outboard load splits between the skins by the lever rule. The base is one
on-edge runner per side between the skins and two on-edge bridges dropped into runner
mortises. Members loaded in their own plane (rib, link, bell, cheek, crosspieces) are
glued laminates with bosses where a pin bears: in-plane strength, pin ligaments and the
free edge of a thin ply need the full thickness, which spacing does not give. The swivel
nut and the thrust case are boxes of two side plates spaced by the nut; screw thrust goes
into plywood edges through fender washers in slots. The drive plate, a thrust mount and
three tab-and-slot webs make a yoke on the frame's outer skin. `MIX` says which paired
plies are cut as one 6.2 mm ply; `LOG` holds each step's price and least safety factor.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from typing import cast

import numpy as np
import shapely
from shapely import Point, Polygon, box
from shapely.affinity import rotate, scale, translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_thin as ft

OUT = Path("build/fork/ponoko")
T = 3.2                     # Ponoko birch plywood 3.2 mm (its id 10)
BED = (795.0, 395.0)        # Ponoko's largest design, mm
GAP = 2.0                   # between nested parts, mm
BORE = 6.45                 # 1/2 in pivot bolt bore radius
SCREW = 3.3                 # 1/4-20 clearance radius
PIN_D = ft.D_BOLT

# ---- Ponoko's price (pricing model v4.17, read from its app 2026-12-14) -------------------
# build/fork/thinquotes/ponoko_law.py reproduces 96 live 6.2 mm lines within 0.09 %; the
# material table and cut speeds here are Ponoko's own /api/v1/materials for each sheet.
PONOKO = {
    "setup_min": 1.5, "pick_min": 1.25, "pick_sheet_min": 0.6, "change_min": 1.6,
    "change_sheet_min": 1.0, "qi_s_per_m2": 50.0, "file_check_min": 3.191,
    "fixed_rate": 0.47, "markup": (1 + 0.06876) * 1.05, "waste": 0.50,
    "sheet_mm2": 303360.0,
}
RATE_TIERS = [(0, 1.91), (11, 1.84), (22, 1.77), (33, 1.70), (44, 1.64), (55, 1.59),
              (67, 1.54), (81, 1.50), (97, 1.45), (117, 1.43), (140, 1.40), (168, 1.38),
              (202, 1.35), (242, 1.33), (290, 1.29), (361, 1.26)]   # USD/min from minute
SHEETS = {
    "birch32": {"name": "Birch Plywood 3.2 mm", "ponoko_id": 10, "t": 3.2,
                "cut_speed": 0.04,
                "ppc": [(0, 0.0096267), (3, 0.0092386), (8, 0.0088869), (33, 0.0085666),
                        (75, 0.0082738), (109, 0.008005), (208, 0.0077576),
                        (300, 0.0075291), (408, 0.0073174), (491, 0.0070495),
                        (675, 0.0068005), (833, 0.0065685), (1011, 0.0063518),
                        (1200, 0.006149), (1875, 0.0059587), (4800, 0.0057798),
                        (9633, 0.0056113), (10800, 0.0054524), (12033, 0.0053023),
                        (16133, 0.0051602), (22533, 0.0050255), (30000, 0.0048976)]},
    "acrylic3": {"name": "Clear Acrylic 3.0 mm", "ponoko_id": 55, "t": 3.0,
                 "cut_speed": 0.04,
                 "ppc": [(0, 0.0079833), (3, 0.0076615), (8, 0.0073698), (33, 0.0071042),
                         (75, 0.0068614), (109, 0.0066385), (208, 0.0064334),
                         (300, 0.0062438), (408, 0.0060683), (491, 0.0058461),
                         (675, 0.0056396), (833, 0.0054472), (1011, 0.0052675),
                         (1200, 0.0050993), (1875, 0.0049415), (4800, 0.0047931),
                         (9633, 0.0046534), (10800, 0.0045217), (12033, 0.0043971),
                         (16133, 0.0042793), (22533, 0.0041676), (30000, 0.0040616)]},
    "birch62": {"name": "Birch Plywood 6.2 mm", "ponoko_id": 181, "t": 6.2,
                "cut_speed": 0.015,
                "ppc": [(0, 0.0111933), (3, 0.0107422), (8, 0.0103332), (33, 0.0099607),
                        (75, 0.0096202), (109, 0.0093078), (208, 0.0090201),
                        (300, 0.0087544), (408, 0.0085083), (491, 0.0081968),
                        (675, 0.0079073), (833, 0.0076375), (1011, 0.0073855),
                        (1200, 0.0071497), (1875, 0.0069284), (4800, 0.0067204),
                        (9633, 0.0065245), (10800, 0.0063398), (12033, 0.0061652),
                        (16133, 0.0059999), (22533, 0.0058433), (30000, 0.0056947)]},
}


def _tier(x, tiers):
    return [p for lo, p in tiers if x >= lo][-1]


def cut_minutes(sheet, cut_mm):
    return cut_mm / (434 * SHEETS[sheet]["cut_speed"]) / 60


def line_price(sheet, w, h, cut_mm, qty=1):
    """One quote line as Ponoko's client prices it (ponoko_law.line_price, any sheet)."""
    p = PONOKO
    a = w * h * qty
    sheets = math.ceil(a / p["sheet_mm2"])
    making = (cut_minutes(sheet, cut_mm * qty) + p["setup_min"] + p["pick_min"]
              + p["pick_sheet_min"] * sheets + p["change_min"] + p["change_sheet_min"] * sheets
              + p["qi_s_per_m2"] * a / 1e6 / 60)
    area = a / 100 * (1 + p["waste"])
    base = (_tier(making, RATE_TIERS) * making + area * _tier(area, SHEETS[sheet]["ppc"])
            + p["file_check_min"] * p["fixed_rate"])
    return base * p["markup"]


def cart_price(files):
    """A cart of nested files [(sheet, w, h, cut_mm)]: NOTES.md's fit to Ponoko's
    multiple-part discount (file setup per line, picking, changeover and file check once
    per material), +0.7..+3.9 % against four live carts."""
    p = PONOKO
    sheets_used = sorted({s for s, *_ in files})
    minutes = 0.0
    material = 0.0
    for s in sheets_used:
        mine = [x for x in files if x[0] == s]
        minutes += p["pick_min"] + p["change_min"] + p["pick_sheet_min"] + p["change_sheet_min"]
        a = sum(w * h for _, w, h, _ in mine) / 100 * (1 + p["waste"])
        material += a * _tier(a, SHEETS[s]["ppc"])
    for s, w, h, cut in files:
        minutes += (p["setup_min"] + cut_minutes(s, cut) + p["qi_s_per_m2"] * w * h / 1e6 / 60
                    + (p["pick_sheet_min"] + p["change_sheet_min"])
                    * (math.ceil(w * h / p["sheet_mm2"]) - 1))
    minutes += 1.5            # the fit's 5.95 min once per cart (4.45 picking/changeover + 1.5)
    rate = _tier(minutes, RATE_TIERS)
    return {"usd": round((rate * minutes + material + p["file_check_min"] * p["fixed_rate"])
                         * p["markup"], 2),
            "minutes": round(minutes, 1), "material_usd": round(material * p["markup"], 2),
            "lines_usd": round(sum(line_price(s, w, h, c) for s, w, h, c in files), 2)}


# ---- geometry ----------------------------------------------------------------------------

class _Drop:
    frame_drop = 18.0        # frames' feet down to the table (no runner under them)


def rings(poly):
    return [poly.exterior, *poly.interiors]


def cut_length(poly):
    return sum(r.length for r in rings(poly))


def boss(poly, at, r, fillet=8.0):
    """Grow material round a pin (a nose or lobe), keeping the part one piece."""
    grown = f.join(Polygon(poly.exterior), f.disc(at, r), fillet=fillet)
    assert isinstance(grown, Polygon)
    return Polygon(Polygon(grown).exterior, [h.exterior for h in map(Polygon, poly.interiors)])


def drop_holes(poly, near, radius=1.0):
    return Polygon(poly.exterior, [r for r in poly.interiors
                                   if Polygon(r).distance(Point(near)) > radius])


def rect_slot(cx, cy, w, h, deg=0.0):
    return rotate(box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), deg, origin=(cx, cy))


def hexagon(af, at=(0.0, 0.0)):
    return ft.hexagon(af, at)


# Z layout, drive side (+z); the plain side mirrors the tray, tower and runner.
Z = {
    "rib": (131.0, 3), "rib_nose": (140.6, 1),     # 3 plies + nose doubler, 131..143.8
    "link": (156.0, 4),                            # 156..168.8 (drawn link plane 154..172)
    "frame_in": (176.6, 2), "runner": (197.3, 1), "frame_out": (214.8, 2),
    "bell": (233.2, 4), "cheek": (246.0, 4),
    "mount": (261.5, 2),
    "side_in": (270.675, 4), "side_out": (302.525, 4),   # nut gap 19.05 at the screw plane
    "outer_bell": (318.3, 2), "plate": (327.5, 2),
    "tower_in": (-155.2, 1), "tower_out": (-196.6, 1), "runner_a": (-175.9, 1),
}


def zspan(key):
    z0, n = Z[key]
    return z0, z0 + n * T


def zmid(key):
    a, b = zspan(key)
    return (a + b) / 2


DIMS = {
    "runner_x": (-192.0, 516.0), "runner_h": 64.0, "runner_r": 10.0,
    "bridge_x": (-125.0, 440.0), "mortise": (3.6, 8.0, 41.0),   # width, y0, y1
    "bridge_h": 32.0, "notch": 4.0,
    "foot_bolts": (0.0, 120.0, 240.0), "foot_y": 32.0,
    "frame_x0": -80.0,             # drive frame foot (the bridge at x -125 clears it)
    "lip_nose": 45.0,              # drive frame and rib nose radius at the lip
    "column_x": (-75.0, 45.0),     # drive frame column widened (clear of the K and X bolts)
    "o2_nose": 46.0,               # drive plate round O2
    "tenon_h": 26.5, "tenon_out": 9.0, "cotter": 1.8,   # tusk tenon, cotter hole radius
    "mortise_w": 6.8,              # crosspiece laminate 6.4 + clearance
    "rib_nose_u": 215.0,           # nose doubler from the lip to here
    "xk": (48.0, 30.0),
    "side": (112.0, 64.0),         # swivel / case side plate, along the rod x across
    "washer_x": 25.0, "washer_slot": (3.4, 38.6),       # 1-1/2 in fender washer
    "tie_x": 42.0,
    "rear_deepen": 24.0,
    "web_x": (212.0, 276.0), "web_y": (190.0, 268.0), "xweb_y": 272.0,
    "web_tab": 3.2,
    "shear_webs": {"frame": ((-10.0, 330.0), (180.0, 60.0)),
                   "tower": ((0.0, 330.0), (0.0, 130.0))},
    "shear_web": (50.0, 30.0),     # web length along the skin, tab length
    "spacers": {"frame": ((0.0, 420.0), (-25.0, 150.0), (150.0, 40.0), (60.0, 300.0)),
                "tower": ((0.0, 440.0), (0.0, 230.0), (70.0, 30.0))},
}


# ---- parts -------------------------------------------------------------------------------

@dataclass
class Part:
    key: str
    desc: str
    poly: Polygon
    qty: int
    sheet: str = "birch32"
    group: str = ""            # what it is part of (frame, rib, ...)
    note: str = ""


@cache
def mech():
    return ft.mech()


def frame_skin(outer):
    """The drive frame skin: T12L's frame outline on the table, its foot trimmed behind,
    the lip nose grown (no park holes on the drive side: the screw holds the drive rib),
    the post above A for the drive-plate webs (outer skin), foot and spacer bolt holes,
    web slots."""
    g = mech()
    d = DIMS
    poly = ft.lean_frame("frame", _Drop())
    poly = drop_holes(poly, (0.0, 523.0), 30.0)          # the two park holes at the lip
    poly = Polygon(poly.exterior, [r for r in poly.interiors
                                   if Polygon(r).distance(Point(0, 528)) > 15])
    poly = boss(poly, f.LIP, d["lip_nose"])
    x0, x1 = d["column_x"]
    grown = f.join(Polygon(poly.exterior), box(x0, 0, x1, f.LIP[1]), fillet=10)
    assert isinstance(grown, Polygon)
    poly = Polygon(grown.exterior, list(poly.interiors))
    poly = _one(poly.intersection(box(d["frame_x0"], -1, 1e4, 1e4)))
    if outer:
        x0, x1 = d["web_x"][0] - 10, d["web_x"][1] + 10
        post = box(x0, g["A"][1], x1, d["xweb_y"] + 10)
        grown = f.join(Polygon(poly.exterior), post, fillet=10)
        assert isinstance(grown, Polygon)
        poly = Polygon(grown.exterior, list(poly.interiors))
        poly = poly.difference(web_slots("frame"))
    cut = [f.disc((x, d["foot_y"]), SCREW) for x in d["foot_bolts"]]
    cut += [f.disc(p, SCREW) for p in d["spacers"]["frame"]]
    cut += [shear_web_slot(p) for p in d["shear_webs"]["frame"]]
    return f.orient_polygons(_one(poly.difference(unary_union(cut))))


def frame_boss():
    fin = frame_skin(False)
    return f.orient_polygons(_one(f.disc(f.LIP, DIMS["lip_nose"]).intersection(
        Polygon(fin.exterior)).difference(f.disc(f.LIP, BORE))))


def tower_skin():
    """Plain tower skin: T12L's straight post with its foot brace (a narrower post fails
    in its own plane: the lip's sideways share bends it over 550 mm), the service window
    closed, the park holes (r27, LEVEL and PARK) kept; spacing gives the sway stiffness."""
    d = DIMS
    poly = ft.post_tower(_Drop())
    assert isinstance(poly, Polygon)
    poly = Polygon(poly.exterior, [r for r in poly.interiors if Polygon(r).area < 1000])
    cut = [f.disc((x, d["foot_y"]), SCREW) for x in d["foot_bolts"][:2]]
    cut += [f.disc(p, SCREW) for p in d["spacers"]["tower"]]
    cut += [shear_web_slot(p) for p in d["shear_webs"]["tower"]]
    return f.orient_polygons(_one(poly.difference(unary_union(cut))))


def shear_web_slot(at):
    _, tab = DIMS["shear_web"]
    return box(at[0] - T / 2 - 0.1, at[1] - tab / 2 - 0.1, at[0] + T / 2 + 0.1,
               at[1] + tab / 2 + 0.1)


def shear_web(gap):
    """A tab-and-slot shear web between the two skins of a spaced pair (glued)."""
    w, tab = DIMS["shear_web"]
    body = box(0, 0, gap, w)
    tabs = [box(-T, (w - tab) / 2, 0.01, (w + tab) / 2),
            box(gap - 0.01, (w - tab) / 2, gap + T, (w + tab) / 2)]
    return f.orient_polygons(unary_union([body, *tabs]))


def runner():
    d = DIMS
    x0, x1 = d["runner_x"]
    poly = box(x0, 0, x1, d["runner_h"]).buffer(-d["runner_r"]).buffer(d["runner_r"])
    mw, y0, y1 = d["mortise"]
    cut = [box(x - mw / 2, y0, x + mw / 2, y1) for x in d["bridge_x"]]
    cut += [f.disc((x, d["foot_y"]), SCREW) for x in d["foot_bolts"]]
    return f.orient_polygons(poly.difference(unary_union(cut)))


def runner_z():
    return {"drive": zmid("runner"), "plain": zmid("runner_a")}


def bridge():
    """On edge across both runners, dropped 4 mm onto the mortises' sills (notches)."""
    d = DIMS
    zs = sorted(runner_z().values())
    s0, s1 = zs[0] - 20, zs[1] + 20
    poly = box(s0, 0, s1, d["bridge_h"]).buffer(-4).buffer(4)
    notches = [box(z - d["mortise"][0] / 2, -1, z + d["mortise"][0] / 2, d["notch"])
               for z in zs]
    return f.orient_polygons(poly.difference(unary_union(notches)))


def riser():
    """Two crossed strips under the receiver (loose, like the receiver): its drawn height
    36 mm, standing on the table between the runners."""
    a = box(0, 0, 150, 36).difference(box(75 - T / 2 - 0.2, 18, 75 + T / 2 + 0.2, 37))
    return f.orient_polygons(a)


def rib_skin(drive, ply):
    """A tray rib ply: T12L's outline, every station a tusk-tenon mortise through all
    plies, the lip and X bores; the plain rib keeps the park hole (r27 from the lip)."""
    d = DIMS
    front, rear, heel = rib_stations()
    rib = ft.poly_of("Tray rib")
    w, h = d["mortise_w"], d["tenon_h"] + 0.4
    slot = unary_union([rect_slot(u, v, w, h) for u, v in front]).convex_hull
    morts = [rect_slot(u, v, w, h) for u, v in (*rear, *heel)]
    grown = unary_union([Polygon(rib.exterior), f.disc((0.0, 0.0), d["lip_nose"])]
                        + [m.envelope.buffer(9.0, 4) for m in (slot, *morts)])
    grown = grown.buffer(4).buffer(-4)
    out = Polygon(grown.exterior)
    if ply == "nose":
        out = _one(out.intersection(box(-100, -200, d["rib_nose_u"], 200)).buffer(4).buffer(-4))
    out = f.holes(out, (0.0, 0.0), r=BORE)
    if drive:
        out = f.holes(out, tuple(mech()["K_loc"]), r=BORE)
    else:
        out = f.holes(out, (0.0, -ft.PARK_PIN["r"]), r=ft.PARK_PIN["hole"] / 2)
    return f.orient_polygons(_one(out.difference(unary_union([slot, *morts]))))


def rib_stations():
    """Crosspiece centres (u, v): the drawn neck station; the rear saddle's centre and the
    heel face (bottle side) where the drawn 18 mm parts had them."""
    from spiderpig import fork_travel as fk
    front, rear, heel = zip(*(f._mounts(f.setting("fork", k)) for k in fk.SIZES),
                            strict=True)
    face = 9.0 - 3.2           # the drawn heel's bottle face, a 6.4 mm laminate's centre
    return ([(58.0, v) for _, v in front], list(rear), [(u - face, v) for u, v in heel])


def tusk(poly, v, z_end=131.0, rib=None):
    """A crosspiece (z, v) with a tusk tenon at each end: through the rib, out
    `tenon_out`, a cotter hole hard against the rib's outer face."""
    d = DIMS
    hh = d["tenon_h"] / 2
    rib_t = rib_t_() if rib is None else rib
    add, cut = [], []
    for s in (-1, 1):
        a, b = sorted((s * z_end, s * (z_end + rib_t + d["tenon_out"])))
        add.append(box(a, v - hh, b, v + hh))
        zc = s * (z_end + rib_t + d["cotter"] + 0.2)
        cut.append(f.disc((zc, v), d["cotter"]))
    return f.orient_polygons(_one(unary_union([poly, *add]).difference(unary_union(cut))))


def crosspieces():
    d = DIMS
    front, rear, heel = rib_stations()
    rear_v = ft.deepen(ft.poly_of("Rear V"), d["rear_deepen"])
    out = [("saddle-rear", "Rear saddle (V), 21 mm deeper below the apex, 2 plies glued",
            tusk(rear_v, rear[-1][1]), 2, "crosspiece"),
           ("heel-rest", "Heel rest, 28 mm webbing slots, 2 plies glued",
            tusk(ft.heel_rest(), heel[-1][1]), 2, "crosspiece")]
    blade = ft.poly_of("Neck blade")
    out.append(("saddle-neck", "Neck blade, 3 plies glued (tenons through the rib nose)",
                tusk(blade, front[-1][1], rib=rib_t_() + T), 3, "crosspiece"))
    return out


def link_ply():
    return f.orient_polygons(ft.xk_link(*DIMS["xk"]))


def bell_ply(pocket):
    """Lower bell: drawn outline, window closed; plies 2-4 carry a hex pocket for the
    inner N stub's head (trapped by the cheek)."""
    bell = ft.poly_of("Lower bell")
    bell = Polygon(bell.exterior, [r for r in bell.interiors if Polygon(r).area < 1000])
    n_loc = tuple(mech()["N_loc"])
    if pocket:
        bell = Polygon(bell.exterior, [r for r in bell.interiors
                                       if Polygon(r).distance(Point(n_loc)) > 1])
        bell = bell.difference(hexagon(19.4, n_loc))
    else:
        bell = f.holes(Polygon(bell.exterior, [r for r in bell.interiors
                                               if Polygon(r).distance(Point(n_loc)) > 1]),
                       n_loc, r=BORE)
    return f.orient_polygons(bell)


def cheek_ply():
    cheek = f.join(ft.poly_of("Nut cheek"), box(5, -110, 45, -78), fillet=4)
    assert isinstance(cheek, Polygon)
    return f.orient_polygons(f.holes(Polygon(cheek.exterior), (25, -159), ft.FORK_TIE,
                                     r=BORE))


def outer_bell_ply():
    return f.orient_polygons(f.holes(ft.outer_bell(), ft.FORK_TIE, r=BORE))


def side_plate(kind):
    """Swivel / thrust-case side plate ply (x along the rod, trunnion at the origin):
    fender-washer slots either side of the nut, two tie-bolt holes. kind "bore": a 1/2 in
    bore; "hex": a hex pocket for a stub head."""
    d = DIMS
    L, W = d["side"]
    plate = box(-L / 2, -W / 2, L / 2, W / 2).buffer(-6).buffer(6)
    sw, sl = d["washer_slot"]
    cut = [box(s * d["washer_x"] - sw / 2, -sl / 2, s * d["washer_x"] + sw / 2, sl / 2)
           for s in (-1, 1)]
    cut += [f.disc((s * d["tie_x"], 0.0), SCREW) for s in (-1, 1)]
    cut.append(hexagon(19.4) if kind == "hex" else f.disc((0, 0), BORE))
    return f.orient_polygons(plate.difference(unary_union(cut)))


def mount_ply():
    """Inner thrust-stub support at A: T12L's thrust mount with a closed bore, its top
    bar slotted for the two yoke webs."""
    d = DIMS
    m = ft.mount_layer(True)
    top = box(d["web_x"][0] - 10, mech()["A"][1], d["web_x"][1] + 10, d["web_y"][1] + 2)
    assert isinstance(m, Polygon)
    grown = f.join(Polygon(m.exterior), top, fillet=8)
    assert isinstance(grown, Polygon)
    m = Polygon(grown.exterior, list(m.interiors))
    return f.orient_polygons(_one(m.difference(web_slots("mount"))))


def web_slots(where):
    """Slots for the yoke webs' tabs in a plate at A (the mount takes only the y webs)."""
    out = []
    for kind in ("y",) if where == "mount" else ("y", "x"):
        at, (w, h) = web_tabs(kind)
        out += [box(x - w / 2 - 0.1, y - h / 2 - 0.1, x + w / 2 + 0.1, y + h / 2 + 0.1)
                for x, y in at]
    return unary_union(out)


def drive_plate_ply():
    """Outer drive plate: O2's outer bearing and the outer thrust stub, grown up to the
    yoke webs; the guard's three standoff holes."""
    g = mech()
    d = DIMS
    (ox, oy), (ax, ay) = g["O2"], g["A"]
    hull = unary_union([f.disc((ox, oy), d["o2_nose"]), f.disc((ax, ay), 35),
                        box(d["web_x"][0] - 10, d["web_y"][0], d["web_x"][1] + 10,
                            d["xweb_y"] + 10)]).convex_hull
    hull = hull.buffer(-8).buffer(8)
    hull = f.holes(hull, (ox, oy), (ax, ay), r=BORE)
    hull = f.holes(hull, *GUARD_HOLES, r=2.3)
    return f.orient_polygons(hull.difference(web_slots("plate")))


def yoke_web(kind, seg):
    """Yoke web between the frame's outer skin and the drive plate, in two segments either
    side of the mount (frame -> mount, mount -> plate), tabs glued into slots of both;
    kind "y": in a y-z plane, "x": in the x-z plane (above the mount, one piece)."""
    d = DIMS
    za, zb = zspan("mount")
    z0, z1 = zspan("frame_out")[1], zspan("plate")[0]
    if kind == "x":
        a, b = z0, z1
    else:
        a, b = (z0, za) if seg == "in" else (zb, z1)
    span = b - a
    tab = 24.0
    lo, hi = (d["web_y"] if kind == "y" else (d["web_x"][0] + 4, d["web_x"][1] - 4))
    at = (lo + 14, hi - 14)
    body = box(0, lo, span, hi)
    tabs = [box(-T, c - tab / 2, 0.01, c + tab / 2) for c in at]
    tabs += [box(span - 0.01, c - tab / 2, span + T, c + tab / 2) for c in at]
    return f.orient_polygons(unary_union([body, *tabs]))


def web_tabs(kind):
    """Tab centres of the yoke webs in a plate's plane (x, y): y webs at x = web_x."""
    d = DIMS
    if kind == "y":
        lo, hi = d["web_y"]
        return [(x, c) for x in d["web_x"] for c in (lo + 14, hi - 14)], (T, 24.0)
    lo, hi = d["web_x"][0] + 4, d["web_x"][1] - 4
    return [(c, d["xweb_y"]) for c in (lo + 14, hi - 14)], (24.0, T)


def wheel_plies():
    big = ft.poly_of("Handwheel", 1) if ft.poly_of("Handwheel", 0).bounds[2] < 40 \
        else ft.poly_of("Handwheel", 0)
    small = ft.poly_of("Handwheel", 0) if ft.poly_of("Handwheel", 0).bounds[2] < 40 \
        else ft.poly_of("Handwheel", 1)
    return f.orient_polygons(big), f.orient_polygons(small)


GUARD_AT = (-160.0, 70.0)          # the guard face's corner on the drive side (x, y)
GUARD_HOLES = ((267.0, 240.0), (137.0, 230.0), (177.0, 130.0))   # standoffs, in the plate


def guard():
    """The drawn clear face (F34), on three standoffs from the drive plate; the returns
    and end (F35-F37) dropped: the face alone shields the screw from the outside."""
    face = box(0, 0, 473, 184).buffer(-12).buffer(12)
    holes = [(x - GUARD_AT[0], y - GUARD_AT[1]) for x, y in GUARD_HOLES]
    return f.orient_polygons(f.holes(face, *holes, r=2.3))


def _one(geom):
    parts = sorted(shapely.get_parts(geom), key=lambda g: -g.area)
    if len(parts) > 1 and parts[1].area > 2.0:
        raise ValueError(f"part split: pieces {[round(g.area) for g in parts]}")
    return parts[0]


# Which laminates are cut from 6.2 mm birch (pairs of 3.2 mm plies become one 6.2 mm
# ply): (sheet, plies). Ponoko's 6.2 costs less material per mm of thickness and more
# cutting time per metre; the rest stays 3.2 mm.
MIX = {"link": ("birch62", 2), "cheek": ("birch62", 2), "outer-bell": ("birch62", 1),
       "frame-in": ("birch62", 1), "frame-out": ("birch62", 1), "frame-boss": ("birch62", 1),
       "plate": ("birch62", 1), "mount": ("birch62", 1), "saddle-rear": ("birch62", 1),
       "heel-rest": ("birch62", 1), "wheel-large": ("birch62", 1),
       "wheel-small": ("birch62", 1), "rib-b": ("birch32", 1), "rib-a": ("birch32", 1),
       "rib-b-62": ("birch62", 1), "rib-a-62": ("birch62", 1)}


def rib_t_():
    return (3 * T if not MIX else MIX["rib-b"][1] * T + MIX["rib-b-62"][1] * 6.2)


@cache
def parts():
    """The cut list: one entry per distinct profile, quantity = pieces."""
    q: list[Part] = []

    def add(key, desc, poly, qty, group, sheet="birch32", note=""):
        sheet, qty = MIX.get(key, (sheet, qty))
        if qty:
            q.append(Part(key, desc, f.orient_polygons(poly), qty, sheet, group, note))

    add("runner", "Runner, on edge between the frame skins (both sides alike)", runner(), 2,
        "base")
    add("bridge", "Bridge, on edge through the runners' mortises (both alike)", bridge(), 2,
        "base")
    add("riser", "Receiver riser strip (two, crossed; loose)", riser(), 2, "base")
    add("frame-in", "Drive frame, inner skin ply (2 glued)", frame_skin(False), 2, "frame")
    add("frame-out", "Drive frame, outer skin ply (2 glued; post for the yoke webs)",
        frame_skin(True), 2, "frame")
    add("frame-boss", "Lip boss on the inner frame skin (in the gap)", frame_boss(), 2, "frame")
    add("tower", "Plain tower skin (inner and outer alike)", tower_skin(), 2, "tower")
    gap_f = zspan("frame_out")[0] - zspan("frame_in")[1]
    gap_t = zspan("tower_in")[0] - zspan("tower_out")[1]
    add("web-frame", "Shear web between the frame skins", shear_web(gap_f), 2, "frame")
    add("web-tower", "Shear web between the tower skins", shear_web(gap_t), 2, "tower")
    add("rib-b", "Tray rib ply, drive side (X bore)", rib_skin(True, "full"), 3, "rib")
    add("rib-a", "Tray rib ply, plain side (park hole)", rib_skin(False, "full"), 3, "rib")
    add("rib-b-62", "Tray rib 6.2 mm ply, drive side", rib_skin(True, "full"), 0, "rib")
    add("rib-a-62", "Tray rib 6.2 mm ply, plain side", rib_skin(False, "full"), 0, "rib")
    add("rib-b-nose", "Rib nose doubler, drive side", rib_skin(True, "nose"), 1, "rib")
    add("rib-a-nose", "Rib nose doubler, plain side", rib_skin(False, "nose"), 1, "rib")
    for key, desc, poly, n, grp in crosspieces():
        add(key, desc, poly, n, grp)
    add("link", "X-K link ply (4 glued)", link_ply(), 4, "link")
    add("bell", "Lower bell ply with the N bore (inner)", bell_ply(False), 1, "bell")
    add("bell-hex", "Lower bell ply with the N stub head pocket", bell_ply(True), 3, "bell")
    add("cheek", "Nut cheek ply (4 glued on the bell)", cheek_ply(), 4, "bell")
    add("outer-bell", "Outer bell ply (2 glued)", outer_bell_ply(), 2, "bell")
    add("side-bore", "Side plate ply, bored (swivel inner plate)", side_plate("bore"), 4 + 3,
        "drive", note="4 plies of the swivel's inner plate + the bored ply of the other three")
    add("side-hex", "Side plate ply, stub-head pocket", side_plate("hex"), 9, "drive")
    add("mount", "Thrust mount ply (2 glued)", mount_ply(), 2, "drive")
    add("plate", "Drive plate ply (2 glued)", drive_plate_ply(), 2, "drive")
    add("web-y-in", "Yoke web, y-z plane, frame to mount", yoke_web("y", "in"), 2, "drive")
    add("web-y-out", "Yoke web, y-z plane, mount to plate", yoke_web("y", "out"), 2, "drive")
    add("web-x", "Yoke web, x-z plane", yoke_web("x", "in"), 1, "drive")
    big, small = wheel_plies()
    add("wheel-large", "Handwheel ply (2 glued)", big, 2, "drive")
    add("wheel-small", "Handwheel hub ply (2 glued)", small, 2, "drive")
    add("guard", "Guard face, clear acrylic 3 mm", guard(), 1, "guard", sheet="acrylic3")
    return tuple(q)


# ---- checks ------------------------------------------------------------------------------

ASSUMPTIONS = [
    "Loads, allowables and load cases are fork_thin's (ft.ASSUMPTIONS): 2.0 kN screw jam "
    "at every tilt and either sense, 496 N working; plywood 30 MPa momentary / 15 "
    "sustained in bending, 40 / 26.7 in a pin bore (edge bearing), 7 / 4.7 shear-out, "
    "5 MPa on a clamped face; 1/2 in grade 2 bolt bending at 250 MPa.",
    "Glued plies act as one section; a nose doubler or boss counts only where it lies "
    "(the cut sweep weights each sampled point by the plies covering it).",
    "Spaced skins share a pin's load by the lever rule about the load's own plane (the "
    "rib's mid-plane at the lip, the screw plane at O2 and A): the inner frame skin takes "
    "about twice the lip load and the outer skin the reverse, so each skin is checked "
    "alone with its own share.",
    "Thrust and nut loads go into plywood edges through 1-1/2 in fender washers seated in "
    "slots (edge bearing, the washer's segment beyond the nut gap), never through a "
    "ply face.",
    "A stub fixed in one laminate and pivoting in another is a cantilever: bolt bending "
    "at its arm, and the holding laminate's edge-bearing couple 6 M / (d L^2).",
    "A spaced skin in compression buckles between its connectors (spacer bolts, shear "
    "webs, pivot sleeves, foot bolts): Euler on the skin's own strip, b = 80 mm.",
    "The drive plate, mount and yoke webs are one rigid yoke; the webs carry what the plate "
    "and mount receive to the frame's outer skin.",
]
E = ft.E
GRADE2 = 250.0


def zshare(z_in, z_out, z_load):
    """Lever rule on a pin between supports z_in and z_out with its load at z_load:
    (share on the inner support, share on the outer)."""
    a = (z_out - z_load) / (z_out - z_in)
    return a, 1 - a


def layered_stress(layers, loads, support=None, step=9.0, dang=15.0, buckle=None):
    """Peak |N|/A + |M| c / I (2, n_tilt) over straight cuts of a laminate whose plies
    differ in outline: layers [(poly, thickness)], each sampled point weighted by the
    thickness covering it."""
    outline = unary_union([p for p, _ in layers])
    outline = Polygon(max(shapely.get_parts(outline), key=lambda g: g.area).exterior,
                      list(shapely.get_parts(outline)[0].interiors)) \
        if outline.geom_type != "Polygon" else outline
    pts = tuple((float(p.at[0]), float(p.at[1])) for p in loads)
    cuts = ft._cuts(outline.wkb, pts, support.wkb if support is not None else b"", step, dang)
    worst, best = -1.0, np.zeros(loads[0].force.shape[:2])
    kb = 0.43 * math.pi ** 2 * E / (12 * (1 - 0.3 ** 2))
    worst_b, best_b = -1.0, (0.0, 1.0)
    for c in cuts:
        s = np.concatenate([np.arange(a + 0.25, b, 0.5) for a, b in c.segs])
        xy = c.origin + s[:, None] * c.e
        w = cast(np.ndarray,
                 sum(t * shapely.contains_xy(p, xy[:, 0], xy[:, 1]) for p, t in layers))
        if w.sum() <= 0:
            continue
        a = 0.5 * w.sum()
        sc = 0.5 * (w * s).sum() / a
        inertia = 0.5 * (w * (s - sc) ** 2).sum()
        reach = np.abs(s[w > 0] - sc).max()
        pc = c.origin + c.e * sc
        nrm = np.array([-c.e[1], c.e[0]])
        R = sum(loads[i].force for i in c.loads)
        M = sum(ft.cross(np.array(loads[i].at) - pc, loads[i].force) for i in c.loads)
        sig = np.abs(R @ nrm) / a + np.abs(M) * reach / inertia
        if sig.max() > worst:
            worst, best = sig.max(), sig
        if buckle is not None and reach <= buckle:
            # free compression edge, outstand = the cut's reach from its centroid (cuts
            # across the member only: a lengthwise cut is not an outstand)
            t_edge = w[(np.abs(s - sc) >= reach - 5.0) & (w > 0)].max()
            scr = kb * (t_edge / reach) ** 2
            comp = (np.abs(M) * reach / inertia - (R @ nrm) / a).max()
            if comp / scr > worst_b:
                worst_b, best_b = comp / scr, (comp, scr)
    return (best, best_b) if buckle is not None else best


def bore_multi(layers, centre, force, d=PIN_D):
    """Bearing over every ply round the bore and shear-out summed ply by ply."""
    mag = np.linalg.norm(force, axis=-1)
    t_bear, cap = 0.0, 0.0
    for poly, t in layers:
        if poly.is_empty or not Polygon(poly.exterior).contains(Point(centre)):
            continue
        _, _, lig = ft.bore(poly, centre, force, t, t, d)
        t_bear += t
        cap += 2 * lig * t
    return mag / (d * t_bear), mag / cap


def segment_area(r, d):
    """Area of a disc of radius r beyond a chord at distance d (a washer's bearing segment)."""
    return r * r * math.acos(d / r) - d * math.sqrt(r * r - d * d)


def checks():
    """Every check of the Ponoko build, both cases."""
    out: list[ft.Check] = []
    g = mech()
    d = DIMS
    tilt = g["tilt"]
    P = {p.key: p for p in parts()}
    k_loc, n_loc = tuple(g["K_loc"]), tuple(g["N_loc"])
    o2, lip, a_pt = (tuple(map(float, g[k])) for k in ("O2", "LIP", "A"))
    loc = ft.to_local

    def add(part, check, case, demand, kind, allow=None):
        out.append(ft.Check(part, check, case, float(demand),
                            ft.ALLOW[case][kind] if allow is None else allow))

    def pk(a):
        return float(np.max(np.abs(a)))

    # shares (lever rule)
    z_rib = (zspan("rib")[0] + zspan("rib_nose")[1]) / 2
    zi, zo = zmid("frame_in"), zmid("frame_out")
    lam_in, lam_out = zshare(zi, zo, z_rib)          # lip pin on the frame skins
    s_frame, s_plate = zshare(zo, zmid("plate"), ft.SCREW_Z)   # O2 axle
    z_bell = (zspan("bell")[0] + zspan("cheek")[1]) / 2
    sw_in, sw_out = zshare(z_bell, zmid("outer_bell"), ft.SCREW_Z)   # the N stubs
    ts = 4 * T                                        # swivel / case side plate

    def th(*keys):
        return sum(P[k].qty * SHEETS[P[k].sheet]["t"] for k in keys if k in P)

    t_rib, t_link, t_bell = th("rib-b", "rib-b-62"), th("link"), th("bell", "bell-hex")
    for case in ("work", "jam"):
        st = ft.statics(case)
        F = ft.F_CASE[case]
        fx, pv = loc(st["fX"], tilt), loc(st["P"], tilt)
        # -- tray rib (drive rib, the envelope for both)
        rib = [(P["rib-b"].poly, t_rib), (P["rib-b-nose"].poly, th("rib-b-nose"))]
        if case == "work":
            rear = (406.5 - 52) / (440 - 52)
            pts = [((52.0, -22.0), pv * (1 - rear)), ((440.0, -88.8), pv * rear)]
        else:
            pts = [((582.0, -15.0), pv)]
        loads = [ft.Load((0.0, 0.0), -(fx + pv)), ft.Load(k_loc, fx)] + \
            [ft.Load(a, b) for a, b in pts]
        sig, (comp, scr) = cast("tuple[np.ndarray, tuple[float, float]]",
                                layered_stress(rib, loads, buckle=100.0))
        add("Tray rib", "in-plane cut sweep (3 plies, 4 at the nose)", case, pk(sig), "bend")
        out.append(ft.Check("Tray rib", "free compression edge buckling of the laminate, "
                            "outstand = the cut's reach (MPa)", case, comp, scr))
        for name, at, force in (("lip bore", (0.0, 0.0), -(fx + pv)), ("X bore", k_loc, fx)):
            b, sh = bore_multi(rib, at, force)
            add("Tray rib", name + " bearing (4 plies)", case, pk(b), "bear")
            add("Tray rib", name + " shear-out (4 plies)", case, pk(sh), "shear")
        # -- X-K link, 4 plies glued
        w, eye = d["xk"]
        q = pk(st["Q"])
        add("X-K link", "shank axial (4 plies)", case, q / (w * t_link), "bend")
        add("X-K link", "eye bearing", case, q / (PIN_D * t_link), "bear")
        add("X-K link", "eye shear-out", case, q / (2 * (eye - BORE) * t_link), "shear")
        if case == "jam":
            length = float(np.linalg.norm(g["X"][0] - g["K"][0]))
            pcr = math.pi ** 2 * E * (w * t_link ** 3 / 12) / length ** 2
            out.append(ft.Check("X-K link", "Euler buckling out of plane (N)", case, q, pcr))
        # -- lower bell, 4 plies (+ the cheek's 4 round N)
        bell = [(P["bell"].poly, th("bell")), (P["bell-hex"].poly, th("bell-hex"))]
        fN, fK, fO2 = (loc(st[k], tilt) for k in ("fN", "fK", "fO2"))
        sig = layered_stress(bell, [ft.Load((0.0, 0.0), fO2 * s_frame / s_frame),
                                    ft.Load(k_loc, fK), ft.Load(n_loc, fN)])
        add("Lower bell", "in-plane cut sweep (4 plies, full loads)", case, pk(sig), "bend")
        b, sh = bore_multi(bell, (0.0, 0.0), fO2 * sw_in)
        add("Lower bell", "O2 bore bearing (inner share)", case, pk(b), "bear")
        b, sh = bore_multi(bell, k_loc, fK)
        add("Lower bell", "K bore bearing", case, pk(b), "bear")
        add("Lower bell", "K bore shear-out", case, pk(sh), "shear")
        if case == "jam":
            nodes = {"O": np.zeros(2), "N": np.array(n_loc), "K": np.array(k_loc)}
            widths = {"ON": 54.0, "OK": 38.0, "NK": 32.0}
            u = {m: ft.unit(nodes[m[1]] - nodes[m[0]]) for m in widths}
            comp = dict.fromkeys(widths, 0.0)
            for i in range(2):
                for j in range(len(tilt)):
                    t_on, t_nk = np.linalg.solve(np.array([-u["ON"], u["NK"]]).T, -fN[i, j])
                    sol = np.linalg.lstsq(np.array([-u["OK"]]).T,
                                          -(fK[i, j] - t_nk * u["NK"]), rcond=None)[0]
                    for m, val in (("ON", t_on), ("NK", t_nk), ("OK", sol[0])):
                        comp[m] = max(comp[m], -float(val))
            for m, wd in widths.items():
                if comp[m] > 0:
                    length = float(np.linalg.norm(nodes[m[1]] - nodes[m[0]]))
                    pcr = math.pi ** 2 * E * wd * t_bell ** 3 / 12 / length ** 2
                    out.append(ft.Check("Lower bell", f"arm {m} buckling out of plane (N)",
                                        case, comp[m], pcr))
        # -- outer bell plate, 2 plies
        t_ob = th("outer-bell")
        ob = [(P["outer-bell"].poly, t_ob)]
        u_on = ft.unit(np.array(n_loc))
        add("Outer bell plate", "O2-N arm axial (54 mm)", case,
            pk(np.abs(fN @ u_on) * sw_out) / (54 * t_ob), "bend")
        b, sh = bore_multi(ob, n_loc, fN * sw_out)
        add("Outer bell plate", "N stub bore bearing", case, pk(b), "bear")
        add("Outer bell plate", "N stub bore shear-out", case, pk(sh), "shear")
        b, sh = bore_multi(ob, (0.0, 0.0), fO2 * sw_out)
        add("Outer bell plate", "O2 bore bearing", case, pk(b), "bear")
        # -- nut cheek (4 plies) and the fork tie
        b, sh = bore_multi([(P["cheek"].poly, th("cheek"))], n_loc, fN * sw_in)
        add("Nut cheek", "N stub bore bearing (4 plies)", case, pk(b), "bear")
        add("Nut cheek", "N stub bore shear-out", case, pk(sh), "shear")
        perp = np.array([-u_on[1], u_on[0]])
        vb = np.abs(fN @ perp) * sw_in
        gap = zspan("outer_bell")[0] - zspan("cheek")[1]
        out.append(ft.Check("Fork tie", f"1/2 in bolt bending over half the {gap:.0f} mm gap "
                            "(MPa)", case, pk(vb) * gap / 2 / (math.pi * PIN_D ** 3 / 32),
                            GRADE2))
        # -- swivel nut box and thrust case: side plates of 4 plies, nut gap 19.05
        seg = segment_area(19.05, 9.525)
        add("Swivel nut", "fender washer on both plates' slot walls (edge bearing)", case,
            F / (2 * seg), "bear")
        sw_w, _ = d["washer_slot"]
        shoulder = d["side"][0] / 2 - d["washer_x"] - sw_w / 2
        add("Swivel nut", f"slot shoulder shear-out ({shoulder:g} mm, both plates)", case,
            F / (2 * 2 * shoulder * ts), "shear")
        wash = 2 * 2.8                                   # two washers stacked
        add("Swivel nut", "two stacked fender washers bending across the 19 mm gap (MPa)",
            case, F * 19.05 / 8 / ((38.1 - 13.5) * wash ** 2 / 6), "bend",
            allow=GRADE2 * 0.8)
        add("Swivel nut", "inner side plate stub bore (4 bored plies)", case,
            F * sw_in / (PIN_D * ts), "bear")
        add("Swivel nut", "outer side plate: stub head in its hex pocket (3 plies) + bored ply",
            case, F * sw_out / (19.05 * 3 * T + PIN_D * T), "bear")
        arm_in = zspan("side_in")[0] + 2 * T - zspan("cheek")[1]
        add("Nut cheek", f"inner N stub cantilever {arm_in:.0f} mm: holding couple in bell "
            "pocket + cheek (22.4 mm)", case,
            6 * F * sw_in * arm_in / (PIN_D * (th("cheek") + 3 * T) ** 2), "bear")
        out.append(ft.Check("Swivel nut", f"inner N stub bolt bending ({arm_in:.0f} mm arm, "
                            "MPa)", case, F * sw_in * arm_in / (math.pi * PIN_D ** 3 / 32),
                            GRADE2))
        arm_out = zmid("outer_bell") - zspan("side_out")[1]
        add("Swivel nut", f"outer N stub cantilever {arm_out:.1f} mm: holding couple in the "
            "side plate (12.8 mm)", case, 6 * F * sw_out * arm_out / (PIN_D * ts ** 2), "bear")
        add("Thrust case", "thrust washers on both plates' end edges (edge bearing)", case,
            F / (2 * seg), "bear")
        arm_m = zspan("side_in")[0] - zmid("mount")
        add("Thrust case", f"inner stub in the mount (2 plies), cantilever {arm_m:.1f} mm "
            "couple in the case plate", case, 6 * F / 2 * arm_m / (PIN_D * ts ** 2), "bear")
        add("Thrust mount", "inner stub bore bearing", case, F / 2 / (PIN_D * th("mount")),
            "bear")
        arm_p = zmid("plate") - zspan("side_out")[1]
        add("Thrust case", f"outer stub: clamped by a jam nut on a 1-1/2 in fender washer, "
            f"{arm_p:.1f} mm to the plate (5 MPa face)", case,
            F / 2 * arm_p / (math.pi * 38.1 ** 3 / 32) * ft.ALLOW[case]["bend"] / 5, "bend")
        add("Drive plate", "outer stub bore bearing", case, F / 2 / (PIN_D * th("plate")),
            "bear")
        # -- drive plate and yoke webs
        plate = [(P["plate"].poly, th("plate"))]
        web_at, _ = web_tabs("y")
        support = unary_union([Point(p).buffer(14) for p in web_at])
        o2_plate = -st["fO2"] * s_plate
        a_plate = st["fA"] / 2
        sig = ft.cut_stress(P["plate"].poly, [ft.Load(o2, o2_plate), ft.Load(a_pt, a_plate)],
                            th("plate"), support)[0]
        add("Drive plate", "in-plane cut sweep, O2 and the outer stub to the webs", case,
            pk(sig), "bend")
        b, sh = bore_multi(plate, o2, o2_plate)
        add("Drive plate", "O2 bore bearing", case, pk(b), "bear")
        add("Drive plate", "O2 bore shear-out", case, pk(sh), "shear")
        yoke = o2_plate + st["fA"]                    # plate + mount, into the frame
        web_len = d["web_y"][1] - d["web_y"][0]
        add("Yoke webs", "y webs in shear (two)", case,
            pk(yoke[..., 1]) / (2 * web_len * T), "shear")
        xlen = d["web_x"][1] - d["web_x"][0] - 8
        add("Yoke webs", "x web in shear", case, pk(yoke[..., 0]) / (xlen * T), "shear")
        add("Yoke webs", "tabs bearing in the frame skin's slots (4 x 24 mm)", case,
            pk(np.linalg.norm(yoke, axis=-1)) / (4 * 24 * T), "bear")
        mount = [(P["mount"].poly, th("mount"))]
        sig = ft.cut_stress(P["mount"].poly, [ft.Load(a_pt, st["fA"] / 2)], th("mount"),
                            support)[0]
        add("Thrust mount", "in-plane, the inner stub to the webs", case, pk(sig), "bend")
        b, sh = bore_multi(mount, a_pt, st["fA"] / 2)
        add("Thrust mount", "inner stub bore shear-out", case, pk(sh), "shear")
        # -- drive frame: two skins of 2 plies, spaced, lever-rule shares
        lip_load = -st["lip_drive"]
        footbox = box(-400, -10, 800, 57)
        f_in, f_out = P["frame-in"].poly, P["frame-out"].poly
        lay_in = [(f_in, th("frame-in")), (P["frame-boss"].poly, th("frame-boss"))]
        sig = layered_stress(lay_in, [ft.Load(lip, lip_load * lam_in)], footbox)
        add("Drive frame", f"inner skin in-plane ({lam_in:.2f} x the lip load)", case,
            pk(sig), "bend")
        b, sh = bore_multi(lay_in, lip, lip_load * lam_in)
        add("Drive frame", "inner skin lip bore bearing (2 plies + 2-ply boss)", case,
            pk(b), "bear")
        add("Drive frame", "inner skin lip bore shear-out", case, pk(sh), "shear")
        web_c = tuple(np.mean(np.array(web_at), axis=0))
        out_loads = [ft.Load(lip, lip_load * lam_out), ft.Load(o2, -st["fO2"] * s_frame),
                     ft.Load(web_c, yoke)]
        lay_out = [(f_out, th("frame-out"))]
        sig = layered_stress(lay_out, out_loads, footbox)
        add("Drive frame", "outer skin in-plane (lip reverse, O2 share, the yoke)", case,
            pk(sig), "bend")
        b, sh = bore_multi(lay_out, lip, lip_load * lam_out)
        add("Drive frame", "outer skin lip bore bearing", case, pk(b), "bear")
        add("Drive frame", "outer skin lip bore shear-out", case, pk(sh), "shear")
        b, sh = bore_multi(lay_out, o2, -st["fO2"] * s_frame)
        add("Drive frame", "outer skin O2 bore bearing", case, pk(b), "bear")
        add("Drive frame", "outer skin O2 bore shear-out", case, pk(sh), "shear")
        if case == "jam":
            col = pk(lip_load) * lam_in
            pcr = math.pi ** 2 * E * (80 * th("frame-in") ** 3 / 12) / 140.0 ** 2
            out.append(ft.Check("Drive frame", "inner skin buckling between connectors "
                                "(140 mm, N)", case, col, pcr))
        # -- plain tower: two single skins
        tower = P["tower"].poly
        ti, to = zmid("tower_in"), zmid("tower_out")
        lam_t, _ = zshare(-ti, -to, z_rib)
        sig = layered_stress([(tower, T)], [ft.Load(lip, -st["lip_idle"] * lam_t)], footbox)
        add("Plain tower", f"inner skin in-plane ({lam_t:.2f} x the lip load)", case, pk(sig),
            "bend")
        b, sh = bore_multi([(tower, T)], lip, -st["lip_idle"] * lam_t)
        add("Plain tower", "inner skin lip bore bearing (1 ply)", case, pk(b), "bear")
        add("Plain tower", "inner skin lip bore shear-out", case, pk(sh), "shear")
        # -- saddles and tenons
        p_bottle = pk(st["torque"]) / 573.0 if case == "jam" else 0.0
        r_rear = 93.4 + p_bottle * (573 - 61) / (440 - 61)
        depth = 18.0 + d["rear_deepen"]
        add("Rear saddle", f"mid-span bending, {depth:g} mm under the apex (2 plies)", case,
            r_rear / 2 * (131 - 50) / (th("saddle-rear") * depth ** 2 / 6), "bend")
        if case == "work":
            add("Heel rest", "heel thrust 83 N out of plane (2 plies)", case,
                83.2 / 2 * (131 - 44.5) / (100 * th("heel-rest") ** 2 / 6), "bend")
        else:
            add("Heel rest", "heel-end block in plane, 262 mm span", case,
                p_bottle * 262 / 4 / (th("heel-rest") * 100 ** 2 / 6), "bend")
        add("Neck blade", "front reaction (x3 handling momentary), 9 mm under the drain "
            "(3 plies)", case, (15.7 if case == "work" else 3 * 15.7) / 2 * 110
            / (th("saddle-neck") * 9 ** 2 / 6), "bend")
        add("Seat tenon", "tusk tenon bearing on the rib plies (6.4 x 9.6)", case,
            r_rear / 2 / (th("saddle-rear") * t_rib), "bear")
        add("Seat tenon", "tenon root shear (26.5 x 6.4)", case,
            r_rear / 2 / (d["tenon_h"] * th("saddle-rear")), "shear")
        # -- base
        wt = ft.WEIGHT
        if case == "work":
            h = d["runner_h"]
            _, y0, y1 = d["mortise"]
            inertia = T * (h ** 3 - (y1 - y0) ** 3) / 12
            add("Runner", "spans 274 mm end to sole, half the weight, one strip on edge "
                "(at a mortise)", case, wt / 2 * 274 * (h / 2) / inertia, "bend")
            add("Bridge", "80 N receiver: on the riser, not the bridges", case, 0.0, "bend")
        else:
            hb = d["bridge_h"] - d["notch"]
            add("Bridge", "half the tower roll moment at a notch (two bridges)", case,
                ft.LATERAL * 550 / 4 / (T * hb ** 2 / 6), "bend")
            add("Bridge", "roll moment as bearing in the mortise (3.2 x 28)", case,
                ft.LATERAL * 550 / 4 / 150 / (T * hb), "bear")
            for nm, gap_ in (("Drive frame", zo - zi), ("Plain tower", ti - to)):
                push = ft.LATERAL * 550 / abs(gap_)
                add(nm, f"sway moment as skin push-pull ({push:.0f} N) on two 1/4-20 foot "
                    "bolts", case, push / 2 / (2 * SCREW * T), "bear")
                skin_t = th("frame-out") if nm == "Drive frame" else T
                worst = 0.0
                poly = f_out if nm == "Drive frame" else tower
                for y in np.arange(70, 520, 10):
                    segs = ft._sections(poly, "y", y)
                    if len(segs):
                        width = float((segs[:, 1] - segs[:, 0]).sum())
                        lever = (abs(gap_) + skin_t) / 2
                        inertia = 2 * (width * skin_t ** 3 / 12 + width * skin_t * lever ** 2)
                        worst = max(worst, ft.LATERAL * (550 - y) * (lever + skin_t / 2)
                                    / inertia)
                add(nm, "sway: 50 N sideways at the lip, spaced pair", case, worst, "bend")
    return out


def min_sf(cs, case="jam"):
    out: dict[str, float] = {}
    for c in cs:
        if c.case == case:
            out[c.part] = min(out.get(c.part, 99.0), c.sf)
    return out


# ---- nesting -----------------------------------------------------------------------------

RES = 1.0                   # raster mm per cell


@dataclass
class Placed:
    key: str
    index: int
    poly: Polygon            # in bed coordinates, mm


@dataclass
class Bed:
    sheet: str
    placed: list = field(default_factory=list)

    @property
    def bounds(self):
        return unary_union([p.poly for p in self.placed]).bounds

    @property
    def size(self):
        x0, y0, x1, y1 = self.bounds
        return x1 - x0, y1 - y0

    @property
    def cut_mm(self):
        return sum(cut_length(p.poly) for p in self.placed)


def _mask(poly, pad):
    from PIL import Image, ImageDraw
    p = poly.buffer(pad, quad_segs=4)
    x0, y0, x1, y1 = p.bounds
    w, h = math.ceil((x1 - x0) / RES) + 1, math.ceil((y1 - y0) / RES) + 1
    img = Image.new("1", (w, h), 0)
    ImageDraw.Draw(img).polygon([((x - x0) / RES, (y - y0) / RES) for x, y in p.exterior.coords],
                                fill=1)
    return np.array(img, dtype=np.float32), (x0, y0)


def _orientations(poly):
    """Quarter turns of the part turned to its least box, each also flipped
    (a flat part cut face down is the same part)."""
    out = []
    for base in (ft.rot_min(poly),):
        for mirror in (False, True):
            q = scale(base, -1, 1, origin=(0, 0)) if mirror else base
            for ang in (0, 90, 180, 270):
                r = rotate(q, ang, origin=(0, 0))
                out.append(translate(r, -r.bounds[0], -r.bounds[1]))
    uniq = []
    for r in out:
        if not any(r.symmetric_difference(u).area < 1.0 for u in uniq):
            uniq.append(r)
    return uniq


ORDERS = {
    "box": lambda poly: -box(*poly.bounds).area,
    "long": lambda poly: -max(ft.bbox_wh(ft.rot_min(poly))),
    "area": lambda poly: -poly.area,
    "strips": lambda poly: -(1e9 * (max(ft.bbox_wh(ft.rot_min(poly))) > 650)
                             + box(*poly.bounds).area),   # bed-long strips first
}


def nest(items, sheet, bed=BED, order="box"):
    """Bottom-left raster nesting into as few beds as needed, packing toward x = 0 so the
    last bed is as short as it can be (Ponoko prices each file's bounding box)."""
    from scipy.signal import fftconvolve
    H, W = int(bed[1] / RES), int(bed[0] / RES)
    pieces = [(p.key, i, p.poly) for p in items for i in range(p.qty)]
    pieces.sort(key=lambda t: ORDERS[order](t[2]))
    beds: list[tuple[Bed, np.ndarray]] = []
    cache_o = {}
    for key, i, poly in pieces:
        if key not in cache_o:
            cache_o[key] = [(o, *_mask(o, GAP / 2 + RES / 2)) for o in _orientations(poly)]
        placed = False
        for b, occ in [*beds, (None, None)]:
            if b is None:
                b, occ = Bed(sheet), np.zeros((H, W), np.float32)
                beds.append((b, occ))
            best = None
            for o, m, (ox, oy) in cache_o[key]:
                h, w = m.shape
                if h > H or w > W:
                    continue
                hit = fftconvolve(occ, m[::-1, ::-1], mode="valid")
                ok = np.argwhere(hit < 0.5)
                if not len(ok):
                    continue
                score = (ok[:, 1] + w) * 4 + ok[:, 0] / H
                j = int(np.argmin(score))
                cand = (float(score[j]), int(ok[j, 0]), int(ok[j, 1]), o, m, ox, oy)
                if best is None or cand[0] < best[0]:
                    best = cand
            if best is None:
                if not b.placed:
                    raise ValueError(f"{key} does not fit the bed")
                continue
            _, r, c, o, m, ox, oy = best
            occ[r:r + m.shape[0], c:c + m.shape[1]] += m
            b.placed.append(Placed(key, i, translate(o, c * RES - ox, r * RES - oy)))
            placed = True
            break
        assert placed
    out = []
    for b, _ in beds:
        x0, y0, _, _ = b.bounds
        b.placed = [Placed(p.key, p.index, translate(p.poly, -x0, -y0)) for p in b.placed]
        out.append(b)
    return out


def nest_all(ps=None, orders=("box",)):
    """Each sheet nested in every order given; the cheapest set of files is kept."""
    ps = parts() if ps is None else ps
    beds = []
    for sheet in sorted({p.sheet for p in ps}):
        mine = [p for p in ps if p.sheet == sheet]
        tries = [nest(mine, sheet, order=o) for o in orders]
        beds += min(tries, key=lambda bs: cart_price([(b.sheet, *b.size, b.cut_mm)
                                                     for b in bs])["usd"])
    return beds


def bed_faults(b):
    """Anything outside the bed or nearer another part than 1.5 mm."""
    out = []
    w, h = b.size
    if w > BED[0] + 1e-6 or h > BED[1] + 1e-6:
        out.append(f"bed {w:.1f} x {h:.1f}")
    tree = shapely.STRtree([p.poly for p in b.placed])
    for i, p in enumerate(b.placed):
        out += [f"{p.key}#{p.index} near {b.placed[j].key}#{b.placed[j].index}"
                for j in tree.query(p.poly.buffer(1.5))
                if j > i and p.poly.distance(b.placed[j].poly) < 1.5]
    return out


def price(beds):
    files = [(b.sheet, *b.size, b.cut_mm) for b in beds]
    return cart_price(files) | {"files": [
        {"sheet": s, "w_mm": round(w, 1), "h_mm": round(h, 1), "cut_m": round(c / 1000, 2),
         "line_usd": round(line_price(s, w, h, c), 2)} for s, w, h, c in files]}


# ---- iterations, bought parts, outputs -----------------------------------------------------

# Each step on Ponoko's law (cart fit, USD before shipping) and the least jam safety factor
# after it, as run during the design.
LOG = [
    ("First list: frames and towers as spaced pairs (frame skins 2 x 3.2), on-edge runners "
     "and bridges, 2-ply ribs with nose doublers, 4-ply link and bell, swivel and case as "
     "boxes of 4-ply side plates, a mount and webs tying the drive plate to the frame "
     "(7 birch beds + acrylic)", 321.53, 0.61),
    ("Checks met: frame column widened to 120 mm (the inner skin takes 2.1 x the lip "
     "load by the lever rule), drive plate's O2 nose r46, guard standoffs moved off the O2 "
     "ligament, rib 3 plies + 1 nose ply (free-edge buckling of a 2-ply rib, SF 1.18), "
     "rear saddle 24 mm deeper", 343.11, 1.50),
    ("Plain tower as a 60 mm post: fails in its own plane (SF 0.54), reverted to the "
     "braced post", 343.11, 1.50),
    ("Frame skins counted as the 2 plies each the checks use, and the inner skin's lip "
     "boss added", 363.43, 1.50),
    ("Paired 3.2 mm plies cut as one 6.2 mm ply where it is cheaper (frame skins, link, "
     "cheek, outer bell, drive plate, mount, rear saddle, heel rest, wheels, one rib ply): "
     "less material, more cutting time", 349.26, 1.49),
    ("Nesting: quarter turns of the drawn and least-box orientations, flipped, three "
     "piece orders, the cheapest kept (the law's 8 files)", 349.26, 1.49),
]

# Live Ponoko guest quote of the eight bed files, 14 Dec 2026 (no account details given;
# delivery to Ponoko's IP default, Pittsburgh 15219: changing it to 15206 opens a full
# address form with name and phone, not filled). Each line matched line_price to the cent.
LIVE = {"lines_usd": 466.60, "multiple_part_discount_usd": -116.96, "subtotal_usd": 349.64,
        "ups_ground_usd": 30.58, "grand_total_usd": 379.24, "arrives": "Mon 28 Dec (3 day "
        "production + UPS Ground)", "zip": "15219"}

BOUGHT = [
    # what, qty, USD each (hardware store / McMaster list, estimates), why
    ("1/2 in bronze flange sleeve or 1/2 in washers to fill each pivot gap", 1, 6.00,
     "pivot gaps (washers ~0.15 each)"),
    ("1/4-20 x 2 in bolt, nut, washers (frame/tower foot through the runner)", 5, 0.60,
     "foot bolts"),
    ("1/4 in ID nylon spacer 9/16 in (between skin and runner)", 10, 0.45, "foot bolts"),
    ("1/4-20 x 2 in bolt + 1-1/4 in spacer (frame skins) / 1-1/2 in (tower)", 7, 1.40,
     "spacer bolts between the skins"),
    ("1/2 in steel spacer 3 in (O2 axle, bell to outer bell)", 1, 4.50, "as T12L's EMT"),
    ("1/2-13 x 5 in hex bolt, nylon nut (fork tie) + spacer", 1, 2.40, "as T12L"),
    ("1-1/2 in x 1/2 in fender washer, slotted into the swivel and case", 6, 0.35,
     "nut and thrust washers on plywood edges"),
    ("1/4-20 x 1-3/4 in bolt + 3/4 in nylon spacer (swivel and case tie bolts)", 4, 1.20,
     "box ties"),
    ("1/2-13 x 2-1/2 in bolts (four trunnion stubs), jam nut, 1-1/2 in fender washer", 4, 1.10,
     "stubs"),
    ("#8 x 1 in screws + 5/8 in nylon spacers (guard)", 3, 0.70, "guard standoffs"),
    ("1/8 in x 1 in cotter pins (tusk tenons)", 6, 0.10, "seat locks"),
    ("Titebond II 8 oz in place of 4 oz (laminates)", 1, 4.00, "glue"),
    ("Dropped from fork-basket.csv: six seat screws and barrel nuts, bridge knobs and tee "
     "nuts, runner locators", 1, -14.00, "tusk tenons and drop-in bridges"),
]

BENCH = [
    "Tusk tenons through the 9.4 mm rib with 1/8 in cotters: seat at each of the five "
    "stations, check play and the 2 mm pad fit.",
    "Swivel box: coupling nut clamped between the side plates by the tie bolts, the two "
    "slotted fender washers seated, 2 kN pull on a press or a lever rig (washer bending SF "
    "is set at 0.8 x 250 MPa).",
    "Lip pin on the spaced frame skins (lever rule, 2.1 x the lip load on the inner skin): "
    "pull test at 2.4 kN on a frame offcut pair with the 6.2 mm boss.",
    "Bridges dropped into the runner mortises: rock test with 50 N at the lip (roll).",
    "Laminate glue lines (6.2 + 3.2 rib, 4-ply bell): a cut test piece, no voids.",
    "Inner skin buckling between connectors (SF 1.49): keep every spacer bolt and shear web.",
]


def parts_rows(beds):
    where = {}
    for i, b in enumerate(beds, start=1):
        for p in b.placed:
            where.setdefault(p.key, []).append(i)
    rows = []
    for p in parts():
        w, h = ft.bbox_wh(ft.rot_min(p.poly))
        rows.append({"key": p.key, "part": p.desc, "group": p.group,
                     "sheet": SHEETS[p.sheet]["name"], "qty": p.qty,
                     "bbox_w_mm": round(w, 1), "bbox_h_mm": round(h, 1),
                     "area_cm2": round(p.poly.area / 100, 1),
                     "cut_cm": round(cut_length(p.poly) / 10, 1),
                     "holes": len(p.poly.interiors), "fits_bed": fits(p.poly),
                     "beds": " ".join(f"bed-{i:02}" for i in sorted(set(where.get(p.key, ()))))})
    return rows


def fits(poly):
    w, h = sorted(ft.bbox_wh(ft.rot_min(poly)))
    return w <= BED[1] and h <= BED[0]


def write_dxf(bed, path):
    """One closed LWPOLYLINE per ring on layer CUT, mm, no names or metadata."""
    from ezdxf.filemanagement import new
    doc = new("R2010", units=4)
    doc.layers.add("CUT", color=7)
    msp = doc.modelspace()
    for p in bed.placed:
        for ring in rings(p.poly):
            msp.add_lwpolyline([(round(x, 3), round(y, 3)) for x, y in list(ring.coords)[:-1]],
                               close=True, dxfattribs={"layer": "CUT"})
    doc.saveas(path)


def write_svg(bed, path):
    w, h = bed.size
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.1f}mm" height="{h:.1f}mm" '
           f'viewBox="0 0 {w:.1f} {h:.1f}">',
           f'<rect width="{w:.1f}" height="{h:.1f}" fill="#f6f1e7"/>']
    for p in bed.placed:
        d = " ".join("M " + " L ".join(f"{x:.2f},{h - y:.2f}" for x, y in ring.coords) + " Z"
                     for ring in rings(p.poly))
        out.append(f'<path d="{d}" fill="#d9c39a" fill-rule="evenodd" stroke="#7a4a1e" '
                   f'stroke-width="0.4"><title>{p.key}</title></path>')
        c = p.poly.representative_point()
        out.append(f'<text x="{c.x:.1f}" y="{h - c.y:.1f}" font-size="7" '
                   f'font-family="sans-serif" fill="#3b2a14">{p.key}</text>')
    out.append("</svg>")
    path.write_text("\n".join(out))


def group_costs(beds):
    """Each group's share of the law price: its bed area by its pieces' share of the net
    area on each sheet, its cutting minutes at the cart's rate (the fixed minutes apart)."""
    pr = price(beds)
    rate = _tier(pr["minutes"], RATE_TIERS) * PONOKO["markup"]
    by_sheet = {}
    for b in beds:
        a = b.size[0] * b.size[1]
        by_sheet.setdefault(b.sheet, [0.0, 0.0])[0] += a
    for p in parts():
        by_sheet[p.sheet][1] += p.qty * p.poly.area
    mat_rate = {}
    for s_, (bbox, net) in by_sheet.items():
        a = bbox / 100 * (1 + PONOKO["waste"])
        mat_rate[s_] = a * _tier(a, SHEETS[s_]["ppc"]) * PONOKO["markup"] / net
    out: dict[str, float] = {}
    for p in parts():
        usd = p.qty * (p.poly.area * mat_rate[p.sheet]
                       + cut_minutes(p.sheet, cut_length(p.poly)) * rate)
        out[p.group] = out.get(p.group, 0.0) + usd
    return {k: round(v, 1) for k, v in sorted(out.items(), key=lambda kv: -kv[1])}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    cs = checks()
    beds = nest_all(orders=tuple(ORDERS))
    faults = [x for b in beds for x in bed_faults(b)]
    if faults:
        raise ValueError(faults)
    for old in a.out.glob("bed-*.*"):
        old.unlink()
    for i, b in enumerate(beds, start=1):
        write_dxf(b, a.out / f"bed-{i:02}.dxf")
        write_svg(b, a.out / f"bed-{i:02}.svg")
    rows = parts_rows(beds)
    with (a.out / "parts.csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    pr = price(beds)
    with (a.out / "beds.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["file", "sheet", "w_mm", "h_mm", "pieces", "cut_m", "line_usd_alone"])
        for i, (b, fl) in enumerate(zip(beds, pr["files"], strict=True), start=1):
            w.writerow([f"bed-{i:02}.dxf", SHEETS[b.sheet]["name"], fl["w_mm"], fl["h_mm"],
                        len(b.placed), fl["cut_m"], fl["line_usd"]])
    sf = min_sf(cs, "jam")
    report = {
        "assumptions": ft.ASSUMPTIONS + ASSUMPTIONS,
        "pieces": sum(p.qty for p in parts()), "profiles": len(parts()),
        "beds": len(beds), "law": {k: v for k, v in pr.items() if k != "files"},
        "min_jam_sf": round(min(sf.values()), 2),
        "min_work_sf": round(min(c.sf for c in cs if c.case == "work"), 2),
        "weakest": sorted((round(x, 2), k) for k, x in sf.items())[:6],
        "per_part_jam": {k: round(x, 2) for k, x in sorted(sf.items())},
        "iterations": LOG, "live_quote": LIVE, "cost_by_group_usd": group_costs(beds),
        "net_area_cm2": {s_: round(sum(p.qty * p.poly.area for p in parts()
                                       if p.sheet == s_) / 100) for s_ in SHEETS},
        "cut_m": {s_: round(sum(b.cut_mm for b in beds if b.sheet == s_) / 1000, 1)
                  for s_ in SHEETS},
        "bought": BOUGHT,
        "bought_usd": round(sum(q * u for _, q, u, _ in BOUGHT), 2), "bench": BENCH,
        "checks": [c.__dict__ | {"sf": round(c.sf, 3)} for c in cs],
    }
    (a.out / "checks.json").write_text(json.dumps(report, indent=1, default=float))
    print(json.dumps({k: report[k] for k in ("pieces", "profiles", "beds", "law", "min_jam_sf",
                                             "min_work_sf", "weakest", "cost_by_group_usd",
                                             "net_area_cm2", "cut_m", "bought_usd")},
                     default=float))


if __name__ == "__main__":
    main()
