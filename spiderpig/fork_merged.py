"""Fork merged: arm A (One tool) with the council's structural fixes in real geometry.

Keep A's planar linkage, routed split blocks, one-tool base and seats. Change:

- **Outer drive plane closed.** Two identical shouldered ties (`TIE`), 160 mm apart, one
  above the screw and one below, replace A's butt-bonded thrust bridge. Each tie is a
  horizontal 12 mm plate whose tenons run through the four mounts and the frame (inner
  end) and through the cap and drive plate (outer end); the shoulders bear on the mount
  top and the cap. The mounts, cap, drive plate and frame grow a column at A to host
  them (`COLUMN`).
- **Fork block tenoned.** A's six-ply bonded block keeps its plies; its two outer plies
  carry through tenons into the cheek and lower bell and through the outer bell (`FORK`),
  so torque and shear reach the bell plates in bearing, not through edge bonds.
- **Arms.** The bell band is a 68 mm capsule with r36 eyes at O2 and K, the lower bell grown
  under it; the rib band's neck is 64 mm or more, the rib grown under it (`BANDS`). The
  link moves to z 170.6-206.6 so the X and K spans are under 40 mm (`JOURNALS`).
- **Outer thrust journal.** The cap and drive plate are bored at A as one 24 mm journal;
  the guard shoe grows over the bore as the outer pin's keeper (`PINS`, `shoe`).
- **Post.** The drive post is two plies from the foot to the lip, O2 bored 13 mm through
  both (no relief), and widened toward +x (`POST`).
- **Block plates.** Each clamp hole gets a square-neck pocket on its outer face, so a
  1/4-20 carriage bolt needs one wrench (`NECK`).
- **Base.** Runners keep A's slots and elevator pockets; the two bridges grow into
  outriggers with glued feet so the empty machine resists 50 N at the lip at SF 1.4
  (`BASE`, `tipping`).

`python -m spiderpig.fork_merged` writes build/fork/merged/parts/ (one DXF per profile,
parts.csv, geometry.json). Contract for the other modules: build/fork/merged/geometry.md.
"""
from __future__ import annotations

import argparse
import csv
import importlib
import json
import math
from dataclasses import dataclass, field
from functools import cache
from itertools import pairwise
from pathlib import Path
from typing import Any, cast

import numpy as np
from shapely import LineString, MultiPoint, Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_onetool as A
from spiderpig import fork_onetool_layout as L
from spiderpig import fork_thin as th

OUT = Path("build/fork/merged/parts")
T = 12.0
R_BONE = A.R_BONE
SCREW = th.SCREW_Z

# ---- planes ------------------------------------------------------------------------------

# z (mm) across the machine, drive side +z. A's table plus the members A placed by hand.
Z: dict[str, tuple[float, float]] = dict(
    A.Z,
    rib=(131.0, 143.0), rib_band=(143.0, 167.0), post_inner=(170.0, 182.0),
    doubler=(182.0, 194.0), link=(170.6, 206.6), bell_band=(210.0, 234.0),
    fork_block=(258.0, 322.0), shoe=(350.0, 362.0), shield=(362.0, 374.0),
    boss=(334.0, 346.0),
    rib_a=(-143.0, -131.0), tower_dbl=(-198.0, -186.0),
    rib_band_a=(-155.0, -143.0), tower_inner=(-174.0, -162.0))
# The plain lip as a journal pair (checks: not single shear on 12 mm at 43 mm offset): the
# plain rib and a band, 24 mm; the tower and an inner ply, 24 mm; span 31, gap 7.
PLAIN_JOURNALS = {"tray": (-155.0, -131.0), "post": (-186.0, -162.0)}

# Journal z ranges of each pivot, per side, and the centre-to-centre spans they make.
JOURNALS: dict[str, dict[str, tuple[float, float]]] = {
    "lip": {"tray": (131.0, 167.0), "post": (170.0, 206.0)},
    "X": {"tray": (131.0, 167.0), "link": Z["link"]},
    "K": {"link": Z["link"], "bell": (210.0, 246.0)},
}
SPAN_MAX, GAP_MAX = 40.0, 4.0          # council: span 40 mm or less, gap 4 mm or less


def spans():
    """{pivot: (centre-to-centre span, wood gap between the two journals)} in mm."""
    out = {}
    for name, sides in JOURNALS.items():
        (a0, a1), (b0, b1) = sorted(sides.values())
        out[name] = (round((b0 + b1) / 2 - (a0 + a1) / 2, 2), round(b0 - a1, 2))
    return out


# Drive lip: the rib stack's outer face (131 + 3t) to the lip ring's inner face (206 - 3t):
# 63 - 5t mm, filled with one 1/2 in SAE washer chosen by thickness (`lip_stack`).
LIP = {"play_max": 0.5, "washer": (1.88, 3.07)}      # ASME B18.22.1 SAE 1/2: min, max


def lip_stack(t=T):
    """Gap (mm) between the rib stack and the post stack at the drive lip, and the washer
    thickness window that leaves 0.1 to 0.5 mm of play (select from the 36 SAE washers)."""
    gap = Z["frame"][1] - 3 * t - (Z["rib"][0] + 3 * t)
    lo, hi = gap - LIP["play_max"], gap - 0.1
    return {"gap": round(gap, 2), "washer_mm": (round(lo, 2), round(hi, 2)),
            "stocked": lo <= LIP["washer"][1] and hi >= LIP["washer"][0]}


# ---- the drive column and its two ties ---------------------------------------------------

# Every tie: a horizontal plate at y (lo, hi) world; its body x and tenon x; shoulders on
# the mount top (z 254) and the cap (z 326); tenons through z 194-254 and 326-350.
# The body overhangs the column so each shoulder keeps a >= 5 mm web beside its dog-bone
# relief (the router's corner fillet would otherwise stop it seating) and bears on the
# column face over the two pads clear of the relieved mortise.
TIE = {"y": ((28.0, 40.0), (193.0, 205.0)), "body": (205.0, 292.0),
       "tenon": (224.0, 272.0), "mortise": 13.0, "fit": 0.3,
       "inner": (Z["frame"][0], Z["mount"][1]), "span": (Z["mount"][1], Z["cap"][0]),
       "outer": (Z["cap"][0], Z["shoe"][1])}
TIE_SPACING_MIN = 160.0
# The column at A that mounts, cap, drive plate and frame grow to host the ties.
# The mounts, cap and plate are notched where the handwheel (fork_merged_drive, r48 at s
# 55-67 along the screw) sweeps past the column, 3 mm clear; the upper tie sits above it.
COLUMN = {"x": (208.0, 288.0), "y": (13.0, 211.5), "r": 6.0, "notch": (279.5, 138.0, 186.0)}


def tie_centres():
    return [(sum(TIE["tenon"]) / 2, sum(y) / 2) for y in TIE["y"]]


def tie_mortises():
    """The two tie mortises in world xy (frame, mounts, cap, drive plate)."""
    w = TIE["tenon"][1] - TIE["tenon"][0] + TIE["fit"]
    return [th.dog_rect(x, y, w, TIE["mortise"], r=R_BONE) for x, y in tie_centres()]


def column(notched=True):
    x0, x1 = COLUMN["x"]
    y0, y1 = COLUMN["y"]
    r = COLUMN["r"]
    body = box(x0, y0, x1, y1).buffer(-r).buffer(r)
    if notched:
        nx, ny0, ny1 = COLUMN["notch"]
        body = th._one(body.difference(box(nx, ny0, nx + 100.0, ny1).buffer(r)
                                       .buffer(-r)).buffer(-r).buffer(r))
    return body


def tie():
    """One tie in (x, z) world: body between the shoulders, a tenon each end."""
    (b0, b1), (t0, t1) = TIE["body"], TIE["tenon"]
    s0, s1 = TIE["span"]
    body = box(b0, s0, b1, s1)
    tenon = box(t0, TIE["inner"][0], t1, TIE["outer"][1])
    d = R_BONE / math.sqrt(2)
    relief = [Point(x + sx * d, z + sz * d).buffer(R_BONE)
              for x, sx in ((t0, -1), (t1, 1)) for z, sz in ((s0, 1), (s1, -1))]
    return th._one(unary_union([body, tenon]).difference(unary_union(relief)))


# ---- the fork block ----------------------------------------------------------------------

# Six plies 64 (z) x `broad` stacked along the radial pad axis (A's angle, broadened from
# A's 72 mm, moved `drop` mm toward N so the outer double tenon's mortise clears the lower
# bell's O2-K arm root; the screw then passes 3.5 mm from the block); plies 0-1 and 4-5
# carry tenons each end (two 24 mm double tenons, 48 mm apart), `w` wide, through the
# cheek and lower bell (24 mm) and the outer bell (12).
FORK = {"plies": 6, "tenon_plies": (0, 1, 4, 5), "drop": 12.0, "broad": 88.0, "w": 56.0,
        "land": 7.0,
        "fit": 0.3, "mortise_per_ply": 13.0,      # A's rule: 12.0-12.7 mm sheet per ply
        "inner": (Z["bell"][0], Z["cheek"][1]),
        "outer": (Z["outer_bell"][0], Z["outer_bell"][1])}
PAD_T = FORK["plies"] * T


def pad(poly):
    """Pad frame (broad along x, plies stacked along y) into the bell frame: A's pad,
    moved `drop` mm away from O2 (toward N) so the outer double tenon clears the arm root."""
    return L.pad(translate(poly, 0.0, -FORK["drop"]))


def fork_box():
    return box(-FORK["broad"] / 2, -PAD_T / 2, FORK["broad"] / 2, PAD_T / 2)


def fork_ply(tenoned):
    """One block ply in (z from the cheek face, broad from its edge): 64 x `broad`, tenons
    in z on the tenoned plies (A's `box(0, 0, 64, PAD_W)` frame)."""
    body = box(0, 0, Z["fork_block"][1] - Z["fork_block"][0], FORK["broad"])
    if not tenoned:
        return body
    lo = FORK["inner"][0] - Z["fork_block"][0]
    hi = FORK["outer"][1] - Z["fork_block"][0]
    w0, w1 = FORK["broad"] / 2 - FORK["w"] / 2, FORK["broad"] / 2 + FORK["w"] / 2
    s0, s1 = 0.0, Z["fork_block"][1] - Z["fork_block"][0]
    d = R_BONE / math.sqrt(2)
    relief = [Point(z + sz * d, w + sw * d).buffer(R_BONE)
              for z, sz in ((s0, 1), (s1, -1)) for w, sw in ((w0, -1), (w1, 1))]
    return th._one(unary_union([body, box(lo, w0, hi, w1)]).difference(unary_union(relief)))


def tenon_groups():
    """Runs of adjacent tenoned plies: each run is one mortise."""
    runs: list[list[int]] = []
    for i in FORK["tenon_plies"]:
        if runs and runs[-1][-1] == i - 1:
            runs[-1].append(i)
        else:
            runs.append([i])
    return runs


def fork_mortises():
    """The block's tenon mortises in the bell frame (cheek, lower bell, outer bell)."""
    w = FORK["w"] + FORK["fit"]
    out = []
    for run in tenon_groups():
        y0 = -PAD_T / 2 + run[0] * T
        y1 = -PAD_T / 2 + (run[-1] + 1) * T
        out.append(pad(th.dog_rect(0.0, (y0 + y1) / 2, w, len(run) * FORK["mortise_per_ply"],
                                   r=R_BONE)))
    return out


def fork_land():
    return pad(fork_box().buffer(FORK["land"], join_style="round"))


# ---- arms --------------------------------------------------------------------------------

BANDS = {"bell_half": 34.0, "eye": 36.0, "rib_top": 70.0, "rib_floor": 7.0}


def bell_band():
    """O2 to K at full depth: a 68 mm capsule, r36 eyes, bored at both."""
    k = tuple(th.mech()["K_loc"])
    arm = f.join(f.capsule((0, 0), k, BANDS["bell_half"]), f.disc((0, 0), BANDS["eye"]),
                 f.disc(k, BANDS["eye"]), fillet=8)
    return th.finish_corners(f.holes(arm, (0, 0), k))


def rib_band():
    """Lip to X: r36 eyes, the neck between v 7 (clear of the neck seat washers) and v 70,
    with A's two park bores through the lip eye."""
    k = tuple(th.mech()["K_loc"])
    top, floor = BANDS["rib_top"], BANDS["rib_floor"]
    mid = Polygon([(0, 36), (30, top), (150, top), (185, 52), (176, -12), (80, floor),
                   (42, floor), (22, -23)])
    arm = f.join(f.disc((0, 0), BANDS["eye"]), mid, f.disc(k, BANDS["eye"]), fillet=10)
    arm = f.holes(arm, (0, 0), k)
    for angle in (0, -50):
        arm = arm.difference(rotate(Point(0, -th.PARK_PIN["r"]).buffer(3.4), angle,
                                    origin=(0, 0)))
    return th.finish_corners(arm)


def neck_width(band, start=40.0, stop=140.0):
    """Least width of the rib band across its lip-X axis between u start and stop."""
    k = np.asarray(th.mech()["K_loc"])
    u = k / np.linalg.norm(k)
    n = np.array([-u[1], u[0]])
    best = 1e9
    for s in np.arange(start, stop, 2.0):
        c = u * s
        cut = band.intersection(LineString([c - 200 * n, c + 200 * n]))
        best = min(best, cut.length)
    return float(best)


# ---- post --------------------------------------------------------------------------------

# The drive frame's tabs into the drive runner: A's two, lengthened to 60 mm, and a third.
FRAME_TABS = ((-70.0, -10.0), (90.0, 150.0), (210.0, 270.0))


def frame_tabs(poly):
    """`fork_thin.frame_tabs` on `FRAME_TABS`: tabs from the foot (y 12) into the runner."""
    bottom = poly.bounds[1]
    tabs = [box(x0, bottom - 11.5, x1, bottom + 0.5) for x0, x1 in FRAME_TABS]
    relief = [Point(x + sx * th.R_TOOL / math.sqrt(2), bottom + th.R_TOOL / math.sqrt(2))
              .buffer(th.R_TOOL) for (x0, x1) in FRAME_TABS for x, sx in ((x0, -1), (x1, 1))]
    return th._one(unary_union([poly, *tabs]).difference(unary_union(relief)))


def runner_tab_slots(rail):
    """The drive runner's slots for every frame tab (A cut two; the third is added)."""
    zf = Z["frame"]
    slots = [th.dog_rect((x0 + x1) / 2, sum(zf) / 2, x1 - x0 + 0.5, zf[1] - zf[0] + 0.5)
             for x0, x1 in FRAME_TABS]
    return f.orient_polygons(rail.difference(unary_union(slots)))


def tower_inner(tower):
    """Plain post inner ply (z -174..-162) from y 300 (the tower doubler's top) to the lip:
    the tower's outline and its holes there (the screw window, the drive owner's slots),
    the lip bored; glued along its length and held by the lip axle."""
    region = Polygon(tower.exterior).intersection(box(-1e4, 300.0, 1e4, 1e4))
    body = th._one(region.buffer(-4).buffer(4))
    holes = [r for r in tower.interiors if Polygon(body.exterior).contains(Polygon(r))]
    return f.orient_polygons(Polygon(body.exterior, holes))


def rib_band_a(rib_a):
    """The plain rib's band (z -155..-143): the rib band without the X bore, with rib-a's
    holes inside it (the drive owner's key slot, if any)."""
    band = cast(Polygon, f.holes(Polygon(rib_band().exterior), (0.0, 0.0)))
    holes = [r for r in rib_a.interiors
             if band.contains(Polygon(r)) and Polygon(r).distance(Point(0, 0)) > 1.0]
    return f.orient_polygons(Polygon(band.exterior, [*list(band.interiors), *holes]))

POST = {"right": 45.0, "y": (140.0, 525.0), "dbl_x": (-70.0, 45.0), "dbl_y": (14.0, 600.0),
        "park_clear": 8.0}


# Two 1/4-20 carriage bolts along z through the column (frame, mounts, gap, cap, plate,
# shoe: 168 mm of wood), staggered: they hold the ties' shoulders in compression and the
# mounts against peel. Square neck in a pocket on the shoe's outer face; fender and nylon
# lock nut on the frame's inner face.
COLUMN_BOLTS = ((273.0, 60.0), (262.0, 170.0))     # heads clear of the shield (x <= 250)
COLUMN_BOLT_HOLE = 7.0


def column_bolt_holes():
    return [f.disc(c, COLUMN_BOLT_HOLE / 2) for c in COLUMN_BOLTS]


def column_bolt_necks():
    reach = NECK["flat"] / 2
    return [A.Pocket(f.capsule((x, y - reach), (x, y + reach), NECK["w"] / 2), NECK["depth"],
                     "outer", "column bolt square neck") for x, y in COLUMN_BOLTS]


def grow_frame(frame):
    """The drive frame: the post widened to x 45 between y 140 and 525, the column at A,
    the two tie mortises; holes kept."""
    lo, hi = POST["y"]
    body = f.join(Polygon(frame.exterior), box(-20, lo, POST["right"], hi),
                  column(notched=False), fillet=12)
    body = cast(Polygon, body.intersection(box(-1e4, frame.bounds[1], 1e4, 1e4)))
    out = Polygon(th._one(body).exterior, list(frame.interiors))
    return f.orient_polygons(out.difference(unary_union(tie_mortises()
                                                        + column_bolt_holes())))


O2_CLEAR = 16.0     # the post inner ply's O2 hole: clearance, so the O2 pin bears 182-206


def post_inner(dbl):
    """Third post ply (z 170-182), foot to lip: the doubler's outline, bored at the lip
    (bearing) and cleared at O2 (the O2 pin bears only in the doubler and frame, nearer the
    bell: less bending). The lower end clears the bridge by 3 mm."""
    o2 = th.mech()["O2"]
    body = Polygon(dbl.exterior).intersection(box(-1e4, 27.0, 1e4, 1e4))
    body = th._one(body.buffer(-6).buffer(6))
    out = Polygon(body.exterior, [r for r in dbl.interiors
                                  if Polygon(body.exterior).contains(Polygon(r))
                                  and Polygon(r).distance(Point(o2)) > 1.0])
    return f.orient_polygons(f.holes(out, tuple(o2), r=O2_CLEAR / 2))


def doubler(frame):
    """Second ply of the drive post (z 182-194), foot to lip: the frame's outline over the
    post, the O2 and lip bores at 13 mm, the park pin holes cleared at 16 mm."""
    g = th.mech()
    x0, x1 = POST["dbl_x"]
    y0, y1 = POST["dbl_y"]
    region = Polygon(frame.exterior).intersection(box(x0, y0, x1, y1))
    dbl = th._one(region.buffer(-2).buffer(2))
    dbl = Polygon(dbl.exterior)
    bores = [tuple(g["O2"]), th.LIP_XY]
    for b in bores:       # the frame's own bore at each axle (13 mm, or a sleeve's bore)
        own = [Polygon(r) for r in frame.interiors if Polygon(r).contains(Point(b))]
        dbl = dbl.difference(own[0] if own else f.disc(b, 6.5))
    park = [Polygon(r).centroid for r in frame.interiors
            if Polygon(r).area < 100 and all(Polygon(r).centroid.distance(Point(b)) > 3
                                              for b in bores)]
    park = [p for p in park if Polygon(cast(Polygon, dbl).exterior).contains(p)]
    if park:
        dbl = f.holes(dbl, *[(p.x, p.y) for p in park], r=POST["park_clear"])
    return f.orient_polygons(th._one(dbl))


# ---- drive blocks, pins, keeper ----------------------------------------------------------

# A's pins with deeper seats: the outer thrust pin through the 24 mm cap + plate journal to
# the keeper (the shoe's inner face, z 350); the inner thrust pin 3 in from a 6.35 mm blind
# pocket in the frame (18.9 mm in the block). Hardened stock 1/2 in dowel pins (WDS), three
# lengths: 1-1/4, 1-1/2 (two), 3 in.
FRAME_POCKET = 6.35
# The inner swivel pin runs through the cheek into a 7 mm blind pocket in the lower bell
# (19 mm seat, the cheek's bond no longer the only path); 1-1/4 in, as 1-1/2 in would leave a
# 3 mm wall between its channel stop and the nut window.
PINS: dict[str, tuple[str, str, float, float, str]] = dict(
    A.PINS, **{"thrust-out": ("thrust", "out", 1.5, Z["shoe"][0],
                              "guard shoe face (keeper) over the 24 mm cap + plate journal"),
               "swivel-in": ("swivel", "in", 1.25, Z["bell"][1] - A.POCKET,
                             "7 mm blind pocket in the lower bell, through the cheek"),
               "swivel-out": ("swivel", "out", 1.5, Z["boss"][0] + A.POCKET,
                              "7 mm blind pocket in the outer bell boss, through the outer "
                              "bell (on the nut flat inside)"),
               "thrust-in": ("thrust", "in", 3.0, Z["frame"][1] - FRAME_POCKET,
                             "6.35 mm blind pocket in the frame at A, through the four "
                             "mount bores")})
# The outer swivel pin's seat: a boss glued on the outer bell round N, bored by the pin.
BOSS_R = 20.0
BELL_POCKET_FACE = "outer +z (toward the swivel)"
PIN_SPEC = "hardened and ground 1/2 in dowel pin, stock length"
THRUST_OUT_PLAY = 0.45
# 1/4-20 carriage bolt (ASME B18.5) square neck: 0.260 in across flats, 0.156 in deep.
# Clamp holes (s, z) and the axis each neck pocket runs along: the swivel's move 2 mm in
# along s so its pocket keeps a 5 mm wall to the plate's end.
NECK = {"w": 7.3, "flat": 6.6, "depth": 5.0,
        "holes": {"swivel": ((24.0, 18.0), "s"), "thrust": ((16.35, 18.0), "z")}}
# Thrust holes stay at A's s 16.35: 0.8 mm in would leave 4.6 mm to the 3 in pin channel's
# dog-bone. A 1/4 SAE washer (0.625 in OD) on the nut ends at s 24.3, clear of the 1/2 x 2 in
# fender at the block's end face (s 25); a USS washer (0.734 in) would not be.


def pin_stack(name):
    """A's `pin_stack` on this module's pins: (lo, hi, length, engage, stop)."""
    block, side, inches, stop_z, _ = PINS[name]
    length = inches * 25.4
    play = THRUST_OUT_PLAY if name == "thrust-out" else A.END_PLAY
    b = A.BLOCKS[block]
    edge = SCREW + (b["z"][0] if side == "in" else b["z"][1])
    if side == "in":
        lo, hi = stop_z, stop_z + length
        engage, stop = hi - edge, SCREW - (hi + A.END_PLAY)
    else:
        lo, hi = stop_z - length, stop_z
        engage, stop = edge - lo, (lo - play) - SCREW
    return {"lo": lo, "hi": hi, "length": length, "engage": engage, "stop": stop}


def block_plate(kind):
    """(through profile, [Pocket]) of one block plate: A's plate with this module's pin
    stops and a square-neck pocket on the outer face at each clamp hole."""
    b = A.BLOCKS[kind]
    s, (z0, z1) = b["s"], b["z"]
    blank = box(-s, z0, s, z1)
    (hs, hz), axis = NECK["holes"][kind]
    through: list[Any] = [f.disc((sx * hs, sz * hz), A.CLAMP_HOLE / 2)
                          for sx in (-1, 1) for sz in (-1, 1)]
    if b["window"]:
        through.append(th.dog_rect(0.0, 0.0, *A.WINDOW, r=R_BONE))
    pockets = [A.Pocket(box(-s - 3, -A.CHANNEL["rod"] / 2, s + 3, A.CHANNEL["rod"] / 2),
                        A.POCKET, "mating", "rod channel")]
    for side, edge, sign in (("in", z0, -1), ("out", z1, 1)):
        into = b["stop"][side] == "nut"
        stop = A.NUT["af"] / 2 - 1.0 if into else pin_stack(f"{kind}-{side}")["stop"]
        pockets.append(A.Pocket(A._channel(stop, edge, sign, bones=not into), A.POCKET,
                                "mating", f"trunnion pin channel, {side}"))
    reach = (NECK["flat"] + NECK["w"]) / 2 - NECK["w"] / 2
    for sx in (-1, 1):
        for sz in (-1, 1):
            c = np.array((sx * hs, sz * hz))
            d = np.array((reach, 0.0) if axis == "s" else (0.0, reach))
            pockets.append(A.Pocket(f.capsule(tuple(c - d), tuple(c + d), NECK["w"] / 2),
                                    NECK["depth"], "outer", "carriage bolt square neck"))
    poly = A.finish(f.orient_polygons(blank.difference(unary_union(through))))
    return poly, pockets


def shoe():
    """The guard shoe grown over the column (z 350-362, world xy): A's counterhold jaws,
    solid over the A bore (the outer thrust pin's keeper), the third ply of the ties' outer
    sockets, the column bolts' necks on its outer face."""
    face = box(-68, -21, 68, 21).buffer(-8).buffer(8)
    big = th.rrect(-60, 0, 45, 19.45, 3.3)
    small = th.rrect(64, 0, 36, 11.45, 3.3)
    jaws = L.shoe_position(face.difference(big).difference(small))
    body = f.join(jaws, column(), f.disc(tuple(th.mech()["A"]), 24.0), fillet=8)
    body = Polygon(th._one(body).exterior, list(th._one(jaws).interiors))
    return f.orient_polygons(body.difference(unary_union(tie_mortises()
                                                         + column_bolt_holes())))


def mount():
    """Four mounts and the cap, one profile: A's r35 disc at A and the column (A's bridge
    tab, which the bell band's r36 eye would now sweep, is gone), A bored, two mortises."""
    a = tuple(th.mech()["A"])
    body = f.join(f.disc(a, 35.0), column(), fillet=6)
    body = Polygon(th._one(body).exterior)
    return f.orient_polygons(f.holes(body, a).difference(unary_union(
        tie_mortises() + column_bolt_holes())))


def drive_plate():
    """The outer drive plate: A's plate, the column, the O2 bore and now the A bore (the
    outer half of the 24 mm thrust journal), the tie mortises."""
    g = th.mech()
    body = f.join(Polygon(cast(Polygon, A.drive_plate()).exterior), column(), fillet=8)
    body = f.holes(Polygon(th._one(body).exterior), tuple(g["O2"]), tuple(g["A"]))
    return f.orient_polygons(body.difference(unary_union(tie_mortises()
                                                         + column_bolt_holes())))


# ---- base --------------------------------------------------------------------------------

# Two bridges (landing x -72, stretcher x 440) grown into outriggers: 64 mm wide across the
# runners (A's slots and wing washers), 44 mm beyond the drive runner; each end sits on a
# glued 12 mm foot so the bridge's underside stays coplanar with the runners.
BASE = {"bridge_x": (-72.0, 440.0), "bridge_w": 64.0, "arm_w": 44.0, "arm_from": 246.0,
        "z": (-266.0, 495.0), "foot": 17.5}
LATERAL_SF = 1.4


def bridge():
    """One bridge in (x, z): A's strip grown to `BASE['z']`, narrowed to `arm_w` on the
    drive outrigger, A's two open-ended screw slots kept at the runners."""
    x = BASE["bridge_x"][1]
    z0, z1 = BASE["z"]
    w, a = BASE["bridge_w"] / 2, BASE["arm_w"] / 2
    shape = f.join(box(x - w, z0, x + w, BASE["arm_from"]), box(x - a, z0, x + a, z1),
                   fillet=10).buffer(-12).buffer(12)
    for z, end in ((-130, -160), (151, 182)):
        shape = shape.difference(f.capsule((x, z), (x, end), 5.5))
    return f.orient_polygons(shape)


def foot():
    """A bridge-end foot in (x, z), glued under the bridge, flush with its end."""
    a = BASE["arm_w"] / 2
    return box(-a, 0, a, BASE["foot"]).buffer(-8).buffer(8)


def foot_spots():
    """(x, z0, z1) of each foot, world: both ends of both bridges."""
    z0, z1 = BASE["z"]
    return [(x, a, b) for x in BASE["bridge_x"]
            for a, b in ((z0, z0 + BASE["foot"]), (z1 - BASE["foot"], z1))]


# Each half stands alone during setup (steps 1-7, before the bridges), pinned at LEVEL or
# parked: it must stand on its runner tilted `STAND["deg"]` either way across z (CoG over
# the hull edge). The drive half's CoG sits outboard of A's runner (z 239 vs 230), so the
# drive runner flares outward at both ends; the plain runner flares a little too (the
# plain lip pair's plies raise the plain half's CoG).
FLARE = {"front_plain": -172.0, "front_drive": -211.0, "rear": (420.0, 492.0),
         "z": 320.0, "z_plain": -236.0, "fillet": 20.0}
STAND = {"deg": 10.0, "poses": (0, 50)}
DRIVE_HALF = {"runner-b", "frame-b", "frame-b-dbl", "post-inner", "thrust-mount", "tie",
              "drive-plate", "shoe", "shield", "rib-b", "rib-band", "link", "bell",
              "bell-boss",
              "bell-band", "cheek", "bell-outer", "fork-block", "fork-block-tenon",
              "swivel-plate", "thrust-plate", "wheel-small", "wheel-large"}
PLAIN_HALF = {"runner-a", "frame-a", "frame-a-dbl", "rib-a", "rib-band-a", "tower-inner"}


def flared(rail, z_out=None):
    """A runner with an outward lobe at each end reaching z `z_out` (holes and slots kept)."""
    z_out = FLARE["z"] if z_out is None else z_out
    z0, z1 = sorted((rail.bounds[1] if z_out > 0 else rail.bounds[3], z_out))
    # Carry the front tipping edge forward on the drive side only. Growing
    # both runners separates the nested halves in the LEVEL pack.
    front = FLARE["front_drive" if z_out > 0 else "front_plain"]
    lobes = [box(x0, z0, x1, z1).buffer(-24).buffer(24)
             for x0, x1 in ((front, -100.0), FLARE["rear"])]
    body = f.join(Polygon(rail.exterior), *lobes, fillet=FLARE["fillet"])
    return f.orient_polygons(Polygon(th._one(body).exterior, list(rail.interiors)))


# ---- the variant -------------------------------------------------------------------------

@dataclass
class MergedVariant(A.OnetoolVariant):
    arm: str = "merged"
    place: dict = field(default_factory=dict)   # extra placements: key -> callable(v)


# member -> profile keys re-derived from v.shapes by `profiles`
MEMBER_KEYS = {"frame": ("frame-b", "frame-b-dbl"), "tower": ("frame-a", "frame-a-dbl"),
               "rib": ("rib-b", "rib-a"), "bell": ("bell",), "bell_outer": ("bell-outer",),
               "cheek": ("cheek",), "Idle runner": ("runner-a",),
               "Drive runner": ("runner-b",)}


def _profile(v, key):
    return next((p for p in v.profiles if p.key == key), None)


def _set(v, key, part, poly, qty, after=None):
    """Replace a profile's outline (or add it, after `after`)."""
    p = _profile(v, key)
    poly = A.finish(f.orient_polygons(poly))
    if p is None:
        p = th.Profile(key, part, poly, qty)
        keys = [q.key for q in v.profiles]
        at = keys.index(after) + 1 if after in keys else len(keys)
        v.profiles.insert(at, p)
    else:
        p.part, p.poly, p.qty = part, poly, qty
    return p


def _drop(v, key):
    v.profiles[:] = [p for p in v.profiles if p.key != key]
    v.pockets.pop(key, None)


def structure(v):
    """Every structural edit on A's variant, in place."""
    g = th.mech()
    # Frame and post: column, ties, widened post, two plies foot to lip.
    v.shapes["frame"] = grow_frame(v.shapes["frame"])
    v.ply2["frame"] = doubler(v.shapes["frame"])
    _drop(v, "lip-ring")
    _set(v, "post-inner", "Drive post inner ply, lip to below O2 (held on both axles)",
         post_inner(v.ply2["frame"]), 1, after="frame-b-dbl")
    # Arms: bands at full depth, hosts grown under them.
    rb, bb = rib_band(), bell_band()
    rib = v.shapes["rib"]
    rib = Polygon(cast(Polygon, f.join(Polygon(rib.exterior), Polygon(rb.exterior),
                                       fillet=4)).exterior,
                  list(rib.interiors))
    v.shapes["rib"] = f.orient_polygons(rib)
    bell = v.shapes["bell"]
    bell = Polygon(cast(Polygon, f.join(Polygon(bell.exterior), Polygon(bb.exterior),
                                        fork_land(), fillet=4)).exterior,
                   list(bell.interiors))
    v.shapes["bell"] = f.orient_polygons(bell.difference(unary_union(fork_mortises())))
    for member in ("cheek", "bell_outer"):
        s = v.shapes[member]
        s = Polygon(cast(Polygon, f.join(Polygon(s.exterior), fork_land(),
                                         fillet=4)).exterior, list(s.interiors))
        v.shapes[member] = f.orient_polygons(s.difference(unary_union(fork_mortises())))
    _set(v, "rib-band", "Rib band, lip to X (two plies, 64 mm neck)", rb, 2)
    _set(v, "bell-band", "Bell band, O2 to K (two plies, 68 mm, r36 eyes)", bb, 2)
    # Fork block: plain plies and the double-tenoned ones.
    _set(v, "fork-block", "Fork block ply, plain (bonded face to face)", fork_ply(False),
         FORK["plies"] - len(FORK["tenon_plies"]))
    _set(v, "fork-block-tenon", "Fork block ply, tenoned through both bell plates",
         fork_ply(True), len(FORK["tenon_plies"]), after="fork-block")
    # Thrust side: ties, mounts/cap, drive plate, keeper.
    _drop(v, "thrust-bridge")
    _set(v, "thrust-mount", "Thrust mount and cap, one profile (4 mounts + cap): A bore, "
         "column, two tie mortises", mount(), 5)
    _set(v, "tie", "Drive tie, shouldered and through-tenoned both ends (upper, lower)",
         tie(), len(TIE["y"]), after="thrust-mount")
    _set(v, "drive-plate", "Outer drive plate: O2 and A bores (24 mm outer thrust journal "
         "with the cap), column, tie mortises, column bolts", drive_plate(), 1)
    v.pockets["drive-plate"] = []
    v.pockets["frame-b"] = [A.Pocket(f.disc(tuple(g["A"]), A.CHANNEL["pin"] / 2),
                                     FRAME_POCKET, "outer +z (toward the mounts)",
                                     "inner thrust pin, blind")]
    n_loc = tuple(g["N_loc"])
    v.pockets["bell"] = [A.Pocket(f.disc(n_loc, A.CHANNEL["pin"] / 2), A.POCKET,
                                  BELL_POCKET_FACE, "inner swivel pin, blind")]
    _set(v, "shoe", "Guard shoe over the column: counterhold jaws, keeper over the A "
         "bore, tie mortises, column bolt necks", shoe(), 1)
    v.pockets["shoe"] = column_bolt_necks()
    ob = v.shapes["bell_outer"]
    v.shapes["bell_outer"] = f.orient_polygons(f.holes(ob, tuple(g["N_loc"]),
                                                       r=A.CHANNEL["pin"] / 2))
    v.pockets["bell-outer"] = []
    _set(v, "bell-boss", "Outer bell boss round N (outer swivel pin's blind seat)",
         f.disc(tuple(g["N_loc"]), BOSS_R), 1, after="bell-outer")
    v.pockets["bell-boss"] = [A.Pocket(f.disc(tuple(g["N_loc"]), A.CHANNEL["pin"] / 2),
                                       A.POCKET, "toward the swivel",
                                       "outer swivel pin, blind")]
    # Blocks: pin stops for the new outer thrust pin, carriage-bolt neck pockets.
    for kind in A.BLOCKS:
        poly, pockets = block_plate(kind)
        p = _set(v, f"{kind}-plate", cast(th.Profile, _profile(v, f"{kind}-plate")).part,
                 poly, 2)
        v.pockets[p.key] = pockets
    # Base: the drive runner flared for standing alone, outrigger bridges with feet.
    v.shapes["Drive runner"] = runner_tab_slots(flared(v.shapes["Drive runner"]))
    v.shapes["Idle runner"] = flared(v.shapes["Idle runner"], FLARE["z_plain"])
    _set(v, "bridge", "Base bridge and outrigger (landing and stretcher alike)", bridge(), 2)
    _set(v, "bridge-foot", "Outrigger foot, glued under each bridge end", foot(), 4,
         after="bridge")
    v.dims["checks"] = checks_dims(v)
    v.dims["merged"] = {"spans": spans(), "lip": lip_stack(v.t), "tie": TIE, "fork": FORK,
                        "bands": BANDS, "post": POST, "base": BASE, "g_A": g["A"].tolist()}


def profiles(v):
    """Re-derive the member profiles from `v.shapes` / `v.ply2` (A's `profiles` for those
    keys), leaving every other profile as it is. Returns `v.profiles`."""
    k = tuple(th.mech()["K_loc"])
    rib = v.shapes["rib"]
    v.ply2["frame"] = doubler(v.shapes["frame"])
    derived = {
        "post-inner": post_inner(v.ply2["frame"]),
        "frame-b": frame_tabs(v.shapes["frame"]),
        "frame-b-dbl": v.ply2["frame"],
        "frame-a": th.frame_tabs(v.shapes["tower"], "tower"),
        "frame-a-dbl": v.ply2["tower"],
        "rib-b": rib,
        "rib-a": Polygon(rib.exterior, [r for r in rib.interiors
                                         if Polygon(r).distance(Point(k)) > 1]),
        "bell": v.shapes["bell"], "bell-outer": v.shapes["bell_outer"],
        "cheek": v.shapes["cheek"], "runner-a": v.shapes["Idle runner"],
        "runner-b": v.shapes["Drive runner"],
    }
    for p in v.profiles:
        if p.key in derived and not derived[p.key].is_empty:
            p.poly = A.finish(f.orient_polygons(derived[p.key]))
    rib_a = _profile(v, "rib-a")
    _set(v, "tower-inner", "Plain post inner ply, y 300 to the lip (plain lip journal pair)",
         tower_inner(v.shapes["tower"]), 1, after="frame-a-dbl")
    if rib_a is not None:
        _set(v, "rib-band-a", "Plain rib band, lip to X (plain lip journal pair)",
             rib_band_a(rib_a.poly), 1, after="rib-band")
    from spiderpig import fork_merged_lip
    fork_merged_lip.apply(v)
    return v.profiles


def checks_dims(v):
    """What `fork_merged_checks` reads (build/fork/merged/checks.md)."""
    g = th.mech()
    trun = {}
    for name in PINS:
        st = pin_stack(name)
        block, side, _, stop_z, _ = PINS[name]
        b = A.BLOCKS[block]
        edge = SCREW + (b["z"][0] if side == "in" else b["z"][1])
        lever = {"swivel-in": (stop_z, Z["cheek"][1]),
                 "swivel-out": (Z["outer_bell"][0], stop_z),
                 "thrust-in": (stop_z, Z["mount"][1]),
                 "thrust-out": (Z["cap"][0], Z["plate"][1])}[name]
        blk = (edge, st["hi"]) if side == "in" else (st["lo"], edge)
        trun[name] = {"lever": lever, "block": blk, "d": A.PIN_D, "len": st["length"],
                      "spec": PIN_SPEC}
    ties = []
    for (y0, y1), name in zip(TIE["y"], ("lower", "upper"), strict=True):
        ties.append({"name": name, "at": (sum(TIE["body"]) / 2, (y0 + y1) / 2),
                     "angle": 0.0, "w": TIE["body"][1] - TIE["body"][0], "t": T,
                     "z": TIE["span"],
                     "tenon": {"x": sum(TIE["tenon"]) / 2,
                               "w": TIE["tenon"][1] - TIE["tenon"][0],
                               "len": TIE["outer"][1] - TIE["outer"][0],
                               "len_inner": TIE["inner"][1] - TIE["inner"][0],
                               "len_outer": TIE["outer"][1] - TIE["outer"][0],
                               "shoulder": True, "fit_mm": TIE["fit"]}})
    lip = lip_stack(v.t)
    return {
        "z": {"rib": JOURNALS["X"]["tray"], "link": Z["link"], "bell": JOURNALS["K"]["bell"],
              "post_lip": JOURNALS["lip"]["post"], "frame_o2": (Z["doubler"][0], Z["frame"][1]),
              "outer_bell_o2": Z["outer_bell"], "plate_o2": Z["plate"],
              "plain_rib": PLAIN_JOURNALS["tray"], "plain_post": PLAIN_JOURNALS["post"]},
        "trunnions": trun,
        "outer_thrust_seat": Z["plate"][1] - Z["cap"][0],
        "rib_band": rib_band(), "bell_band": bell_band(),
        "arm_plies": {"rib": 3, "bell": 3},
        "eye_r": {"lip": BANDS["eye"], "X": BANDS["eye"], "K": BANDS["eye"],
                  "O2": BANDS["eye"]},
        "fork_block": {"poly": pad(fork_box()),
                       "z": Z["fork_block"], "plies": "edge",
                       "tenons": [{"w": FORK["w"], "t": len(run) * T,
                                   "len": FORK["outer"][1] - FORK["outer"][0],
                                   "len_inner": FORK["inner"][1] - FORK["inner"][0],
                                   "len_outer": FORK["outer"][1] - FORK["outer"][0],
                                   "n": 1, "into": "both", "plies": run,
                                   "offset": -PAD_T / 2 + (run[0] + run[-1] + 1) * T / 2}
                                  for run in tenon_groups()]},
        "ties": ties,
        "pivots": {
            "lip": {"len_in": 4.5, "head_z": Z["rib"][0], "dir": 1, "grade": "G8",
                    "shank_d": 12.3},
            "plain_lip": {"len_in": 4.5, "head_z": Z["rib_a"][1], "dir": -1, "grade": "G8",
                          "shank_d": 12.3,
                          "note": "wood -186..-131 (55 mm, two journals of 24 and a 7 mm gap)"},
            "X": {"len_in": 4.5, "head_z": Z["rib"][0], "dir": 1, "grade": "G8",
                  "shank_d": 12.3},
            "K": {"len_in": 4.5, "head_z": Z["bell"][1], "dir": -1, "grade": "G8",
                  "shank_d": 12.3},
            "O2": {"len_in": 9.0, "head_z": Z["plate"][1], "dir": -1, "grade": "G8",
                   "shank_d": 12.5, "gauge_min": 12.5,
                   "note": "bears in the doubler + frame (182-206), the bell (210-246), the "
                           "outer bell and the plate; clears the post inner ply (16 mm); wood "
                           "grip 170-350; length and spacer are the hardware owner's"},
        },
        "rings": [],            # no glued ring: the post inner ply is held on both axles
        "post_inner": {"z": Z["post_inner"], "held_by": ("lip",), "o2_clear": O2_CLEAR},
        "mount_poly": mount(), "cap_poly": mount(), "plate_poly": drive_plate(),
        "outer_doubler": {"poly": shoe(), "z": Z["shoe"],
                          "note": "the shoe: third ply of the ties' outer sockets"},
        "clamp_washer": (14.3, 7.0),   # 1/4-20 carriage head (ASME B18.5 min), the smaller face
        "frame_tabs": FRAME_TABS,
        "column_bolts": [{"at": c, "d_in": 0.25, "len_in": 7.0, "min_length_mm": 179.8,
                          "head_washer": (20.6375, 10.31875, 1.35),
                          "nut_washer_t": 1.25, "nut_height": 7.8,
                          "z": (Z["frame"][0], Z["shoe"][1]),
                          "kind": "1/4-20 carriage, 3/8 SAE under head, fender + nylon "
                                  "lock nut on the frame"} for c in COLUMN_BOLTS],
        "lip_play": round(lip["gap"] - lip["washer_mm"][1], 2) if lip["stocked"] else None,
        "lip_gap": lip["gap"],
        "footprint": footprint(v),
        "mass": None,          # filled by `variant` from `tipping`
        "post_two_ply": POST["dbl_y"][0], "post_two_ply_to": th.LIP_XY[1],
        "o2_ref": g["O2"].tolist(),
    }


def footprint(v):
    """Floor contacts in plan, world (x0, x1, z0, z1): the two runners and four feet."""
    out = []
    for member in ("Idle runner", "Drive runner"):
        x0, z0, x1, z1 = v.shapes[member].bounds
        out.append((x0, x1, z0, z1))
    w = BASE["arm_w"] / 2
    out += [(x - w, x + w, a, b) for x, a, b in foot_spots()]
    return out


def apply_drive(v):
    """`fork_merged_drive.apply(v)` when that module exists (the drive owner's edits)."""
    try:
        drive = importlib.import_module("spiderpig.fork_merged_drive")
    except ModuleNotFoundError as e:
        if e.name != "spiderpig.fork_merged_drive":
            raise
        return False
    drive.apply(v)
    return True


def variant(drive=True) -> MergedVariant:
    """A's variant with the structural edits, then the drive owner's, then the member
    profiles re-derived."""
    a = A.variant()
    v = MergedVariant(**{k: getattr(a, k) for k in a.__dataclass_fields__ if k != "arm"})
    v.profiles = list(a.profiles)
    v.pockets = dict(a.pockets)
    v.xk = (48.0, 30.0)
    structure(v)
    from spiderpig import fork_merged_collar
    fork_merged_collar.apply(v)
    if drive:
        v.dims["drive_applied"] = apply_drive(v)
    profiles(v)
    from spiderpig import fork_merged_base
    fork_merged_base.apply(v)
    tip = tipping(v)
    v.dims["checks"]["mass"] = {"empty_N": tip["empty_N"], "cg": tip["cg"]}
    v.dims["tipping"] = tip
    return v


# ---- placement ---------------------------------------------------------------------------

def mat4(r=None, t=(0.0, 0.0, 0.0)):
    q = np.eye(4)
    if r is not None:
        q[:3, :3] = r
    q[:3, 3] = t
    return q


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


# Sketch (a, b) extruded along c (fork_merged_scene_parts.AXES).
AXES = {"z": np.eye(3),
        "x": np.array([[0, 0, 1.0], [0, 1, 0], [1, 0, 0]]),
        "y": np.array([[1.0, 0, 0], [0, 0, 1], [0, 1, 0]])}


def bodies(i):
    """4x4 per body at tilt index i (fork_merged_scene_parts.bodies)."""
    g = th.mech()
    tilt = float(g["tilt"][i])
    o2, a = g["O2"], g["A"]
    n, x, k = g["N"][i], g["X"][i], g["K"][i]
    bearing = math.degrees(math.atan2(a[1] - n[1], a[0] - n[0]))
    lk = math.degrees(math.atan2(k[1] - x[1], k[0] - x[0]))
    return {"frame": mat4(), "tray": mat4(rz(tilt), (*th.LIP_XY, 0.0)),
            "o2": mat4(rz(tilt), (*o2, 0.0)), "link": mat4(rz(lk), (*x, 0.0)),
            "nut": mat4(rz(bearing), (*n, SCREW)), "shaft": mat4(rz(bearing), (*a, SCREW))}


def scene_places(v):
    """{profile key: [(axis, lo, hi, body, group, pre 4x4 or None)]}, one per piece, in
    `fork_merged_scene_parts` form, for every piece this module moves or adds."""
    out: dict[str, list] = {}
    out["link"] = [("z", Z["link"][0] + j * T, Z["link"][0] + (j + 1) * T, "link", "drive",
                    None) for j in range(3)]
    out["tie"] = [("y", y0, y1, "frame", "drive", None) for y0, y1 in TIE["y"]]
    ay = mat4(AXES["y"])
    # The ply's sketch turned 90 deg and moved to (PAD_W / 2, cheek face) in its own plane
    # (as fork_merged_scene_parts does for A), carried through the "y" axes, then the pad.
    sketch = mat4(None, (FORK["broad"] / 2, Z["fork_block"][0], 0.0)) @ mat4(rz(90.0))
    pad = mat4(rz(L.PAD_ANGLE), (*L.PAD_CENTRE, 0.0)) @ mat4(None, (0.0, -FORK["drop"], 0.0))

    def ply(j):
        pre = pad @ ay @ sketch @ ay
        lo = -PAD_T / 2 + j * T
        return ("y", lo, lo + T, "o2", "drive", pre)

    plain = [j for j in range(FORK["plies"]) if j not in FORK["tenon_plies"]]
    out["fork-block"] = [ply(j) for j in plain]
    out["fork-block-tenon"] = [ply(j) for j in FORK["tenon_plies"]]
    out["frame-b-dbl"] = [("z", *Z["doubler"], "frame", "drive", None)]
    out["drive-plate"] = [("z", *Z["plate"], "frame", "drive", None)]
    out["thrust-mount"] = [("z", Z["mount"][0] + j * T, Z["mount"][0] + (j + 1) * T, "frame",
                            "drive", None) for j in range(4)] + [("z", *Z["cap"], "frame",
                                                                  "drive", None)]
    out["bell-band"] = [("z", Z["bell_band"][0] + j * T, Z["bell_band"][0] + (j + 1) * T,
                         "o2", "drive", None) for j in range(2)]
    out["rib-band"] = [("z", Z["rib_band"][0] + j * T, Z["rib_band"][0] + (j + 1) * T,
                        "tray", "drive", None) for j in range(2)]
    out["rib-band-a"] = [("z", *Z["rib_band_a"], "tray", "plain", None)]
    out["tower-inner"] = [("z", *Z["tower_inner"], "frame", "plain", None)]
    out["shoe"] = [("z", *Z["shoe"], "frame", "guard", None)]
    out["bell-boss"] = [("z", *Z["boss"], "o2", "drive", None)]
    # Bridges: landing (x -72) and stretcher (x 440); the profile is drawn at x 440.
    dx = BASE["bridge_x"][0] - BASE["bridge_x"][1]
    out["bridge"] = [("y", T, 2 * T, "frame", "base", mat4(None, (d, 0.0, 0.0)))
                     for d in (dx, 0.0)]
    out["bridge-foot"] = [("y", 0.0, T, "frame", "base", mat4(None, (x, 0.0, z0)))
                          for x, z0, _ in foot_spots()]
    out.update(drive_places(v))
    for key, fn in v.place.items():
        out[key] = fn(v)
    return out


def drive_places(v):
    """The drive owner's `places()` for its discs centred on the screw (frame "screw", an
    s range, no offset), in this module's form; anything else it must give in `v.place`."""
    try:
        drive = importlib.import_module("spiderpig.fork_merged_drive")
    except ModuleNotFoundError:
        return {}
    keys = {p.key for p in v.profiles}
    out = {}
    for key, spots in drive.places(v).items():
        if key not in keys:
            continue
        if all(d.get("frame") == "screw" and len(d.get("s", ())) == 2 and "at_r" not in d
               for d in spots):
            out[key] = [("x", float(d["s"][0]), float(d["s"][1]), "shaft", "drive", None)
                        for d in spots]
    return out


A_SIMPLE = {   # A's own keys this module does not move: (axis, [(lo, hi)], body)
    "runner-a": ("y", [(0.0, T)], "frame"), "runner-b": ("y", [(0.0, T)], "frame"),
    "rib-b": ("z", [Z["rib"]], "tray"), "rib-a": ("z", [Z["rib_a"]], "tray"),
    "frame-b": ("z", [Z["frame"]], "frame"), "frame-a": ("z", [Z["tower"]], "frame"),
    "frame-a-dbl": ("z", [Z["tower_dbl"]], "frame"), "bell": ("z", [Z["bell"]], "o2"),
    "cheek": ("z", [Z["cheek"]], "o2"), "bell-outer": ("z", [Z["outer_bell"]], "o2"),
    "shield": ("z", [Z["shield"]], "frame"),
}


@cache
def _stations():
    return th.lean_stations()


def pieces(v, i=50):
    """[(key, n, world 4x4 of the sketch frame, lo, hi, axis, body)] at tilt index i for
    every piece this module can place; the rest are listed in `unplaced(v)`."""
    places = scene_places(v)
    b = bodies(i)
    out = []
    front, rear, heel = _stations()
    for p in v.profiles:
        spots: list = []
        if p.key in places:
            spots = [(ax, lo, hi, body, pre) for ax, lo, hi, body, _, pre in places[p.key]]
        elif p.key in A_SIMPLE:
            ax, spans_, body = A_SIMPLE[p.key]
            spots = [(ax, lo, hi, body, None) for lo, hi in spans_]
        elif p.key == "receiver-pad":
            spots = [("y", 2 * T, 3 * T, "frame", mat4(None, (BASE["bridge_x"][0], 0, 0)))]
        elif p.key == "post-inner":
            spots = [("z", *Z["post_inner"], "frame", None)]
        elif p.key in ("swivel-plate", "thrust-plate"):
            body = "nut" if p.key.startswith("swivel") else "shaft"
            spots = [("y", -T, 0.0, body, None), ("y", -T, 0.0, body, mat4(rz(180.0)))]
        elif p.key in WHEEL:
            spots = [("x", *WHEEL[p.key], "shaft", None)]
        elif p.key in A_CROSS:
            u = {"saddle-neck": front, "saddle-neck-b": front, "saddle-rear-a": rear,
                 "saddle-rear-b": rear, "heel-rest": heel}[p.key][-1][0]
            off = A_CROSS[p.key]
            spots = [("x", u + off - T / 2, u + off + T / 2, "tray", None)]
        for n, (ax, lo, hi, body, pre) in enumerate(spots[:p.qty], 1):
            m = mat4(AXES[ax])
            if pre is not None:
                m = pre @ m
            out.append((p.key, n, b[body] @ m, lo, hi, ax, body))
    return out


# A's handwheel and hub on the screw beyond A, s (mm) along it (A's `clearances` hub box);
# the drive owner may place its own through `v.place`.
WHEEL = {"wheel-small": (64.0, 76.0), "wheel-large": (76.0, 88.0)}
A_CROSS = {"saddle-neck": 0.0, "saddle-neck-b": T, "saddle-rear-a": 0.0,
           "saddle-rear-b": T, "heel-rest": 0.0}


def unplaced(v):
    placed = {k for k, *_ in pieces(v)}
    return sorted(p.key for p in v.profiles if p.key not in placed)


def world_prism(poly, m, lo, hi):
    """A placed piece as [(xy footprint polygon, (z0, z1))] in world: exact for pieces in xy
    planes; a piece standing on edge (a sketch axis along world z) as horizontal slices, each
    its projected box; the projected bounding box otherwise."""
    r = m[:3, :3]
    if abs(r[2, 2]) > 0.999:            # sketch in an xy plane, extruded along z
        z0 = m[2, 3] + r[2, 2] * lo
        z1 = m[2, 3] + r[2, 2] * hi
        xy = np.asarray(poly.exterior.coords) @ r[:2, :2].T + m[:2, 3]
        return [(Polygon(xy), (min(z0, z1), max(z0, z1)))]
    up = next((j for j in (0, 1) if abs(r[2, j]) > 0.999), None)
    x0, y0, x1, y1 = poly.bounds
    if up is None:
        return [_box_prism(r, m, (x0, x1), (y0, y1), (lo, hi))]
    lo_up, hi_up = (x0, x1) if up == 0 else (y0, y1)
    cuts = np.unique(np.round([c[up] for c in poly.exterior.coords]))
    if len(cuts) > 16:                  # bands stay conservative: each is its own bounds
        cuts = np.unique(np.r_[lo_up, np.quantile(cuts, np.linspace(0, 1, 15)), hi_up])
    cuts = np.unique(np.clip(cuts, lo_up, hi_up))
    out = []
    for a, b in pairwise(cuts):
        if b - a < 0.5:
            continue
        band = box(x0 - 1, a, x1 + 1, b) if up == 1 else box(a, y0 - 1, b, y1 + 1)
        part = poly.intersection(band)
        if part.is_empty:
            continue
        px0, py0, px1, py1 = part.bounds
        out.append(_box_prism(r, m, (px0, px1), (py0, py1), (lo, hi)))
    return out


def _box_prism(r, m, xs, ys, zs):
    corners = np.array([[a, b, c] for a in xs for b in ys for c in zs])
    w = corners @ r.T + m[:3, 3]
    hull = MultiPoint(w[:, :2]).convex_hull.buffer(0.01)
    return hull, (float(w[:, 2].min()), float(w[:, 2].max()))


# ---- moving envelopes, clearances ---------------------------------------------------------

def _rod_parts(i, hub=True):
    """The screw, its stop pairs at both travel ends, the two blocks and A's hub box, as
    (body, xy poly in the body, z range)."""
    g = th.mech()
    reach = np.linalg.norm(g["A"] - g["N"], axis=1)
    half, pair = A.BLOCKS["swivel"]["s"], 2 * A.NUT["t"]
    far = float(reach.max()) + half
    near = float(reach.min()) - half
    nut = (SCREW - 11.1, SCREW + 11.1)
    return [("shaft", box(-410.0, -6.35, 199.6, 6.35), (SCREW - 6.35, SCREW + 6.35)),
            ("nut", A.block_envelope("swivel"), (SCREW - 33.0, SCREW + 28.0)),
            ("shaft", A.block_envelope("thrust"), (SCREW - 36.0, SCREW + 32.0)),
            *([("shaft", box(64.0, -46.0, 82.0, 46.0), (SCREW - 46.0, SCREW + 46.0))]
              if hub else []),
            ("shaft", box(-far - pair, -11.1, -far, 11.1), nut),
            ("shaft", box(-near, -11.1, -near + pair, 11.1), nut)]


def scene_xy(v, i):
    """[(name, body, world xy polygon, (z0, z1))] at tilt index i."""
    prof = {p.key: p.poly for p in v.profiles}
    out = []
    for key, n, m, lo, hi, _, body in pieces(v, i):
        for poly, zr in world_prism(prof[key], m, lo, hi):
            out.append((f"{key}#{n}", body, poly, zr))
    for j, c in enumerate(COLUMN_BOLTS):
        out.append((f"column-bolt#{j}", "frame", Point(c).buffer(3.2),
                    (Z["frame"][0] - 8.0, Z["shoe"][1] + 5.0)))
        out.append((f"column-bolt-nut#{j}", "frame", Point(c).buffer(12.7),
                    (Z["frame"][0] - 8.0, Z["frame"][0])))
        out.append((f"column-bolt-head#{j}", "frame", Point(c).buffer(8.0),
                    (Z["shoe"][1], Z["shoe"][1] + 4.0)))
    b = bodies(i)
    hub = not any(p.key == "drive-wheel" for p in v.profiles)
    for j, (body, poly, zr) in enumerate(_rod_parts(i, hub)):
        m = b[body]
        coords = np.asarray(poly.exterior.coords) @ m[:2, :2].T + m[:2, 3]
        out.append((f"drive-{j}", body, Polygon(coords), zr))
    return out


# Pairs that touch by design (a pin, a bolt or a glued face joins them).
JOINED = {frozenset(("tray", "link")), frozenset(("link", "o2")),
          frozenset(("o2", "nut")), frozenset(("frame", "shaft")),
          frozenset(("nut", "shaft"))}
MIN_GAP = 3.0


def collisions(v, step=4):
    """Least xy gap (mm) between pieces of different bodies whose z ranges overlap, over
    the sweep (every `step`-th pose and both ends): {pair: gap}, the six least."""
    g = th.mech()
    n = len(g["tilt"])
    idx = sorted(set(range(0, n, step)) | {n - 1})
    best: dict[tuple, float] = {}
    for i in idx:
        sc = scene_xy(v, i)
        for a in range(len(sc)):
            na, ba, pa, za = sc[a]
            for c in range(a + 1, len(sc)):
                nc, bc, pc, zc = sc[c]
                if ba == bc:
                    continue
                if min(za[1], zc[1]) - max(za[0], zc[0]) <= 0.2:
                    continue
                key = tuple(sorted((na.split("#")[0], nc.split("#")[0])))
                ax0, ay0, ax1, ay1 = pa.bounds
                cx0, cy0, cx1, cy1 = pc.bounds
                near = max(cx0 - ax1, ax0 - cx1, cy0 - ay1, ay0 - cy1)
                if near >= min(best.get(key, 1e9), 30.0):
                    continue                 # boxes apart: cannot be the least gap
                if frozenset((ba, bc)) in JOINED and pa.intersects(pc):
                    continue                 # pinned or bonded neighbours (by design)
                best[key] = min(best.get(key, 1e9), pa.distance(pc))
    return dict(sorted(best.items(), key=lambda kv: kv[1])[:12])


def clearances(v):
    """Named least gaps (mm) over the sweep for what this module changed."""
    g = th.mech()
    o2, a_pt, tilt = g["O2"], g["A"], g["tilt"]
    rod = np.degrees(np.arctan2(a_pt[1] - g["N"][:, 1], a_pt[0] - g["N"][:, 0]))

    def sweep(poly, origin, angles):
        return unary_union([translate(rotate(poly, a, origin=(0, 0)), *origin)
                            for a in angles])

    k = tuple(g["K_loc"])
    band = bell_band()
    bell = sweep(unary_union([v.shapes["bell"], band]), o2, tilt)
    case = sweep(A.block_envelope("thrust"), a_pt, rod)
    wheel = drive_places(v).get("drive-wheel")
    r = _profile(v, "drive-wheel")
    hub = sweep(box(wheel[0][1], -r.poly.bounds[3], wheel[0][2], r.poly.bounds[3])
                if wheel and r else box(64, -46, 82, 46), a_pt, rod)
    swivel = unary_union([translate(rotate(A.block_envelope("swivel"), r - t, origin=(0, 0)),
                                    *g["N_loc"]) for r, t in zip(rod, tilt, strict=True)])
    del k
    ties = [box(TIE["body"][0], y0, TIE["body"][1], y1) for y0, y1 in TIE["y"]]
    link = th.xk_link(*v.xk)
    ang = np.degrees(np.arctan2(*(g["K"] - g["X"]).T[::-1]))
    links = unary_union([translate(rotate(link, a, origin=(0, 0)), *x)
                         for a, x in zip(ang, g["X"], strict=True)])
    col = mount()
    out = {
        **A.rod_clearance(g),
        "bell_and_band_to_mount_column": bell.distance(col),
        "handwheel_to_mount_column": hub.distance(col),
        "handwheel_to_ties": min(hub.distance(t) for t in ties),
        "thrust_case_to_ties": min(case.distance(t) for t in ties),
        "swivel_to_fork_block": swivel.distance(pad(fork_box())),
        "link_to_drive_frame": links.distance(v.shapes["frame"]),
        "rib_to_plain_tower_gap": Z["rib_band_a"][0] - Z["tower_inner"][1],
    }
    return {k_: round(float(x), 1) for k_, x in out.items()}


# ---- kinematics: every bore on its pivot -------------------------------------------------

BORES = {   # profile key: pivots whose 13 mm bores it must have (world, at every pose)
    "frame-b": ("O2", "LIP"), "frame-b-dbl": ("O2", "LIP"), "post-inner": ("LIP",),
    "tower-inner": ("LIP",), "rib-band-a": ("LIP",), "frame-a": ("LIP",), "rib-a": ("LIP",),
    "rib-b": ("LIP", "X"), "rib-band": ("LIP", "X"), "link": ("X", "K"),
    "bell-band": ("O2", "K"), "bell": ("O2", "K"), "bell-outer": ("O2", "N"),
    "cheek": ("N",),
    "drive-plate": ("O2", "A"), "thrust-mount": ("A",),
}


def pivot_faults(v):
    """Each pin or sleeve bore must align at rest, level and pour."""
    from spiderpig import fork_merged_lip as insert

    g = th.mech()
    prof = {p.key: p.poly for p in v.profiles}
    out = []
    for i in (0, 50, len(g["tilt"]) - 1):
        world = {"O2": g["O2"], "LIP": np.array(th.LIP_XY), "X": g["X"][i], "K": g["K"][i],
                 "A": g["A"], "N": g["N"][i]}
        for key, n, m, _lo, _hi, ax, _body in pieces(v, i):
            if key not in BORES or ax != "z":
                continue
            r = m[:3, :3]
            holes = [Polygon(np.asarray(h.coords) @ r[:2, :2].T + m[:2, 3])
                     for h in prof[key].interiors]
            for piv in BORES[key]:
                c = Point(world[piv])
                hit = [h for h in holes if h.contains(c)]
                dia = insert.BORE if piv == "LIP" and key in insert.PARTS else 13.0
                ok = any(abs(math.sqrt(4 * h.area / math.pi) - dia) < 0.6
                         and h.centroid.distance(c) < 0.3 for h in hit)
                if not ok:
                    out.append(f"{key}#{n}: no {dia:g} mm bore on {piv} at tilt index {i}")
    return sorted(set(out))


# ---- bottle mounting ---------------------------------------------------------------------

SEAT_WASHER_R = A.SEAT_SCREW["washer_od"] / 2


def seat_faults(v):
    """Every size's three seats still mount: each station's mortise is cut in both ribs,
    no band covers a seat screw's washer (on the drive rib's outer face) with 3 mm to
    spare for fingers, and every bottle clears the ribs' inner faces."""
    from spiderpig import fork_mounts as mounts
    from spiderpig import fork_travel as ft
    out = []
    front, rear, heel = th.lean_stations()
    band = Polygon(rib_band().exterior)
    for key in ("rib-b", "rib-a"):
        rib = _profile(v, key)
        if rib is None:
            out.append(f"{key}: missing")
            continue
        holes = unary_union([Polygon(r) for r in rib.poly.interiors])
        for name, spots in (("neck", front), ("rear", rear), ("heel", heel)):
            for size, (u, w) in zip(ft.SIZES, spots, strict=True):
                if not holes.contains(Point(u, w)):
                    out.append(f"{key}: no {name} mortise for {size} at ({u:.0f}, {w:.0f})")
                gap = band.distance(Point(u, w).buffer(SEAT_WASHER_R))
                if key == "rib-b" and gap < 3.0:
                    out.append(f"rib band {gap:.1f} mm from the {name} washer ({size})")
    inner = Z["rib"][0]
    for size in ft.SIZES:
        b = mounts._bottle(size)
        r = max(b.radius_at(u) for u in np.arange(0.0, b.length, 2.0))
        if r > inner - 5.0:
            out.append(f"{size}: body radius {r:.0f} mm against the ribs at {inner:.0f}")
    return out


# ---- fabrication -------------------------------------------------------------------------

def pocket_faults(poly, pockets, t=T):
    """A's pocket rules, with walls between pockets checked only on the same face (a wall
    between pockets on opposite faces is backed by its floor); opposite-face pockets that
    overlap in plan must leave 5 mm between their floors."""
    out = []
    for face in {p.face for p in pockets}:
        same = [p for p in pockets if p.face == face]
        out += A.pocket_faults(poly, same, t)
    for i, a in enumerate(pockets):
        for b in pockets[i + 1:]:
            overlap = a.face != b.face and a.poly.intersection(b.poly).intersection(
                poly).area > 1
            if overlap and t - a.depth - b.depth < th.ROUTER["min_wall"] - 1e-6:
                    out.append(f"{a.label} / {b.label}: floors {t - a.depth - b.depth:.1f}")
    return sorted(set(out))


def fabrication_faults(v):
    out = {}
    for p in v.profiles:
        faults = th.router_faults(p.poly) + pocket_faults(p.poly, v.pockets.get(p.key, []))
        if faults:
            out[p.key] = faults
    return out


PANEL_AREA = 2 * 1219.2 * 609.6
NEST_FILL = 0.72       # the share of two panels a nest of these parts reaches comfortably


def area_m2(v):
    return sum(p.poly.area * p.qty for p in v.profiles) / 1e6


# ---- mass and tipping --------------------------------------------------------------------

RHO_PLY = 680.0e-9    # kg/mm3, birch plywood (the manager's 7.74 kg for A's net wood)
# Steel lumps: (what, kg, world (x, y, z)); positions at rest-to-level mid stroke.
STEEL = [
    ("1/2-13 x 24 in rod, stops and swivel nuts", 0.62, None),
    ("O2 bolt, spacers, nuts", 0.33, "O2"),
    ("drive lip bolt, washers", 0.15, "LIP+"),
    ("plain lip bolt, spacers", 0.16, "LIP-"),
    ("X bolt", 0.15, "X"), ("K bolt", 0.15, "K"),
    ("trunnion dowels, clamp bolts, thrust washers", 0.30, "A"),
    ("seat thumb screws, nuts, washers (both sides)", 0.18, "seats"),
    ("base elevator bolts, wing nuts, washers", 0.20, "base"),
    ("hold, spinner, springs, park pins, straps", 0.17, "A"),
]


def _steel_at(where, i=50):
    g = th.mech()
    if where is None:
        mid = (g["A"] + g["N"][i]) / 2
        return (mid[0], mid[1], SCREW)
    if where == "O2":
        return (*g["O2"], 266.0)
    if where == "LIP+":
        return (*th.LIP_XY, 168.0)
    if where == "LIP-":
        return (*th.LIP_XY, -160.0)
    if where in ("X", "K"):
        p = g[where][i]
        return (p[0], p[1], 189.0 if where == "X" else 208.0)
    if where == "A":
        return (*g["A"], SCREW)
    if where == "seats":
        p = np.array(th.LIP_XY) + th.rot(np.array([300.0, -40.0]), g["tilt"][i])
        return (p[0], p[1], 0.0)
    return (sum(BASE["bridge_x"]) / 2, 12.0, 9.0)


def tipping(v, i=50, lateral=th.LATERAL, height=None):
    """Empty machine at LEVEL: mass from the placed wood (`RHO_PLY`) and `STEEL`, its CoG,
    the floor contacts' z extent, and the SF against `lateral` N at the lip either way."""
    prof = {p.key: p.poly for p in v.profiles}
    m_tot, mom = 0.0, np.zeros(3)
    placed = set()
    for key, n, m, lo, hi, _ax, _body in pieces(v, i):
        poly = prof[key]
        mass = poly.area * (hi - lo) * RHO_PLY
        c = poly.centroid
        world = m[:3, :3] @ np.array([c.x, c.y, (lo + hi) / 2]) + m[:3, 3]
        m_tot += mass
        mom += mass * world
        placed.add((key, n))
    loose = [(p.key, p.poly.area * T * RHO_PLY * (p.qty - sum(1 for k, _ in placed
                                                              if k == p.key)))
             for p in v.profiles]
    loose_kg = sum(x for _, x in loose if x > 0)
    wood = m_tot + loose_kg
    for _, kg, where in STEEL:
        mom += kg * np.array(_steel_at(where, i))
        m_tot += kg
    m_tot += loose_kg
    cg = mom / m_tot
    fp = footprint(v)
    z_lo, z_hi = min(r[2] for r in fp), max(r[3] for r in fp)
    h = th.LIP_XY[1] if height is None else height
    weight = m_tot * 9.81
    arms = {"plain": cg[2] - z_lo, "drive": z_hi - cg[2]}
    sf = {k: weight * a / (lateral * h) for k, a in arms.items()}
    need = LATERAL_SF * lateral * h / weight
    return {"empty_N": round(weight, 1), "wood_kg": round(wood, 2),
            "steel_kg": round(sum(kg for _, kg, _ in STEEL), 2),
            "loose_unplaced_kg": round(loose_kg, 2),
            "cg": tuple(round(float(x), 1) for x in cg), "floor_z": (z_lo, z_hi),
            "arms_mm": {k: round(float(a), 1) for k, a in arms.items()},
            "sf": {k: round(float(s), 2) for k, s in sf.items()},
            "lever_needed_mm": round(float(need), 1)}


def _tip_deg(cg, contacts):
    """How far (deg) a body on floor `contacts` (plan polygons x, z) tilts across z, either
    way, before its CoG passes the hull's edge at the CoG's x."""
    hull = unary_union(contacts).convex_hull
    cut = hull.intersection(LineString([(cg[0], -2000), (cg[0], 2000)]))
    if cut.is_empty:
        return {"plain": 0.0, "drive": 0.0}
    z0, z1 = cut.bounds[1], cut.bounds[3]
    arms = {"plain": cg[2] - z0, "drive": z1 - cg[2]}
    return {k: round(math.degrees(math.atan2(a, cg[1])), 1) for k, a in arms.items()}


def stand(v, i=0):
    """Each half alone on its runner at tilt index i: mass, CoG and the tilt (deg) it
    stands either way (the drive half carries the tray rib, linkage and drive; the plain
    half its tower and rib)."""
    prof = {p.key: p.poly for p in v.profiles}
    out = {}
    for name, keys, runner, steel in (
            ("drive", DRIVE_HALF, "Drive runner",
             [s_ for s_ in STEEL if s_[2] not in ("LIP-", "seats", "base")]),
            ("plain", PLAIN_HALF, "Idle runner", [s_ for s_ in STEEL if s_[2] == "LIP-"])):
        m_tot, mom = 0.0, np.zeros(3)
        for key, _, m, lo, hi, _, _ in pieces(v, i):
            if key not in keys:
                continue
            poly = prof[key]
            mass = poly.area * (hi - lo) * RHO_PLY
            c = poly.centroid
            mom += mass * (m[:3, :3] @ np.array([c.x, c.y, (lo + hi) / 2]) + m[:3, 3])
            m_tot += mass
        for _, kg, where in steel:
            mom += kg * np.array(_steel_at(where, i))
            m_tot += kg
        cg = mom / m_tot
        out[name] = {"kg": round(m_tot, 2), "cg": tuple(round(float(x), 1) for x in cg),
                     "tip_deg": _tip_deg(cg, [v.shapes[runner]])}
    return out


# ---- faults, report, output --------------------------------------------------------------

def faults(v):
    """Everything geometric that fails: router and pocket rules, spans, lip stack, tie
    spacing, pivots, collisions, tipping, panel area."""
    from spiderpig import fork_merged_lip
    out = fork_merged_lip.faults(v)
    for key, fl in fabrication_faults(v).items():
        out += [f"{key}: {x}" for x in fl]
    for name, (span, gap) in spans().items():
        if span > SPAN_MAX + 1e-6 or gap > GAP_MAX + 1e-6:
            out.append(f"{name} journal: span {span} mm, gap {gap} mm")
    lip = lip_stack(v.t)
    if not lip["stocked"]:
        out.append(f"drive lip: no stock washer fits the {lip['gap']} mm gap")
    (a0, a1), (b0, b1) = TIE["y"]
    if (b0 + b1) / 2 - (a0 + a1) / 2 < TIE_SPACING_MIN:
        out.append("ties closer than 160 mm")
    out += pivot_faults(v)
    out += seat_faults(v)
    for (a, b), gap in collisions(v).items():
        if gap < MIN_GAP:
            out.append(f"clearance {a} / {b}: {gap:.1f} mm over the sweep")
    tip = v.dims.get("tipping") or tipping(v)
    for side, sf in tip["sf"].items():
        if sf < LATERAL_SF:
            out.append(f"tipping toward the {side} side: SF {sf}")
    for i in STAND["poses"]:
        for half, st in stand(v, i).items():
            for side, deg in st["tip_deg"].items():
                if deg < STAND["deg"]:
                    out.append(f"{half} half alone, tilt index {i}: tips at {deg} deg "
                               f"toward the {side} side")
    if unplaced(v):
        out.append(f"unplaced pieces: {', '.join(unplaced(v))}")
    return out


def holds(v):
    """What geometry cannot settle alone: each an open item for another owner."""
    out = []
    fill = area_m2(v) * 1e6 / PANEL_AREA
    if fill > NEST_FILL:
        out.append(f"nest: {area_m2(v):.3f} m2 of wood is {fill:.0%} of two 24 x 48 panels "
                   f"(A nested 0.951 m2, 64 %); two panels unproven until "
                   "fork_merged_nest.faults(v) == []")
    z0, z1 = BASE["z"]
    out.append(f"pack: the bridges are {z1 - z0:.0f} mm long (A 324) for the outriggers; "
               "the scene owner confirms the bundle")
    out.append("tipping: mass and CoG are this module's estimate (RHO_PLY, STEEL); weigh the "
               "built machine empty and confirm the CoG z before quoting the SF")
    return out


def report(v):
    return {"pieces": sum(p.qty for p in v.profiles), "profiles": len(v.profiles),
            "area_m2": round(area_m2(v), 3), "spans": spans(), "lip": lip_stack(v.t),
            "rib_band_neck_mm": round(neck_width(rib_band()), 1),
            "clearances_mm": clearances(v), "collisions_mm": {
                " / ".join(k): round(x, 1) for k, x in collisions(v).items()},
            "tipping": v.dims.get("tipping"), "stand": stand(v), "faults": faults(v),
            "holds": holds(v),
            "pins": {k: {kk: round(x, 2) for kk, x in pin_stack(k).items()} for k in PINS},
            "unplaced": unplaced(v)}


def write(v, folder=OUT):
    """DXFs (A's layers), parts.csv and geometry.json."""
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for p in v.profiles:
        path = folder / f"{p.key}.dxf"
        pockets = v.pockets.get(p.key, [])
        A.dxf(p.poly, pockets, path)
        w_, h_ = th.bbox_wh(p.poly)
        cut = sum(r.length for r in (p.poly.exterior, *p.poly.interiors))
        rows.append([path.name, p.part, p.qty, round(w_, 1), round(h_, 1),
                     round(p.poly.area / 100, 1), round(cut / 10, 1), len(p.poly.interiors),
                     "; ".join(f"{q.label} {q.depth:g} mm ({q.face})" for q in pockets)])
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2",
                    "cut_length_cm", "holes", "pockets"])
        w.writerows(rows)
    rep = report(v)
    (folder / "geometry.json").write_text(json.dumps(rep, indent=1, default=str))
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    rep = write(variant(), a.out)
    print(json.dumps({k: rep[k] for k in ("pieces", "profiles", "area_m2", "spans",
                                          "rib_band_neck_mm", "clearances_mm", "tipping",
                                          "faults", "holds")}, indent=1, default=str))


if __name__ == "__main__":
    main()
