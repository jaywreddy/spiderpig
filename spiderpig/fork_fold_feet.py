"""Fork fold feet: packing arm A for the merged Fork (one rigid core, swing-out outriggers).

The two halves of `fork_merged` never come apart. Both posts, the tray with its seats, the
drive and two permanent narrow base bridges stay as one rigid core. Floor layout, world
(x, z) at y = 0, drive side +z:

- **Runners.** `fork_merged`'s runners lose their flares (they existed so each half could
  stand alone) and are trimmed to `RUNNER_X`. Their outer edges stay at A's z.
- **Bridges** (`BRIDGE`). Two 12 mm bridges on the runners at x `BRIDGE['x']`, z from the
  plain runner's outer edge to `BRIDGE['z'][1]`. Each is bolted for good by `fork_merged`'s
  two elevator bolts per bridge, with nylon lock nuts set by the shop. There are no slots and
  no wing nuts. The rear bridge moves from x 440 to 380, inside the packed envelope.
- **Rear lobe** (`LOBE`). The drive runner keeps one fixed lobe at its rear end, out to z
  `LOBE['z']`, inside the packed envelope (the plunger head reaches z 388).
- **Outrigger** (`ARM`). One 12 mm arm at the front bridge on the drive side. It lies on
  the floor under the bridge's drive end and swings about a vertical 1/4-20 elevator bolt
  at (x_front, `PIVOT_Z`). Stowed, the arm points +x beside the drive runner, inside the
  core's plan. Deployed, it points +z and its tip reaches `ARM['reach']`. A 16 mm slot lets
  the arm slide 16 mm along itself. Pushed home (inward), its tongue enters a notch in the
  drive runner's outer edge (`NOTCH`), which positively locks the swing either way. Pulled
  out, the tongue clears the runner and the arm swings. A rear swing arm cannot stow: the
  floor behind the posts lies 1 mm under the drive column (x 202-288, z 206-362), and
  forward of the column it would cross the front arm. The fixed lobe takes its place.

The tray packs at rest (tilt -50 deg, `PACK_TILT`), where the machine is most compact. The
screw holds it with the hold engaged. There is no strap, pin or timing mark. `pack()`
measures the bundle from the merged scene's own solids (wood and installed hardware) plus
this module's base, and `pack_bound()` gives the smallest box over every orientation.

Integration: `apply(v)` edits a `fork_merged.MergedVariant` in place. It replaces the
runner and bridge profiles, drops the bridge feet, adds the `outrigger` profile and places
the bridges and outriggers through `v.place`, so `fork_merged.pieces(v, i)` works unchanged.
`variant(state)` is `fork_merged.variant()` plus `apply`. The scene and hardware owners
read `places(state)`, `hardware(state)` and `arm_pose(...)`. `python -m
spiderpig.fork_fold_feet` writes build/fork/fold/feet/ (DXFs, parts.csv, feet.json).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from functools import cache
from pathlib import Path

import numpy as np
from shapely import LineString, Point, Polygon, box
from shapely.affinity import translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_merged as M
from spiderpig import fork_onetool as A
from spiderpig import fork_thin as th

OUT = Path("build/fork/fold/feet")   # feet.md for the council sits one level up
T = M.T
PACK_TILT = -50.0                 # rest: the most compact pose inside the travel (pack_scan)
TARGET_L = 150.0

# ---- base geometry (world plan x, z at the floor) ---------------------------------------

RUNNER_X = (-172.0, 432.0)        # A's front; rear inside the rod tip (x 437 at rest)
LOBE = {"x": (300.0, 432.0), "z": 385.0, "r": 20.0}   # drive runner rear lobe, fixed
RUNNER_Z = {"plain": (-212.0, -106.0), "drive": (120.0, 230.0)}   # A's, without flares
BOLT_Z = {"plain": -130.0, "drive": 151.0}   # fork_merged's elevator bolts in the runners
OLD_X = (-72.0, 440.0)            # fork_merged's landing and stretcher bridges
BRIDGE = {"x": (-118.0, 380.0), "z": (-212.0, 380.0), "w": 64.0, "end_w": 100.0,
          "end_from": 222.0, "hole": 7.0}   # front clears the drive post foot (x -80)
PIVOT_Z = 272.0
# The arm in its own frame: u along it (deployed +z), w across. With the arm home (locked)
# the pivot bolt sits at u = 0; pulled out it sits at u = -slide.
ARM = {"w": 50.0, "reach": 530.0, "slide": 16.0, "tongue_w": 24.0, "body_root": -15.0,
       "slot_w": 7.0, "head_r": 13.5, "head_depth": 3.0}
NOTCH = {"depth": 10.0, "fit": 0.5}
STATES = ("deployed", "stowed")
# Plan angle of the arm's +u in (x, z), deg: deployed +z; the front arm stows toward +x,
# the rear toward -x, so the two never share floor.
STOW = {"front": 0.0}
ARMS = ("front",)
DEPLOY = 90.0
BASE_KEYS = ("runner-a", "runner-b", "bridge", "bridge-foot", "receiver-pad", "outrigger")
MU_FLOOR = 0.6                    # foot friction for the in-plane check (rubber on tile ~0.6)
PIVOT_GAP = 2.0                   # minimum clearance of the swinging tongue to the runner


def runner_flank():
    return RUNNER_Z["drive"][1]


def tip_centre():
    """u of the arm's tip centre (deployed tip edge at ARM['reach'])."""
    return ARM["reach"] - PIVOT_Z - ARM["w"] / 2


def tongue_root():
    """u of the tongue's end when home: the notch floor."""
    return runner_flank() - NOTCH["depth"] - PIVOT_Z


def arm():
    """The outrigger in its own frame (u, w): a 50 mm capsule from the root to the tip, a
    24 mm tongue toward the runner, the pivot slot along u."""
    r = ARM["w"] / 2
    body = f.capsule((ARM["body_root"], 0.0), (tip_centre(), 0.0), r)
    tw = ARM["tongue_w"] / 2
    tongue = box(tongue_root(), -tw, ARM["body_root"] + 5.0, tw)
    poly = f.join(body, tongue, fillet=4.0)
    slot = f.capsule((-ARM["slide"], 0.0), (0.0, 0.0), ARM["slot_w"] / 2)
    return A.finish(f.orient_polygons(poly.difference(slot)))


def arm_pockets():
    """The elevator head's sliding seat on the arm's floor face."""
    seat = f.capsule((-ARM["slide"], 0.0), (0.0, 0.0), ARM["head_r"])
    return [A.Pocket(seat, ARM["head_depth"], "floor face (underside)",
                     "pivot elevator head, sliding seat")]


def bridge():
    """One bridge in plan (x, z), drawn at x 0: the 64 mm strip, widened to 84 mm over the
    drive runner and the arm's root, holes for the two base bolts and the pivot."""
    z0, z1 = BRIDGE["z"]
    w, e = BRIDGE["w"] / 2, BRIDGE["end_w"] / 2
    poly = f.join(box(-w, z0, w, z1), box(-e, BRIDGE["end_from"], e, z1), fillet=12.0)
    poly = poly.buffer(-10.0).buffer(10.0)
    for z in (*BOLT_Z.values(), PIVOT_Z):
        poly = poly.difference(f.disc((0.0, z), BRIDGE["hole"] / 2))
    return A.finish(f.orient_polygons(poly))


def notch(x):
    """The lock notch in the drive runner's outer edge at bridge x."""
    h = ARM["tongue_w"] / 2 + NOTCH["fit"]
    z = runner_flank()
    return box(x - h, z - NOTCH["depth"], x + h, z + 5.0)


def runners(v):
    """(plain, drive) runner outlines: fork_merged's, flares cut off, trimmed to RUNNER_X,
    the rear bolt hole moved to the new rear bridge, the drive runner notched."""
    out = []
    for key, side in (("runner-a", "plain"), ("runner-b", "drive")):
        prof = M._profile(v, key)
        assert prof is not None
        poly = prof.poly
        z0, z1 = RUNNER_Z[side]
        holes = [Polygon(r) for r in poly.interiors]
        bolt = {i: [h for h in holes if h.distance(Point(x, BOLT_Z[side])) < 1e-6]
                for i, x in enumerate(OLD_X)}
        holes = [h for h in holes if not any(h in b for b in bolt.values())]
        keep = Polygon(poly.exterior).intersection(box(RUNNER_X[0], z0, RUNNER_X[1], z1))
        keep = f.join(keep).buffer(-6.0).buffer(6.0)
        if side == "drive":
            (x0, x1), r = LOBE["x"], LOBE["r"]
            lobe = box(x0, z0 + 20.0, x1, LOBE["z"]).buffer(-r).buffer(r)
            keep = f.join(keep, lobe.intersection(box(x0 - r, z0, x1, LOBE["z"])),
                          fillet=r)
            keep = Polygon(th._one(keep).exterior).difference(notch(BRIDGE["x"][0]))
        # Holes last: the fillets above would close them.
        cut = [h for h in holes if h.within(keep)] + [
            translate(h, xoff=BRIDGE["x"][i] - OLD_X[i]) for i, hs in bolt.items() for h in hs]
        keep = keep.difference(unary_union(cut))
        out.append(A.finish(f.orient_polygons(th._one(keep))))
    return out


def shift_pockets(pockets):
    """The runners' elevator head pockets follow their bridges."""
    out = []
    for p in pockets:
        c = p.poly.centroid
        for old, new in zip(OLD_X, BRIDGE["x"], strict=True):
            if abs(c.x - old) < 1.0:
                p = A.Pocket(translate(p.poly, xoff=new - old), p.depth, p.face, p.label)
        out.append(p)
    return out


# ---- placement ---------------------------------------------------------------------------

def ry_plan(deg):
    """World rotation about +y that turns the plan direction +x toward +z by `deg`."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def arm_pose(which, state, home=None):
    """(plan angle deg, arm-origin x, arm-origin z) of the front or rear arm. Home (locked)
    by default when deployed, pulled out when stowed."""
    phi = DEPLOY if state == "deployed" else STOW[which]
    home = (state == "deployed") if home is None else home
    x = BRIDGE["x"][0 if which == "front" else 1]
    s = 0.0 if home else ARM["slide"]
    c, si = math.cos(math.radians(phi)), math.sin(math.radians(phi))
    return phi, x + s * c, PIVOT_Z + s * si


def arm_matrix(which, state, home=None):
    """The `pre` 4x4 for the arm's sketch (u, w) on the "y" axes (sketch u -> world x before
    the turn): rotate in plan by the pose angle, then move to the arm origin."""
    phi, x, z = arm_pose(which, state, home)
    return M.mat4(ry_plan(phi), (x, 0.0, z))


def places(state="deployed"):
    """{profile key: [(axis, lo, hi, body, group, pre)]} for this module's base pieces, in
    `fork_merged.scene_places` form (the bridge sketch is drawn at x 0)."""
    return {
        "bridge": [("y", T, 2 * T, "frame", "base", M.mat4(None, (x, 0.0, 0.0)))
                   for x in BRIDGE["x"]],
        "outrigger": [("y", 0.0, T, "frame", "base", arm_matrix(w, state)) for w in ARMS],
    }


def hardware(state="deployed"):
    """This base's fittings for the scene and basket owners, replacing fork_merged_scene_hw's
    `base` (wing nuts at x -72 and 440): [(item, role, world (x, y, z) of the shank axis at
    the floor, axis, frame)]. The pivot set moves with the arm; the frame is "frame"."""
    out = []
    for x in BRIDGE["x"]:
        for z in BOLT_Z.values():
            out += [("1/4-20 x 1-1/2 in zinc elevator bolt", "base bolt, head under the runner",
                     (x, 0.5, z), "y", "frame"),
                    ("1/4 x 1 in fender washer", "base bolt, on the bridge", (x, 2 * T, z),
                     "y", "frame"),
                    ("1/4-20 nylon lock nut", "base bolt, set once", (x, 2 * T + 1.25, z),
                     "y", "frame")]
    for which in ARMS:
        _, ax, az = arm_pose(which, state)
        x = BRIDGE["x"][0 if which == "front" else 1]
        out += [("1/4-20 x 1-1/2 in zinc elevator bolt", f"{which} outrigger pivot, head in "
                 f"the arm's sliding seat (arm origin {ax:.0f}, {az:.0f})",
                 (x, ARM["head_depth"] - 2.49, PIVOT_Z), "y", "frame"),
                ("1/4 x 1 in fender washer", f"{which} outrigger pivot, on the bridge",
                 (x, 2 * T, PIVOT_Z), "y", "frame"),
                ("1/4-20 nylon lock nut", f"{which} outrigger pivot, running fit",
                 (x, 2 * T + 1.25, PIVOT_Z), "y", "frame")]
    return out


def world_plan(poly, pre):
    """A plan sketch (a, b) under `pre @ AXES['y']`, as a world (x, z) polygon."""
    m = pre @ M.mat4(M.AXES["y"])
    xyz = np.c_[np.asarray(poly.exterior.coords), np.zeros(len(poly.exterior.coords))]
    w = xyz @ m[:3, :3].T + m[:3, 3]
    return Polygon(w[:, [0, 2]])


# ---- the variant -------------------------------------------------------------------------

def apply(v, state="deployed"):
    """Edit a fork_merged variant in place: unflared trimmed runners with the lock notches,
    permanent narrow bridges, no bridge feet, two outriggers placed in `state`."""
    ra, rb = runners(v)
    M._set(v, "runner-a", "Plain runner, unflared, trimmed to the packed envelope", ra, 1)
    M._set(v, "runner-b", "Drive runner, unflared, trimmed, fixed rear lobe, outrigger "
           "lock notch", rb, 1)
    for key in ("runner-a", "runner-b"):
        if key in v.pockets:
            v.pockets[key] = shift_pockets(v.pockets[key])
    M._set(v, "bridge", "Base bridge, permanent (two lock-nutted elevator bolts) and "
           "outrigger pivot", bridge(), 2)
    v.pockets.pop("bridge", None)
    M._drop(v, "bridge-foot")
    M._set(v, "outrigger", "Swing outrigger: slot, tongue, sliding head seat", arm(),
           len(ARMS), after="bridge")
    v.pockets["outrigger"] = arm_pockets()
    v.place["bridge"] = lambda _v: places(state)["bridge"]
    v.place["outrigger"] = lambda _v: places(_v.dims["fold"]["state"])["outrigger"]
    v.dims["fold"] = {"state": state}
    v.dims["checks"]["footprint"] = footprint(v)
    return v


@cache
def _merged():
    return M.variant()


def variant(state="deployed"):
    """fork_merged's variant with this base (a fresh copy each call)."""
    v = M.variant()
    return apply(v, state)


def set_state(v, state):
    v.dims["fold"]["state"] = state
    v.place["bridge"] = lambda _v: places(state)["bridge"]
    return v


# ---- floor contacts, mass, tipping -------------------------------------------------------

def contacts(v, state="deployed"):
    """Floor contact outlines in plan (x, z): the runners and the outriggers."""
    prof = {p.key: p.poly for p in v.profiles}
    out = []
    for key in ("runner-a", "runner-b"):
        poly = prof[key]
        out.append(Polygon([(x, z) for x, z in poly.exterior.coords]))
    for _ax, _lo, _hi, _b, _g, pre in places(state)["outrigger"]:
        out.append(world_plan(prof["outrigger"], pre))
    return out


def footprint(v, state="deployed"):
    """Contacts as (x0, x1, z0, z1) boxes, the form fork_merged_checks reads."""
    return [(c.bounds[0], c.bounds[2], c.bounds[1], c.bounds[3]) for c in contacts(v, state)]


STEEL_BASE = ("base elevator bolts, lock nuts, washers, pivots", 0.14)


def mass(v, i=50):
    """(N, CoG world) of the empty machine at tilt index i: placed wood (RHO_PLY) and the
    steel lumps of fork_merged, its base lump replaced by this base's fittings."""
    prof = {p.key: p.poly for p in v.profiles}
    m_tot, mom = 0.0, np.zeros(3)
    for key, _n, m, lo, hi, _ax, _body in M.pieces(v, i):
        poly = prof[key]
        kg = poly.area * (hi - lo) * M.RHO_PLY
        c = poly.centroid
        mom += kg * (m[:3, :3] @ np.array([c.x, c.y, (lo + hi) / 2]) + m[:3, 3])
        m_tot += kg
    for _what, kg, where in M.STEEL:
        if where == "base":
            kg = STEEL_BASE[1]
            at = np.array([sum(BRIDGE["x"]) / 2, 2 * T, 60.0])
        else:
            at = np.array(M._steel_at(where, i))
        mom += kg * at
        m_tot += kg
    return m_tot * 9.81, mom / m_tot, m_tot


def tipping(v, i=50, lateral=th.LATERAL, height=None, state="deployed"):
    """SF against `lateral` N at the lip, sideways (both ways, across z) and fore-aft (both
    ways, along x), on the convex hull of the floor contacts at the CoG's line."""
    weight, cg, kg = mass(v, i)
    hull = unary_union(contacts(v, state)).convex_hull
    h = th.LIP_XY[1] if height is None else height
    cut_z = hull.intersection(LineString([(cg[0], -2000), (cg[0], 2000)])).bounds
    cut_x = hull.intersection(LineString([(-2000, cg[2]), (2000, cg[2])])).bounds
    arms = {"plain": cg[2] - cut_z[1], "drive": cut_z[3] - cg[2],
            "front": cg[0] - cut_x[0], "rear": cut_x[2] - cg[0]}
    sf = {k: weight * a / (lateral * h) for k, a in arms.items()}
    return {"tilt": float(th.mech()["tilt"][i]), "empty_N": round(weight, 1),
            "kg": round(kg, 2), "cg": tuple(round(float(x), 1) for x in cg),
            "arms_mm": {k: round(float(a), 1) for k, a in arms.items()},
            "sf": {k: round(float(s), 3) for k, s in sf.items()},
            "lever_needed_mm": round(M.LATERAL_SF * lateral * h / weight, 1)}


# ---- loads -------------------------------------------------------------------------------

def tip_reactions(v, i=50):
    """At the sideways tipping limit toward the drive side the whole weight stands on the
    outrigger tip and the rear lobe's corner, shared by the lever rule in x."""
    weight, cg, _ = mass(v, i)
    xf, xr = BRIDGE["x"][0], LOBE["x"][1] - LOBE["r"]
    share = {"front": (xr - cg[0]) / (xr - xf), "lobe": (cg[0] - xf) / (xr - xf)}
    return {k: weight * min(1.0, max(0.0, s)) for k, s in share.items()}


def checks(v):
    """Member and joint checks of the base under the empty-machine tipping limit (the whole
    weight on the outrigger tips, the most a 50 N or larger shove can put there), against
    fork_thin's working allowables. Each a `fork_thin.Check`."""
    out = []
    r = max(tip_reactions(v, i)["front"] for i in (0, 50, 80))
    tip = ARM["reach"] - 5.0                 # reaction 5 mm inside the rounded tip
    e = BRIDGE["z"][1]                       # bridge end: the arm's fulcrum
    p = PIVOT_Z
    bolt_t = r * (tip - e) / (e - p)         # pivot bolt pulls the arm up
    bear = r + bolt_t                        # bridge end presses the arm down
    allow = th.ALLOW["work"]
    w = ARM["w"]
    out.append(th.Check("Outrigger", "arm bending at the bridge end (tip reaction x "
                        f"{tip - e:.0f} mm)", "tip", r * (tip - e) * 6 / (w * T**2),
                        allow["bend"]))
    out.append(th.Check("Outrigger", "bridge end bearing on the arm face (50 x 10 mm strip)",
                        "tip", bear / (w * 10.0), 5.0))
    head = math.pi * (12.8 ** 2 - (ARM["slot_w"] / 2) ** 2)
    floor = T - ARM["head_depth"]
    out.append(th.Check("Outrigger", "pivot head bearing on the seat floor", "tip",
                        bolt_t / head, 5.0))
    out.append(th.Check("Outrigger", f"pivot head punching shear through the {floor:g} mm "
                        "floor (rolling shear 2.0)", "tip",
                        bolt_t / (math.pi * 25.6 * floor), 2.0))
    out.append(th.Check("Outrigger", "pivot bolt 1/4-20 tension (Grade 2, 250 MPa)", "tip",
                        bolt_t / 20.5, 250.0))
    # In-plane: friction at the tip twists the arm about the pivot; the tongue carries it.
    arm_r = tip - p
    tongue_r = p - (runner_flank() - NOTCH["depth"] / 2)
    f_t = MU_FLOOR * r * arm_r / tongue_r
    out.append(th.Check("Outrigger", "tongue bearing on the notch wall (12 x 10 mm)", "tip",
                        f_t / (T * NOTCH["depth"]), allow["bear"]))
    out.append(th.Check("Outrigger", "tongue root shear (24 x 12 mm), rolling 2.0", "tip",
                        f_t / (ARM["tongue_w"] * T), 2.0))
    out.append(th.Check("Drive runner", "notch wall shear-out beside the tongue (10 mm)",
                        "tip", f_t / (2 * NOTCH["depth"] * T), allow["shear"]))
    # The bridge carries the arm's moment back to the runner at its outer edge.
    m_root = r * (tip - runner_flank())
    out.append(th.Check("Base bridge", f"root bending at the drive runner edge "
                        f"({BRIDGE['end_w']:g} mm wide)", "tip",
                        m_root * 6 / ((BRIDGE["end_w"] - BRIDGE["hole"]) * T**2),
                        allow["bend"]))
    lever = runner_flank() - BOLT_Z["drive"]
    t_base = m_root / lever
    out.append(th.Check("Base bridge", "drive base bolt tension (fender on the bridge, "
                        "467 mm2 face)", "tip", t_base / 467.0, 5.0))
    out.append(th.Check("Drive runner", "elevator head bearing under the runner", "tip",
                        t_base / head, 5.0))
    # Self weight between the runners (the receiver pad's 80 N, as fork_merged_base).
    span = RUNNER_Z["drive"][0] - RUNNER_Z["plain"][1]
    out.append(th.Check("Base bridge", "80 N receiver between the runners", "work",
                        80 * span / 4 * 6 / (BRIDGE["w"] * T**2), allow["bend"]))
    tips = [tipping(v, i) for i in (0, 50, 80)]
    out += [th.Check("Machine", f"tipping toward the {side} side, empty, 50 N sideways at "
                     f"the lip, tilt {tp['tilt']:+.0f}", "tip", 1.0, tp["sf"][side])
            for tp in tips for side in ("plain", "drive")]
    return out


def loads(v):
    """The numbers behind `checks`, for the report."""
    r = max(tip_reactions(v, i)["front"] for i in (0, 50, 80))
    tip, e, p = ARM["reach"] - 5.0, BRIDGE["z"][1], PIVOT_Z
    bolt_t = r * (tip - e) / (e - p)
    return {"tip_reaction_N": round(r, 1), "pivot_bolt_N": round(bolt_t, 1),
            "bridge_end_bearing_N": round(r + bolt_t, 1),
            "arm_moment_Nm": round(r * (tip - e) / 1000, 2),
            "bridge_root_moment_Nm": round(r * (tip - runner_flank()) / 1000, 2),
            "tongue_force_N": round(MU_FLOOR * r * (tip - p) /
                                    (p - runner_flank() + NOTCH["depth"] / 2), 1)}


# ---- geometry faults ---------------------------------------------------------------------

def swing_faults(v):
    """The pulled-out tongue clears the runner over the whole swing; home, it sits in the
    notch; stowed arms stay off the runner and off each other."""
    out = []
    prof = {p.key: p.poly for p in v.profiles}
    rb = Polygon(prof["runner-b"].exterior)
    arm_poly = prof["outrigger"]
    for which in ARMS:
        a0, a1 = sorted((DEPLOY, STOW[which]))
        for phi in np.linspace(a0, a1, 31):
            x = BRIDGE["x"][0 if which == "front" else 1]
            c, s = math.cos(math.radians(phi)), math.sin(math.radians(phi))
            pre = M.mat4(ry_plan(phi), (x + ARM["slide"] * c, 0.0, PIVOT_Z + ARM["slide"] * s))
            gap = world_plan(arm_poly, pre).distance(rb)
            if gap < PIVOT_GAP:
                out.append(f"{which} arm pulled out at {phi:.0f} deg: {gap:.1f} mm to the "
                           "drive runner")
                break
        home = world_plan(arm_poly, arm_matrix(which, "deployed"))
        if home.intersection(rb).area > 1.0:
            out.append(f"{which} arm home overlaps the drive runner")
        x = BRIDGE["x"][0 if which == "front" else 1]
        if home.intersection(notch(x)).area < ARM["tongue_w"] * (NOTCH["depth"] - 1):
            out.append(f"{which} tongue does not fill its notch")
    stowed = [world_plan(arm_poly, arm_matrix(w, "stowed")) for w in ARMS]
    out += [f"stowed {w} arm within 5 mm of the drive runner"
            for w, s in zip(ARMS, stowed, strict=True) if s.distance(rb) < 5.0]
    return out


def clearance_faults(v, state):
    """Base pieces against every other placed piece at rest, LEVEL and full pour (the
    prisms of `fork_merged.world_prism`); 3 mm wherever their heights overlap."""
    prof = {p.key: p.poly for p in v.profiles}
    set_state(v, state)
    out = []
    own = ("bridge", "outrigger")
    for i in (0, 50, 80):
        prisms = [(k, n, M.world_prism(prof[k], m, lo, hi))
                  for k, n, m, lo, hi, _ax, _b in M.pieces(v, i)]
        mine = [p for p in prisms if p[0] in own]
        rest = [p for p in prisms if p[0] not in BASE_KEYS]
        for k, n, slabs in mine:
            for k2, n2, slabs2 in rest:
                for poly, (y0, y1) in slabs:
                    for poly2, (y2, y3) in slabs2:
                        if min(y1, y3) - max(y0, y2) <= -M.MIN_GAP:
                            continue
                        if poly.distance(poly2) < M.MIN_GAP:
                            out.append(f"{state} {k} {n} / {k2} {n2} at tilt index {i}")
    return sorted(set(out))


def faults(v):
    out = []
    for key in ("runner-a", "runner-b", "bridge", "outrigger"):
        p = M._profile(v, key)
        assert p is not None
        fl = th.router_faults(p.poly) + M.pocket_faults(p.poly, v.pockets.get(key, []))
        out += [f"{key}: {x}" for x in fl]
    out += swing_faults(v)
    for state in STATES:
        out += clearance_faults(v, state)
    set_state(v, "deployed")
    for c in checks(v):
        if c.sf < M.LATERAL_SF - 1e-9:
            out.append(f"{c.part}: {c.check} SF {c.sf:.2f}")
    if len(SETUP) > 4:
        out.append(f"setup takes {len(SETUP)} hand actions")
    return out


# ---- pack --------------------------------------------------------------------------------

def _scene():
    from spiderpig import fork_merged_scene as S
    return S, S.build()


def core_points(tilt=PACK_TILT, wood_only=False, scene=None):
    """World vertices of every rigid-core solid at `tilt` (the merged scene: wood and
    installed hardware, the bottle, webbing, loose kit, level pins and the merged base
    left out). (points, labels)."""
    S, sc = scene or _scene()
    from spiderpig.fork_merged_scene_parts import apply as apply_t
    st = S.assembled(sc, tilt, bottle=False)
    pins = {s.id for s in sc.pins}
    pts, tags = [], []
    for s in sc.solids:
        w = st.get(s.id)
        if w is None or s.id in pins or s.kind not in ("wood", "hardware"):
            continue
        if s.kind == "wood" and s.key in BASE_KEYS:
            continue
        if s.kind == "hardware" and (s.role == "base" or wood_only):
            continue
        v_ = apply_t(s.own_mesh()[0], w @ s.place)
        pts.append(v_)
        tags += [s.key or s.name] * len(v_)
    return np.vstack(pts), tags


def base_points(v, state="stowed"):
    """World corners of this module's base pieces in `state`, plus the base fittings'
    extents (nuts on the bridges, heads under the runners and arms)."""
    set_state(v, state)
    prof = {p.key: p.poly for p in v.profiles}
    pts = []
    for k, _n, m, lo, hi, _ax, _b in M.pieces(v):
        if k not in ("runner-a", "runner-b", "bridge", "outrigger", "receiver-pad"):
            continue
        xy = np.asarray(prof[k].exterior.coords)
        for c in (lo, hi):
            q = np.c_[xy, np.full(len(xy), c)]
            pts.append(q @ m[:3, :3].T + m[:3, 3])
    top = 2 * T + 1.25 + 8.33          # fender washer and 1/4-20 nylon lock nut on a bridge
    pts += [np.array([[x, top, z], [x, 0.5, z]]) for x in BRIDGE["x"]
            for z in (*BOLT_Z.values(), PIVOT_Z)]
    set_state(v, "deployed")
    return np.vstack(pts)


def box_of(points):
    lo, hi = points.min(0), points.max(0)
    return lo, hi, float(np.prod(hi - lo)) / 1e6


def min_box(points, n=1500, seed=7):
    """Smallest box over sampled rotations then a local refinement (litres, dims)."""
    from scipy.spatial import ConvexHull
    from scipy.spatial.transform import Rotation
    h = points[ConvexHull(points).vertices]
    # scipy's stub omits the keyword-only random_state it still takes (rng= draws others)
    rnd = Rotation.random(n, random_state=seed)  # pyright: ignore[reportCallIssue]
    rots = np.concatenate([rnd.as_matrix(), [np.eye(3)]])
    vols = [np.prod((h @ r.T).max(0) - (h @ r.T).min(0)) for r in rots]
    best_v, best_r = float(min(vols)), rots[int(np.argmin(vols))]
    rng = np.random.default_rng(seed)
    for s in (0.1, 0.03, 0.01):
        for _ in range(300):
            r = Rotation.from_rotvec(rng.normal(0, s, 3)).as_matrix() @ best_r
            q = h @ r.T
            vol = float(np.prod(q.max(0) - q.min(0)))
            if vol < best_v:
                best_v, best_r = vol, r
    q = h @ best_r.T
    return round(best_v / 1e6, 1), [round(float(d), 1) for d in q.max(0) - q.min(0)]


def pack(v, scene=None):
    """The packed bundle, upright on its runners at PACK_TILT with the arms stowed, as the
    axis box (mm, litres); the smallest box over every orientation; and the bounds that no
    rigid core of this frame can beat (the core alone, and its wood alone)."""
    scene = scene or _scene()
    core, _ = core_points(PACK_TILT, scene=scene)
    pts = np.vstack([core, base_points(v, "stowed")])
    lo, hi, litres = box_of(pts)
    best = min_box(pts)
    wood, _ = core_points(PACK_TILT, wood_only=True, scene=scene)
    inside = bool(np.all(base_points(v, "stowed").min(0) >= core.min(0) - [0, 1, 0]) and
                  np.all(base_points(v, "stowed").max(0) <= core.max(0)))
    return {"tilt": PACK_TILT, "upright_mm": [round(float(d), 1) for d in hi - lo],
            "upright_L": round(litres, 1), "lo": lo.round(1).tolist(),
            "hi": hi.round(1).tolist(), "best_L": best[0], "best_mm": best[1],
            "core_only_best_L": min_box(core)[0], "wood_only_best_L": min_box(wood)[0],
            "base_inside_core_box": inside, "meets_150": litres <= TARGET_L}


SCAN_TILTS = (-50, -40, -30, -20, -10, 0, 10, 20, 30)


def pack_scan(scene=None, tilts=SCAN_TILTS):
    """Upright and best box of the core at each tilt: where packing is smallest."""
    scene = scene or _scene()
    out = {}
    for t in tilts:
        core, _ = core_points(float(t), scene=scene)
        out[t] = {"upright_L": round(box_of(core)[2], 1), "best_L": min_box(core, n=600)[0]}
    return out


def what_it_takes(p):
    """How far each core dimension would have to shrink, alone, for the upright bundle to
    reach TARGET_L."""
    dims = p["upright_mm"]
    vol = float(np.prod(dims))
    need = vol / (TARGET_L * 1e6)
    names = ("length x (tray and drive at rest, rod)", "height y (posts to the lip)",
             "width z (plain bolt head to drive plunger)")
    return {n: {"now_mm": d, "max_mm": round(d / need, 1), "cut_mm": round(d - d / need, 1)}
            for n, d in zip(names, dims, strict=True)}


# ---- setup, counts, cost -----------------------------------------------------------------

SETUP = [
    "Lift the machine out by both posts and stand it on its runners (one person, ~13 kg).",
    "Swing the outrigger out from under the drive side and push it home 16 mm: the "
    "tongue enters its notch in the drive runner.",
    "Crank from rest to LEVEL and check the empty swing and the hold seat.",
]
PACK_STEPS = [
    "Crank to rest (-50 deg) and let the hold seat.",
    "Pull the outrigger out 16 mm and swing it in along the drive runner.",
    "Lift the machine into its bag.",
]
HARDWARE_DELTA = [      # (item, qty change, usd each, why) against fork_merged's basket
    ("1/4-20 zinc wing nut", -4, 0.09, "the bridges are permanent"),
    ("1/4-20 nylon lock nut", +4, 0.08, "base bolts set once by the shop"),
    ("1/4-20 x 1-1/2 in zinc elevator bolt", +1, 0.27, "outrigger pivot, head in the arm"),
    ("1/4 x 1 in fender washer", +1, 0.12, "outrigger pivot, under the nut"),
    ("1/4-20 nylon lock nut", +1, 0.08, "outrigger pivot, running fit"),
]
MERGED = {"pieces": 57, "profiles": 37, "glue_ups": 17, "skus": 28, "hw_pieces": 138,
          "shop_steps": 39, "setup_steps": 11, "setup_min": (3.7, 8.3), "people": 2,
          "packed_L": 148.1, "basket": 131.52, "cut_m": 50.52, "tip_sf": 1.644}


def cut_m(v):
    return sum((p.poly.exterior.length + sum(r.length for r in p.poly.interiors)) * p.qty
               for p in v.profiles) / 1000


def wood_cost(length_m, base):
    """fork_merged's council model: a third of the baseline fixed, the rest by cut length
    against T12L's 30.5 m."""
    return base * (1 / 3 + 2 / 3 * length_m / 30.5)


def counts(v, merged=None):
    merged = merged or _merged()
    base_cut = cut_m(merged)
    mine = cut_m(v)
    # The merged ledger's 50.52 m counts its pocketed profiles' paths too; carry the delta.
    cut = MERGED["cut_m"] + (mine - base_cut)
    hw_usd = sum(q * u for _, q, u, _ in HARDWARE_DELTA)
    skus = MERGED["skus"] - 1          # the wing nut is gone; every addition is stocked
    basket = MERGED["basket"] + hw_usd
    wood = {b: round(wood_cost(cut, b), 2) for b in (100.0, 145.0)}
    return {
        "pieces": sum(p.qty for p in v.profiles), "profiles": len(v.profiles),
        "glue_ups": MERGED["glue_ups"] - 1,      # the four feet are gone
        "skus": skus, "hw_pieces": MERGED["hw_pieces"] + sum(q for _, q, _, _ in
                                                             HARDWARE_DELTA),
        "shop_steps": MERGED["shop_steps"] + 1,   # pivots fitted; base bolts already counted
        "setup_actions": len(SETUP), "people": 1,
        "setup_min": (round(len(SETUP) * 20 / 60, 1), round(len(SETUP) * 45 / 60, 1)),
        "area_m2": round(M.area_m2(v), 3), "area_m2_merged": round(M.area_m2(merged), 3),
        "cut_m": round(cut, 2), "cut_delta_m": round(mine - base_cut, 2),
        "basket": round(basket, 2), "basket_delta": round(hw_usd, 2),
        "wood_usd": wood, "taxed_at_145": round((145.0 + basket) * 1.07, 2),
        "taxed_model": {b: round((w + basket) * 1.07, 2) for b, w in wood.items()},
    }


def bom_delta(v, merged=None):
    """Wood profiles added, removed and changed against fork_merged."""
    merged = merged or _merged()
    a = {p.key: p for p in merged.profiles}
    b = {p.key: p for p in v.profiles}
    rows = []
    for k in sorted(set(a) | set(b)):
        pa, pb = a.get(k), b.get(k)
        if pa and pb and pa.qty == pb.qty and abs(pa.poly.area - pb.poly.area) < 1:
            continue
        rows.append({"key": k, "qty": (pa.qty if pa else 0, pb.qty if pb else 0),
                     "area_cm2": (round(pa.poly.area / 100, 1) if pa else 0,
                                  round(pb.poly.area / 100, 1) if pb else 0)})
    return rows


# ---- report ------------------------------------------------------------------------------

def transforms():
    """Every base piece's world 4x4 (sketch frame on the "y" axes), by state."""
    out = {}
    for state in STATES:
        rows = {}
        for key, spots in places(state).items():
            rows[key] = [np.round(pre @ M.mat4(M.AXES["y"]), 3).tolist()
                         for *_, pre in spots]
        out[state] = rows
    return out


def report(v, scene=None, scan=False):
    scene = scene or _scene()
    p = pack(v, scene)
    rep = {
        "pack": p, "what_it_takes": what_it_takes(p),
        "tipping": {str(i): tipping(v, i) for i in (0, 50, 80)},
        "loads": loads(v),
        "checks": [{"part": c.part, "check": c.check, "case": c.case,
                    "demand": round(c.demand, 3), "allow": c.allow, "sf": round(c.sf, 3)}
                   for c in checks(v)],
        "faults": faults(v), "counts": counts(v), "bom_delta": bom_delta(v),
        "setup": SETUP, "pack_steps": PACK_STEPS,
        "transforms": transforms(),
        "arm_poses": {w: {s: [round(x, 2) for x in arm_pose(w, s)] for s in STATES}
                      for w in ARMS},
    }
    if scan:
        rep["pack_scan"] = pack_scan(scene)
    return rep


def write(v, folder=OUT, scan=True):
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for key in ("runner-a", "runner-b", "bridge", "outrigger"):
        p = M._profile(v, key)
        assert p is not None
        path = folder / f"{key}.dxf"
        A.dxf(p.poly, v.pockets.get(key, []), path)
        w_, h_ = th.bbox_wh(p.poly)
        rows.append([path.name, p.part, p.qty, round(w_, 1), round(h_, 1),
                     round(p.poly.area / 100, 1), len(p.poly.interiors)])
    with (folder / "parts.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2", "holes"])
        w.writerows(rows)
    rep = report(v, scan=scan)
    (folder / "feet.json").write_text(json.dumps(rep, indent=1, default=str))
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--no-scan", action="store_true")
    a = ap.parse_args(argv)
    rep = write(variant(), a.out, scan=not a.no_scan)
    print(json.dumps({k: rep[k] for k in ("pack", "what_it_takes", "loads", "faults",
                                          "counts")}, indent=1, default=str))
    print(json.dumps({k: v["sf"] for k, v in rep["tipping"].items()}, indent=1))


if __name__ == "__main__":
    main()
