"""Fork Travel concept. Two pre-pinned side frames with five removable crosspieces.

Objects are in millimetres. The local tray coordinate u points along the bottle,
from its lip to its heel. The existing products and fabrication orders are untouched.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
from ezdxf import filemanagement as ezdxf
from scipy.spatial.transform import Rotation
from shapely import Point, Polygon, box

from spiderpig import cradle_forms as f
from spiderpig import cradle_forms_stock as stock
from spiderpig import fork_mounts as mounts

OUT = Path("build/fork")
PUBLIC = Path("viewer/public/fork-travel.json")
PARK = -50
# Front has the larger, rounded receiver platform. Keys and slots are match-drilled.
TIES = [("landing", -72, 110), ("stretcher", 440, 32)]
CROSS = ["front", "rear", "heel", "landing", "stretcher"]
SIZES = tuple(f.SIZES)


def base(m):
    for side, z0, z1 in [("idle", -235, -106), ("drive", 120, 278)]:
        rail = box(-192, z0, 516, z1).buffer(-39).buffer(39)
        # Leave full width at the two landing pads and beneath the permanent feet.
        centres = [(-72, -130 if side == "idle" else 151),
                   (440, -130 if side == "idle" else 151)]
        rail = f.holes(rail, *centres, r=3.3)
        m.panel(side.title()+" runner", "base", rail, 0, 18, axis="y")
        m.parts[-1]["pack_group"] = side
    for name, x, r in TIES:
        start = len(m.parts)
        outline = box(x-32, -151, x+32, 173).buffer(-15).buffer(15)
        if name == "landing":
            outline = f.join(outline, f.disc((x, 0), r), fillet=21)
        outline = f.holes(outline, (x, -130), (x, 151), r=3.3)
        m.panel(name.title()+" bridge", "base", outline, 18, 36, axis="y")
        if name == "landing":
            ring = f.disc((x, 0), 78).difference(f.disc((x, 0), 75))
            m.panel("Receiver index", "base", ring, 36, 37, "bronze", axis="y")
        for z in (-130, 151):
            m.turned("Bridge keeper", "pivot", "black",
                     [(36, 0), (36, 13), (40, 19), (47, 19), (49, 14), (49, 0)],
                     (x, 0, z), "y", n=24)
        f._mark(m, start, name, False)
    # Same vessel and height. A wider removable flare projects forward another 40 mm.
    start = len(m.parts)
    f.receiver(m)
    for p in m.parts[start:]:
        v = np.array(p["vertices"]).reshape(-1, 3)
        if p["name"] in ("Catch funnel", "Funnel rim"):
            ratio = 1 + .2*np.clip((v[:, 1]-275)/56, 0, 1)
            v[:, 0] = (v[:, 0]+52)*ratio-52
            v[:, 2] *= ratio
        v[:, 0] -= 20
        p["vertices"] = v.round(4).flatten().tolist()


def restraint(m, size):
    """Geometry of the split shoulder stop and two webbing legs (not rated)."""
    start = len(m.parts)
    b = f.SIZES[size]
    tray = f.poses(m.rows)
    c = mounts._collar(size)
    a, h, r = c["ua"], c["ub"], c["outer"]
    bore = [(u, b.radius_at(u)+.4) for u in np.linspace(a, h, 14)]
    m.turned("Lined shoulder stop", "cradle", "strap",
             [(a, bore[0][1]), (a, r-3), (a+3, r), (h-2, r), (h, r-2),
              *reversed(bore)], axis="x", path=tray, n=56)
    m.turned("Collar binding", "cradle", "bronze", [(a+4, r+.3), (a+6, r+.3)],
             axis="x", path=tray, n=56)
    path, _ = mounts._leg_path(size, c)
    elev = math.radians(mounts._phi()[0])
    for side in (-1, 1):
        pts = [(u, rad*math.sin(elev)+d*math.cos(elev),
                side*(rad*math.cos(elev)-d*math.sin(elev)))
               for u, rad in path for d in (-10, 10)]
        tri = [[i, i+1, i+2] for i in range(len(pts)-2)]
        fs = np.array(tri)
        m.mesh("Bridle", "cradle", "strap", np.array(pts), np.vstack((fs, fs[:, ::-1])), tray)
    f._mark(m, start, "harness")


def tray(m, size):
    f.open_sides(m)
    # Use the same outer key stations as Fork. The central bearing blade
    # occupies only the rear 18 mm, with laminated ears at both ends.
    start, ps = len(m.parts), len(m.panels)
    f.fit_tray(m, size)
    m.parts[start:] = [p for p in m.parts[start:] if p["name"] not in ("Front V", "Heel pad")]
    heel = f.setting("fork", size)["heel_u"]
    m.panel("Heel pad", "cradle", box(heel-2, -55, heel, 38), -89, 89, "strap",
            f.poses(m.rows))
    f._mark(m, len(m.parts)-1, "heel")
    m.panels[ps:] = [p for p in m.panels[ps:] if p.name != "Front V"]
    setting = f.setting("fork", size)
    v = setting["front_v"]
    start = len(m.parts)
    # A narrow drain below the apex, behind the removable drip band.
    profile = Polygon([(-131, v-13), (131, v-13), (131, v+24), (24*math.sqrt(3), v+24),
                       (6, v+6/math.sqrt(3)), (6, v-4), (-6, v-4),
                       (-6, v+6/math.sqrt(3)), (-24*math.sqrt(3), v+24), (-131, v+24)])
    path = f.poses(m.rows)
    m.panel("Neck blade", "cradle", profile, 52, 70, "walnut", path, "x")
    for z in (-131, 89):
        m.panel("Neck ear", "cradle", box(z, v-13, z+42, v+24),
                34, 52, "walnut", path, "x")
    f._mark(m, start, "front")
    restraint(m, size)


def heel_slots():
    """Two radiused through slots for the webbing in the heel crosspiece."""
    a = math.radians(mounts._phi()[0])
    for side in (-1, 1):
        def end(d, side=side):
            return (side*(mounts.ANCHOR_RADIUS*math.cos(a) - d*math.sin(a)),
                    mounts.ANCHOR_RADIUS*math.sin(a) + d*math.cos(a))
        yield f.capsule(end(-10), end(10), 2)


def rib_face(rib, radius):
    """The back of the mortise must stop a screw head, including at the neck slot."""
    front, rear, heel = zip(*(f._mounts(f.setting("fork", k)) for k in SIZES), strict=True)
    stations = (*front, *rear, *heel)
    # Keep the decorative windows and journal holes, close the key apertures.
    face = Polygon(rib.exterior, [ring for ring in rib.interiors
                   if not any(Polygon(ring).contains(Point(p)) for p in stations)])
    face = f.holes(face, *rear, *heel, r=radius)
    return face.difference(f.capsule(front[0], front[-1], radius))


def finish(m):
    """Local jig drilling and short assembly slots after profile cutting.

    Match the park holes at level (service) and at rest (transport). The
    single service window on the idle upright clears a long straight key.
    """
    by_name = {}
    for p in m.panels:
        by_name.setdefault(p.name, []).append(p)
    for panel in m.panels:
        shape = panel.poly
        if panel.name in ("Landing bridge", "Stretcher bridge"):
            x = -72 if panel.name == "Landing bridge" else 440
            for z, sign in ((-130, -1), (151, 1)):
                for dx, radius in ((0, 3.3), (18, 4.15)):
                    shape = shape.difference(
                        f.capsule((x+dx, z), (x+dx, z+sign*10), radius))
        if panel.name.endswith("runner"):
            z = -130 if panel.hi <= 18 and shape.centroid.y < 0 else 151
            shape = f.holes(shape, (-54, z), (458, z), r=4)
        if panel.name == "Hinge tower":
            shape = shape.difference(f.capsule((52, 528), (52, 538), 6))
        if panel.name in ("Hinge tower", "Bow frame", "Lip bearing"):
            for a in (0, PARK):
                x, y, _ = f.world((0, -24, 0), (0, 550, 0, a))
                shape = f.holes(shape, (x, y), r=3.25)
        if panel.name == "Tray rib" or (panel.name == "Bearing land"
                                        and abs(shape.centroid.x) < 1):
            shape = f.holes(shape, (0, -24), r=3.25)
        if panel.name == "Tray rib":
            panel.lo, panel.hi = (131, 140) if panel.lo > 0 else (-140, -131)
        if panel.name == "Heel rest":
            panel.axis = "x"
            panel.lo, panel.hi = shape.bounds[0], shape.bounds[2]
            shape = box(-131, -58, 131, 42).difference(f.join(*heel_slots()))
        if panel.name == "Thrust case":
            shape = f.holes(shape, (0, 0), r=7.94)
        if panel.name.endswith(" key"):
            # Short tenons allow both cheeks to part with just 10 mm travel.
            if panel.lo > 0:
                panel.hi = 139
            else:
                panel.lo = -139
            # Finish the 6.3 mm pilot to an inch screw clearance.
            shape = f.holes(shape, shape.centroid.coords[0], r=3.35)
        panel.poly = f.orient_polygons(shape.simplify(.04))
    # The mesh order for each name follows the order of the wood solids.
    for part in m.parts:
        if part["name"] in ("front lock", "rear lock", "heel lock"):
            v = np.array(part["vertices"]).reshape(-1, 3)
            c = v[:, :2].mean(axis=0)
            v[:, :2] = c + (v[:, :2]-c)*3.175/3
            # The shoulder bears 3.5 mm below the outer face. Show the
            # exposed part of the screw only. The blind pilot is a shop op.
            side = np.sign(v[0, 2])
            v[:, 2] = side*np.minimum(np.abs(v[:, 2]), 145.5)
            part["vertices"] = v.round(4).flatten().tolist()
        if part["material"] not in f.WOOD:
            continue
        p = by_name[part["name"]].pop(0)
        v, t = f.prism(p.poly, p.lo, p.hi, p.axis)
        part.update(vertices=v.round(4).flatten().tolist(), faces=t.flatten().tolist())
    # Two depths of a single 9 mm outer ply, leaving 5.5 mm under the head.
    for panel in list(m.panels):
        if panel.name == "Tray rib":
            side = 1 if panel.lo > 0 else -1
            for label, a, b, radius in [("Rib backing", 140, 145.5, 3.35),
                                        ("Rib face", 145.5, 149, 5.1)]:
                m.panel(label, "cradle", rib_face(panel.poly, radius), a*side, b*side,
                        path=panel.path)
                m.parts[-1]["pack_group"] = "rib-left" if side == 1 else "rib-right"
    for part in list(m.parts):
        if part["name"].endswith(" lock"):
            v = np.asarray(part["vertices"]).reshape(-1, 3)
            u, y, z = v.mean(axis=0)
            side = np.sign(z)
            sec = [(side*a, r) for a, r in [(145.5, 0), (145.5, 4.76),
                                            (148.7, 4.76), (148.7, 0)]]
            m.turned(part["name"], "pivot", "black", sec[::int(side)], (u, y, 0),
                     path=part["poses"], n=24)
            f._mark(m, len(m.parts)-1, part["pack_group"])
    for z, tag in ((-130, "idle"), (151, "drive")):
        for u in (-54, 458):
            m.turned("Locator", "base", "steel", [(18, 0), (18, 4), (24, 4), (24, 0)],
                     (u, 0, z), "y", n=20)
            m.parts[-1]["pack_group"] = tag


def build(size="methuselah", *, finished=True):
    rows = f.motion.motion("rcm")
    m = f.Model("fork", rows)
    base(m)
    tray(m, size)
    f.parallel(m, 1)
    f.hinge_frame(m, -1)
    f.screw(m, rows[0]["points"]["O2"])
    if finished:
        finish(m)
    return m


def dxf(poly, path):
    """One closed part in mm. No project metadata, dimensions or hidden sheets."""
    doc = ezdxf.new("R2010", units=4)
    space = doc.modelspace()
    x, y, *_ = poly.bounds
    for ring in (poly.exterior, *poly.interiors):
        space.add_lwpolyline([(a-x, b-y) for a, b in list(ring.coords)[:-1]], close=True)
    if path.exists():
        old = ezdxf.readfile(path)
        paths = list(old.modelspace().query("LWPOLYLINE"))
        rings = [poly.exterior, *poly.interiors]
        matches = len(paths) == len(rings) and all(
            Polygon([(a, b) for a, b in ent.get_points("xy")]).hausdorff_distance(
                Polygon([(u-x, v-y) for u, v in ring.coords])) < 1e-5
            for ent, ring in zip(paths, rings, strict=True))
        if matches:
            return
    doc.saveas(path)


# Per-profile quantities are for the actual 9 mm birch cutting option.
# F01..F15 are shared with the previous concept and preserve their drawing units.
FILES = [
    ("X – K", 2), ("Lower bell", 2), ("Hinge tower", 2), ("Bow frame", 2),
    ("Nut cheek", 4), ("Swivel nut", 12), ("Thrust mount", 4), ("Thrust cap", 2),
    ("Handwheel", 2), ("Handwheel", 2), ("Bearing land", 4), ("Bearing land", 2),
    ("Lip bearing", 2), ("Rear V", 4), ("Heel rest", 2), ("Tray rib", 1),
    ("Tray rib", 1), ("Neck blade", 2), ("Idle runner", 2), ("Drive runner", 2),
    ("Landing bridge", 2), ("Stretcher bridge", 2), ("Sole", 2), ("Sole", 2),
    ("Inner haunch", 2), ("Haunch", 2), ("Haunch", 4), ("Bridge", 2),
    ("Thrust bridge", 2), ("Cover cleat", 4), ("Neck ear", 4), ("Saddle and heel keys", 6)
]


def profiles(m, folder, finished):
    folder.mkdir(exist_ok=True, parents=True)
    selected = []
    left = list(m.panels)
    for i, (name, n) in enumerate(FILES, start=1):
        target = "front key" if i == 32 else name
        p = next(j for j in left if j.name == target)
        left.remove(p)
        if i in (5, 11, 27, 30, 31):
            left.remove(next(j for j in left if j.name == name))
        if i == 6:
            left.remove(next(j for j in left if j.name == "Thrust case"))
        if i == 32:
            left = [j for j in left if not j.name.endswith(" key")]
        poly = box(0, 0, 42, 37) if i == 31 else stock.piece_of(name, p).poly
        if i in (16, 17):
            name = "Inner rib idle" if i == 16 else "Inner rib drive"
        file = f"F{i:02}"
        x, y, w, h = poly.bounds
        dxf(poly, folder/(file+".dxf"))
        selected.append((file, name, n, round(w-x, 3), round(h-y, 3)))
    if left:
        raise ValueError([p.name for p in left])
    extra = [("Small-part blanks", 2, box(0, 0, 200, 150)),
             ("Clear face", 1, box(0, 0, 473, 184).buffer(-12).buffer(12)),
             ("Lower return", 1, box(0, 0, 471, 94)),
             ("Upper return", 1, box(0, 0, 471, 106)),
             ("Shield end", 1, box(0, 0, 117, 180))]
    for index, (name, qty, poly) in enumerate(extra, start=33):
        dxf(poly, folder/f"F{index}.dxf")
        selected.append((f"F{index}", name, qty, poly.bounds[2], poly.bounds[3]))
    # Each inner rib gets a different outer skin. These replace the
    # second copies of F16 and F17 from the initial price comparison.
    for i, rib in enumerate((p for p in finished.panels if p.name == "Rib backing"), 38):
        dxf(rib.poly, folder/f"F{i}.dxf")
        x, y, w, h = rib.poly.bounds
        name = "Outer rib idle" if i == 38 else "Outer rib drive"
        selected.append((f"F{i}", name, 1, round(w-x, 3), round(h-y, 3)))
    with (folder/"profiles.csv").open("w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["file", "profile", "quote qty", "width mm", "height mm"])
        w.writerows(selected)
    return selected


def local_stock(m, folder):
    """Alternative for local cutting. Mill relief in 18 mm stock from each face."""
    panels = [replace(p, poly=rib_face(p.poly, 3.35)) if p.name == "Tray rib" else p
              for p in m.panels]
    parts = stock.pieces(replace(m, panels=panels))
    # Cut the ears flat. Both must be a full 37 mm tall.
    parts = [stock.Piece(p.name, p.material, box(0, 0, 42, 37), 1, 18)
             if p.name.startswith("Neck ear") else p for p in parts]
    layout = stock.pack("travel", parts, stock.STOCKS[0], "blank")
    if not layout.ok or stock.validate(layout, parts):
        raise ValueError("Fork no longer fits the local sheet layout")
    row = stock.summary("travel", parts, layout, [layout])
    (folder/"stock.json").write_text(json.dumps(row, indent=2))
    (folder/"stock.svg").write_text(stock.svg(
        layout, parts, "Fork Travel  /  18 mm blanks  ·  Machine pockets and bores locally"))


# Local case axes are x along the runners, z across the box. The drive goes
# in first, mechanism up. Clock the idle side half a turn in plan, not about
# the bottle axis. The 230 mm stagger leaves a bay for the screw housing.
CASE = (750, 320, 850)
STEPS = [
    ("ready", "Return to rest",
     "Support the tray at −50°. Remove the receiver and funnel. Support the bottle before "
     "opening the straps and collar. Lift it out."),
    ("level", "Lock at level",
     "Crank the empty tray to 0°. Engage both red service pins. Use the oval window on "
     "the plain side to reach the neck screw."),
    ("keys", "Release the seats",
     "Sling the three bars. Remove six seat screws with a ⅛″ hex key. Loosen four bridge "
     "knobs and slide each runner out 10 mm."),
    ("lift", "Lift out three bars",
     "Lift out the neck saddle, rear saddle and heel one at a time. Keep both bridges "
     "installed. Zip the screws into the wrap."),
    ("park", "Pin both sides for travel",
     "With each rib supported, move both to the −50° marks. Reinsert the pins. Lift off "
     "the two base bridges. Leave all linkage pins in place."),
    ("wrap", "Make two bundles",
     "Strap the five pieces in the wrap behind the plain side. Retain the split collar "
     "and folded straps in the pocket. Hands and intermediate handling are omitted."),
    ("drive", "Lay both halves flat",
     "Support each frame on padded blocks. Keep the screw and shield upward. Place the "
     "drive half in the case first."),
    ("turn", "Reverse the second side",
     "The runner on the plain side goes against the opposite wall. Lower it onto the "
     "separate supports, clear of the screw and guard."),
    ("nest", "Check the two layers",
     "Both runners should sit on the fitted supports. Nothing should bear on the clear "
     "shield, crank or pins."),
    ("lid", "Close the case",
     "Check the lid and padding before closing. For setup, reverse the sequence. Install "
     "the bridges before releasing either parking pin."),
]


def pose(x=0., y=0., z=0., r=None):
    q = np.eye(4)
    if r is not None:
        q[:3, :3] = r
    q[:3, 3] = (x, y, z)
    return q


def turn(axis, deg):
    return Rotation.from_euler(axis, deg, degrees=True).as_matrix()


def apply(v, t):
    return v @ t[:3, :3].T + t[:3, 3]


def bounds(v):
    return np.array([v.min(axis=0), v.max(axis=0)])


def frame(t, visible=True):
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    return [*t[:3, 3].round(5).tolist(), *q.round(8).tolist(), int(visible)]


def parked(part):
    if "poses" in part:
        x, y, z, deg = part["poses"][PARK+50]
        return pose(x, y, z, turn("z", deg))
    return pose()


def group(part):
    tag = part.get("pack_group")
    if tag in CROSS or tag in ("straps", "harness", "drive", "idle"):
        return tag
    if part["role"] in ("receiver", "bottle"):
        return "glass"
    if tag in ("rib-left", "rib-right"):
        return "drive" if tag == "rib-left" else "idle"
    v = apply(np.array(part["vertices"]).reshape(-1, 3), parked(part))
    return "drive" if v[:, 2].mean() > 0 else "idle"


def stow(g, size):
    # A pocket board outside the idle upright. Its five sleeves are aligned
    # with the height of the side. The locating tenons stay on the pieces.
    if g in ("landing", "stretcher"):
        dx = 0 if g == "landing" else 80-440
        return pose(dx, 286, -188, turn("x", -90))
    if g in ("front", "rear", "heel"):
        s = f.setting("fork", size)
        x, y = dict(zip(("front", "rear", "heel"), f._mounts(s), strict=True))[g]
        xpos = {"front": 138, "rear": 189, "heel": 288}[g]
        return pose(xpos+y, 297, x-223, [[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
    raise ValueError(g)


def accessories(m):
    start = len(m.parts)
    # Sleeve backing and its retention straps are shown as folded goods,
    # not a rigid carry case or a second structural deck.
    m.panel("Sleeve backing", "case", box(-187, 114, 514, 478).buffer(-10).buffer(10),
            -205, -202, "foam")
    for x in (-52, 304):
        m.panel("Transport strap", "case", box(x-13, 114, x+13, 478), -247, -242, "strap")
    for y in (158, 424):
        m.panel("Wrap binding", "case", box(-185, y, 512, y+12), -242, -241, "black")
    m.panel("Soft kit pocket", "case", box(350, 150, 512, 460).buffer(-8).buffer(8),
            -239, -207, "strap")
    for p in m.parts[start:]:
        p["pack_group"] = "wrap"
    # A parking pin is fitted with the mechanism at rest and both sides
    # supported. Drill the through positions together on the assembly jig.
    start = len(m.parts)
    px, py, _ = f.world((0, -24, 0), (0, 550, 0, PARK))
    for side, end in (("idle", -188), ("drive", 224)):
        sign = 1 if end > 0 else -1
        z0, z1 = sorted((sign*113, end))
        m.turned("Park pin", "pivot", "steel", [(z0, 0), (z0, 3.175), (z1, 3.175), (z1, 0)],
                 (px, py, 0), n=16)
        m.turned("Park button", "pivot", "foil", [(0, 0), (0, 5), (5, 5), (5, 0)],
                 (px, py, end if sign == 1 else end-5), n=20)
        for p in m.parts[-2:]:
            p["pack_group"] = side
    return m.parts[start:]


def shell():
    m = f.Model("case", [])
    x, h, z = np.array(CASE)/2
    # y = 0 at the table, 12 at the box floor.
    m.panel("Case floor", "case", box(-x-9, -z-9, x+9, z+9), 0, 12, "case", axis="y")
    for side in (-1, 1):
        m.panel("End wall", "case", box(-z-9, 12, z+9, 12+2*h), side*x, side*(x+9),
                "case", axis="x")
        m.panel("Long wall", "case", box(-x, 12, x, 12+2*h), side*z, side*(z+9), "case")
    m.panel("Lower liner", "case", box(-x, -z, x, z), 12, 21, "foam", axis="y")
    # The upper runner and the sleeve back each have their own landing
    # in the unused front bay, beyond the lower drive's footprint.
    for x in (-250, 250):
        m.panel("Runner riser", "case", box(x-42, -405, x+42, -387),
                21, 174, "foam", axis="y")
    m.panel("Sleeve riser", "case", box(-315, -257, 316, -210), 21, 162,
            "foam", axis="y")
    m.panel("Drive rail pad", "case", box(-324, 387, 324, 405), 21, 33,
            "foam", axis="y")
    lip_pad = f.disc((-162, -145), 28).difference(f.disc((-162, -145), 15))
    pin = f.world((0, -24, 0), (0, 550, 0, PARK))
    lip_pad = lip_pad.difference(f.disc((-162+pin[0], 405-pin[1]), 6))
    m.panel("Drive bearing pad", "case", lip_pad, 21, 26, "foam", axis="y")
    m.panel("Clear lid", "case", box(-x-10, -z-10, x+10, z+10), 12+2*h, 23+2*h,
            "lid", axis="y")
    return m.parts


def scene(m, size="methuselah"):
    """A storyboard of physical states. Re-stowing soft goods is a cutaway."""
    m = replace(m, parts=list(m.parts), panels=list(m.panels))
    accessories(m)
    bottom = pose(-162, 26-113, 405, turn("x", -90))
    top = pose(162, 26-113+496, -405, turn("x", -90) @ turn("z", 180))
    stand = pose(-162, 0, -20)
    side_by_side = {"drive": pose(-545, 0, -227),
                    "idle": pose(545, 0, -180, turn("y", 180))}
    items, spots = [], []
    for p in m.parts:
        g = "wrap" if p.get("pack_group") == "wrap" else group(p)
        bundle = "drive" if g == "drive" else "idle"
        v = np.array(p["vertices"]).reshape(-1, 3)
        # Centre each mesh so the viewer interpolates around it, not the origin.
        mid = bounds(v).mean(axis=0)
        home = parked(p)
        folded = stow(g, size) if g in CROSS else home
        loose_screw = p["name"].endswith(" lock")
        keep = g not in ("straps", "harness", "glass") and not loose_screw
        packing = bottom if bundle == "drive" else top
        ts = []
        for i in range(len(STEPS)):
            visible = keep or i == 0
            if loose_screw:
                visible = i < 2
            if g == "wrap":
                visible = i >= 5
            is_pin = p["name"] in ("Park pin", "Park button")
            if is_pin:
                visible = i >= 1
            if i < 5:
                moving = home
                if i in (1, 2, 3):
                    if "poses" in p:
                        u, y, z, a = p["poses"][50]
                        moving = pose(u, y, z, turn("z", a))
                    if is_pin:
                        moving = pose(0, 550, 0, turn("z", -PARK)) @ pose(0, -550)
                shift = pose()
                if 2 <= i <= 4 and g in ("drive", "idle"):
                    shift = pose(z=10 if g == "drive" else -10)
                if 2 <= i <= 3 and p["name"] == "Bridge keeper":
                    shift = pose(y=1, z=10 if mid[2] > 0 else -10)
                if i >= 3 and g in ("front", "rear", "heel"):
                    shift = pose(y=170)
                    if i == 4:
                        visible = False
                if i == 4 and g in ("landing", "stretcher"):
                    shift = pose(y=34)
                t = stand @ shift @ moving
            elif i == 5:
                t = side_by_side[bundle] @ folded
            elif i == 6:
                t = (pose(x=-395) @ bottom if bundle == "drive"
                     else pose(x=395, y=-145) @ top) @ folded
            elif i == 7 and bundle == "idle":
                t = pose(y=285) @ top @ folded
            else:
                t = packing @ folded
            ts.append(frame(t @ pose(*mid), visible))
        items.append({"name": p["name"], "role": p["role"], "material": p["material"],
                      "vertices": (v-mid).round(5).flatten().tolist(), "faces": p["faces"],
                      "frames": ts, "bundle": bundle if keep else "removed"})
        if keep:
            spots.append((bundle, g, p["name"], bounds(apply(v, packing @ folded))))
    pads = []
    for p in shell():
        if p["material"] == "foam":
            pads.append((p["name"], bounds(np.array(p["vertices"]).reshape(-1, 3))))
        lid = p["material"] == "lid"
        ts = [frame(pose(y=130 if lid and i == 8 else 0), i >= (8 if lid else 7))
              for i in range(len(STEPS))]
        items.append({**p, "frames": ts, "bundle": "box"})
    return {"steps": [dict(zip(("name", "title", "body"), s, strict=True)) for s in STEPS],
            "box": list(CASE), "parts": items}, check_case(spots, pads)


def check_case(spots, pads):
    lo = np.min([s[-1][0] for s in spots], 0)
    hi = np.max([s[-1][1] for s in spots], 0)
    clear = np.r_[lo-[-CASE[0]/2, 12, -CASE[2]/2], [CASE[0]/2, CASE[1]+12, CASE[2]/2]-hi]
    gaps, bundles = [], []
    for i, (a, g, one, box1) in enumerate(spots):
        for b, h, two, box2 in spots[:i]:
            if g == h or (a == b and "wrap" in (g, h)):
                continue
            delta = np.maximum(box2[0]-box1[1], box1[0]-box2[1])
            gaps.append((float(max(delta)), g+" "+one, h+" "+two))
            if a != b:
                bundles.append(float(max(delta)))
    if min(clear) < 0 or min(gaps)[0] < 0:
        raise ValueError("Case or module interference")

    # Zero is intentional contact. Keep the lip and park pin tips clear
    # of the bearing pad by cutting the centre and a separate relief.
    contacts = []
    for pad, support in pads:
        for _, _, name, part in spots:
            depth = np.minimum(support[1], part[1])-np.maximum(support[0], part[0])
            if min(depth) > 0.001:
                raise ValueError(f"{name} intersects {pad}")
            if abs(min(depth)) <= 0.001 and name not in ("Lip shaft", "Park pin"):
                contacts.append([pad, name])
    return {"case_mm": CASE, "pad_contacts": contacts, "occupied_mm": (hi-lo).round(2).tolist(),
            "wall_gaps_mm": clear.round(2).tolist(), "closest": sorted(gaps)[:12],
            "bundle_gap_mm": round(min(bundles), 2),
            "axes": "x length, y height, z width",
            "module_count": 2, "crosspieces": len(CROSS)}


def size_data(reference):
    """Use the travel sides for every bottle, including the independent size page."""
    fittings = []
    for size in SIZES:
        model = reference if size == "methuselah" else build(size)
        setting = f.setting("fork", size)
        fittings.append({
            "key": size, "label": f.SIZE_LABELS[size],
            "front_u": 61, **{k: round(setting[k], 2)
                              for k in ("front_v", "rear_u", "rear_v", "heel_u")},
            "parts": [p for p in model.parts if p.get("fitted")],
        })
    return {"variants": [{
        "key": "travel", "name": "Fork Travel",
        "mechanism": "Screw and four-bar",
        "note": ("The neck saddle bears 61 mm from the lip. Match its height, "
                "rear saddle, heel and shoulder collar to the bottle. Use See-through "
                "to inspect the fit."),
        "budget": "Prototype", "wood_l": round(sum(reference.totals().values()), 2),
        "saving": 0, "parts": [p for p in reference.parts if not p.get("fitted")],
        "fittings": fittings,
    }]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", action="store_true")
    args = ap.parse_args()
    m = build()
    if not args.scene:
        blanks = build(finished=False)
        profiles(blanks, OUT/"quote", m)
        local_stock(blanks, OUT)
        m.key = "fork-travel"
        f.step_study(m, 16, OUT/"wood")
        m.key = "fork"
    data, check = scene(m)
    OUT.mkdir(exist_ok=True, parents=True)
    PUBLIC.parent.mkdir(exist_ok=True, parents=True)
    (OUT/"case.json").write_text(json.dumps(check, indent=2))
    print(check)
    PUBLIC.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    PUBLIC.with_name("fork-sizes.json").write_text(
        json.dumps(size_data(m), separators=(",", ":"), allow_nan=False))


if __name__ == "__main__":
    main()
