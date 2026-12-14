"""Every piece of the merged Fork as an exact solid: the wood from the variant's own
profiles and pockets, the hardware at nominal catalog sizes, placed in the machine.

A `Solid` is a stack of prisms in its own frame (an outline in x, y, extruded along z),
and `place`, a proper rigid transform from that frame into its moving body's frame.
Bodies follow `fork_thin.mech()` (fork_travel's convention: x along the machine, y up, z
across, +z the drive side). Wood placements read the variant's plane table (`Z`, from
`fork_onetool`, or the variant module's own `Z`); a key nobody places is reported, never
guessed. Hardware instances are counted against hardware.csv by `item`.
"""
from __future__ import annotations

import csv
import importlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import shapely
from shapely import Point, Polygon
from shapely.affinity import rotate, scale, translate
from shapely.ops import unary_union

from spiderpig import cradle_forms as f
from spiderpig import fork_thin as th

T = 12.0
HARDWARE = Path(__file__).resolve().parents[1] / "docs/agentlib/pourer/forms/merged/hardware.csv"
SEG = 6                     # quad_segs for hardware discs (24-gons)


def load(module=None):
    """(variant module, variant, note). Default: fork_merged; when it fails to import or
    to build, fork_onetool, and the note says why (the scene marks itself provisional)."""
    if module:
        mod = importlib.import_module(module)
        return mod, mod.variant(), ""
    try:
        mod = importlib.import_module("spiderpig.fork_merged")
        return mod, mod.variant(), ""
    except Exception as e:  # noqa: BLE001 - any failure of the work in progress
        note = f"fork_merged failed ({type(e).__name__}: {e}); drawn from fork_onetool"
    mod = importlib.import_module("spiderpig.fork_onetool")
    return mod, mod.variant(), note


# ---- solids ------------------------------------------------------------------------------

@dataclass
class Prism:
    poly: Any
    lo: float
    hi: float


@dataclass
class Solid:
    id: str
    name: str
    label: str
    kind: str                     # wood / hardware / bottle / strap / receiver
    key: str                      # profile key, or hardware.csv item
    group: str                    # drive / plain / cross / base / guard / bottle / loose
    body: str                     # frame / tray / o2 / link / nut / shaft
    material: str
    finish: str
    role: str
    prisms: list = field(default_factory=list)
    place: np.ndarray = field(default_factory=lambda: np.eye(4))
    mesh: tuple | None = None     # (V, F) in the own frame, when not the prisms' own
    item: str = ""
    where: str = ""
    placed: bool = True           # False: no installed position known (kit and pack only)
    stack_ok: bool = True

    def own_mesh(self):
        if self.mesh is not None:
            return self.mesh
        vs, fs, n = [], [], 0
        for p in self.prisms:
            for g in shapely.get_parts(p.poly):
                if g.area < 1e-3:
                    continue
                v, fc = f.prism(f.orient_polygons(g), p.lo, p.hi, "z")
                vs.append(v)
                fs.append(np.asarray(fc) + n)
                n += len(v)
        self.mesh = (np.vstack(vs), np.vstack(fs))
        return self.mesh

    def body_vertices(self):
        v, _ = self.own_mesh()
        return apply(v, self.place)


def mat4(r=None, t=(0.0, 0.0, 0.0)):
    q = np.eye(4)
    if r is not None:
        q[:3, :3] = r
    q[:3, 3] = t
    return q


def apply(v, t):
    return np.asarray(v, float) @ t[:3, :3].T + t[:3, 3]


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rx(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def ry(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


# Sketch (a, b) extruded along c, onto the body axes, as fork_travel's `prism` axes.
AXES = {"z": np.eye(3),
        "x": np.array([[0, 0, 1.0], [0, 1, 0], [1, 0, 0]]),     # a -> z, b -> y, c -> x
        "y": np.array([[1.0, 0, 0], [0, 0, 1], [0, 1, 0]]),     # a -> x, b -> z, c -> y
        "s": np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])}     # a -> y, b -> z, c -> x


def proper(poly, m):
    """A reflection is a mirrored outline under a rotation: the same part, other face up."""
    if np.linalg.det(m) < 0:
        return scale(poly, 1, -1, origin=(0, 0)), m @ np.diag([1.0, -1, 1])
    return poly, m


def plate(sid, name, key, group, body, poly, lo, hi, axis="z", pre=None, pockets=(),
          material="birch", role="frame", label=None):
    """One wood piece: the outline, its pockets cut `depth` from the named face ("lo" or
    "hi" of the extrusion). One depth per face."""
    m = AXES[axis]
    mirror = np.linalg.det(m) < 0
    poly, m = proper(poly, m)
    cuts: dict[str, list] = {"lo": [], "hi": []}
    depth = {"lo": 0.0, "hi": 0.0}
    for side, d, region in pockets:
        cuts[side].append(scale(region, 1, -1, origin=(0, 0)) if mirror else region)
        depth[side] = max(depth[side], d)
    prisms = []
    a, b = lo + depth["lo"], hi - depth["hi"]
    if cuts["lo"]:
        prisms.append(Prism(poly.difference(unary_union(cuts["lo"])), lo, a))
    prisms.append(Prism(poly, a, b))
    if cuts["hi"]:
        prisms.append(Prism(poly.difference(unary_union(cuts["hi"])), b, hi))
    place = mat4(m)
    if pre is not None:
        place = pre @ place
    return Solid(sid, name, label or name, "wood", key, group, body, material, "birch ply",
                 role, prisms, place)


# ---- the mechanism -----------------------------------------------------------------------

def bodies(i, phase=0.0):
    """4x4 per moving body at tilt index i (tilt = index - 50 deg); "screw" is the shaft
    turned `phase` degrees about the screw (what spins with it: rod, nuts, wheel)."""
    g = th.mech()
    tilt = float(g["tilt"][i])
    o2, a = g["O2"], g["A"]
    n, x, k = g["N"][i], g["X"][i], g["K"][i]
    bearing = math.degrees(math.atan2(a[1] - n[1], a[0] - n[0]))
    lk = math.degrees(math.atan2(k[1] - x[1], k[0] - x[0]))
    z = th.SCREW_Z
    shaft = mat4(rz(bearing), (*a, z))
    return {"frame": mat4(), "tray": mat4(rz(tilt), (*th.LIP_XY, 0.0)),
            "o2": mat4(rz(tilt), (*o2, 0.0)), "link": mat4(rz(lk), (*x, 0.0)),
            "nut": mat4(rz(bearing), (*n, z)), "shaft": shaft,
            "screw": shaft @ mat4(rx(phase))}


def tilt_index(deg):
    return round(deg) + 50


def screw_length(i):
    """N to A at tilt index i, mm: the swivel's place on the screw (shaft frame x = -this)."""
    g = th.mech()
    return float(np.linalg.norm(g["A"] - g["N"][i]))


# ---- wood --------------------------------------------------------------------------------

LABELS = {
    "runner-a": "Plain runner", "runner-b": "Drive runner", "bridge": "Base bridge",
    "bridge-foot": "Bridge foot", "receiver-pad": "Receiver pad", "rib-a": "Plain rib",
    "rib-b": "Drive rib", "rib-band": "Rib band", "saddle-neck": "Neck blade",
    "saddle-neck-b": "Neck blade ply", "saddle-rear-a": "Rear saddle",
    "saddle-rear-b": "Rear saddle ply", "heel-rest": "Heel rest", "frame-b": "Drive frame",
    "frame-b-dbl": "Drive frame doubler", "frame-a": "Plain tower",
    "frame-a-dbl": "Plain tower doubler", "link": "X-K link", "bell": "Lower bell",
    "bell-band": "Bell band", "bell-outer": "Outer bell", "cheek": "Nut cheek",
    "swivel-plate": "Swivel block plate", "thrust-plate": "Thrust block plate",
    "thrust-mount": "Thrust mount", "tie": "Drive tie", "drive-plate": "Outer drive plate",
    "shield": "Screw shield", "shoe": "Guard shoe", "fork-block": "Fork block ply",
    "fork-block-tenon": "Fork block tenon ply", "lip-ring": "Lip ring",
    "drive-wheel": "Handwheel", "spinner-knob": "Spinner knob", "fuse-washer": "Fuse washer",
    "collar": "Shoulder collar", "wheel-small": "Handwheel hub", "wheel-large": "Handwheel",
    "level-key": "Level key",
}


def short(key, part):
    import re
    return LABELS.get(key) or re.split(r"[,(:]", part, maxsplit=1)[0].strip()


def planes(mod):
    """The variant's plane table: its own `Z`, else fork_onetool's."""
    from spiderpig import fork_onetool as ot
    return dict(getattr(mod, "Z", ot.Z))


DRIVE_KEYS = ("drive-wheel", "spinner-knob", "fuse-washer")
SPINS = ("drive-wheel", "spinner-knob")


def wheel_frame(wood_solids):
    """From the placed handwheel: (its spinner hole's (y', z) in the shaft frame, one rim
    notch's angle in the (y', z) plane, deg, the rim radius); None without one."""
    w = next((s for s in wood_solids if s.key == "drive-wheel"), None)
    if w is None:
        return None
    poly = w.prisms[0].poly
    holes = sorted((Polygon(r) for r in poly.interiors), key=lambda h: h.area)
    spin = holes[0].centroid                      # the smallest: the spinner's square
    mid = (w.prisms[0].lo + w.prisms[-1].hi) / 2
    sp_body = apply(np.array([[spin.x, spin.y, mid]]), w.place)[0]
    # a notch: the outline's deepest dent below the rim, nearest the sketch +y
    r = float(np.max(np.hypot(*np.asarray(poly.exterior.coords).T)))
    pts = np.asarray(poly.exterior.coords)
    rad = np.hypot(pts[:, 0], pts[:, 1])
    dents = pts[rad < r - 3.0]
    ang = np.degrees(np.arctan2(dents[:, 1], dents[:, 0]))
    near = float(ang[np.argmin(np.abs(((ang - 90.0) + 180) % 360 - 180))])
    a0 = near + float(np.mean(((ang[np.abs(((ang - near) + 180) % 360 - 180) < 12] - near)
                               + 180) % 360 - 180))
    tip = np.array([[r * math.cos(math.radians(a0)), r * math.sin(math.radians(a0)), mid]])
    nb = apply(tip, w.place)[0]
    return (float(sp_body[1]), float(sp_body[2])), math.degrees(math.atan2(nb[2], nb[1])), r


def drive_mod():
    return importlib.import_module("spiderpig.fork_merged_drive")


CROSS = {"saddle-neck", "saddle-neck-b", "saddle-rear-a", "saddle-rear-b", "heel-rest"}


def wood(mod, v):
    """Every wood piece, one Solid each; (solids, unplaced keys)."""
    from spiderpig import fork_onetool_layout as lay
    z = planes(mod)
    g = th.mech()
    ax, _ay = g["A"]
    front, rear, heel = th.lean_stations()
    u_f, u_r, u_h = front[-1][0], rear[-1][0], heel[-1][0]
    pockets = getattr(v, "pockets", {}) or {}
    out, unplaced = [], []
    face = {"underside": "lo", "toward the swivel": "lo", "mating": "hi", "outer": "lo",
            "case side": "lo"}

    def pk(key, flip=False):
        res = []
        for q in pockets.get(key, []):
            side = face.get(q.face)
            if side is None and "+z" in q.face:
                side = "hi"
            if side is None and "-z" in q.face:
                side = "lo"
            if side is None:
                unplaced.append(f"{key}: pocket face '{q.face}' unknown, cut from the top")
                side = "hi"
            res.append(("lo" if flip and side == "hi" else side, q.depth, q.poly))
        return res

    def add(key, n, name, group, body, poly, lo, hi, axis="z", pre=None, flip=False,
            role="frame"):
        mat = "walnut" if key in CROSS else "birch"
        out.append(plate(f"w:{key}#{n}", name, key, group, body, poly, lo, hi, axis, pre,
                         pk(key, flip), mat, role, label=short(key, name)))

    # (axis, [(lo, hi)...], body, group) for the simple keys; one entry per piece
    tower = z["tower"]
    simple = {
        "runner-a": ("y", [(0, T)], "frame", "plain", "base"),
        "runner-b": ("y", [(0, T)], "frame", "drive", "base"),
        "rib-b": ("z", [(131, 131 + T)], "tray", "drive", "cradle"),
        "rib-a": ("z", [(-131 - T, -131)], "tray", "plain", "cradle"),
        "post-inner": ("z", [z.get("post_inner", (170.0, 182.0))], "frame", "drive", "frame"),
        "frame-b": ("z", [z["frame"]], "frame", "drive", "frame"),
        "frame-b-dbl": ("z", [(z["frame"][0] - T, z["frame"][0])], "frame", "drive", "frame"),
        "frame-a": ("z", [tower], "frame", "plain", "frame"),
        "frame-a-dbl": ("z", [(tower[0] - T, tower[0])], "frame", "plain", "frame"),
        "link": ("z", [(z.get("link", (171.2,))[0] + j * T,
                        z.get("link", (171.2,))[0] + (j + 1) * T) for j in range(3)], "link",
                 "drive", "link"),
        "rib-band": ("z", [(143.0, 155.0), (155.0, 167.0)], "tray", "drive", "cradle"),
        "bell-band": ("z", [(z["bell"][0] - 2 * T, z["bell"][0] - T),
                            (z["bell"][0] - T, z["bell"][0])], "o2", "drive", "link"),
        "bell": ("z", [z["bell"]], "o2", "drive", "link"),
        "cheek": ("z", [z["cheek"]], "o2", "drive", "link"),
        "bell-outer": ("z", [z["outer_bell"]], "o2", "drive", "link"),
        "drive-plate": ("z", [z["plate"]], "frame", "drive", "frame"),
        "thrust-mount": ("z", [(z["mount"][0] + j * T, z["mount"][0] + (j + 1) * T)
                               for j in range(4)] + [z["cap"]], "frame", "drive", "drive"),
        "shield": ("z", [(362.0, 374.0)], "frame", "guard", "guard"),
        "saddle-neck": ("x", [(u_f - T / 2, u_f + T / 2)], "tray", "cross", "cradle"),
        "saddle-rear-a": ("x", [(u_r - T / 2, u_r + T / 2)], "tray", "cross", "cradle"),
        "saddle-rear-b": ("x", [(u_r + T / 2, u_r + 1.5 * T)], "tray", "cross", "cradle"),
        "heel-rest": ("x", [(u_h - T / 2, u_h + T / 2)], "tray", "cross", "cradle"),
    }
    extra = getattr(mod, "scene_places", None)
    extra = extra(v) if extra else {}
    for prof in v.profiles:
        key, poly = prof.key, prof.poly
        if key in extra:                           # the variant module places its own
            for n, (axis, lo, hi, body, group, pre) in enumerate(extra[key], 1):
                if key in SPINS and body == "shaft":
                    body = "screw"
                add(key, n, prof.part, group, body, poly, lo, hi, axis, pre)
            continue
        if key in simple:
            axis, spans, body, group, role = simple[key]
            if len(spans) != prof.qty:
                unplaced.append(f"{key}: {prof.qty} cut, {len(spans)} places")
            for n, (lo, hi) in enumerate(spans[:prof.qty], 1):
                add(key, n, prof.part, group, body, poly, lo, hi, axis, role=role)
            continue
        if key == "bridge":
            for n, (name, dx) in enumerate((("landing", -512.0), ("stretcher", 0.0)), 1):
                add(key, n, f"Base bridge ({name})", "base", "frame",
                    translate(poly, dx, 0), T, 2 * T, "y", role="base")
        elif key == "receiver-pad":
            add(key, 1, prof.part, "base", "frame", translate(poly, -72.0, 0.0), 2 * T,
                3 * T, "y", role="base")
        elif key == "lip-ring":
            lo = z["frame"][0] - 2 * T
            add(key, 1, prof.part, "drive", "frame", translate(poly, *th.LIP_XY), lo, lo + T)
        elif key == "fork-block":
            for j in range(prof.qty):
                cp = translate(rotate(poly, 90, origin=(0, 0)), lay.PAD_W / 2, z["cheek"][1])
                pre = mat4(rz(lay.PAD_ANGLE), (*lay.PAD_CENTRE, 0.0))
                lo = -lay.PAD_T / 2 + j * T
                add(key, j + 1, prof.part, "drive", "o2", cp, lo, lo + T, "y", pre,
                    role="link")
        elif key in ("swivel-plate", "thrust-plate"):
            body = "nut" if key.startswith("swivel") else "shaft"
            for j in range(2):
                pre = None if j == 0 else mat4(rz(180.0))
                add(key, j + 1, prof.part, "drive", body, poly, -T, 0.0, "y", pre,
                    role="drive")
        elif key == "thrust-bridge":
            d = th.LEAN_DIMS
            add(key, 1, prof.part, "drive", "frame",
                translate(poly, ax + d["tab_dx"] - d["tab"] / 2, z["mount"][1]),
                *d["bridge_y"], "y", role="drive")
        elif key == "shoe":
            add(key, 1, prof.part, "guard", "frame", lay.shoe_position(poly), 350.0, 362.0,
                role="guard")
        elif key in DRIVE_KEYS:
            st = drive_mod().stack()
            if key == "drive-wheel":
                add(key, 1, prof.part, "drive", "screw", poly, *st["wheel"], "s", role="drive")
            elif key == "spinner-knob":     # centred; `spinner_axis` moves it onto its hole
                add(key, 1, prof.part, "drive", "screw", poly, *st["knob"], "s", role="drive")
            elif key == "fuse-washer":
                # the recess faces the case: the outer one's low face, the inner one turned
                lo, hi = st["fuse"]
                for n, pre in enumerate((None, mat4(ry(180.0))), 1):
                    add(key, n, prof.part, "drive", "shaft", poly, lo, hi, "s", pre,
                        role="drive")
        elif key in ("wheel-small", "wheel-large"):
            lo, hi = WHEEL[key]
            add(key, 1, prof.part, "drive", "shaft", poly, lo, hi, "x", role="drive")
        else:
            unplaced.append(key)
            for n in range(1, prof.qty + 1):
                add(key, n, prof.part, "loose", "frame", poly, 0, T)
                out[-1].placed = False
    return out, unplaced


# ---- the drive stack along the screw (shaft frame: x from A toward the handwheel) ---------

def drive_stack():
    """s positions (shaft frame x, mm) of the outer thrust collar and the handwheel. One
    jam pair each end of the thrust block; the hub and wheel clamped between the outer
    pair's two nuts (the only nuts the basket leaves for it)."""
    from spiderpig import fork_onetool as ot
    s = ot.BLOCKS["thrust"]["s"]
    out = {"fender": s, "nylon": s + FENDER_T, "nut1": s + FENDER_T + NYLON_T}
    out["hub"] = out["nut1"] + NUT["h"]
    out["wheel"] = out["hub"] + T
    out["nut2"] = out["wheel"] + T
    return out


# ---- hardware: nominal sizes (ASME B18.2.1/.2, catalog pages in hardware.csv) -------------

NUT = {"af": 19.05, "h": 11.11}                 # 1/2-13 finished hex nut
LOCK = {"af": 19.05, "h": 15.06, "hex": 10.4}   # 1/2-13 nylon insert
HEAD = {"af": 19.05, "h": 7.94}                 # 1/2-13 hex cap screw
WASH = {"od": 26.97, "id": 13.49, "t": 2.46, "range": (1.9, 3.1)}   # 1/2 SAE
FENDER_T, FENDER_OD = 1.8, 50.8                 # 1/2 x 2 in fender
NYLON_T, NYLON_OD = 1.6, 31.75                  # 1/2 x 1-1/4 in nylon
SPACER = {"od": 19.05, "id": 13.1}              # 3/4 OD aluminium
Q = {"af": 11.11, "head_h": 3.97, "lock_h": 8.33, "sq": 11.11, "sq_h": 5.56,
     "wash_od": 18.64, "wash_t": 1.65, "fender_od": 25.4, "fender_t": 1.6}
R12, R14 = 6.35, 3.175
WHEEL: dict[str, tuple[float, float]] = {}      # filled from drive_stack below


def disc(r, c=(0.0, 0.0)):
    return Point(c).buffer(r, quad_segs=SEG)


def ring(ro, ri, c=(0.0, 0.0)):
    return disc(ro, c).difference(disc(ri, c))


def hexa(af, c=(0.0, 0.0)):
    return th.hexagon(af, c)


def hw(sid, item, name, body, prisms, place, where, finish="zinc", material="steel",
       group="drive", role="pivot"):
    return Solid(sid, name, name, "hardware", item, group, body, material, finish, role,
                 prisms, place, item=item, where=where)


def along(axis, origin, flip=False):
    """Own z onto a body axis ('x', 'y', 'z'), the own origin at `origin`."""
    r = {"z": np.eye(3), "x": ry(90.0), "y": rx(-90.0)}[axis]
    if flip:
        r = r @ rx(180.0)
    return mat4(r, origin)


def bolt_half(length, thread=None, af=HEAD["af"], h=HEAD["h"], r=R12):
    """A hex bolt, under the head at z 0, shank to +length."""
    return [Prism(hexa(af), -h, 0.0), Prism(disc(r), 0.0, length)]


def nut(af=NUT["af"], h=NUT["h"], r=R12):
    return [Prism(hexa(af).difference(disc(r)), 0.0, h)]


def lock_nut(af=LOCK["af"], h=LOCK["h"], hexh=LOCK["hex"], r=R12):
    return [Prism(hexa(af).difference(disc(r)), 0.0, hexh),
            Prism(ring(af / 2 * 0.92, r), hexh, h)]


def washer(od, idd, t):
    return [Prism(ring(od / 2, idd / 2), 0.0, t)]


ITEMS = {
    "rod": "1/2-13 x 24 in threaded rod",
    "nut": "1/2-13 zinc hex nut",
    "lock": "1/2-13 zinc nylon lock nut",
    "bolt45": "1/2-13 x 4-1/2 in Grade 8 hex bolt",
    "bolt8": "1/2-13 x 8 in Grade 8 hex bolt",
    "wash": "1/2 in SAE flat washer",
    "fender": "1/2 x 2 in fender washer",
    "nylon": "1/2 in nylon washer 4-pack",
    "spacer": "1/2 ID x 3/4 OD x 15/16 in aluminum spacer",
    "pin": "1/4-20 x 4-1/2 in zinc hex bolt",
    "thumb": "1/4-20 x 2 in zinc spade thumb screw",
    "square": "1/4-20 zinc square nut",
    "carriage": "1/4-20 x 1-1/2 in zinc carriage bolt",
    "carriage7": "1/4-20 x 7 in zinc carriage bolt",
    "elevator": "1/4-20 x 1-1/2 in zinc elevator bolt",
    "wing": "1/4-20 zinc wing nut",
    "fender14": "1/4 x 1 in fender washer",
    "lock14": "1/4-20 nylon lock nut",
    "wash14": "1/4 in SAE washer",
    "strap": "One inch cam straps 4-pack",
    "spring": "Spring assortment",
    "funnel": "8 in funnel",
    "dowel3": "1/2 in steel dowel pin x 3 in",
    "pawl": "1/2-13 x 2 in hex bolt, zinc",
    "dowel1": "1/2 in steel dowel pin x 1 in",
    "dowel15": "1/2 in steel dowel pin x 1-1/2 in",
    "dowel125": "1/2 in steel dowel pin x 1-1/4 in",
    "dowel25": "1/2 in steel dowel pin x 2-1/2 in",
}


def rows(path=HARDWARE):
    with Path(path).open(newline="") as fh:
        return [r for r in csv.DictReader(fh)
                if r.get("category", "installed") == "installed" and int(r["pieces_used"]) > 0]


def basket(path=HARDWARE):
    """{item: pieces_used} of the installed hardware."""
    return {r["item"]: int(r["pieces_used"]) for r in rows(path)}


def inches(text):
    """'1/2-13 x 4-1/2 in Grade 8 hex bolt' -> 4.5 (the length after the x)."""
    import re
    m = re.search(r" x (\d+)(?:-(\d+)/(\d+))? in", text)
    if not m:
        raise ValueError(text)
    whole, num, den = m.groups()
    return int(whole) + (int(num) / int(den) if num else 0.0)


def resolve(path=HARDWARE):
    """Point the pivot bolt keys at the basket's own rows: the O2 bolt is the 1/2-13 Grade 8
    row whose application names O2, the other pivots' the remaining one."""
    bolts = [r for r in rows(path) if r["item"].startswith("1/2-13 x") and "bolt" in r["item"]]
    o2 = [r for r in bolts if "O2" in r["application"]]
    rest = [r for r in bolts if r not in o2]
    if o2:
        ITEMS["bolt8"] = o2[0]["item"]
    if rest:
        ITEMS["bolt45"] = rest[0]["item"]


def _wheels():
    s = drive_stack()
    WHEEL.update({"wheel-small": (s["hub"], s["hub"] + T),
                  "wheel-large": (s["wheel"], s["wheel"] + T)})


_wheels()
