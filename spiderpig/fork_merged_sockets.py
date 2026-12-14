"""Mechanical restraint of the merged Fork's column, pin sockets and glued seats.

`fork_merged_checks` counts three rows on glue in tension: the ties' tenon withdrawal,
the mount stack's peel under the inner thrust pin and the nut cheek's peel under the inner
swivel pin. The geometry now has mechanical restraints for each (column bolts, through
tenons, pins in blind pockets). This module asks what actually holds
each face, from the geometry and the same loads, and gives rows to replace the bond rows
only where a mechanical path carries the load with no glue in tension.

Column (`column_rows`): the outer stack (cap, plate, shoe) and the mount stack are free
bodies in z. The outer stack's out-of-plane load (the checks' `outer_plane`: its in-plane
forces at their z, the link's Z, with the ties' in-plane forces at mid-span) and the mount
stack's overturning moment (the inner thrust pin on the mounts and the ties' inner tenons'
share of their socket pressure) must be carried by:

- the tie shoulders: compression only, on the real contact pads (shoulder face minus the
  tie's corner reliefs, inside the column face, outside the mortise and its dog-bones), each
  pad a strut from the mount top to the cap face (the same force both ends);
- the two column carriage bolts: tension only; capacity is the least of the steel (Grade 2
  at 0.66 proof on the tensile stress area), the carriage head on the shoe face less the
  square-neck pocket, and the fender washer on the frame face, both at the 5 MPa clamped
  face rating;
- the O2 bolt: tension only (head on the drive plate, nut on the post's inner ply; in
  compression the load would run through the rotating bell stack and its play), the least
  of the Grade 8 steel, the head washer on the plate face and the piece under the nut on
  the post's inner ply around its 16 mm O2 clearance hole (the scene's own nut-end order:
  `fork_merged_scene_hw.pivots`), both at the face rating;
- the frame face under the mount stack: compression only, on square patches of the
  backed contact (the mount stack's bottom ply on the frame, both with their holes, less
  the tie mortises and the column bolt holes), each patch's force at its centroid capped by
  its own area at the face rating (a piecewise-uniform pressure: a real lower-bound state,
  not a point reaction).

The six equilibrium equations per pose leave the supports statically indeterminate. The row
is a plastic lower bound (a linear program: the least uniform utilisation of every support
for which an equilibrium state exists). Every support is ductile (steel yield, wood
crushing under a face), and by the lower-bound theorem a preload is a self-stress that does
not change the collapse load. The preload itself is a separate row (declared, provisional,
never a backing row). The shoulder pads' area is a ply thickness deep: the column is also
solved with the pads at the minimum (`@tol`, 11.44 mm) and the selected stock
(`@selected stock`, 11.95 mm) sheet.

Nut cheek (`seat_rows`): with no bond credit the cheek is still pinned to the lower bell by
the fork block's tenons, which run through the cheek and the bell (24 mm socket). The inner
swivel pin's whole lever-side force is put on the cheek (an upper bound for the cheek path),
carried to the two tenons as a rigid pair, on the mortise walls at the worst eccentricity
(the resultant at a cheek face: 4x the mean pressure), the tenons in rolling shear between
the cheek and the bell, the cheek's own section between pin and tenons (`fork_thin`'s cut
sweep). The across-width tenon fit is 0.3 mm. The face
bond's shear (rated) keeps the seats aligned in service and this path is the fallback.

The integral 7 mm blind pocket at swivel-out is assessed using the actual pin span
and bearing depths by fork_merged_checks.trunnion_rows.

The seat rows are the envelope over every split (`SPLITS`) and both cheek shares (the
trunnion rows' elastic split, and the whole lever force with its resultant at a face).

Fork block tenons (`fork_tenon_rows`): the end walls, independently of the checks' split.

API: `rows(v, case, d, op_by)` -> [checks.Row] (op_by as `fork_merged_checks.evaluate`
builds it), `all_rows(v)`, `replacements(v)`, `holds(v)`, `report(v)`.
"""
from __future__ import annotations

import math
from typing import Any, cast

import numpy as np
from scipy.optimize import linprog
from shapely import LineString, Point, Polygon, box
from shapely.ops import unary_union

from spiderpig import fork_merged_checks as mc
from spiderpig import fork_thin as th

# ---- hardware (stock, catalogue figures) -------------------------------------------------

IN = 25.4
CARRIAGE = {"d": 0.25 * IN, "As": 0.0318 * IN**2, "head": 0.563 * IN, "grade": "G2",
            "spec": "1/4-20 x 7 in zinc carriage bolt (ASME B18.5 head 0.563 in min; "
                    "unmarked zinc: Grade 2 / A307 taken; tensile stress area 0.0318 in2)"}
FENDER = {"od": 1.0 * IN, "id": 0.3125 * IN,
          "spec": "1/4 x 1 in fender washer (1 in OD, 5/16 in hole taken: the larger hole)"}
# 1/2 in SAE washer (ASME B18.22.1 narrow): 1.062 in OD -0.007, 0.531 in hole +0.015;
# the smallest face in the lot
O2_WASHER = ((1.062 - 0.007) * IN, (0.531 + 0.015) * IN)
O2_SPACER = (19.05 - 0.13, 12.93)  # 3/4 OD aluminium spacer, OD less a turned tolerance
O2_BOLT = {"As": 0.1419 * IN**2, "grade": "G8",
           "spec": "1/2-13 Grade 8 (tensile stress area 0.1419 in2)"}
SPACER_ALLOW = 0.66 * 145.0        # MPa: unknown aluminium, 6063-T5 yield taken
SNUG_N = 400.0                    # declared seating preload per column bolt (provisional)
SELECTED_MIN = 11.95               # below this, reject the stock for this build
FRAME_CELL = 10.0                 # mm: the frame-face patches' square


def _cases():
    return mc.CASES


# ---- geometry ----------------------------------------------------------------------------

def _geom():
    from spiderpig import fork_merged as m
    return m


def shoulder_pads(v, d):
    """The tie shoulders' contact pads: [{"tie", "at", "area", "inner", "outer"}], world
    xy; area is the least of the mount-top and cap contacts of that pad."""
    m = _geom()
    tie = m.tie()
    s0, s1 = m.TIE["span"]
    mount = cast(Polygon, d.get("mount_poly") or m.mount())
    cap = cast(Polygon, d.get("cap_poly") or mount)
    out = []
    for name, (y0, y1) in zip(("lower", "upper"), m.TIE["y"], strict=True):
        faces = {}
        for side, z_, face in (("inner", s0 + 0.05, mount), ("outer", s1 - 0.05, cap)):
            line = LineString([(-1e3, z_), (1e3, z_)]).intersection(tie)
            segs = [g for g in getattr(line, "geoms", [line]) if g.length > 0]
            region = unary_union([box(g.bounds[0], y0, g.bounds[2], y1) for g in segs])
            faces[side] = region.intersection(Polygon(face.exterior)
                                              .difference(unary_union(m.tie_mortises())))
        # pair the inner and outer pads by side of the tenon
        xc = sum(m.TIE["tenon"]) / 2
        for sgn in (-1, 1):
            half = box(xc if sgn > 0 else -1e3, -1e3, 1e3 if sgn > 0 else xc, 1e3)
            pin = faces["inner"].intersection(half)
            pout = faces["outer"].intersection(half)
            if pin.is_empty or pout.is_empty:
                continue
            area = min(pin.area, pout.area)
            small = pin if pin.area <= pout.area else pout
            out.append({"tie": name, "side": "+x" if sgn > 0 else "-x",
                        "at": np.array(small.centroid.coords[0]), "area": float(area),
                        "inner": pin, "outer": pout})
    return out


def widen_pads(pads, x_left, x_right):
    """The pads with their outer edges moved to x_left / x_right (a wider tie body and
    column at the tie bands): a geometry study."""
    out = []
    for p in pads:
        x0, y0, x1, y1 = p["inner"].intersection(p["outer"]).bounds
        if p["side"] == "-x":
            x0 = min(x0, x_left)
        else:
            x1 = max(x1, x_right)
        b = box(x0, y0, x1, y1).difference(p["outer"].symmetric_difference(p["inner"]))
        out.append(dict(p, area=float(b.area), at=np.array(b.centroid.coords[0])))
    return out


def head_face(v, d, j):
    """The column bolt head's bearing on the shoe's outer face (mm2): the carriage head
    disc, or the washer under it when the geometry declares one (`head_washer`: OD, ID,
    thickness), less the square-neck pocket, inside the shoe."""
    m = _geom()
    cb = d["column_bolts"][j]
    x, y = cb["at"]
    hw = cb.get("head_washer")
    if hw:
        # Bolt Depot #2978. Allow the smallest OD and largest bore in the lot.
        disc = Point(x, y).buffer(min(hw[0], 0.805 * IN) / 2, 256).difference(
            Point(x, y).buffer(max(hw[1], 0.421 * IN) / 2, 256))
    else:
        disc = Point(x, y).buffer(CARRIAGE["head"] / 2, 256)
    pocket = m.column_bolt_necks()[j].poly
    shoe = cast(Polygon, (d.get("outer_doubler") or {}).get("poly") or m.shoe())
    face = disc.difference(pocket).intersection(Polygon(shoe.exterior))
    return float(face.area)


def fender_face(v, d, j):
    """The fender washer on the frame's inner face, inside the frame outline (mm2)."""
    x, y = d["column_bolts"][j]["at"]
    ring = Point(x, y).buffer(FENDER["od"] / 2, 256).difference(
        Point(x, y).buffer(FENDER["id"] / 2, 256))
    frame = v.shapes.get("frame")
    if frame is not None:
        ring = ring.intersection(Polygon(frame.exterior))
    return float(ring.area)


def frame_contact(v, d):
    """Where the mount stack bears on the frame: its bottom ply (with its holes) on the
    frame's face (with its holes), less the tie mortises and the column bolt holes."""
    m = _geom()
    mount = d.get("mount_poly") or m.mount()
    frame = mc._profile_poly(v, "frame-b")
    if frame is None:
        frame = v.shapes.get("frame")
    region = mount if frame is None else mount.intersection(frame)
    return region.difference(unary_union(list(m.tie_mortises()) + m.column_bolt_holes()))


def frame_patches(v, d, cell=FRAME_CELL):
    """The backed contact cut into `cell` squares: (centroids (n, 2), areas (n,))."""
    region = frame_contact(v, d)
    x0, y0, x1, y1 = region.bounds
    pts, areas = [], []
    for x in np.arange(x0, x1, cell):
        for y in np.arange(y0, y1, cell):
            piece = region.intersection(box(x, y, x + cell, y + cell))
            if piece.area > 1e-3 * cell**2:
                pts.append(piece.centroid.coords[0])
                areas.append(piece.area)
    return np.array(pts, float), np.array(areas, float)


def _ring(xy, od, idia):
    return Point(*xy).buffer(od / 2, 256).difference(Point(*xy).buffer(idia / 2, 256))


def o2_nut_stack():
    """The O2 bolt's pieces under its nut, the wood's first (the scene's own order)."""
    try:
        from spiderpig import fork_merged_scene_hw as hw
        row = next(x for x in hw.pivots(_geom().Z) if x[0] == "O2")
        return list(row[-1])
    except (ImportError, StopIteration, KeyError):       # pragma: no cover
        return ["spacer", "wash"]


def o2_faces(v, nut_first=None):
    """The O2 bolt's tension capacities' faces (mm2): the head washer on the drive plate,
    the first nut-end piece on the post's inner ply around its O2 clearance hole."""
    o2 = th.mech()["O2"]
    head = _ring(o2, *O2_WASHER)
    plate = mc._profile_poly(v, "drive-plate")
    if plate is not None:
        head = head.intersection(Polygon(plate.exterior))
    first = nut_first or o2_nut_stack()[0]
    od = O2_WASHER[0] if first == "wash" else O2_SPACER[0]
    nut = _ring(o2, od, _geom().O2_CLEAR)
    post = mc._profile_poly(v, "post-inner")
    if post is not None:
        nut = nut.intersection(post)
    return {"head": float(head.area), "nut": float(nut.area), "nut_piece": first}


# ---- loads -------------------------------------------------------------------------------

def _outer_rhs(op, d, a_pt, o2):
    """The outer stack's z load as `outer_plane` posed it, rebuilt from its solution:
    (z force, C form couple) with points relative to A; shape (2, n, 3)."""
    pts = [np.asarray(t_["at"], float) - a_pt for t_ in d["ties"]] + [o2 - a_pt]
    sol = op["axial"] + [op["bolt"]]
    r0: Any = sum(-s_ for s_ in sol)
    r12 = sum(p * s_[..., None] for p, s_ in zip(pts, sol, strict=True)) + op["c_res"]
    return np.concatenate([r0[..., None], r12], -1)


def _mount_couple(op, d):
    """The mount stack's overturning (C form about its bond plane): the inner thrust pin's
    resultant on the mounts, and each tie's inner tenon share of its socket's linear
    pressure (the tenon's force at the tie's mid-span inflection)."""
    z = d["z"]
    zb = z["mount"][0]
    cc = op["f_in"] * (op["z_in"] - zb)
    ff = np.array(op["f_in"], float)
    for f_, zm, tie in zip(op["forces"], op["z_mid"], d["ties"], strict=True):
        ten = tie.get("tenon") or {}
        lo = z["frame"][0]
        hi = lo + ten.get("len_inner", ten.get("len", 0.0))
        w, zc = hi - lo, 0.5 * (lo + hi)
        if w <= 0:
            continue
        fs, cs = mc._journal_slice(f_, f_ * (zm - zc), w, zc, zb, hi, zb)
        cc, ff = cc + cs, ff + fs
    return cc, ff


# ---- the column LP -----------------------------------------------------------------------

def _column_supports(v, d, case, fix=None):
    """The column's supports and capacities; `fix` (a study, never the default): {"head":
    mm2 under each bolt head, "pad_x": (x left, x right) the shoulder pads' outer edges}."""
    fix = fix or {}
    g = th.mech()
    a_pt = np.asarray(g["A"], float)
    o2 = np.asarray(g["O2"], float)
    face = mc.allow(case, "face")
    steel = mc.STEEL[CARRIAGE["grade"]] * CARRIAGE["As"]
    bolts = []
    for j, cb in enumerate(d["column_bolts"]):
        caps = {"steel": steel, "head": face * fix.get("head", head_face(v, d, j)),
                "fender": face * fender_face(v, d, j)}
        bolts.append({"at": np.asarray(cb["at"], float) - a_pt, "caps": caps,
                      "cap": min(caps.values())})
    pads = shoulder_pads(v, d)
    if "pad_x" in fix:
        pads = widen_pads(pads, *fix["pad_x"])
    k_t = fix.get("k_t", 1.0)                 # the pads are a ply thick: thinner sheet
    for p in pads:
        p["area"] = p["area"] * k_t
        p["cap"] = face * p["area"]
        p["rel"] = p["at"] - a_pt
    pts, areas = frame_patches(v, d)
    of = o2_faces(v, fix.get("o2_nut"))
    o2_caps = {"steel": mc.STEEL[O2_BOLT["grade"]] * O2_BOLT["As"],
               "head washer on the plate": face * of["head"],
               f"{'washer' if of['nut_piece'] == 'wash' else 'spacer'} under the nut on "
               "the post's inner ply": face * of["nut"]}
    if of["nut_piece"] != "wash":
        o2_caps["spacer"] = SPACER_ALLOW * math.pi / 4 * (O2_SPACER[0]**2 - O2_SPACER[1]**2)
    return {"a": a_pt, "o2": o2, "bolts": bolts, "pads": pads, "hull": pts - a_pt,
            "patch_caps": face * areas, "o2_caps": o2_caps, "o2_faces": of,
            "o2_cap": min(o2_caps.values())}


def _lp_matrix(sup):
    """Equality matrix (6 x n) and capacity vector for x = [T.., P.., B, R..]."""
    nb, npd, nv = len(sup["bolts"]), len(sup["pads"]), len(sup["hull"])
    n = nb + npd + 1 + nv
    a = np.zeros((6, n))

    def put(row0, j, fz, p):
        a[row0, j] += fz
        a[row0 + 1:row0 + 3, j] += -fz * p

    for j, b in enumerate(sup["bolts"]):
        put(0, j, -1.0, b["at"])
    for k, p in enumerate(sup["pads"]):
        put(0, nb + k, 1.0, p["rel"])
        put(3, nb + k, -1.0, p["rel"])
    put(0, nb + npd, -1.0, sup["o2"] - sup["a"])
    for i, h in enumerate(sup["hull"]):
        put(3, nb + npd + 1 + i, 1.0, h)
    return a, (nb, npd, nv)


def _solve_lp(a, sizes, sup, b, definite=True) -> tuple[float, Any]:
    """Least t with every support within t x its capacity; then (`definite`) the least
    total utilisation at that t (a definite state). Returns (t, x) or (inf, None)."""
    del sizes                                  # the layout is in `a`
    n = a.shape[1]
    caps = np.concatenate([[x["cap"] for x in sup["bolts"]], [x["cap"] for x in sup["pads"]],
                           [sup["o2_cap"]], np.asarray(sup["patch_caps"], float)])
    # variables [x (n), t]; every support x_j - t cap_j <= 0, all of them one-sided
    a_eq = np.hstack([a, np.zeros((6, 1))])
    rows = np.hstack([np.eye(n), -caps[:, None]])
    rhs = np.zeros(n)
    bounds = [(0, None)] * (n + 1)
    c = np.zeros(n + 1)
    c[-1] = 1.0
    res = linprog(c, A_ub=rows, b_ub=rhs, A_eq=a_eq, b_eq=b,
                  bounds=bounds, method="highs")
    if res.status != 0:
        return math.inf, None
    t = float(res.x[-1])
    if not definite:
        return t, res.x[:-1]
    c2 = np.zeros(n + 1)
    c2[:n] = 1.0 / caps[:n]
    bounds2 = [*bounds[:-1], (0, t * (1 + 1e-07) + 1e-12)]
    res2 = linprog(c2, A_ub=rows, b_ub=rhs, A_eq=a_eq, b_eq=b,
                   bounds=bounds2, method="highs")
    return t, (res2.x[:-1] if res2.status == 0 else res.x[:-1])


def column_state(v, case, d, op_by, fix=None, screen=None):
    """The column's plastic lower bound over every pose, split, placement and sense:
    {"t": least utilisation at the worst pose, "x": its support forces, "where": label,
    "sup": supports, "bond_shear": the mount stack's face-bond shear peak (MPa), "screen":
    every pose's (t, load, label)}. `screen`, a nominal state's, with `fix["k_t"]` (only
    the pads thinner): a pose's t is at least its nominal t and at most that over k_t, so
    the poses that cannot govern are skipped (exact)."""
    sup = _column_supports(v, d, case, fix)
    a, sizes = _lp_matrix(sup)
    worst: dict[str, Any] = {"t": -1.0}
    m_area = Polygon(cast(Polygon, d.get("mount_poly") or _geom().mount()).exterior)
    mpoly = d.get("mount_poly") or _geom().mount()
    m_a, (mx, my), (ixx, iyy, _), hull = mc._poly_moments(mpoly)
    r_max = float(np.max(np.hypot(hull[:, 0], hull[:, 1])))
    shear = 0.0
    poses = []
    for label, op in op_by.items():
        rhs_o = _outer_rhs(op, d, sup["a"], sup["o2"])
        cc, ff = _mount_couple(op, d)
        tq = th.cross(sup["a"] - (mx, my), op["f_in"])
        shear = max(shear, mc._peak(mc._norm(ff) / m_a + np.abs(tq) * r_max / (ixx + iyy)))
        b_all = np.concatenate([rhs_o, np.zeros((*cc.shape[:-1], 1)), -cc], -1)
        for idx, b in enumerate(b_all.reshape(-1, 6)):
            poses.append((math.inf, b, f"{label} pose {idx}"))
    k_t = (fix or {}).get("k_t", 1.0)
    pruned = screen is not None and set(fix or {}) <= {"k_t"} and k_t <= 1.0
    if pruned and screen is not None:
        poses = sorted(screen, key=lambda p: -p[0])
    out = []
    for t0, b, where in poses:
        if pruned and t0 / k_t <= worst["t"]:
            break
        t, _ = _solve_lp(a, sizes, sup, b, definite=False)
        out.append((t, b, where))
        if t > worst["t"]:
            worst = {"t": t, "b": b, "where": where}
    worst["t"], worst["x"] = _solve_lp(a, sizes, sup, worst["b"])
    worst.update(sup=sup, sizes=sizes, bond_shear=shear, mount_area=m_area.area,
                 screen=out)
    return worst


SHEETS = (("", 1.0), (" @tol", mc.T_MIN / mc.T_NOM),
          (" @selected stock", SELECTED_MIN / mc.T_NOM))


def _governing(st):
    sup, (nb, npd, _nv), x, t = st["sup"], st["sizes"], st["x"], st["t"]
    gov = []
    if x is None:
        return gov
    for j, b in enumerate(sup["bolts"]):
        if x[j] >= 0.98 * t * b["cap"]:
            gov.append(f"bolt {j + 1} ({min(b['caps'], key=b['caps'].get)})")
    for k, p in enumerate(sup["pads"]):
        if x[nb + k] >= 0.98 * t * p["cap"]:
            gov.append(f"pad {p['tie']} {p['side']}")
    if x[nb + npd] >= 0.98 * t * sup["o2_cap"]:
        gov.append(f"O2 bolt ({min(sup['o2_caps'], key=sup['o2_caps'].get)})")
    pc = np.asarray(sup["patch_caps"])
    full = int(np.sum(x[nb + npd + 1:] >= 0.98 * t * pc))
    if full:
        gov.append(f"{full} of {len(pc)} frame patches")
    return gov


def column_rows(v, case, d, op_by):
    face = mc.allow(case, "face")
    out = []
    st = column_state(v, case, d, op_by)
    for tag, k_t in SHEETS:
        sk = st if not tag else column_state(v, case, d, op_by, {"k_t": k_t}, st["screen"])
        pads = sum(p["area"] for p in sk["sup"]["pads"])
        out.append(mc.Row("Column", "out-of-plane balance of the outer stack and the mount "
                          "stack on the tie shoulders, column bolts, O2 bolt (tension only) "
                          f"and frame-face patches: plastic lower bound{tag} (MPa on the "
                          "face rating)", case, sk["t"] * face, face, "merged:sockets",
                          "face", False, f"pads {pads:.0f} mm2; governing {sk['where']}; at "
                          f"capacity: {', '.join(_governing(sk)) or '-'}"))
    sup, (nb, npd, _nv), x = st["sup"], st["sizes"], st["x"]
    # the components at the governing state (each within t x its capacity)
    if x is not None:
        for j in range(len(sup["bolts"])):
            tj = float(x[j])
            name = f"Column bolt {j + 1}"
            out.append(mc.Row(name, "tension on the tensile stress area at the governing "
                              "state (MPa)", case, tj / CARRIAGE["As"],
                              mc.STEEL[CARRIAGE["grade"]], "merged:sockets",
                              f"steel {CARRIAGE['grade']}", False, CARRIAGE["spec"]))
            out.append(mc.Row(name, "head bearing on the shoe face, less the neck pocket "
                              f"({head_face(v, d, j):.0f} mm2) (MPa)", case,
                              tj / head_face(v, d, j), face, "merged:sockets", "face",
                              False, ""))
            out.append(mc.Row(name, f"fender washer on the frame face "
                              f"({fender_face(v, d, j):.0f} mm2) (MPa)", case,
                              tj / fender_face(v, d, j), face, "merged:sockets", "face",
                              False, FENDER["spec"]))
        for k, p in enumerate(sup["pads"]):
            out.append(mc.Row(f"Tie ({p['tie']})", f"shoulder pad {p['side']} "
                              f"({p['area']:.0f} mm2) in compression at the governing state "
                              "(MPa)", case, float(x[nb + k]) / p["area"], face,
                              "merged:sockets", "face", False, ""))
        b_o2 = float(x[nb + npd])
        of = sup["o2_faces"]
        nut = "washer" if of["nut_piece"] == "wash" else "3/4 in OD spacer"
        out.append(mc.Row("O2 bolt", "column tension at the governing state, tensile stress "
                          "area (MPa)", case, b_o2 / O2_BOLT["As"], mc.STEEL[O2_BOLT["grade"]],
                          "merged:sockets", f"steel {O2_BOLT['grade']}", False,
                          O2_BOLT["spec"]))
        out.append(mc.Row("O2 bolt", f"head washer on the drive plate face ({of['head']:.0f} "
                          "mm2) at the column's governing state (MPa)", case,
                          b_o2 / of["head"], face, "merged:sockets", "face", False,
                          "1/2 SAE, smallest OD and largest hole in the lot"))
        out.append(mc.Row("O2 bolt", f"{nut} under the nut on the post's inner ply around "
                          f"its {_geom().O2_CLEAR:g} mm clearance hole ({of['nut']:.0f} mm2) "
                          "at the column's governing state (MPa)", case, b_o2 / of["nut"],
                          face, "merged:sockets", "face", False,
                          "the nut end's first piece as the scene stacks it"))
        pc = np.asarray(sup["patch_caps"])
        r_ = np.asarray(x[nb + npd + 1:])
        out.append(mc.Row("Column", f"frame-face patches under the mount stack "
                          f"({len(pc)} of {FRAME_CELL:g} mm, {pc.sum() / face:.0f} mm2 backed) "
                          "at the governing state, the most loaded (MPa)", case,
                          float(np.max(r_ / pc)) * face if len(pc) else math.inf, face,
                          "merged:sockets", "face", False, ""))
    # the declared seating preload alone on the shoulder pads (sustained clamp)
    pads_area = sum(p["area"] for p in sup["pads"])
    n_b = len(sup["bolts"])
    out.append(mc.Row("Column", f"declared seating preload ({n_b} x {SNUG_N:g} N) alone on "
                      f"the tie shoulder pads ({pads_area:.0f} mm2) (MPa)", case,
                      n_b * SNUG_N / pads_area, mc.allow(case, "face"), "merged:sockets",
                      "declared preload", True,
                      "preload is an assumption until the nut's seating torque is set and "
                      "measured; a wrench-tight 1/4-20 exceeds it many times"))
    out.append(mc.Row("Bond: Mount stack", "face-bond shear with the ties' inner tenon "
                      "shares and the thrust pin's torque (MPa)", case, st["bond_shear"],
                      mc.allow(case, "rolling"), "merged:sockets", "rolling", True,
                      "bond in shear over a face (allowed); peel goes to the column LP"))
    return out


FIXES = {
    "as drawn": {},
    "3/8 x 1-1/4 in fender under each carriage head": {"head": None},
    "column to x 195-302 at the tie bands (tie body too)": {"pad_x": (195.0, 302.0)},
    "fender + column grown to the tie body (x 205-292)": {"head": None,
                                                          "pad_x": (205.0, 292.0)},
    "fender + column and tie body x 200-297": {"head": None, "pad_x": (200.0, 297.0)},
    "fender + column and tie body x 195-302": {"head": None, "pad_x": (195.0, 302.0)},
    "hex head on a 1/4 x 1 in fender (two wrenches) + column to x 205-292": {
        "head": "fender", "pad_x": (205.0, 292.0)},
}
FENDER_38 = {"od": 1.25 * IN, "id": 0.406 * IN,
             "spec": "3/8 x 1-1/4 in fender washer under the carriage head: the 0.260 in "
                     "square neck (0.368 in across corners) passes its 13/32 in hole"}


def column_fixes(v, case="jam"):
    """{fix: column SF} for the studies in `FIXES` (none is applied to the design)."""
    d = mc.dims(v)[0]
    op_by = op_table(v, case, d)
    ring = math.pi / 4 * (FENDER_38["od"]**2 - FENDER_38["id"]**2)
    out = {}
    for name, fix in FIXES.items():
        fx = {k: ((fender_face(v, d, 0) if val == "fender" else ring) if k == "head"
                  else val) for k, val in fix.items()}
        out[name] = round(1.0 / column_state(v, case, d, op_by, fx)["t"], 3)
    return out


# ---- pins in blind pockets: the cheek ---------------------------------------

def _tenon_spec(v, d):
    fb = d["fork_block"]
    ang = math.radians(fb.get("stack_angle", th_pad_angle()))
    ew = np.array([math.cos(ang), math.sin(ang)])
    es = np.array([-math.sin(ang), math.cos(ang)])
    c = np.array(fb["poly"].centroid.coords[0])
    return mc._fork_tenons(fb, v.t), ew, es, c


def th_pad_angle():
    from spiderpig import fork_onetool_layout as lay
    return lay.PAD_ANGLE


def seat_rows(v, case, d):
    """Nut cheek on the two tenons, both cheek shares and every journal split."""
    out = []
    g = th.mech()
    st = mc.statics(case)
    z = d["z"]
    tc = z["cheek"][1] - z["cheek"][0]
    tenons, ew, es, c = _tenon_spec(v, d)
    n_loc = np.asarray(g["N_loc"], float)
    cheek_in = [t_ for t_ in tenons if t_[3] >= v.t + tc - 1e-6]   # through bell + cheek
    s_by = {label: mc.solve_path(v, case, h, "tray", 0.5, d) for label, h in mc.SPLITS.items()}
    if len(cheek_in) >= 2:
        spec = [(o_ * es, tt * tc, wt * tc) for o_, wt, tt, *_ in cheek_in]
        tr = d["trunnions"]["swivel-in"]
        lv, bl = tr["lever"], tr["block"]
        wl, wb = lv[1] - lv[0], bl[1] - bl[0]
        span = abs(0.5 * (lv[0] + lv[1]) - 0.5 * (bl[0] + bl[1]))
        rl = wl**3 / (wl**3 + wb**3)
        sgn = 1.0 if 0.5 * (lv[0] + lv[1]) > 0.5 * (bl[0] + bl[1]) else -1.0
        zc_l = 0.5 * (lv[0] + lv[1])
        zm = 0.5 * (z["cheek"][0] + z["cheek"][1])
        cheek = v.shapes.get("cheek")
        worst: dict[str, tuple[float, str]] = {}

        def keep(key, val, where):
            if val > worst.get(key, (-1.0, ""))[0]:
                worst[key] = (val, where)

        for label, s in s_by.items():
            f_si = th.to_local(st["fN"] * s["s_in"], g["tilt"])
            # the cheek's share of the lever seat as the trunnion rows split it (linear
            # pressure over the seat, couple by the seats' stiffness), and the whole lever
            # force with its resultant at a cheek face (an upper bound)
            f_c, c_c = mc._journal_slice(f_si, -sgn * f_si * span * rl, wl, zc_l,
                                         z["cheek"][0], z["cheek"][1], zm)
            for share, (fc, cc) in (("elastic", (f_c, c_c)),
                                    ("whole at a face", (f_si, 0.5 * tc * f_si))):
                where = f"{label}, {share}"
                torque = th.cross(n_loc - c, fc)
                f_t = mc._rigid_share(spec, ew, es, fc, torque)
                fn = np.maximum(mc._norm(fc), 1e-9)
                k = 1 + 6 * (mc._norm(cc) / fn) / tc
                for j, (_, wt, tt, *_r) in enumerate(cheek_in):
                    fj = f_t[..., j, :]
                    keep("end", mc._peak(k * (fj @ ew) / (tt * tc)), where)
                    keep("side", mc._peak(k * (fj @ es) / (wt * tc)), where)
                    keep("panel", mc._peak(1.5 * (fj @ ew) / (wt * tt)), where)
                    keep("rolling", mc._peak(1.5 * (fj @ es) / (wt * tt)), where)
                if cheek is not None:
                    loads = [th.Load(tuple(n_loc), fc)]
                    for j, (o_, *_r) in enumerate(cheek_in):
                        loads.append(th.Load(tuple(c + o_ * es), -f_t[..., j, :]))
                    sig, _ = th.cut_stress(cheek, loads, tc)
                    keep("cut", mc._peak(sig), where)
        note = ("no bond credit; engages after the 0.3 mm tenon fit; envelope over the splits "
                "and the cheek shares, governing ")
        for key, part, kind, prov in (
                ("end", "inner swivel pin on the fork tenons' mortise end walls in the cheek, "
                        "with its eccentricity", "bear", False),
                ("side", "the same on the mortise side walls", "bear", False),
                ("panel", "fork tenons between the cheek and the lower bell, shear along the "
                          "plies, panel", "shear", False),
                ("rolling", "fork tenons between the cheek and the lower bell, shear across "
                            "the plies, rolling", "rolling", True),
                ("cut", "in-plane cut sweep, pin to tenons", "bend", False)):
            if key not in worst:
                continue
            val, where = worst[key]
            out.append(mc.Row("Nut cheek", f"{part} (MPa)", case, val, mc.allow(case, kind),
                              "merged:sockets", kind, prov, note + where))
    else:
        out.append(mc.Row("Nut cheek", "no two fork tenons run through the cheek: no "
                          "mechanical path (MPa)", case, math.inf, mc.allow(case, "bear"),
                          "merged:sockets", "bear", False, "HOLD"))
    return out


# ---- the fork block's tenons -------------------------------------------------------------

def fork_tenon_rows(v, case, d):
    """The fork block's tenon end walls, independently: the block's in-plane force and
    torque as `fork_merged_checks.fork_block_rows` poses them (the outer bell's O2 reaction
    and the outer swivel seat), the tenons a rigid pair; the block's sway moment V L over
    its gap shared between the inner (bell + cheek) and outer (outer bell) sockets (a) by
    their rotational stiffness (depth cubed), (b) all on the inner socket (the plastic
    lower bound: the outer socket carries none). Both at nominal and minimum sheet."""
    g = th.mech()
    tilt = g["tilt"]
    fb = d["fork_block"]
    ang = math.radians(fb.get("stack_angle", th_pad_angle()))
    ew = np.array([math.cos(ang), math.sin(ang)])
    es = np.array([-math.sin(ang), math.cos(ang)])
    c = np.array(fb["poly"].centroid.coords[0])
    span = fb["z"][1] - fb["z"][0]
    n_loc = np.asarray(g["N_loc"], float)
    tenons = mc._fork_tenons(fb, v.t)
    out = []
    if len(tenons) < 2:
        return out
    worst: dict[tuple, float] = {}
    for h in mc.SPLITS.values():
        s = mc.solve_path(v, case, h, "tray", 0.5, d)
        st = mc.statics(case)
        r_o = th.to_local(s["R_o"], tilt)
        f_so = th.to_local(st["fN"] * (1 - s["s_in"]), tilt)
        force = -(r_o + f_so)
        torque = -(th.cross(-c, r_o) + th.cross(n_loc - c, f_so))
        for tol, k_t in (("", 1.0), (" @tol", mc.T_MIN / mc.T_NOM),
                         (" @selected stock", SELECTED_MIN / mc.T_NOM)):
            li = [t_[3] * k_t for t_ in tenons]
            lo = [t_[4] * k_t for t_ in tenons]
            ki, ko = sum(x**3 for x in li), sum(x**3 for x in lo)
            splits = (("stiffness", ko / (ki + ko)), ("inner takes all", 0.0))
            if tol == " @selected stock":
                splits = (("equal", 0.5),)
            for share, m_o in splits:
                for end, lens, frac in (("inner", li, 1 - m_o), ("outer", lo, m_o)):
                    spec = [(t_[0] * k_t * es, t_[2] * k_t * ln, t_[1] * ln)
                            for t_, ln in zip(tenons, lens, strict=True)]
                    f_b = mc._rigid_share(spec, ew, es, force, np.zeros_like(torque))
                    f_t = mc._rigid_share(spec, ew, es, np.zeros_like(force), torque)
                    tot = f_b + f_t
                    for j, (t_, ln) in enumerate(zip(tenons, lens, strict=True)):
                        tt = t_[2] * k_t
                        val = (np.abs(tot[..., j, :] @ ew) / (tt * ln)
                               + 6 * np.abs(f_b[..., j, :] @ ew) * span * frac / (tt * ln**2))
                        key = (end, share, tol)
                        worst[key] = max(worst.get(key, 0.0), mc._peak(val))
    bear = mc.allow(case, "bear")
    for (end, share, tol), val in sorted(worst.items()):
        out.append(mc.Row("Fork block", f"{end} tenons on the mortise end walls, sway shared "
                          f"{share}{tol}, elastic (MPa)", case, val, bear, "merged:sockets",
                          "bear", False, "independent of the checks' equal split V L / 2"))
    return out


# ---- what replaces what ------------------------------------------------------------------

def rows(v, case, d, op_by):
    """Every row of this module for one case (op_by: `fork_merged_checks.evaluate`'s
    {label: outer_plane(...)} for every split and placement)."""
    return column_rows(v, case, d, op_by) + seat_rows(v, case, d) + \
        fork_tenon_rows(v, case, d)


def op_table(v, case, d):
    op_by = {}
    for label, h in mc.SPLITS.items():
        s = mc.solve_path(v, case, h, "tray", 0.5, d)
        for placement in (0, 1):
            op_by[f"{label} p{placement}"] = mc.outer_plane(v, case, s, d, placement)
    return op_by


def all_rows(v):
    d = mc.dims(v)[0]
    out = []
    for case in _cases():
        out += rows(v, case, d, op_table(v, case, d))
    return out


def _least(rs, part, prefix=""):
    sel = [r for r in rs if r.part == part and r.check.startswith(prefix)]
    return min((r.sf for r in sel), default=math.inf)


def replacements(v, rs=None):
    """[{"old": (part, check prefix), "by": [(part, check prefix)], "backed": bool,
    "reason"}]: an old bond row may be superseded only where "backed" is True, i.e. every
    replacing row passes its case's minimum."""
    rs = rs if rs is not None else all_rows(v)

    def ok(pairs):
        for p, c in pairs:
            found = [r for r in rs if r.part == p and r.check.startswith(c)]
            if {r.case for r in found} != set(mc.CASES) or any(
                    not r.sf >= 1.4 for r in found):
                return False
        return True

    # every sheet (nominal, @tol, @selected stock) and the O2 bolt's tension rows; never
    # the declared preload (provisional: it cannot back anything)
    col = [("Column", "out-of-plane balance"), ("Column", "frame-face patches"),
           ("O2 bolt", "")]
    cheek = [("Nut cheek", "")]
    out = []
    for tie in ("lower", "upper"):
        out.append({"old": (f"Tie ({tie})", "tenon withdrawal in tension, no keeper"),
                    "by": col, "backed": ok(col),
                    "reason": "the column bolts clamp the outer stack across the tie "
                              "shoulders: the ties carry no tension"})
        out.append({"old": (f"Tie ({tie})", "shoulders on the plate faces, compression"),
                    "by": [*col, (f"Tie ({tie})", "shoulder pad")],
                    "backed": ok([*col, (f"Tie ({tie})", "shoulder pad")]),
                    "reason": "the checks' row takes the whole shoulder (body less tenon). "
                              "The real contact is two pads beside the reliefs"})
    out.append({"old": ("Bond: Mount stack", "rigid-block peel"),
                "by": [*col, ("Bond: Mount stack", "face-bond shear with")],
                "backed": ok([*col, ("Bond: Mount stack", "face-bond shear with")]),
                "reason": "the mount stack's overturning bears on the frame face and the "
                          "tie shoulder pads, held down by the column bolts"})
    out.append({"old": ("Bond: Nut cheek", "rigid-block peel"), "by": cheek,
                "backed": ok(cheek),
                "reason": "the fork block's tenons run through the cheek and the lower "
                          "bell: the cheek's pin load reaches the bell with no glue"})
    return out


def holds(v, rs=None):
    """Open items: every replacement not backed."""
    rs = rs if rs is not None else all_rows(v)
    out = []
    for rep in replacements(v, rs):
        if not rep["backed"]:
            bad = sorted({f"{r.part}: {r.check} [{r.case} {r.sf:.3f}]" for r in rs
                          if r.sf < mc.SF_MIN[r.case] and any(
                              r.part == p and r.check.startswith(c) for p, c in rep["by"])})
            old = rep["old"]
            out.append(f"{old[0]}: {old[1]} not replaced: " + "; ".join(bad[:4]))
    return out


def report(v):
    rs = all_rows(v)
    return {"rows": [{"part": r.part, "check": r.check, "case": r.case,
                      "demand": round(r.demand, 3), "allow": round(r.allow, 3),
                      "sf": round(r.sf, 3), "note": r.note} for r in rs],
            "replacements": replacements(v, rs), "holds": holds(v, rs)}


if __name__ == "__main__":         # pragma: no cover
    import json

    from spiderpig import fork_merged as _m
    _v = _m.variant()
    print(json.dumps(report(_v), indent=1, default=str))
