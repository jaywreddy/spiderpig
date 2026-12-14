"""A decanting cradle rated "what if": other sheets on the geometry as drawn, the gearbox on
a pivot instead of the crank (simplification round 4, 2026-12-13: ``docs/agentlib/
DECANTER.md``).

A material question ("could the stand be acrylic?", "would 12 mm birch links hold?") is a
rating question first, and a sheet the construction can't yet be built in (a thicker frame
moves the riser, the screws and the stack) can still be rated on the drawn machine's
geometry and loads: :func:`rate` fabricates the cradle as drawn once, then runs
:func:`cradle_report.structure` and :func:`strength.check` with the variant's sheets (their
thickness, moduli and allowables per load case, :func:`materials.allowable_mpa`) in place of
the drawn ones. What it keeps of the drawn machine: every joint's place, every chord's
width, the posts' spans, the parts' masses (aluminium's: a lighter sheet's links weigh
less, the 6 L bottle's 11 kg governs) and the pins. So it answers "would this sheet hold
here", not "does it build": a variant that rates well is a brief for the construction, one
that fails by a factor is dropped before any CAD.

``pivot=True`` moves the drive: the worm gearbox's shaft turns the driven arm at its ground
pivot (B's b2 at O2), the crank, its crankpin and the rod gone (:func:`cradle_report.
at_pivot`). The walking loads past that arm are the same (the same bottle on the same
linkage); the jam's are not: the crank-rocker turns a capped crank torque into a rod force
that grows toward its toggles, a gearbox on the pivot puts the cap on the arm at every
angle. Its jam torque is the drawn clutch's margin over the bottle's peak
(:func:`cradle_report.jam_nm` over the crank's peak torque) times the pivot's peak, in
either sense (a pivot drive reverses, the crank does not), the worse rated.

``rod_limit`` (N) models an ideal, two-way constant force limit at the rod's far pin.
It is the maximum throughout travel. A real spring rises above preload as it strokes.
The jam's peaks are the clutch's cap times the
crank-rocker's toggle: the cap is a torque on the crank, the rod's force is that torque over
the crank's arm on the rod's line, and the arm goes to nothing at the toggles (the report
skips ``cradle_report.TOGGLE_DEG`` round each for that reason). The screen covers all
sampled starting poses on the drawn linkage, before any travel or rebound:
per angle the crank torque that brings the rod to the limit, or the cap where the clutch
slips first (:func:`_limited`). ``widen={"eyes": f}`` widens every link round its pins: a
bar's net section beside its bore governs a soft link long before its strip does.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from spiderpig.config import BuildConfig
from spiderpig.construction import cradle as cr
from spiderpig.construction.handcrank import HandCrank

TS = 360
"""Crank angles a what-if is rated over (the report's)."""


def drawn(config: BuildConfig, store=None, mech=None) -> dict:
    """The cradle as drawn, fabricated once for any number of :func:`rate` calls (or
    ``mech``, its fabrication at ``t = 1``): its mechanism (masses, the plan's notes) and
    the rod's link."""
    from spiderpig.fabricate import design_side, fabricate, template_for

    tmpl = template_for(config)
    design = design_side(tmpl, config)
    if mech is None:
        mech = fabricate(tmpl, config, 1.0, store=store)
    return {"config": config, "mech": mech, "rider": HandCrank.rider(design.ctx)}


def variant(config: BuildConfig, *, frame: str | None = None, sheet: str | None = None,
            links: dict[str, str] | None = None) -> BuildConfig:
    """``config`` with other sheets: the frame plates' (``frame``), every link's (``sheet``)
    or some links' (``links``, by name)."""
    from spiderpig.materials import default_link_sheets

    fields: dict = {}
    if frame:
        fields["frame_sheet"] = frame
    got = dict(config.link_sheets) if config.link_sheets else default_link_sheets(config.lk)
    if sheet:
        got = dict.fromkeys(config.lk.links, sheet)
    got.update(links or {})
    if sheet or links:
        fields["link_sheets"] = tuple(sorted(got.items()))
    return replace(config, **fields) if fields else config


def driven(config: BuildConfig, rider: str) -> tuple[str, str]:
    """The link the rod turns and its ground pivot (B's ``("b2", "O2")``): where a pivot
    drive's shaft goes."""
    lk = config.lk
    pins = set(lk.links[rider][0]) - set(lk.crank)
    for name, (js, _) in lk.links.items():
        ground = [j for j in js if j in lk.frame]
        if name != rider and pins & set(js) and ground:
            return name, ground[0]
    raise ValueError(f"{lk.key}: the rod {rider} turns no link on a ground pivot")


def rate(base: dict, *, frame: str | None = None, sheet: str | None = None,
         links: dict[str, str] | None = None, pivot: bool = False,
         widen: dict[str, float] | None = None, blocks: bool = False,
         rod_limit: float | None = None, post_bore: float | None = None) -> dict:
    """The drawn cradle ``base`` (:func:`drawn`) rated in other sheets and, with ``pivot``,
    with its gearbox on the driven arm's pivot (the module's docstring): the drive's torques,
    the strength rows (each with its walking and jam safety factors), the side's stiffness
    and sway, its buckling factors, the posts' screwed ends (``joints``: the worst face's
    moment over what opens it walking, its pressure on the plate; ``post_face``: a soft
    stand's face under the screws' preload alone, :func:`_face`). ``widen``:
    :func:`cradle_report.structure`'s factors on the widths rated (``"frame"``, a link's
    name, ``"links"``; ``"eyes"``, every link's width round its pins): how much wider a
    member in a weaker sheet has to be. ``rod_limit``: the rod's force limited to that many N
    (the crank drive's; the module's docstring), the jam rated at every angle; ``rod_limit``
    in the result says what it does (:func:`_rod_doc`). ``post_bore`` (mm) enlarges the post
    holes in the plate section check only. ``spigot`` separately screens bearing at each
    soft plate. ``blocks``: the
    clutch's cap against a cradle blocked at a point as well (``cradle_report.BLOCKS``, the
    record's known limits: a hand or a shelf in the way, not a couple), per point the block's
    force, the weakest part and every part under ``cradle_drive.JAM_FLOOR``."""
    from spiderpig import cradle_report as rep
    from spiderpig.cradle_drive import JAM_FLOOR

    if rod_limit is not None:
        if pivot:
            raise ValueError("a pivot drive has no rod to limit")
        if not math.isfinite(rod_limit) or rod_limit <= 0:
            raise ValueError("rod_limit must be a positive finite force")
    if widen and "eyes" in widen and not (1.0 <= widen["eyes"] < math.inf):
        raise ValueError("eyes must be a finite width factor of at least 1")
    config, mech, rider = base["config"], base["mech"], base["rider"]
    var = variant(config, frame=frame, sheet=sheet, links=links)
    lk = config.lk
    ts = np.linspace(0.0, 2.0 * math.pi, TS, endpoint=False)
    rigid, joints = rep.planar_model(config, mech, 1.0, cr.DESIGN)
    torque, forces = rep.statics(config, rigid, joints, ts)
    crank_peak = float(np.abs(torque).max())
    cap = rep.jam_nm(config)
    near = rep._toggles(config, ts)
    tilt = _tilt_deg(config, ts)
    if post_bore is not None:
        stand = cr.stand_of(lk)
        if post_bore >= min(rep._stand_widths(stand).values()) * (widen or {}).get("frame", 1):
            raise ValueError("post bore must leave material in the narrowest frame member")
    out: dict = {"linkage": lk.key, "frame": var.frame_sheet,
                 "links": dict(var.link_sheets or ()), "widen": dict(widen or {}),
                 "crank_peak_nm": round(crank_peak, 1)}
    if post_bore is not None:
        out["post_bore_mm"] = post_bore
    pivot_data = None
    gone: set[str] = set()
    if pivot:
        body, at = driven(config, rider)
        free = rep.at_pivot(config, rigid)
        p_torque, p_forces = rep.statics(config, free, joints, ts, drive=body)
        pivot_data = (body, at, free, p_forces)
        peak = float(np.abs(p_torque).max())
        jam = round(peak * cap / crank_peak, 1)
        senses: tuple[float, ...] = (jam, -jam)
        gone = {*lk.crank, *lk.links[rider][0]} - set(lk.links[body][0])
        flips = [round(float(tilt[k]), 1) for k in range(len(ts))
                 if p_torque[k] * p_torque[k - 1] < 0]
        out.update({"drive": f"pivot {at}", "pivot_peak_nm": round(peak, 1), "jam_nm": jam,
                    "pivot_nm": [round(float(p_torque.min()), 1),
                                 round(float(p_torque.max()), 1)],
                    # the tilts the bottle's torque on the pivot changes sign at: the worm's
                    # backlash is crossed there (a crank-rocker's only at its toggles)
                    "reverses_at_deg": sorted(set(flips)),
                    "jam_over_peak": round(cap / crank_peak, 2),
                    "hand": _hand(config, peak, jam, float(tilt.max() - tilt.min()))})
    else:
        senses = (cap,)
        pour = math.degrees((ts[int(np.argmax(tilt))] - ts[int(np.argmin(tilt))])
                            % (2.0 * math.pi))
        out.update({"drive": "crank", "jam_nm": cap,
                    "hand": _hand(config, crank_peak, cap, pour)})

    def held(sense: float, where: tuple[float, float] | None = None):
        """The strength rows, the structure and the block's force with the cap ``sense`` on
        the drive: the cradle held by a couple, or at the point ``where``."""
        if pivot_data is not None:
            body, at, free, p_forces = pivot_data
            push, jam_f = rep.statics(config, free, joints, ts, jam_nm=sense, block=where,
                                      drive=body)
            struct = rep.structure(var, mech, ts=ts, crank_nm=sense, drive=(body, at),
                                   block=where, widen=widen, post_bore=post_bore)
            rows = rep.joint_rows(config, rider, joints, p_forces, jam_f)
        elif rod_limit is not None:
            rod = _rod_joint(config, rider, joints)
            s, v, push = _limited(config, rigid, joints, ts, sense, rod, rod_limit, where)
            if where is None:
                out["rod_limit"] = _rod_doc(config, rider, ts, sense, rod, rod_limit, forces,
                                            s, v, near, rigid, joints)
            struct = rep.structure(var, mech, ts=ts, crank_nm=sense, block=where,
                                   skip=np.zeros(len(ts), bool), jam=(s * sense, v),
                                   widen=widen, post_bore=post_bore)
            rows = rep.joint_rows(config, rider, joints, forces, np.hypot(v[..., 0], v[..., 1]))
        else:
            push, jam_f = rep.statics(config, rigid, joints, ts, jam_nm=sense, block=where)
            jam_f = np.where(near[:, None], 0.0, jam_f)
            push = np.where(near, 0.0, push)
            struct = rep.structure(var, mech, ts=ts, crank_nm=sense, skip=near, block=where,
                                   widen=widen, post_bore=post_bore)
            rows = rep.joint_rows(config, rider, joints, forces, jam_f)
        st = rep.strength_check(var, mech, rows, crank_peak, struct)
        return ([r for r in st["rows"] if not (pivot and _of_crank(r, gone, rider))], struct,
                float(np.abs(push).max()))

    merged: dict[str, dict] = {}
    open_: dict = {}
    buckling: dict[str, dict] = {}
    posts: dict[str, dict] = {}
    struct = None
    for sense in senses:                # every figure the worse of the jam's senses
        rows, struct, _ = held(sense)
        _merge(merged, rows)
        _worse(open_, struct["joints"]["worst"])
        for tag, trial in _spigot(var, struct["joints"]["rows"]).items():
            worst = out.setdefault("spigot", {})
            if tag not in worst or trial["diameter_mm"] > worst[tag]["diameter_mm"]:
                worst[tag] = trial
        for tag, b in struct["buckling"].items():
            if tag not in buckling or _sf(b["factor"]) < _sf(buckling[tag]["factor"]):
                buckling[tag] = b
        for tag, by in struct["posts"].items():
            for name, p in by.items():
                have = posts.setdefault(tag, {}).setdefault(name, {"foot_nm": 0.0,
                                                                   "mid_nm": 0.0})
                for k in have:
                    have[k] = max(have[k], p[k])
    out["rows"] = sorted(merged.values(),
                         key=lambda r: min(_sf(r["jam_sf"]), _sf(r["walk_sf"])))
    out["worst"] = out["rows"][0] if out["rows"] else None
    assert struct is not None  # Both drive choices have at least one jam sense.
    stiff = struct["stiffness"]
    out["stiffness"] = {"pivots_n_mm": stiff["pivots_n_mm"], "elastic_mm": stiff["elastic_mm"],
                        "sway_mm": stiff["sway_mm"]}
    out["buckling"] = buckling
    picks = ("open_x", "open_x_at", "slip_x", "bearing_sf", "bearing_sf_at", "screw_sf",
             "head_sf", "head_sf_at", "open_x_relaxed", "slip_x_relaxed")
    out["joints"] = {tag: {k: w[k] for k in picks if k in w} for tag, w in open_.items()}
    out["post_face"] = _face(var)
    out["posts"] = posts
    if blocks:
        out["blocks"] = {}
        for name, where in rep.BLOCKS.items():
            got: dict[str, dict] = {}
            force = 0.0
            for sense in senses:
                rows, _, push = held(sense, where)
                _merge(got, rows)
                force = max(force, push)
            sfs = sorted((r["jam_sf"], r["joint"]) for r in got.values()
                         if r["jam_sf"] is not None)
            out["blocks"][name] = {"at_mm": list(where), "block_n": round(force),
                                   "worst": list(sfs[0]), "floor": JAM_FLOOR,
                                   "under": {j: sf for sf, j in sfs if sf < JAM_FLOOR}}
    return out


def _spigot(config: BuildConfig, rows: dict) -> dict:
    """Screen a metal shoulder through a soft plate, clamp load bypassing the sheet.

    Linear projected pressure on a close-fitting cylinder of diameter d through thickness
    t gives p = V/(dt) + 6M/(dt²) about the middle of the bore. The post model reports
    the moment at the sheet face in both plate idealizations. Taking its magnitude
    plus Vt/2 bounds the mid-plane moment. Combine each end's separate maxima.
    Solve for d at the link bore's allowable and the case's floor. Reuse the original
    reactions. This omits clearance, contact peaks, pull, tear-out, changed stiffness
    and space for the shoulder. The result is a coupon target only.
    """
    from spiderpig.cradle_drive import JAM_FLOOR
    from spiderpig.materials import allowable_mpa, sheet

    sh = sheet(config.frame_sheet)
    if sh.bearing_mpa is None:
        return {}
    t = sh.thickness
    result = {}
    for tag, floor in (("walk", 1.0), ("jam", JAM_FLOOR)):
        allow = sh.bearing_mpa * allowable_mpa(config, sh.key, tag) / sh.yield_mpa
        demand = {end: 4 * by[tag]["shear_n"] / t + 6000 * by[tag]["moment_nm"] / t**2
                  for end, by in rows.items() if tag in by}
        if demand:
            load, end = max((v, k) for k, v in demand.items())
            result[tag] = {"end": end, "diameter_mm": round(floor * load / allow, 2),
                           "allow_mpa": round(allow, 2), "floor": floor}
    return result


def _rod_joint(config: BuildConfig, rider: str, joints) -> int:
    """The rod's far pin among ``joints`` (its index): where it turns the driven arm."""
    return next(k for k, (j, b1, b2) in enumerate(joints)
                if rider in (b1, b2) and j not in config.lk.crank)


def _limited(config: BuildConfig, rigid, joints, ts, cap: float, rod: int, limit: float,
             where: tuple[float, float] | None):
    """The jam with the rod's force limited to ``limit`` N: per crank angle the share ``s``
    of the cap the crank reaches (1 where the clutch slips first), every joint's force vector
    then and what holds the cradle (the couple, or the force at ``where``). The blocked
    cradle's statics are linear in the crank's torque, so its forces at any torque are the
    blocked cradle's under gravity alone plus that share of the cap's part; ``s`` is where
    the rod's reaches the limit."""
    from spiderpig import cradle_report as rep

    # Zero torque selects free motion in statics_vectors. Extrapolate to zero from two
    # blocked solutions to keep the block condition exact.
    hold_h, _, v_h = rep.statics_vectors(config, rigid, joints, ts, jam_nm=cap / 2, block=where)
    hold_c, _, v_c = rep.statics_vectors(config, rigid, joints, ts, jam_nm=cap, block=where)
    hold_g, v_g = 2 * hold_h - hold_c, 2 * v_h - v_c
    a, b = v_g[:, rod], (v_c - v_g)[:, rod]
    aa, ab, bb = (a * a).sum(1), (a * b).sum(1), np.maximum((b * b).sum(1), 1e-12)
    root = np.sqrt(np.maximum(ab * ab - bb * (aa - limit * limit), 0.0))
    s = np.clip((root - ab) / bb, 0.0, 1.0)
    if np.any(np.linalg.norm(a + s[:, None] * b, axis=1) > limit + 1e-6):
        raise ValueError("no equilibrium within the rod limit at a sampled angle")
    return s, v_g + s[:, None, None] * (v_c - v_g), hold_g + s * (hold_c - hold_g)


def _rod_doc(config: BuildConfig, rider: str, ts, cap: float, rod: int, limit: float,
             forces, s, v, near, rigid, joints) -> dict:
    """What a rod limited to ``limit`` N does (``rate``'s ``rod_limit``): the rod's force
    walking (``walk_n``; the limit over it, ``walk_x``), at the cap where the report stops
    rating (``cap_n``, the window's edge)
    and at the least the cap gives over the turn (``least_n``: a limit under it and the
    clutch never slips, refused), the part of the turn the limiter acts over (``acts_deg``),
    the cap's share the crank reaches at worst (``least_share``) and the cartridge's travel
    (``stroke_mm``, :func:`_stroke_mm`)."""
    from spiderpig import cradle_report as rep

    _, full = rep.statics(config, rigid, joints, ts, jam_nm=cap)
    walk, least = float(forces[:, rod].max()), float(full[:, rod].min())
    if limit <= least:
        raise ValueError(f"a rod limited to {limit:g} N never lets the clutch slip: its cap "
                         f"puts {least:.0f} N in the rod at the least (mid stroke)")
    if limit <= walk:
        raise ValueError(f"a rod limited to {limit:g} N strokes under the bottle alone "
                         f"({walk:.0f} N walking)")
    return {"limit_n": limit, "walk_n": round(walk), "walk_x": round(limit / walk, 2),
            "cap_n": round(float(full[~near, rod].max())), "least_n": round(least),
            "acts_deg": round(360.0 * float((s < 1.0).mean()), 1),
            "least_share": round(float(s.min()), 3),
            "rod_n": round(float(np.hypot(v[:, rod, 0], v[:, rod, 1]).max())),
            "stroke_mm": round(_stroke_mm(config, rider, ts, s, cap, limit), 1)}


def _stroke_mm(config: BuildConfig, rider: str, ts, s, cap: float, limit: float) -> float:
    """The travel a limited rod's cartridge needs, from the geometry alone (gravity's part
    of the rod's force left out): the cradle blocked at any angle the limiter acts at, the
    crank turned on either way until its arm on the rod's line gives the cap at the limit
    (the clutch slips there); the most the crankpin's distance to the held pin leaves the
    rod's length by on the way."""
    from spiderpig import cradle_report as rep

    lk = config.lk
    pts = rep._world_joints(config, ts)
    o, m = lk.crank
    far = next(j for j in lk.links[rider][0] if j != m)
    length = float(np.hypot(*(pts[m][0] - pts[far][0])))
    arm, n, worst = 1000.0 * cap / limit, len(ts), 0.0
    for k0 in np.flatnonzero(s < 1.0):
        for step in (1, -1):
            for i in range(1, n):
                k = (k0 + step * i) % n
                d = pts[far][k0] - pts[m][k]
                dist = float(np.hypot(*d))
                worst = max(worst, abs(dist - length))
                r = pts[m][k] - pts[o][k]
                if abs(r[0] * d[1] - r[1] * d[0]) / dist >= arm:
                    break
    return worst


def _merge(into: dict[str, dict], rows: list[dict]) -> None:
    """One jam sense's strength ``rows`` into ``into`` by joint: the lower jam safety factor,
    the larger jam load."""
    for r in rows:
        old = into.get(r["joint"])
        if old is None:
            into[r["joint"]] = dict(r)
            continue
        if _sf(r["jam_sf"]) < _sf(old["jam_sf"]):
            old["jam_sf"] = r["jam_sf"]
        old["jam_n"] = max(old["jam_n"] or 0.0, r["jam_n"] or 0.0)


def _sf(x: float | None) -> float:
    """A safety factor to sort on: a row without one last (a factor of 0.0 is one)."""
    return math.inf if x is None else x


def _face(var: BuildConfig) -> dict | None:
    """A soft stand's two faces at a post's screwed end, before any load: the screw's preload
    band at the drawn tightening torque; its pressure on the post's side through the drawn
    washer (``preload_mpa``) and on the other side under the bare head (``head_mpa``), each
    over what the sheet's face bears for good (``Sheet.face_mpa``: ``preload_sf``,
    ``head_sf``); the preload the weaker face keeps once it has crept (``holds_n``) and the
    torque that gives it (``holds_nm``); and the spreader that would hold the most preload,
    its diameter (``washer_mm``) and, spreading at 45 degrees as
    ``cradle_report.post_joints`` credits a washer, its thickness on the post's side
    (``washer_t_mm``). ``None`` on a metal stand."""
    from spiderpig import cradle_report as rep
    from spiderpig.hardware.fasteners import BUTTON_A2_70_NM, preload_band
    from spiderpig.materials import sheet

    allow = sheet(var.frame_sheet).face_mpa
    if allow is None:
        return None
    lo, hi = preload_band("6", BUTTON_A2_70_NM["6"])
    od, bore = rep.POST_FACE
    w_od, w_t = rep.POST_WASHER
    spread = min(w_od, od + 2 * w_t)
    post_a = math.pi * (spread * spread - bore * bore) / 4.0
    mpa, head = hi / post_a, hi / rep.head_area()
    holds = allow * min(post_a, rep.head_area())
    washer = math.sqrt(4.0 * hi / (math.pi * allow) + bore * bore)
    return {"face_mpa": allow, "tighten_nm": BUTTON_A2_70_NM["6"],
            "preload_n": [round(lo), round(hi)], "preload_mpa": round(mpa, 1),
            "preload_sf": round(allow / mpa, 2), "head_mpa": round(head, 1),
            "head_sf": round(allow / head, 2), "holds_n": round(holds),
            "holds_nm": round(BUTTON_A2_70_NM["6"] * holds / hi, 2),
            "washer_mm": round(washer, 1), "washer_t_mm": round((washer - od) / 2.0, 1)}


def _hand(config: BuildConfig, peak: float, cap: float, sweep_deg: float, box=None) -> dict:
    """What the drive asks of a gearbox (``box``, a ``handcrank.WormBox``: default the drawn
    NRV050, so the push and the turns are its ratio's and its efficiencies') and of the hand
    with ``peak`` N·m on the gearbox's output, the clutch's cap ``cap`` there and
    ``sweep_deg`` of the output for a pour: the gearbox's maximum over the cap (the record's
    floor, ``cradle_drive.GEARBOX_CAP_FLOOR``) and the maximum a gearbox needs to keep the
    floor (``needs_rated_nm``), the push on the grip that starts the peak (the box run in
    and new) beside the light grip's limit, and the handle's turns for the pour."""
    from spiderpig.construction import handcrank as hc
    from spiderpig.cradle_drive import GEARBOX_CAP_FLOOR

    box, r = box or hc.NRV050, hc.handle_r(config)
    start = peak / (box.ratio * box.eta_static)
    new = peak / (box.ratio * box.eta_new())
    return {"gearbox": box.key, "rated_nm": box.rated_nm,
            "cap_sf": round(box.rated_nm / cap, 2), "cap_floor": GEARBOX_CAP_FLOOR,
            "needs_rated_nm": round(cap * GEARBOX_CAP_FLOOR, 1),
            "handle_nm": round(start, 2), "grip_n": round(1000.0 * start / r, 1),
            "grip_n_new": round(1000.0 * new / r, 1), "light_load_n": hc.LIGHT_LOAD_N,
            "turns": round(sweep_deg / 360.0 * box.ratio, 1)}


def _worse(into: dict, worst: dict) -> None:
    """``worst`` (:func:`cradle_report.post_joints`'s, one jam sense's) into ``into``: the
    larger ratios, the smaller factors."""
    for tag, w in worst.items():
        have = into.setdefault(tag, dict(w))
        for k in ("open_x", "slip_x", "open_x_relaxed", "slip_x_relaxed"):
            if k in w and w[k] > have.get(k, 0.0):
                have[k], have[k + "_at"] = w[k], w.get(k + "_at")
        for k in ("screw_sf", "bearing_sf", "strip_sf", "head_sf"):
            if k in w and w[k] < have.get(k, math.inf):
                have[k], have[k + "_at"] = w[k], w.get(k + "_at")


def _tilt_deg(config: BuildConfig, ts) -> np.ndarray:
    """The bottle's tilt per crank angle (degrees: its axis from the mouth)."""
    from spiderpig import cradle_report as rep

    pts = rep._world_joints(config, ts)
    o, ax = cr.mouth_frame(config.lk)
    d = pts[ax] - pts[o]
    return np.degrees(np.unwrap(np.arctan2(d[:, 1], d[:, 0])))


def _of_crank(row: dict, gone: set[str], rider: str) -> bool:
    """A strength row of the crank, its crankpin or the rod: parts a pivot drive hasn't."""
    name = row["joint"]
    return (row.get("kind") == "crank" or rider in (row.get("links") or ())
            or name.split(":")[-1] in gone or name == rider)


def lines(doc: dict, least: float = math.inf) -> list[str]:
    """:func:`rate`'s document as text: the drive, then each row under ``least`` on either
    safety factor (default all), the stiffness and the buckling."""
    links = sorted(set(doc["links"].values())) or ["as drawn"]
    head = (f"{doc['linkage']}: frame {doc['frame']}, links {', '.join(links)}, drive "
            f"{doc['drive']} (jam {doc['jam_nm']:g} N·m"
            + (f", the bottle's peak {doc['pivot_peak_nm']:g} N·m there"
               if "pivot_peak_nm" in doc else f", the bottle's peak {doc['crank_peak_nm']:g}")
            + ")")
    out = [head]
    for r in doc["rows"]:
        if min(_sf(r["jam_sf"]), _sf(r["walk_sf"])) >= least:
            continue
        out.append(f"  {r['joint']:<28}{r.get('kind', ''):<9}{r.get('sheet') or '':<15}"
                   f"walk {r['walk_sf']}  jam {r['jam_sf']}  ({r['walk_n']} / {r['jam_n']} N)")
    s = doc["stiffness"]
    out.append(f"  sway {s['sway_mm']} mm (elastic {s['elastic_mm']}); pivots "
               f"{s['pivots_n_mm']} N/mm; buckling "
               + ", ".join(f"{tag} {b['factor']}" for tag, b in doc["buckling"].items()))
    for tag, j in doc["joints"].items():
        # load over capacity: over 1 the face opens (slips)
        out.append(f"  posts' screwed ends, {tag}: the load is {j['open_x']} x what opens the "
                   f"worst ({j['open_x_at']}) and {j['slip_x']} x what slips it, the plate's "
                   f"face SF {j['bearing_sf']} "
                   f"({j['bearing_sf_at']}), under a bare head {j.get('head_sf')}, the screw "
                   f"{j['screw_sf']}"
                   + (f"; once the faces have crept, {j['open_x_relaxed']} x what opens it and "
                      f"{j['slip_x_relaxed']} x what slips it" if "open_x_relaxed" in j else ""))
    f = doc.get("post_face")
    if f:
        out.append(f"  the posts' ends on this sheet: the screws' preload alone "
                   f"({f['tighten_nm']:g} N·m, up to {f['preload_n'][1]} N) is "
                   f"{f['preload_mpa']} MPa through the drawn washer ({f['preload_sf']} x the "
                   f"face's {f['face_mpa']:g} MPa) and {f['head_mpa']} MPa under the bare head "
                   f"({f['head_sf']} x); the faces keep {f['holds_n']} N ({f['holds_nm']} "
                   f"N·m); the full preload takes a {f['washer_mm']} mm spreader on each "
                   f"face, {f['washer_t_mm']} mm thick under the post")
    for tag, trial in doc.get("spigot", {}).items():
        out.append(f"  spigot bearing envelope at mid-thickness, {tag}: {trial['diameter_mm']} mm "
                   f"at {trial['end']} (coupon target)")
    lim = doc.get("rod_limit")
    if lim:
        out.append(f"  the rod limited to {lim['limit_n']:g} N: {lim['walk_x']} x its "
                   f"{lim['walk_n']} N walking, against {lim['cap_n']} N at the cap where the "
                   f"report stops rating (the least over the turn {lim['least_n']}); it acts "
                   f"over {lim['acts_deg']} degrees of the turn, the crank down to "
                   f"{lim['least_share']} of the cap, and strokes {lim['stroke_mm']} mm")
    for name, blk in (doc.get("blocks") or {}).items():
        under = ", ".join(f"{j} {sf}" for j, sf in blk["under"].items()) or "none"
        out.append(f"  blocked at the {name}: {blk['block_n']} N there, weakest "
                   f"{blk['worst'][1]} {blk['worst'][0]}; under {blk['floor']}: {under}")
    h = doc["hand"]
    out.append(f"  the hand: {h['grip_n']} N on the grip to start the peak ({h['grip_n_new']} "
               f"with the box new; the light grip's limit {h['light_load_n']}), {h['turns']} "
               f"turns for the pour; the {h['gearbox']}'s {h['rated_nm']} N·m is "
               f"{h['cap_sf']} x the cap (floor {h['cap_floor']}: {h['needs_rated_nm']} N·m)")
    if doc.get("pivot_nm"):
        out.append(f"  the bottle's torque on the pivot {doc['pivot_nm'][0]} to "
                   f"{doc['pivot_nm'][1]} N·m, changing sign at tilt "
                   f"{doc['reverses_at_deg'] or 'never'}")
    return out


def main(argv: list[str] | None = None) -> None:
    """``python -m spiderpig.cradle_whatif [--linkage K] [--frame S] [--sheet S] [--link
    b3=S ...] [--widen WHAT=FACTOR ...] [--pivot | --both] [--rod-limit N] [--blocks] [--least
    F] [--json OUT]``: one what-if, printed."""
    import argparse
    import json

    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("--linkage", default="decanter_rcm")
    ap.add_argument("--frame", help="the frame plates' sheet")
    ap.add_argument("--sheet", help="every link's sheet")
    ap.add_argument("--link", action="append", default=[], metavar="NAME=SHEET")
    ap.add_argument("--widen", action="append", default=[], metavar="WHAT=FACTOR",
                    help="frame, links, a link's name or eyes: its widths times the factor")
    ap.add_argument("--rod-limit", type=float, metavar="N",
                    help="the rod's force limited to N newtons (the crank drive's)")
    ap.add_argument("--post-bore", type=float, metavar="MM",
                    help="trial post hole diameter in plate section checks only")
    ap.add_argument("--pivot", action="store_true", help="the gearbox on the driven pivot")
    ap.add_argument("--both", action="store_true", help="rate the crank drive and the pivot's")
    ap.add_argument("--blocks", action="store_true",
                    help="the cap against a cradle blocked at a point too (slower)")
    ap.add_argument("--least", type=float, default=math.inf, help="rows under this factor")
    ap.add_argument("--json", help="write the document(s) here")
    args = ap.parse_args(argv)
    if args.pivot and args.rod_limit is not None:
        ap.error("--pivot has no rod to limit (use --both to compare)")
    base = drawn(BuildConfig(linkage=args.linkage))
    links = dict(item.split("=", 1) for item in args.link)
    widen = {k: float(v) for k, v in (item.split("=", 1) for item in args.widen)}
    docs = [rate(base, frame=args.frame, sheet=args.sheet, links=links, pivot=p, widen=widen,
                 blocks=args.blocks, rod_limit=None if p else args.rod_limit,
                 post_bore=args.post_bore)
            for p in ((False, True) if args.both else (args.pivot,))]
    for doc in docs:
        print("\n".join(lines(doc, args.least)))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(docs, f, indent=1, default=str)


if __name__ == "__main__":
    main()
