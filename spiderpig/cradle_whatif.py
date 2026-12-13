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
         widen: dict[str, float] | None = None, blocks: bool = False) -> dict:
    """The drawn cradle ``base`` (:func:`drawn`) rated in other sheets and, with ``pivot``,
    with its gearbox on the driven arm's pivot (the module's docstring): the drive's torques,
    the strength rows (each with its walking and jam safety factors), the side's stiffness
    and sway, its buckling factors, the posts' screwed ends (``joints``: the worst face's
    moment over what opens it walking, its pressure on the plate; ``post_face``: a soft
    stand's face under the screws' preload alone, :func:`_face`). ``widen``:
    :func:`cradle_report.structure`'s factors on the widths rated (``"frame"``, a link's
    name, ``"links"``): how much wider a member in a weaker sheet has to be. ``blocks``: the
    clutch's cap against a cradle blocked at a point as well (``cradle_report.BLOCKS``, the
    record's known limits: a hand or a shelf in the way, not a couple), per point the block's
    force, the weakest part and every part under ``cradle_drive.JAM_FLOOR``."""
    from spiderpig import cradle_report as rep
    from spiderpig.cradle_drive import JAM_FLOOR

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
    out: dict = {"linkage": lk.key, "frame": var.frame_sheet,
                 "links": dict(var.link_sheets or ()), "widen": dict(widen or {}),
                 "crank_peak_nm": round(crank_peak, 1)}
    if pivot:
        body, at = driven(config, rider)
        free = rep.at_pivot(config, rigid)
        p_torque, p_forces = rep.statics(config, free, joints, ts, drive=body)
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
        if pivot:
            push, jam_f = rep.statics(config, free, joints, ts, jam_nm=sense, block=where,
                                      drive=body)
            struct = rep.structure(var, mech, ts=ts, crank_nm=sense, drive=(body, at),
                                   block=where, widen=widen)
            rows = rep.joint_rows(config, rider, joints, p_forces, jam_f)
        else:
            push, jam_f = rep.statics(config, rigid, joints, ts, jam_nm=sense, block=where)
            jam_f = np.where(near[:, None], 0.0, jam_f)
            push = np.where(near, 0.0, push)
            struct = (rep.structure(var, mech, ts=ts, widen=widen) if where is None else
                      rep.structure(var, mech, ts=ts, crank_nm=sense, skip=near, block=where,
                                    widen=widen))
            rows = rep.joint_rows(config, rider, joints, forces, jam_f)
        st = rep.strength_check(var, mech, rows, crank_peak, struct)
        return ([r for r in st["rows"] if not (pivot and _of_crank(r, gone, rider))], struct,
                float(np.abs(push).max()))

    merged: dict[str, dict] = {}
    open_: dict = {}
    buckling: dict[str, dict] = {}
    posts: dict[str, dict] = {}
    for sense in senses:                # every figure the worse of the jam's senses
        rows, struct, _ = held(sense)
        _merge(merged, rows)
        _worse(open_, struct["joints"]["worst"])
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
    b3=S ...] [--widen WHAT=FACTOR ...] [--pivot | --both] [--blocks] [--least F] [--json
    OUT]``: one what-if, printed."""
    import argparse
    import json

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--linkage", default="decanter_rcm")
    ap.add_argument("--frame", help="the frame plates' sheet")
    ap.add_argument("--sheet", help="every link's sheet")
    ap.add_argument("--link", action="append", default=[], metavar="NAME=SHEET")
    ap.add_argument("--widen", action="append", default=[], metavar="WHAT=FACTOR",
                    help="frame, links or a link's name: its widths times the factor")
    ap.add_argument("--pivot", action="store_true", help="the gearbox on the driven pivot")
    ap.add_argument("--both", action="store_true", help="rate the crank drive and the pivot's")
    ap.add_argument("--blocks", action="store_true",
                    help="the cap against a cradle blocked at a point too (slower)")
    ap.add_argument("--least", type=float, default=math.inf, help="rows under this factor")
    ap.add_argument("--json", help="write the document(s) here")
    args = ap.parse_args(argv)
    base = drawn(BuildConfig(linkage=args.linkage))
    links = dict(item.split("=", 1) for item in args.link)
    widen = {k: float(v) for k, v in (item.split("=", 1) for item in args.widen)}
    docs = [rate(base, frame=args.frame, sheet=args.sheet, links=links, pivot=p, widen=widen,
                 blocks=args.blocks)
            for p in ((False, True) if args.both else (args.pivot,))]
    for doc in docs:
        print("\n".join(lines(doc, args.least)))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(docs, f, indent=1, default=str)


if __name__ == "__main__":
    main()
