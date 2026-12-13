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
         widen: dict[str, float] | None = None) -> dict:
    """The drawn cradle ``base`` (:func:`drawn`) rated in other sheets and, with ``pivot``,
    with its gearbox on the driven arm's pivot (the module's docstring): the drive's torques,
    the strength rows (each with its walking and jam safety factors), the side's stiffness
    and sway, its buckling factors, the posts' screwed ends (``joints``: the worst face's
    moment over what opens it walking, its pressure on the plate). ``widen``:
    :func:`cradle_report.structure`'s factors on the widths rated (``"frame"``, a link's
    name, ``"links"``): how much wider a member in a weaker sheet has to be."""
    from spiderpig import cradle_report as rep

    config, mech = base["config"], base["mech"]
    var = variant(config, frame=frame, sheet=sheet, links=links)
    lk = config.lk
    ts = np.linspace(0.0, 2.0 * math.pi, TS, endpoint=False)
    rigid, joints = rep.planar_model(config, mech, 1.0, cr.DESIGN)
    torque, forces = rep.statics(config, rigid, joints, ts)
    crank_peak = float(np.abs(torque).max())
    cap = rep.jam_nm(config)
    out: dict = {"linkage": lk.key, "frame": var.frame_sheet,
                 "links": dict(var.link_sheets or ()), "widen": dict(widen or {}),
                 "crank_peak_nm": round(crank_peak, 1)}
    if not pivot:
        _, jam_f = rep.statics(config, rigid, joints, ts, jam_nm=cap)
        jam_f = np.where(rep._toggles(config, ts)[:, None], 0.0, jam_f)
        struct = rep.structure(var, mech, ts=ts, widen=widen)
        rows = rep.joint_rows(config, base["rider"], joints, forces, jam_f)
        st = rep.strength_check(var, mech, rows, crank_peak, struct)
        tilt = _tilt_deg(config, ts)
        pour = math.degrees((ts[int(np.argmax(tilt))] - ts[int(np.argmin(tilt))])
                            % (2.0 * math.pi))
        out.update({"drive": "crank", "jam_nm": cap, "rows": st["rows"],
                    "hand": _hand(config, crank_peak, cap, pour)})
    else:
        body, at = driven(config, base["rider"])
        free = rep.at_pivot(config, rigid)
        p_torque, p_forces = rep.statics(config, free, joints, ts, drive=body)
        peak = float(np.abs(p_torque).max())
        jam = round(peak * cap / crank_peak, 1)
        tilt = _tilt_deg(config, ts)
        flips = [round(float(tilt[k]), 1) for k in range(len(ts))
                 if p_torque[k] * p_torque[k - 1] < 0]
        gone = {*lk.crank, *lk.links[base["rider"]][0]} - set(lk.links[body][0])
        merged: dict[str, dict] = {}
        open_: dict = {}
        for sense in (jam, -jam):
            _, jam_f = rep.statics(config, free, joints, ts, jam_nm=sense, drive=body)
            struct = rep.structure(var, mech, ts=ts, crank_nm=sense, drive=(body, at),
                                   widen=widen)
            _worse(open_, struct["joints"]["worst"])
            rows = rep.joint_rows(config, base["rider"], joints, p_forces, jam_f)
            st = rep.strength_check(var, mech, rows, crank_peak, struct)
            for r in st["rows"]:
                if _of_crank(r, gone, base["rider"]):
                    continue
                old = merged.get(r["joint"])
                if old is None:
                    merged[r["joint"]] = dict(r)
                    continue
                if (r["jam_sf"] or math.inf) < (old["jam_sf"] or math.inf):
                    old["jam_sf"] = r["jam_sf"]
                old["jam_n"] = max(old["jam_n"] or 0.0, r["jam_n"] or 0.0)
        out.update({"drive": f"pivot {at}", "pivot_peak_nm": round(peak, 1), "jam_nm": jam,
                    "pivot_nm": [round(float(p_torque.min()), 1),
                                 round(float(p_torque.max()), 1)],
                    # the tilts the bottle's torque on the pivot changes sign at: the worm's
                    # backlash is crossed there (a crank-rocker's only at its toggles)
                    "reverses_at_deg": sorted(set(flips)),
                    "jam_over_peak": round(cap / crank_peak, 2), "rows": list(merged.values()),
                    "hand": _hand(config, peak, jam, float(tilt.max() - tilt.min()))})
    out["rows"].sort(key=lambda r: min(r["jam_sf"] or math.inf, r["walk_sf"] or math.inf))
    out["worst"] = out["rows"][0] if out["rows"] else None
    stiff = struct["stiffness"]
    out["stiffness"] = {"pivots_n_mm": stiff["pivots_n_mm"], "elastic_mm": stiff["elastic_mm"],
                        "sway_mm": stiff["sway_mm"]}
    out["buckling"] = struct["buckling"]
    worst = struct["joints"]["worst"] if not pivot else open_
    out["joints"] = {tag: {k: w.get(k) for k in ("open_x", "open_x_at", "slip_x",
                                                 "bearing_sf", "bearing_sf_at", "screw_sf")}
                     for tag, w in worst.items()}
    out["posts"] = {tag: {name: {"foot_nm": p["foot_nm"], "mid_nm": p["mid_nm"]}
                          for name, p in by.items()} for tag, by in struct["posts"].items()}
    return out


def _hand(config: BuildConfig, peak: float, cap: float, sweep_deg: float) -> dict:
    """What the drive asks of the drawn gearbox and of the hand with ``peak`` N·m on the
    gearbox's output, the clutch's cap ``cap`` there and ``sweep_deg`` of the output for a
    pour: the gearbox's maximum over the cap (the record's floor,
    ``cradle_drive.GEARBOX_CAP_FLOOR``), the push on the grip that starts the peak (the box
    run in and new) beside the light grip's limit, and the handle's turns for the pour."""
    from spiderpig.construction import handcrank as hc
    from spiderpig.cradle_drive import GEARBOX_CAP_FLOOR

    box, r = hc.NRV050, hc.handle_r(config)
    start = peak / (box.ratio * box.eta_static)
    new = peak / (box.ratio * box.eta_new())
    return {"gearbox": box.key, "rated_nm": box.rated_nm,
            "cap_sf": round(box.rated_nm / cap, 2), "cap_floor": GEARBOX_CAP_FLOOR,
            "handle_nm": round(start, 2), "grip_n": round(1000.0 * start / r, 1),
            "grip_n_new": round(1000.0 * new / r, 1), "light_load_n": hc.LIGHT_LOAD_N,
            "turns": round(sweep_deg / 360.0 * box.ratio, 1)}


def _worse(into: dict, worst: dict) -> None:
    """``worst`` (:func:`cradle_report.post_joints`'s, one jam sense's) into ``into``: the
    larger ratios, the smaller factors."""
    for tag, w in worst.items():
        have = into.setdefault(tag, dict(w))
        for k in ("open_x", "slip_x"):
            if w[k] > have[k]:
                have[k], have[k + "_at"] = w[k], w.get(k + "_at")
        for k in ("screw_sf", "bearing_sf", "strip_sf"):
            if w[k] < have[k]:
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
        if min(r["jam_sf"] or math.inf, r["walk_sf"] or math.inf) >= least:
            continue
        out.append(f"  {r['joint']:<28}{r.get('kind', ''):<9}{r.get('sheet') or '':<15}"
                   f"walk {r['walk_sf']}  jam {r['jam_sf']}  ({r['walk_n']} / {r['jam_n']} N)")
    s = doc["stiffness"]
    out.append(f"  sway {s['sway_mm']} mm (elastic {s['elastic_mm']}); pivots "
               f"{s['pivots_n_mm']} N/mm; buckling "
               + ", ".join(f"{tag} {b['factor']}" for tag, b in doc["buckling"].items()))
    for tag, j in doc["joints"].items():
        out.append(f"  posts' screwed ends, {tag}: opens at {j['open_x']} x ({j['open_x_at']}), "
                   f"slips at {j['slip_x']} x, the plate's face SF {j['bearing_sf']} "
                   f"({j['bearing_sf_at']}), the screw {j['screw_sf']}")
    h = doc["hand"]
    out.append(f"  the hand: {h['grip_n']} N on the grip to start the peak ({h['grip_n_new']} "
               f"with the box new; the light grip's limit {h['light_load_n']}), {h['turns']} "
               f"turns for the pour; the {h['gearbox']}'s {h['rated_nm']} N·m is "
               f"{h['cap_sf']} x the cap (floor {h['cap_floor']})")
    if doc.get("pivot_nm"):
        out.append(f"  the bottle's torque on the pivot {doc['pivot_nm'][0]} to "
                   f"{doc['pivot_nm'][1]} N·m, changing sign at tilt "
                   f"{doc['reverses_at_deg'] or 'never'}")
    return out


def main(argv: list[str] | None = None) -> None:
    """``python -m spiderpig.cradle_whatif [--linkage K] [--frame S] [--sheet S] [--link
    b3=S ...] [--pivot] [--json OUT]``: one what-if, printed."""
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
    ap.add_argument("--least", type=float, default=math.inf, help="rows under this factor")
    ap.add_argument("--json", help="write the document(s) here")
    args = ap.parse_args(argv)
    base = drawn(BuildConfig(linkage=args.linkage))
    links = dict(item.split("=", 1) for item in args.link)
    widen = {k: float(v) for k, v in (item.split("=", 1) for item in args.widen)}
    docs = [rate(base, frame=args.frame, sheet=args.sheet, links=links, pivot=p, widen=widen)
            for p in ((False, True) if args.both else (args.pivot,))]
    for doc in docs:
        print("\n".join(lines(doc, args.least)))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(docs, f, indent=1, default=str)


if __name__ == "__main__":
    main()
