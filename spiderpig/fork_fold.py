"""The folding Fork. Export a design study even when the release gate is closed."""
from __future__ import annotations

import argparse
import json
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np

from spiderpig import fork_fold_balance as balance
from spiderpig import fork_fold_basket as basket
from spiderpig import fork_fold_checks as checks
from spiderpig import fork_fold_gauge as gauge
from spiderpig import fork_fold_landing as landing
from spiderpig import fork_fold_publish as files
from spiderpig import fork_fold_release as release
from spiderpig import fork_fold_scene as scene
from spiderpig import fork_fold_seats as seats
from spiderpig import fork_fold_structure as drive
from spiderpig import fork_fold_torque as torque
from spiderpig import fork_merged as merged
from spiderpig import fork_merged_export as export
from spiderpig import fork_merged_scene_parts as sp
from spiderpig.fork_fold_final import FINAL
from spiderpig.fork_merged_identity import geometry

SEQUENCE = [
    ("hero", "scene", 16., "The folding Fork",
     "The 6 L bottle tips about its lip. Both posts, drive and seats travel together."),
    ("rest", "scene", -50., "At rest", "The heel sits low between the posts."),
    ("pour", "scene", 30., "Full pour", "The bottle turns 80° about its mouth."),
    ("drive", "scene", 16., "Screw and bell",
     "The catch stops the notched disc on the screw. The free wheel sits outside it. "
     "Guard and posts hidden."),
    ("limiter", "scene", 16., "Two break pins",
     "Exploded view. The pins join the wheel to the keyed disc. The catch holds the screw."),
    ("kit", "scene", None, "The shop kit", "Cut profiles and installed hardware, before bonding."),
    ("packed", "scene", -50., "Packed at rest",
     "One rigid frame. The front foot stows under the drive. The accessories ride inside."),
    ("step1", "setup", -50., "Stand upright",
     "Set down the frame and take out the accessory bundle."),
    ("step2", "setup", -50., "Swing out",
     "Lift the captive catch and turn the foot out a quarter turn."),
    ("step3", "setup", -50., "Seat and lock",
     "Push the foot in 16 mm. Let the bolt drop and tug to check."),
    ("step4", "setup", 0., "Crank to level",
     "Lift the hub catch, crank empty to level and let it seat."),
]
STEPS = [s[0] for s in SEQUENCE]


def variant():
    v: Any = deepcopy(drive.variant(FINAL))    # Any: basket_path isn't a declared field
    v.arm = "fold"
    bell, rib = merged._profile(v, "bell-band"), merged._profile(v, "rib-band")
    assert bell is not None
    assert rib is not None
    bell.part = "Bell band, O2 to K, 64 mm web"
    rib.part = "Rib band, lip to X, reinforced neck"
    seats.apply(v)
    scene.controls(v)
    landing.apply(v)
    release.apply(v)
    v.basket_path = files.DOCS / "hardware.csv"
    return v


def assemble(v, out):
    model = scene.common(v, FINAL)
    landing.update(model)
    release.update(v, model)
    v.basket_path = out / "hardware.csv"
    basket.write(model, landing.supplies() + release.supplies(), v.basket_path)
    return model


def detail(model):
    """Axial offsets are only used for the explanatory exploded plate."""
    pose = scene.assembled(model, 16., False)
    axis = sp.bodies(sp.tilt_index(16))["shaft"][:3, 0]
    frame, notes = {}, []
    for s in model.wood + model.hardware:
        key = s.key
        where = s.where
        label = ""
        if key == "hub-disc":
            amount, label = 0., "Notched disc"
        elif key in ("drive-wheel", "spinner-knob") or where in release.hub.SPINNER_WHERE:
            amount = 100.
            if key == "drive-wheel":
                label = "Free wheel"
        elif where.startswith("hold pawl") or where.endswith("keyed nut"):
            amount = 0.
            if where.startswith("hold pawl in"):
                label = "Screw catch"
        elif where.startswith("hub,"):
            amount = 100. if "wheel" in where and "bearing" not in where else 0.
            if "shear pin" in where:
                amount, label = 34., "PTFE pins"
            elif "bearing" in where or "shim" in where:
                amount = 64.
                if "bearing" in where:
                    label = "Bearing"
        elif where.endswith(("wheel washer", "wheel nut")):
            amount = 14. if where.endswith("washer") else 119.
        else:
            continue
        w = sp.mat4(None, axis * amount) @ pose[s.id]
        frame[s.id] = w
        if label and not any(n["text"] == label for n in notes):
            pts = sp.apply(s.own_mesh()[0], w @ s.place)
            at = (pts.max(0) + pts.min(0)) / 2
            if s.kind == "wood":
                at = pts[np.argmax(pts[:, 1])]
            notes.append({"text": label, "at": at.round(2).tolist()})
    return frame, notes, [.55, .47, 1.]


def display(model, check=True):
    data, rep = scene.export(model, SEQUENCE, landing.poses(model), detail(model), check=check)
    return data, rep


def study(v, model, out):
    data, collisions = display(model)
    files.save(out / "scene.json", data)
    files.save(out / "contacts.json", collisions)
    machine = balance.sweep(data)
    rows, faults, fits = checks.evaluate(
        v, machine, landing.checks, release.checks, FINAL)
    # Also show what a locked-up or bypassed limiter does to these exact parts.
    unbounded, _, _ = checks.evaluate(
        v, machine, landing.checks, release.checks, replace(FINAL, cap=2000.))
    uncapped = [row for row in unbounded if row.case == "jam"]
    worst = min(uncapped, key=lambda row: row.sf)
    fallback = {"jam_n": 2000., "minimum_sf": worst.sf, "part": worst.part,
                "check": worst.check, "failed_rows": sum(row.sf < 1.4 for row in uncapped)}
    if fallback["minimum_sf"] < 1.4:
        faults.append("Without a qualified limiter, the 2 kN structural screen fails")
    faults.extend(data["issues"])
    tag = geometry(v)
    audit = files.ledger(rows, tag, out)
    files.ledger(uncapped, tag, out, "unprotected")
    metrics = export.metrics(v, v.basket_path)
    export.drawings(v, out / "parts")
    layout = files.sheets(v, out)
    faults.extend(layout["faults"])
    for measure, limit in (("installed_skus", 28), ("installed_pieces", 138)):
        if metrics[measure] > limit:
            faults.append(f"{measure} above {limit}")
    if data["metrics"]["packed_litres"] > 150:
        faults.append("Bundle exceeds 150 L")
    if metrics["scaled_high_over_usd"]:
        faults.append("High quote estimate exceeds $300")
    envelope = torque.release_gate(FINAL.cap)
    faults.extend(envelope["faults"])
    gauges = gauge.evaluate(v, metrics["basket_usd"], spec=FINAL, rows=rows)
    holds = export.release_holds(rows, [
        "Qualify the installed torque distribution, oil limits and dynamic stop reaction.",
        "Test restraint, pin separation, aging, masking, access and loaded recovery.",
        "Confirm gauged hardware, CNC stock, assembly tolerances, stability and a delivered quote.",
    ])
    report = {"geometry": tag, "gate": "HOLD", "faults": list(dict.fromkeys(faults)),
              "holds": holds, "mounts": fits, "service_mm": seats.service(v),
              "nut_stop_mm": release.clearance(), "balance": machine,
              "without_limiter": fallback,
              "pin_sensitivity": release.pin_envelope(), "release_gate": envelope,
              "mass_area_m2": merged.area_m2(v), "viewer": data["metrics"],
              "jam_n": FINAL.cap, "torque": torque.report(), "nest": layout,
              "gauges": gauges["summary"], "row_count": len(audit),
              "governing": {case: min((r for r in audit if r["case"] == case),
                                      key=lambda r: float(r["sf"]))
                            for case in ("work", "screen", "jam", "abuse")}, **metrics}
    files.save(out / "report.json", report)
    files.save(out / "gauges.json", gauges["summary"])
    files.publish(out)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=files.OUT)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--scene", action="store_true", help="Unchecked preview")
    group.add_argument("--search", type=int, help="Seconds of nesting, writes the panel files only")
    group.add_argument("--audit", action="store_true")
    args = parser.parse_args(argv)
    out = args.out
    out.mkdir(exist_ok=True, parents=True)
    files.DOCS.mkdir(exist_ok=True, parents=True)
    with drive.geometry(FINAL):
        v = variant()
        if args.audit:
            from tempfile import TemporaryDirectory

            with TemporaryDirectory(dir=out) as tmp:
                model = assemble(v, Path(tmp))
                current, _ = display(model, check=False)
                r = files.verify(v, STEPS, published=True, out=out, current=current)
            print(json.dumps({k: v for k, v in r.items() if k != "volume_error_pct"}, indent=2))
            return int(bool(r["faults"]))
        model = assemble(v, out)
        if args.scene:
            files.save(out / "scene.json", display(model, check=False)[0])
            return 0
        if args.search:
            print(files.sheets(v, out, args.search))
            return 0
        report = study(v, model, out)
        print(json.dumps({k: report[k] for k in ("gate", "geometry", "faults", "governing",
                                                 "scaled_total_usd")}, indent=2))
        return int(report["gate"] == "HOLD")


if __name__ == "__main__":
    raise SystemExit(main())
