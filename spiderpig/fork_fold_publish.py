"""Generate quote drawings and reconcile the offline Fold page with the cutting list."""

from __future__ import annotations

import csv
import json
import math
import shutil
from dataclasses import asdict
from pathlib import Path

from PIL import Image

from spiderpig import fork_merged_audit as audit
from spiderpig import fork_merged_export as export
from spiderpig import fork_merged_nest as nest
from spiderpig.fork_merged_identity import geometry
from spiderpig.fork_merged_render import PLATES, THEMES, name

DOCS = export.DOCS.parent / "fold"
OUT = Path("build/fork/fold")
FIELDS = ["case", "part", "check", "demand", "allow", "sf", "rating", "source", "provisional",
          "note", "geometry"]


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False, default=float) + "\n")


def ledger(rows, tag, out, stem="checks"):
    """Report a failed check even if the failure involves a singularity."""
    records = []
    for row in rows:
        entry = {**asdict(row), "geometry": tag, "sf": row.sf}
        for key in ("demand", "allow", "sf"):
            value = float(entry[key])
            entry[key] = value if math.isfinite(value) else str(value)
        records.append(entry)
    save(out / f"{stem}.json", records)
    with (out / f"{stem}.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
    return records


def read_layout(v, folder):
    polys = {p.key: p.poly for p in v.profiles}
    return nest._from_csv(nest.pieces(v), polys, folder / "nest.csv")


def sheets(v, out, seconds=0):
    layout = read_layout(v, out)
    if seconds:
        from spiderpig import fork_fold_nest as search

        layout = search.solve(v, seconds=seconds, rules=nest.FLOOR)
    if layout is None:
        layout = read_layout(v, DOCS)
    if layout is None:
        layout = nest.nest(v, out)
    return nest.write(v, out, layout=layout)


def publish(out):
    """Only copy artifacts from this calculation, leaving scratch work in build."""
    for pattern in ("report.json", "hardware.csv", "parts/parts.csv", "checks.csv", "nest.csv",
                    "unprotected.csv", "panel_24x48_*.svg", "panels*.webp"):
        for file in out.glob(pattern):
            shutil.copyfile(file, DOCS / file.name)
    layout = json.loads((out / "report.json").read_text())["nest"]
    if layout["overflow"]:
        for filename in ("overflow.csv", "overflow.svg"):
            shutil.copyfile(out / filename, DOCS / filename)


def verify(v, steps, *, published=False, out=OUT, current=None):
    """Distinguish stale output or missing parts from design-target misses."""
    data = json.loads((out / "scene.json").read_text())
    tag = geometry(v)
    if published:
        html = (DOCS / "assembly.html").read_text()
        embedded = json.loads(html.partition('id="fork-data">')[2].partition("</script>")[0])
        if embedded != data:
            raise ValueError("The offline viewer and saved scene differ")
    result = audit.audit(out, data, module="spiderpig.fork_fold", expected_steps=steps,
                         views=("rest", steps[-1], "hero", "pour"))
    # Count the mass of the moving foot during deployment without
    # claiming a supporting reaction until the tongue and latch seat.
    from spiderpig import fork_merged_balance as balance

    result["unlatched"] = balance.measure(data, ("step1", "step2"), unsupported={"outrigger"})
    from spiderpig import fork_fold_balance as cg

    result["bottles"] = cg.sweep(data)
    faults = result["faults"]
    if current is not None and data["parts"] != json.loads(json.dumps(current["parts"])):
        faults.append("Saved meshes or poses differ from the current assembly")
    for key, props in result["bottles"].items():
        if props["loaded_sf"] < 1.4:
            faults.append(f"{key} loaded tipping SF {props['loaded_sf']:.4f}")
    faults.extend(balance.faults(result["unlatched"]))
    if result["geometry"] != tag:
        faults.append("The saved scene does not match the design")
    if published:
        report = json.loads((out / "report.json").read_text())
        fallback = report["without_limiter"]
        if fallback["minimum_sf"] < 1.4:
            faults.append(f"Unqualified limiter, 2 kN SF {fallback['minimum_sf']:.4f}")
        if (out / "report.json").read_bytes() != (DOCS / "report.json").read_bytes():
            faults.append("Published report differs from the current run")
        if report["geometry"] != tag:
            faults.append("Report geometry differs from the design")
        sheets = ["panel_24x48_1.svg", "panel_24x48_2.svg"]
        csvs = ["parts/parts.csv", "nest.csv", "checks.csv", "unprotected.csv"]
        if report["nest"]["overflow"]:
            sheets.append("overflow.svg")
            csvs.append("overflow.csv")
        for svg in sheets:
            if f"Fork {tag}" not in (DOCS / svg).read_text():
                faults.append(f"Stale {svg}")
        for file in csvs:
            with (DOCS / Path(file).name).open() as f:
                if {r["geometry"] for r in csv.DictReader(f)} != {tag}:
                    faults.append(f"Geometry ID mismatch in {file}")
        for file in [*csvs, *sheets, "hardware.csv"]:
            if (out / file).read_bytes() != (DOCS / Path(file).name).read_bytes():
                faults.append(f"Published data mismatch in {file}")
        for view in (*PLATES, "limiter", "panels"):
            for theme in THEMES:
                file = name(view, theme) + ".webp"
                with Image.open(DOCS / file) as im:
                    if im.getexif().get(270) != f"Fork {tag}":
                        faults.append(f"Stale {file}")
                    im.verify()
        layout = read_layout(v, DOCS)
        if layout is None:
            faults.append("Panel coordinates do not reproduce the published geometry")
        else:
            faults.extend(nest.nest_faults(layout, nest.pieces(v)))
    save(out / "parity.json", result)
    if published:
        shutil.copyfile(out / "parity.json", DOCS / "parity.json")
    return result
