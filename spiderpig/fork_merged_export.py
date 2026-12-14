"""Reproduce the merged Fork study and its release blockers.

The study files stay available for inspection on HOLD. The process status, not
the presence of a review drawing, is the result of the numerical gate.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
from dataclasses import asdict
from decimal import ROUND_FLOOR, ROUND_HALF_UP, Decimal
from pathlib import Path

from spiderpig import fork_onetool as base
from spiderpig import fork_thin as thin
from spiderpig.fork_merged_identity import geometry

OUT = Path("build/fork/merged")
DOCS = Path(__file__).resolve().parents[1] / "docs/agentlib/pourer/forms/merged"
TARGET = 1.4
TAX = Decimal("1.07")
CENT = Decimal("0.01")


def basket(file: Path) -> tuple[int, int, Decimal]:
    """Count installed sizes and pieces. Charge whole packs, supplies and freight."""
    with file.open(newline="") as f:
        rows = list(csv.DictReader(f))
    seen = set()
    total = Decimal(0)
    pieces = 0
    for row in rows:
        category = row["category"]
        line = Decimal(row["usd_per_buy_unit"]) * int(row["buy_units"])
        if category not in {"installed", "supplies", "freight"} or (
            line != Decimal(row["usd_extended"]) or line <= 0
        ):
            raise ValueError(f"Invalid price or category for {row['item']}")
        total += line
        if category == "installed":
            ident = row["vendor"], row["product"]
            qty = int(row["pieces_used"])
            if ident in seen or qty <= 0:
                raise ValueError(f"Duplicate or empty hardware line for {row['item']}")
            seen.add(ident)
            pieces += qty
    if not seen:
        raise ValueError("Missing installed hardware")
    return len(seen), pieces, total


def prices(cut_m: float, hardware: Decimal) -> dict:
    """Council sensitivity model, one-third fixed and two-thirds proportional to routing."""
    factor = (1 + 2 * Decimal(str(cut_m)) / Decimal("30.5")) / 3

    def usd(value):
        return float(value.quantize(CENT, rounding=ROUND_HALF_UP))

    return {
        "basket_usd": usd(hardware),
        "wood_ceiling_usd": float((300 / TAX - hardware).quantize(CENT, rounding=ROUND_FLOOR)),
        "fixed_145_total_usd": usd((145 + hardware) * TAX),
        "scaled_wood_usd": [usd(x * factor) for x in (100, 145)],
        "scaled_total_usd": [usd((x * factor + hardware) * TAX) for x in (100, 145)],
        "scaled_high_over_usd": max(0, usd((145 * factor + hardware) * TAX - 300)),
    }


def metrics(v, hardware: Path) -> dict:
    skus, count, cost = basket(hardware)
    cut = sum(p.poly.length * p.qty for p in v.profiles) / 1000
    return {
        "wood": sum(p.qty for p in v.profiles),
        "profiles": len(v.profiles),
        "pocketed_profiles": sum(bool(v.pockets.get(p.key)) for p in v.profiles),
        "through_cut_m": round(cut, 4),
        "installed_skus": skus,
        "installed_pieces": count,
        "upstate_usd": thin.upstate_usd(v),
        "below_upstate_minimum": thin.under_minimum(v),
        **prices(cut, cost),
    }


def screen(rows: list[thin.Check]) -> list[str]:
    """Gate on original values. Never compare rounded SFs or silently accept NaN."""
    faults = [f"Missing {case} calculations" for case in ("work", "screen", "jam")
              if not any(c.case == case and c.demand > 0 for c in rows)]
    faults.extend(
        f"{c.case} / {c.part} / {c.check} / SF {c.sf:.6g}" for c in rows
        if not all(math.isfinite(x) for x in (c.demand, c.allow, c.sf))
        or c.demand < 0 or c.allow <= 0 or c.sf < TARGET
    )
    return faults


def release_holds(rows, unverified):
    """Keep the numerical screen and permission to fabricate separate."""
    holds = list(unverified)
    pending = sum(bool(getattr(row, "provisional", False)) for row in rows)
    if pending:
        holds.append(f"{pending} provisional rows require coupon, material or preload evidence.")
    return holds


def drawings(v, folder: Path) -> None:
    """DXF CUT and named face pockets share a datum. One file per distinct profile."""
    tag = geometry(v)
    folder.mkdir(exist_ok=True, parents=True)
    with (folder / "parts.csv").open("w", newline="") as fh:
        writer = csv.writer(fh, lineterminator="\n")
        writer.writerow(["file", "part", "qty", "bbox_w_mm", "bbox_h_mm", "area_cm2",
                         "cut_length_cm", "holes", "pockets", "upstate_law_usd_each", "geometry"])
        for p in v.profiles:
            path = folder / f"{p.key}.dxf"
            pockets = v.pockets.get(p.key, [])
            base.dxf(p.poly, pockets, path)
            w, h = thin.bbox_wh(p.poly)
            writer.writerow([path.name, p.part, p.qty, round(w, 2), round(h, 2),
                             round(p.poly.area / 100, 2), round(p.poly.length / 10, 2),
                             len(p.poly.interiors),
                             " | ".join(f"{q.label} {q.depth:g} mm ({q.face})" for q in pockets),
                             round(thin.upstate_piece(thin.rot_min(p.poly)), 2), tag])


def write(folder: Path) -> dict:
    from spiderpig import fork_merged as design
    from spiderpig import fork_merged_base as bridges
    from spiderpig import fork_merged_checks as structure
    from spiderpig import fork_merged_collar as collar
    from spiderpig import fork_merged_drive as drive
    from spiderpig import fork_merged_fit as mount
    from spiderpig import fork_merged_nest as nest

    folder.mkdir(exist_ok=True, parents=True)
    v = design.variant()
    rows = [*structure.checks(v), *drive.checks(v), *collar.checks(v), *bridges.checks(v)]
    path = structure.report(v)
    path.pop("rows")
    tag = geometry(v)
    path["geometry"] = tag
    (folder / "load-path.json").write_text(json.dumps(path, default=float, allow_nan=False,
                                                      indent=2))
    faults = screen(rows)
    faults.extend(bridges.faults(v))
    ring = next(p.poly for p in v.profiles if p.key == "collar")
    faults.extend(collar.faults(ring))
    fits = mount.fit(v)
    faults.extend(mount.faults(fits))
    # design.faults includes both through cuts and face-aware pocket checks.
    faults.extend(path["faults"])
    faults.extend(drive.faults(v))
    faults.extend(design.faults(v))
    hardware = DOCS / "hardware.csv"
    shutil.copyfile(hardware, folder / hardware.name)
    audit = [asdict(c) | {"geometry": tag, "sf": float(c.sf)} for c in rows]
    # A missing wall or an unsolvable reaction is an infinite demand. Preserve
    # the diagnosis on HOLD without emitting invalid JSON or losing the DXFs.
    for row in audit:
        for key in ("demand", "allow", "sf"):
            if not math.isfinite(row[key]):
                row[key] = str(row[key])
    (folder / "checks.json").write_text(json.dumps(audit, default=float, allow_nan=False, indent=2))
    with (folder / "checks.csv").open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=["case", "part", "check", "demand", "allow",
                                                "sf", "rating", "source", "provisional", "note",
                                                "geometry"],
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(audit)
    drawings(v, folder / "parts")
    faults.extend(nest.faults(v))
    layout = nest.write(v, folder)
    holds = release_holds(rows, [*drive.holds(), *design.holds(v),
        "Gauge column projection and neck capture, O2 washer order and bearing play.",
        "Confirm the actual stock thickness, shipping costs and CNC quote before release."])
    summary = {
        "geometry": tag,
        "gate": "HOLD" if faults or holds else "SCREEN PASS",
        "holds": holds,
        "design_case": "2.0 kN design jam, limiter unproven. No clutch credit.",
        "o2_stack": "Inner post, SAE washer, 15/16 in spacer, lock nut. Gauge shank and play.",
        "qualification": "Study only. Physical proof and a firm quote remain outstanding.",
        "faults": list(dict.fromkeys(faults)),
        "mounts": fits,
        "collar": collar.settings(ring),
        "nest": layout,
        "tipping": v.dims["tipping"],
        "governing_jam": min((r for r in audit if r["case"] == "jam"),
                             key=lambda r: float(r["sf"]), default=None),
        **metrics(v, hardware),
    }
    (folder / "report.json").write_text(json.dumps(summary, default=float, allow_nan=False,
                                                   indent=2))
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=OUT)
    report = write(parser.parse_args(argv).out)
    print(json.dumps(report, indent=2, default=float))
    return int(bool(report["faults"] or report.get("holds")))


if __name__ == "__main__":
    raise SystemExit(main())
