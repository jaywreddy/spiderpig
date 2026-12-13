"""Compare cradle B's eight quoted profiles at the required quantities.

The CSV records displayed USD **per part** for one or five sets, 2026-12-13.
OSH Cut's Standby column is a whole-order price instead. The
outer plate is too wide for some materials even though Ponoko displays a price.
FSH Labs uses the same profile rotated 27.736 degrees. See docs/agentlib/CRADLE-STUDY.md
for the sources, assumptions and exclusions. No proposed geometry inherits a price.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from decimal import Decimal
from pathlib import Path

import numpy as np

from spiderpig import cradle_whatif as study
from spiderpig.config import BuildConfig
from spiderpig.hardware.catalog import Item, register
from spiderpig.hardware.sheet_catalog import PLASTIC_RATING, min_yield
from spiderpig.materials import sheet

QUOTES = Path(__file__).with_name("data") / "cradle_quotes.csv"
FRAME = ("outer", "inner")
LINKS = ("b1", "b2", "b3", "b4", "b5", "b6")
AS_DRAWN = "Current aluminum mix"


def costs(row: dict[str, str]) -> tuple[Decimal, Decimal, Decimal | None]:
    """Frame, links and size-compatible total per set, excluding other parts and freight."""
    frame = sum((2 * Decimal(row[k]) for k in FRAME), Decimal(0))
    links = sum(((1 if k == "b1" else 2) * Decimal(row[k]) for k in LINKS), Decimal(0))
    return frame, links, frame + links if row["outer_fits"] in ("yes", "turned") else None


def quoted_mm(row: dict[str, str]) -> float:
    """Nominal metric gauges from vendor listings, or the exact inch gauge for SendCutSend."""
    if row["vendor"] == "SendCutSend":
        return float(row["inch"]) * 25.4
    if row["vendor"] == "FSH Labs" and row["inch"] == "0.250":
        return 6.3
    return round(float(row["inch"]) * 25.4, 1)


def standby(row: dict[str, str]) -> Decimal | None:
    """OSH Cut re-prices the whole order. Keep its discounted total separate from line prices."""
    price = row["standby_order_usd"]
    return Decimal(price) / int(row["kits"]) if price else None


def matching_finish(row: dict[str, str]) -> Decimal | None:
    """SendCutSend total with the same three profiles left as cut as on OSH Cut."""
    if row["b5_as_cut"]:
        return costs({**row, "b5": row["b5_as_cut"]})[2]
    return None


def trial_sheet(material: str, mm: float) -> str | None:
    """Register only in the running study. No cutting rules, BOM prices or product defaults.

    Use the project's screening allowables for cast acrylic and Baltic birch. Suppliers'
    exact grade, temper, tolerances and edge condition need confirmation. Steel is a
    sensitivity case only (250 MPa from Ponoko's A1008 listing, 205 assumed for 304).
    No sustained rating for MDF, bamboo or Delrin.
    """
    key = f"trial_{material.replace(' ', '_')}_{mm}"
    soft = {"Clear Acrylic": "acrylic", "Birch Plywood": "plywood"}.get(material)
    dims: dict = {"thickness": mm}
    if soft:
        short, sustained, bearing, face = PLASTIC_RATING[soft]
        dims.update(material=soft, yield_mpa=short, sustained_mpa=sustained,
                    bearing_mpa=bearing, face_mpa=face)
        if soft == "plywood":
            # Use the weaker direction across the grain, as for the 12 mm routed sheet.
            dims["modulus_gpa"] = sheet("birch_12mm").modulus_gpa
    elif material in ("5052-H32 Aluminum", "6061-T6 Aluminum"):
        dims.update(material="aluminium", metal=True,
                    yield_mpa=min_yield(material[:4], mm / 25.4))
    elif material in ("A1008 Cold Roll Carbon Steel", "304 Stainless Steel"):
        stainless = material.startswith("304")
        dims.update(material="stainless" if stainless else "steel", metal=True,
                    yield_mpa=205.0 if stainless else 250.0)
    else:
        return None
    register(Item(key, f"{mm:g} mm {material} (screen only)", "sheet", dims=dims))
    return key


def minima(doc: dict, kinds: tuple[str, ...]) -> tuple[float, float]:
    """The least sustained and jam safety factors, including any buckling row."""
    rows = [r for r in doc["rows"] if r["kind"] in kinds]
    return (min(r["walk_sf"] for r in rows if r["walk_sf"] is not None),
            min(r["jam_sf"] for r in rows if r["jam_sf"] is not None))


def birch_trials(base: dict) -> None:
    """Try local sheet gauges without changing the metal links or relying on a new drive."""
    print("Birch frame, 16 mm post bores, as-drawn metal links. Last two columns give "
          "required insert diameters for bearing alone. No price or fit implied.")
    print("   mm  width   rod N   frame SF    sway mm  insert mm (sustained/jam)")
    for mm, width in ((12, 1.5), (15, 1), (17.4, 1), (18, 1), (18, 1.25), (21, 1)):
        key = trial_sheet("Birch Plywood", mm)
        for limit in (None, 1000):
            doc = study.rate(base, frame=key, widen={"frame": width}, rod_limit=limit,
                             post_bore=16.0)
            walk, jam = minima(doc, ("frame",))
            ends = doc["spigot"]
            print(f"{mm:5g}  {width:5g}   {limit or 'off':>5}   {walk:.2f}/{jam:.2f}"
                  f"    {doc['stiffness']['sway_mm']:6.2f}"
                  f"     {ends['walk']['diameter_mm']:5.2f}/{ends['jam']['diameter_mm']:.2f}",
                  flush=True)


def balance(base: dict) -> dict[str, dict]:
    """Best possible fixed counterbalance at the driven pivot, one setting per bottle.

    Use the same centre for the empty glass as for the full bottle, as in stability().
    At each tilt one spring torque must serve both fill states. The midpoint minimizes
    the larger residual, even granting an arbitrary torque curve and zero friction.
    """
    from spiderpig import cradle_report as rep
    from spiderpig.construction import cradle as cr

    config = base["config"]
    body, _ = study.driven(config, base["rider"])
    ts = np.linspace(0, 2 * np.pi, study.TS, endpoint=False)

    def torque(bottle):
        rigid, joints = rep.planar_model(config, base["mech"], 1.0, bottle)
        return rep.statics(config, rep.at_pivot(config, rigid), joints, ts, drive=body)[0]

    bare = torque(None)
    result = {}
    for bottle in cr.SIZES:
        full = torque(bottle)
        empty = torque(replace(bottle, mass_full_kg=bottle.mass_full_kg - rep.WINE_KG[bottle.key]))
        residual = float(np.abs(full - empty).max()) / 2
        result[bottle.key] = {"full_nm": round(float(np.abs(full).max()), 2),
                              "empty_nm": round(float(np.abs(empty).max()), 2),
                              "best_residual_nm": round(residual, 2),
                              "lever_200mm_n": round(residual / 0.2, 1),
                              "full_setting_no_bottle_nm": round(float(np.abs(full - bare).max()),
                                                                  2)}
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", action="store_true", help="screen quoted gauges for 6 L")
    parser.add_argument("--birch", action="store_true", help="also screen thicker local frames")
    parser.add_argument("--balance", action="store_true", help="compare full and empty bottles")
    parser.add_argument("--kits", type=int, choices=(1, 5), default=1)
    parser.add_argument("--frame-width", type=float, default=1.0,
                        help="multiply frame member widths for the strength screen only")
    args = parser.parse_args()
    if args.frame_width != 1.0 and not args.rate:
        parser.error("--frame-width requires --rate")
    if not 0 < args.frame_width < float("inf"):
        parser.error("use a positive finite width multiplier")
    solve = args.rate or args.birch or args.balance
    base = study.drawn(BuildConfig(linkage="decanter_rcm")) if solve else None
    print(f"USD per set at {args.kits} set(s), original profiles only. "
          "SIZE means the outer plate exceeds the sheet.")
    if args.rate:
        print(f"Frame width x{args.frame_width:g}. Fixed masses and joint positions. "
              "Factors are sustained/jam. Post ends and point blocks need separate checks.")
    print(f"{'vendor':<13}{'material':<30}{'in':>6}{'frame':>9}{'links':>9}{'set':>9}"
          + ("    frame SF    link+box SF   sway mm" if args.rate else ""))
    rated = {}
    with QUOTES.open(newline="") as file:
        for row in csv.DictReader(file):
            if int(row["kits"]) != args.kits:
                continue
            frame, links, total = costs(row)
            line = (f"{row['vendor']:<13}{row['material']:<30}{row['inch']:>6}"
                    f"{frame:>9}{links:>9}{str(total) if total else 'SIZE':>9}")
            if args.rate and base:
                material = row["material"]
                key = AS_DRAWN if material == AS_DRAWN else trial_sheet(material, quoted_mm(row))
                if key is None:
                    line += "    unrated"
                else:
                    if key not in rated:
                        sub = None if key == AS_DRAWN else key
                        rated[key] = study.rate(base, frame=sub, sheet=sub,
                                                widen={"frame": args.frame_width})
                    doc = rated[key]
                    a, b = minima(doc, ("frame",))
                    c, d = minima(doc, ("link", "box"))
                    line += (f"  {a:5.2f}/{b:<5.2f}   {c:5.2f}/{d:<5.2f}"
                             f"    {doc['stiffness']['sway_mm']:6.2f}")
            print(line, flush=True)
            if (matched := matching_finish(row)) is not None:
                print(f"  {row['vendor']} with b5 also as cut, per set {matched:.2f}")
            if (delayed := standby(row)) is not None:
                print(f"  {row['vendor']} Standby, same parts, per set {delayed:.2f} "
                      f"(whole order {row['standby_order_usd']})")
    if args.birch and base:
        birch_trials(base)
    if args.balance and base:
        for bottle, result in balance(base).items():
            print(bottle, result)


if __name__ == "__main__":
    main()
