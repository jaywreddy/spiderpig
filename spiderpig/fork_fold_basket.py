"""Roll the installed solids up to whole purchases, including shop supplies."""

from __future__ import annotations

import csv
from collections import Counter
from decimal import Decimal

from spiderpig.fork_merged_identity import BASKET

GRADE2 = "1/2-13 x 4-1/2 in Grade 2 hex bolt"
GRADE5 = "1/2-13 x 9 in Grade 5 hex bolt"
BOLT = "https://boltdepot.com/Product-Details?product="
ALBANY = "https://www.albanycountyfasteners.com/"


def supply(item, price, vendor, product, source, application, *, evidence="catalog",
           category="installed", buys=1):
    return {"item": item, "pieces_used": "1", "buy_units": str(buys),
            "usd_per_buy_unit": price, "vendor": vendor, "product": product,
            "source": source, "evidence": evidence, "application": application,
            "category": category}


def catalog():
    with BASKET.open() as f:
        items = {r["item"]: r for r in csv.DictReader(f)}
    items[GRADE2.replace("Grade 2", "Grade 5")] = supply(
        GRADE2.replace("Grade 2", "Grade 5"), "1.74", "Bolt Depot", "400", BOLT + "400",
        "X and K. Gauge smooth grip at each journal")
    items[GRADE2] = supply(GRADE2, "1.12", "Albany County Fasteners", "1104-018-0152",
                           ALBANY + "hex-cap-screws-grade-2-zinc-12-13-x-4-12-pt-1104-018-0152",
                           "Both lips. Gauge every plain grip")
    items[GRADE5] = supply(GRADE5, "4.58", "Bolt Depot", "408", BOLT + "408",
                           "O2. Select smooth grip >=185.6 mm and body >=12.50 mm")
    items["1/2-13 zinc nylon lock nut"]["application"] = "Both lips, X, K, O2, wheel and rod end"
    items["1/2 in SAE flat washer"]["application"] = (
        "Select by thickness for pivots, wheel and thrust. Five spares")
    items["Shipping reserve"]["application"] = (
        "Unquoted freight for bolts, pins, spacers and release hardware")
    return items


def write(model, extra, path):
    """Charge installed quantities once, with explicit exceptions for bags and reserves."""
    counts = Counter(p.item for p in model.hardware)
    table = catalog()
    table.update({entry["item"]: entry for entry in extra})
    if counts.keys() - table.keys():
        raise ValueError(f"Missing hardware prices {counts.keys() - table.keys()}")
    pack = {"1/16 in PTFE rod, 1 ft": 14, "1/2 in nylon washer 4-pack": 4,
            "One inch cam straps 4-pack": 4}
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(next(iter(table.values()))), lineterminator="\n")
        writer.writeheader()
        for key, row in table.items():
            if row["category"] == "installed":
                if not counts[key]:
                    continue
                row["pieces_used"] = str(counts[key])
                n = counts[key] + (5 if key == "1/2 in SAE flat washer" else 0)
                lot = pack.get(key, 1)
                required = (n + lot - 1) // lot
                if key.startswith("NY63"):
                    required = max(required, int(row["buy_units"]))
                row["buy_units"] = str(required)
            row["usd_extended"] = f"{Decimal(row['usd_per_buy_unit']) * int(row['buy_units']):.2f}"
            writer.writerow(row)
