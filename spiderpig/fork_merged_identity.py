"""Stable join key for the offline scene, cutting files and published images."""

from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import shapely

# Nut side of the 9 in Grade 8 axle, starting against the post. The washer carries
# the column reaction around a 16 mm bore. A spacer alone bears on too little wood.
O2_NUT_STACK = ("wash", "spacer")
BASKET = Path(__file__).resolve().parents[1] / "docs/agentlib/pourer/forms/merged/hardware.csv"


def geometry(v):
    """Identify all through cuts, pocket faces and floors, copies and hardware counts."""
    digest = hashlib.sha256(",".join(O2_NUT_STACK).encode())
    for p in v.profiles:
        digest.update(f"{p.key}:{p.qty}:".encode())
        digest.update(shapely.to_wkb(shapely.normalize(p.poly), byte_order=1))
        for q in getattr(v, "pockets", {}).get(p.key, []):
            digest.update(f"{q.face}:{q.depth}:".encode())
            digest.update(shapely.to_wkb(shapely.normalize(q.poly), byte_order=1))
    # A derivative can supply its own manifest without changing the original study.
    with getattr(v, "basket_path", BASKET).open() as f:
        for item in csv.DictReader(f):
            if item["category"] == "installed":
                digest.update(f"{item['item']}:{item['pieces_used']}".encode())
    return digest.hexdigest()[:12]


def publication_errors(folder: Path, tag: str):
    return plate_errors(folder, tag) + sheet_errors(folder, tag)


def sheet_errors(folder: Path, tag: str):
    files = ("panel_24x48_1.svg", "panel_24x48_2.svg", "overflow.svg")
    return [f"Geometry ID mismatch in {file}" for file in files
            if f"Fork {tag}" not in (folder / file).read_text()]


def plate_errors(folder: Path, tag: str):
    """Read back the identifiers, including WebP metadata independent of the footer."""
    from PIL import Image

    from spiderpig.fork_merged_render import PLATES, THEMES, name

    bad = []
    page = (folder / "assembly.html").read_text()
    data = page.partition('id="fork-data">')[2].partition("</script>")[0]
    if not data or json.loads(data)["source"].get("geometry") != tag:
        bad.append("assembly.html")
    for file in ("parts", "nest", "overflow", "checks"):
        with (folder / f"{file}.csv").open() as fh:
            if {r.get("geometry") for r in csv.DictReader(fh)} != {tag}:
                bad.append(f"{file}.csv")
    for view in (*PLATES, "panels"):
        for theme in THEMES:
            file = name(view, theme) + ".webp"
            with Image.open(folder / file) as im:
                if im.getexif().get(270) != f"Fork {tag}":
                    bad.append(file)
    return [f"Geometry ID mismatch in {file}" for file in bad]
