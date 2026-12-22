"""Order files for the easel. All dimensions and transforms are in millimetres.

The nest records whether to reflect in the local x axis, followed by a
counterclockwise rotation about the part origin and a translation. Look at the
labelled preview from the laser side. Keep that face outward on both sides of
the machine, including both plies when gluing each pair.

Nominal paths by default. Kerf varies with stock and focus, and the shop may
already compensate. Cut the separate coupon first. Its three columns run from
tight to loose (-0.15, nominal, +0.15 mm). From bottom to top in the preview,
test the loose tab edge-on, spacer, pin, square neck and prop slot. --kerf
is the full cut width for a shop following the centreline. The steel blanks are always nominal.
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import combinations
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import numpy as np
import shapely as sh
from ezdxf.entities.lwpolyline import LWPolyline
from ezdxf.filemanagement import new, readfile
from shapely import Polygon
from shapely.affinity import rotate, scale, translate

from spiderpig import fork_ponoko as shop

from .records import resolve
from .stand import ARC_WIDTH

DOCS = Path("docs/agentlib/pourer/easel")
BUILD = Path("build/easel/cut")
STOCK = "birch62"


@dataclass(frozen=True)
class Piece:
    key: str
    side: int
    outline: Polygon
    angle: float = 0.0
    mirror_y: bool = False

    @property
    def label(self) -> str:
        return self.key + {-1: " L", 1: " R", 0: ""}[self.side]


@dataclass
class Sheet:
    pieces: list[Piece]

    @property
    def size(self) -> tuple[float, float]:
        x, y, u, v = sh.total_bounds([p.outline for p in self.pieces])
        return float(u - x), float(v - y)

    @property
    def line(self) -> tuple[str, float, float, float]:
        return STOCK, *self.size, sum(p.outline.length for p in self.pieces)

    def validate(self) -> None:
        if not self.pieces or any(a > b for a, b in zip(self.size, shop.BED, strict=True)):
            raise ValueError("empty or oversized sheet")
        for p in self.pieces:
            g = p.outline
            if not g.is_valid or g.is_empty or not sh.box(0, 0, *shop.BED).covers(g):
                raise ValueError(f"invalid or off bed: {p.label}")
        for a, b in combinations(self.pieces, 2):
            if a.outline.distance(b.outline) < shop.GAP:
                raise ValueError(f"spacing: {a.label} and {b.label}")


def compensate(g: Polygon, kerf: float) -> Polygon:
    if kerf == 0:
        return g
    if kerf < 0 or not math.isfinite(kerf):
        raise ValueError("kerf must be a nonnegative width")
    out = g.buffer(kerf / 2, join_style="mitre")
    if not isinstance(out, Polygon) or len(out.interiors) != len(g.interiors):
        raise ValueError("kerf changes topology")
    return out


def sheet_of(pieces: list[Piece]) -> Sheet:
    x, y, *_ = sh.total_bounds([p.outline for p in pieces])
    sheet = Sheet(
        [Piece(p.key, p.side, translate(p.outline, -x, -y), p.angle, p.mirror_y) for p in pieces]
    )
    sheet.validate()
    return sheet


def nest(design: Any = None, path: Path = DOCS / "nest.csv", kerf: float = 0) -> list[Sheet]:
    """Replay the saved search result. Check handedness independently of quantities."""
    d = resolve(design)
    placed = Counter((p["part"], p["side"]) for p in d.PLACED)
    # The prop's local y axis is reversed. Its right-hand blank therefore
    # needs the reflection that the left-hand plate and rib blanks receive.
    reflected = {
        (p["part"], p["side"]): bool(np.cross(p["x"], p["y"]) @ p["t"] < 0)
        for p in d.PLACED
        if p["side"]
    }
    sheets: dict[int, list[Piece]] = defaultdict(list)
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            k, side = r["key"], int(r["side"])
            p = d.PART[k]
            if p["sheet_mm"] != shop.SHEETS[STOCK]["t"]:
                raise ValueError(f"wrong stock for {k}")
            g = compensate(p["outline"], kerf)
            mirror = int(r["mirror_y"])
            if mirror != reflected.get((k, side), False):
                raise ValueError(f"wrong-handed blank: {k}")
            if mirror:
                g = scale(g, 1, -1, origin=(0, 0))
            g = rotate(g, float(r["angle_deg"]), origin=(0, 0))
            g = translate(g, float(r["x_mm"]), float(r["y_mm"]))
            sheets[int(r["sheet"])].append(Piece(k, side, g, float(r["angle_deg"]), bool(mirror)))
    counts = Counter((p.key, p.side) for items in sheets.values() for p in items)
    for part in d.PARTS:
        if part.get("tool"):
            placed[part["key"], 0] = part["qty"]
    if counts != placed or Counter(k for k, _ in counts.elements()) != {
        p["key"]: p["qty"] for p in d.PARTS
    }:
        raise ValueError("missing, extra or wrong-handed pieces")
    return [sheet_of(sheets[i]) for i in range(1, len(sheets) + 1)]


class Grain:
    """The sheet x axis transformed back into each blank's drawing, in degrees."""

    def __init__(self, sheets: list[Sheet]):
        self.axes: dict[str, list[float]] = defaultdict(list)
        for sheet in sheets:
            for p in sheet.pieces:
                self.axes[p.key].append(p.angle if p.mirror_y else -p.angle)

    def angle(self, direction: float, *keys: str) -> float:
        """Largest acute angle to the strip, over both hands and all its plies."""
        return max(abs(math.remainder(direction - a, 180)) for k in keys for a in self.axes[k])


def grain_errors(sheets: list[Sheet], d: Any) -> dict[str, float]:
    """Keep grain along the drive arms and rear seat, and the link and prop on sheet axes."""
    errors = {}
    for sheet in sheets:
        for p in sheet.pieces:
            if p.key in {"reaction", "link", "prop", "crank", "sixv", "doubler"}:
                period = 90 if p.key in {"link", "prop"} else 180
                errors[p.label + str(p.angle)] = abs(math.remainder(p.angle, period))
    return errors


def coupon(design: Any = None, kerf: float = 0) -> Sheet:
    d = resolve(design)
    hardware = {h["key"]: h for h in d.HARDWARE}
    pivot = next(
        r for r in d.PART["plate"]["outline"].interiors if Polygon(r).contains(sh.Point(d.B_S))
    )
    spacer = pivot.bounds[2] - pivot.bounds[0]
    slot = next(
        r for r in d.PART["rib"]["outline"].interiors if Polygon(r).contains(sh.Point(61, -32))
    )
    tab_gap = slot.bounds[2] - slot.bounds[0]
    pin = hardware["dowel"]["solids"][0]["od"]
    neck = next(
        Polygon(r).bounds[2] - Polygon(r).bounds[0]
        for r in d.PART["rib2"]["outline"].interiors
        if Polygon(r).contains(sh.Point(d.KT))
    )
    test = sh.box(0, 0, 54, 69)
    tab_width = 12.0
    half_slot = (tab_width + 0.4) / 2
    for x, offset in zip((9, 27, 45), (-0.15, 0, 0.15), strict=True):
        r = (neck + offset) / 2
        for hole in (
            sh.box(
                x - half_slot, 7 - (tab_gap + offset) / 2, x + half_slot, 7 + (tab_gap + offset) / 2
            ),
            sh.Point(x, 20).buffer((spacer + offset) / 2, 48),
            sh.Point(x, 32).buffer((pin + offset) / 2, 48),
            sh.box(x - r, 43 - r, x + r, 43 + r),
            sh.box(x - 6, 58 - (ARC_WIDTH + offset) / 2, x + 6, 58 + (ARC_WIDTH + offset) / 2),
        ):
            test = test.difference(hole)
    tab = sh.box(57, 0, 73, 14).union(sh.box(59, 13, 59 + tab_width, 25))
    if not isinstance(tab, Polygon) or not isinstance(test, Polygon):
        raise ValueError("coupon geometry")
    return sheet_of([Piece(k, 0, compensate(p, kerf)) for k, p in (("fit", test), ("tab", tab))])


def _rings(sheet: Sheet) -> list[Any]:
    # A contained loop always has less enclosed area, even when one entire
    # piece is inside another's window. Keep the window attached until then.
    return sorted(
        (r for p in sheet.pieces for r in (*p.outline.interiors, p.outline.exterior)),
        key=lambda r: Polygon(r).area,
    )


GRAIN = (
    '<path id="face-grain" d="M3 5H33 M8 2L3 5L8 8 M28 2L33 5L28 8" '
    'stroke="#666666" stroke-width="0.4"/>'
)


def write(sheet: Sheet, svg: Path, dxf: Path) -> None:
    sheet.validate()
    w, h = sheet.size
    doc = new("R2010", units=4)
    doc.layers.add("CUT", color=5)
    model = doc.modelspace()
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" '
        f'viewBox="0 0 {w} {h}" fill="none" stroke="#0000ff" stroke-width="0.01">'
    ]
    # SVG reference mark only. There is no corresponding CUT entity.
    lines.append(GRAIN)
    for ring in _rings(sheet):
        points = list(ring.coords)[:-1]
        model.add_lwpolyline(points, close=True, dxfattribs={"layer": "CUT"})
        coords = " ".join(f"{x:.7f},{h - y:.7f}" for x, y in points)
        lines.append(f'<polygon points="{coords}"/>')
    svg.write_text("\n".join([*lines, "</svg>", ""]))
    doc.saveas(dxf)
    verify(sheet, svg)
    verify(sheet, dxf)


def verify(sheet: Sheet, path: Path) -> None:
    """Recover the parts from nested loops alone, including pieces inside waste."""
    rings = []
    if path.suffix == ".svg":
        root = ET.parse(path).getroot()
        w, h = sheet.size
        if (root.get("width"), root.get("height"), root.get("viewBox")) != (
            f"{w}mm",
            f"{h}mm",
            f"0 0 {w} {h}",
        ):
            raise ValueError("SVG scale")
        if (root.get("stroke"), root.get("stroke-width"), root.get("fill")) != (
            "#0000ff",
            "0.01",
            "none",
        ) or "transform" in root.attrib:
            raise ValueError("SVG stroke or transform")
        if (
            root[0].tag != "{http://www.w3.org/2000/svg}path"
            or root[0].attrib != ET.fromstring(GRAIN).attrib
        ):
            raise ValueError("grain mark")
        for elem in root[1:]:
            if elem.tag != "{http://www.w3.org/2000/svg}polygon" or set(elem.attrib) != {"points"}:
                raise ValueError("unexpected SVG element")
            rings.append(
                Polygon(
                    [
                        (float(x), h - float(y))
                        for x, y in (p.split(",") for p in elem.attrib["points"].split())
                    ]
                )
            )
    else:
        doc = readfile(path)
        if doc.units != 4:
            raise ValueError("DXF units")
        for e in doc.modelspace():
            if not isinstance(e, LWPolyline) or not e.closed or e.dxf.layer != "CUT" or e.has_arc:
                raise ValueError("unexpected DXF entity")
            rings.append(Polygon(e.get_points("xy")))
    if len(rings) != len(_rings(sheet)) or any(
        not r.is_valid or r.is_empty or len(set(r.exterior.coords)) != len(r.exterior.coords) - 1
        for r in rings
    ):
        raise ValueError("missing, duplicate or self-crossing paths")
    if not sh.MultiLineString([r.exterior for r in rings]).is_simple:
        raise ValueError("cut paths intersect")
    # Walk upward from each child to its smallest enclosing loop. Odd
    # depth is waste, even depth is a part (including islands in windows).
    children: dict[int, list[Any]] = defaultdict(list)
    depth = [0] * len(rings)
    for i in reversed(range(len(rings))):
        parents = [j for j, t in enumerate(rings) if t.contains_properly(rings[i])]
        if parents:
            j = min(parents, key=lambda j: rings[j].area)
            if j < i:
                raise ValueError("outer before inner")
            children[j].append(rings[i].exterior)
            depth[i] = depth[j] + 1
    recovered = [Polygon(r.exterior, children[i]) for i, r in enumerate(rings) if depth[i] % 2 == 0]
    if len(recovered) != len(sheet.pieces):
        raise ValueError("wrong piece count")
    for p in sheet.pieces:
        g = p.outline
        match = [
            r
            for r in recovered
            if all(abs(a - b) < 1e-6 for a, b in zip(r.bounds, g.bounds, strict=True))
        ]
        if len(match) != 1:
            raise ValueError(f"bounds: {p.label}")
        part = match[0]
        if (
            len(part.interiors) != len(g.interiors)
            or abs(part.area - g.area) > 0.001
            or part.symmetric_difference(g).area > 0.001
        ):
            raise ValueError(f"outline mismatch: {p.label}")


def preview(sheet: Sheet, path: Path) -> None:
    """Separate assembly key. The upload files contain no labels or fills."""
    w, h = sheet.size
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-2 -2 {w + 4} {h + 4}">',
        '<g fill="#ecd5a4" stroke="#573723" stroke-width=".55" fill-rule="evenodd">',
    ]
    labels = []
    for p in sheet.pieces:
        g = p.outline
        outline = " ".join(
            "M" + " ".join(f"{x:.2f},{h - y:.2f}" for x, y in r.coords) + "Z"
            for r in (g.exterior, *g.interiors)
        )
        lines.append(f'<path d="{outline}"/>')
        c = sh.maximum_inscribed_circle(g, tolerance=0.15).coords[0]
        labels.append(f'<text x="{c[0]}" y="{h - c[1]}">{p.label}</text>')
    path.write_text(
        "\n".join(
            [
                *lines,
                '</g><g fill="#311e13" font-size="7" stroke="white" stroke-width="1" '
                'paint-order="stroke" font-family="sans-serif" '
                'text-anchor="middle" dominant-baseline="central">',
                *labels,
                "</g></svg>",
            ]
        )
    )


def bom(docs: Path, design: Any = None) -> None:
    d = resolve(design)
    for filename, rows, fields in (
        ("parts", d.PARTS, "key name qty sheet_mm glue_group stain tool"),
        (
            "hardware",
            [h for h in d.HARDWARE if h["qty"]],
            "key name qty material kg price vendor part_number source estimated "
            "pack_size packs pack_price supply shipping",
        ),
    ):
        with (docs / f"{filename}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fields.split(), extrasaction="ignore", lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


def price(sheets: list[Sheet], count: int = 1) -> dict:
    """Order repeated copies of the same files as one cart, excluding the coupon."""
    return shop.cart_price([s.line for s in sheets] * count)


def basket(d: Any, supplies: bool = True) -> float:
    return round(
        sum(h["packs"] * h["pack_price"] for h in d.HARDWARE if supplies or not h["supply"]), 2
    )


def pack_cuts(output: Path, design: Any = None, *, sheets: list[Sheet] | None = None) -> None:
    """Write nominal metal blanks and retire obsolete DXFs from the order."""
    d = resolve(design)
    if sheets is None:
        sheets = nest(d)
    current = {f"sheet-{i}.dxf" for i in range(1, len(sheets) + 1)}
    current.add("sheet-coupon.dxf")
    for h in d.HARDWARE:
        if h["vendor"] != "SendCutSend":
            continue
        ring = h["solids"][0]
        doc = new("R2010", units=4)
        doc.layers.add("CUT", color=5)
        m = doc.modelspace()
        attr = {"layer": "CUT"}
        m.add_circle((0, 0), ring["od"] / 2, dxfattribs=attr)
        if "hex_id" in ring:
            r = ring["hex_id"] / math.sqrt(3)
            m.add_lwpolyline(
                [(r * math.cos(i * math.pi / 3), r * math.sin(i * math.pi / 3)) for i in range(6)],
                close=True,
                dxfattribs=attr,
            )
        else:
            m.add_circle((0, 0), ring["id"] / 2, dxfattribs=attr)
        material = h["material"].replace(" ", "-")
        inches = (ring["z1"] - ring["z0"]) / 25.4
        name = f"{h['key']}-{material}-{inches:.3f}in.dxf"
        doc.saveas(output / name)
        current.add(name)
    for path in output.glob("*.dxf"):
        if path.is_file() and path.name not in current:
            path.unlink()


def main(design: Any = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kerf", type=float, default=0, help="full cut width in mm")
    kerf = parser.parse_args().kerf
    d = resolve(design)
    sheets = nest(d, kerf=kerf)
    test = coupon(d, kerf)
    output = BUILD / f"kerf-{kerf:g}mm" if kerf else BUILD
    output.mkdir(parents=True, exist_ok=True)
    docs = output if kerf else DOCS
    print(f"Kerf {kerf:g} mm, SVG in {docs}, DXF and previews in {output}")
    bom(docs, d)
    if not kerf:
        pack_cuts(output, d, sheets=sheets)
    for i, sheet in enumerate([*sheets, test], 1):
        name = f"sheet-{i}" if i <= len(sheets) else "sheet-coupon"
        write(sheet, docs / f"{name}.svg", output / f"{name}.dxf")
        preview(sheet, output / f"{name}-preview.svg")
        w, h = sheet.size
        print(
            f"{name}  {w:.2f} × {h:.2f} mm  {shop.cut_minutes(STOCK, sheet.line[3]):.2f} min"
            f"  ${shop.line_price(*sheet.line):.2f} if ordered alone"
        )
    used = sum(h["qty"] * h["price"] for h in d.HARDWARE if not h["supply"])
    shipping = sum(d.SHIPPING.values())
    wood = price(sheets)["usd"]
    print(
        f"Wood ${wood:.2f}, parts used ${used:.2f}, packs ${basket(d, False):.2f}, "
        f"with supplies ${basket(d):.2f}"
    )
    print(
        f"Shipping ${shipping:.2f}, delivered ${wood + basket(d) + shipping:.2f}, coupon separate"
    )


if __name__ == "__main__":
    main()
