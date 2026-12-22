"""Evaluate the Easel and write a numeric ledger to build/easel/checks.csv.

Run with 'mise run easel'. A waived miss remains visibly failed. There is no
waiver for strength, slip, raising stability or interference. These are model
predictions. The friction pairs and slip spread still need a physical test.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any

import numpy as np

from spiderpig.fork_ponoko import BED, GAP

from . import cut
from .fit import access, fit_checks, folded
from .frames import G
from .loads import EFFICIENCY, SLIP_NMM, Stroke, brake_checks
from .records import Results, resolve
from .strength import strength

WASHER_MM = 25.4 / 32
PLY_MM = (5.8, 6.0, 6.2, 6.5)
WASHERS = {"P": (16, 16, 15, 15), "A": (5, 4, 4, 3), "K": (4, 4, 3, 3), "post": (4, 4, 3, 3)}
OUTPUT = Path("build/easel/checks.csv")


def washer_counts(room_mm: float) -> int:
    """Fill with the largest integral stack that leaves at least 0.30 mm."""
    return math.floor((room_mm - 0.30 + 1e-9) / WASHER_MM)


def stacks(design: Any = None, table: dict[str, tuple[int, ...]] | None = None) -> Results:
    d = resolve(design)
    table = WASHERS if table is None else table
    solids = {h["key"]: h["solids"] for h in d.HARDWARE}

    def length(name: str) -> float:
        solid = solids[name][0]
        return solid["z1"] - solid["z0"]

    room = {
        "P": length("sp34_P"),
        "A": length("sp1") - length("ny38"),
        "K": length("sp1_K") - length("ny58_post"),
        "post": length("sp34_post") - length("ny58_post") - length("ny12"),
    }
    rows = Results()
    for key, space in room.items():
        gaps = []
        for ply in np.linspace(PLY_MM[0], PLY_MM[-1], 71):
            free = space - (2 if key == "A" else 1) * ply
            count = washer_counts(free)
            gaps.append(free - count * WASHER_MM)
        for ply, count in zip(PLY_MM, table[key], strict=True):
            free = space - (2 if key == "A" else 1) * ply
            gaps.append(free - count * WASHER_MM)
            rows.rule(
                f"washers_{key}", count, "=", washer_counts(free), "1/32 in", f"{ply:g} mm ply"
            )
        rows.rule(f"float_{key}", min(gaps), ">=", 0.3 - 1e-9, "mm", "minimum side float")
        rows.rule(f"float_max_{key}", max(gaps), "<=", 1.1, "mm", "maximum side float")
    # Worst measured metal stack. The SAE journal must stay below the brake face.
    corner = solids["jam"][0]["af"] / math.cos(math.pi / 6)
    journal = min(PLY_MM[0] + 3.1 - 5.77, PLY_MM[0] - 3.1, solids["uss34"][0]["id"] - corner)
    rows.rule("stacks", journal, ">", 0.5, "mm", "journal clearance with thinnest ply")
    width = d.PART["gauge"]["outline"].bounds
    gauge = width[3] - width[1]
    rows.rule("gauge", gauge, "=", 18.6, "mm", "cut gauge")
    rows.rule(
        "gap", round(d.Z["flange_out"][0] - d.Z["flange_in"][1], 6), "=", gauge, "mm", "inner faces"
    )
    # Outer face may sit up to 0.10 mm below the end. Count that against the inner inset.
    inset = length("sp54") + length("shim") - gauge - 2 * max(PLY_MM) - 0.10
    rows.rule("inset", inset, ">=", 0.30, "mm", "thickest ply, outer flange recessed 0.10")
    head, pin = solids["pin_C"]
    clip = solids["clip"][0]
    grip = d.C_GRIP_MM
    shift = (clip["z0"] + clip["z1"]) / 2 - head["z1"] - grip
    rows.rule(
        "clip_bore",
        d.C_HOLE_MM / 2 - abs(shift) - length("clip") / 2,
        ">",
        0,
        "mm",
        "wire inside cross-hole",
    )
    rows.rule(
        "clip_flange",
        min(math.dist(d.solve(t)[1], d.B) for t in d.TILTS) - d.FLANGE_R - d.CLIP_RADIUS_MM,
        ">",
        0,
        "mm",
        "installed leg sweep",
    )
    rows.rule(
        "clip_post",
        min(math.dist(d.solve(t)[1], d.POST) for t in d.TILTS)
        - solids["ny12"][0]["od"] / 2
        - d.CLIP_RADIUS_MM,
        ">",
        0,
        "mm",
        "installed leg sweep",
    )
    rows.rule("clevis_min", grip, ">=", 22.8, "mm", "under head to hole centre")
    rows.rule("clevis_max", grip, "<=", 23.5, "mm", "under head to hole centre")
    rows.rule("clevis", d.Z["ratchet"][0] - pin["z1"], ">", 0, "mm", "pin end to ratchet")
    gap = head["z1"] + 22.8 + shift - length("clip") / 2 - solids["shim_C"][0]["z1"]
    rows.rule("clip", gap, ">", 0, "mm", "minimum grip, clip to shim")
    rows.rule("clip_offset", abs(shift - d.CLIP_SHIFT_MM), "<", 0.01, "mm", "installed wire")
    rows.rule(
        "elbow_lock",
        solids["bolt_elbow"][1]["z1"] - solids["jam_elbow"][0]["z1"],
        ">",
        0,
        "mm",
        "end beyond second nut",
    )
    gap = d.ELB - (solids["bolt_elbow"][0]["od"] + solids["uss34"][0]["od"]) / 2
    rows.rule("heads", gap, ">", 0, "mm", "elbow head to hub washers")
    # The outside lock handle misses these heads in z. The shank runs
    # between them on the inner face at both ends of the prop travel.
    lock = solids["pin_lock"][1]["od"]
    for bolt, pitch in (("bolt_H", d.PLG), ("bolt_tail", d.TAIL - d.PLG)):
        gap = pitch - (lock + solids[bolt][0]["od"]) / 2
        rows.rule("lock_heads", gap, ">", 0, "mm", f"lock shank to {bolt} head")
    return rows


def stability(stroke: Stroke) -> Results:
    """Minimise restoring moment over four foot lines and 72 hand directions."""
    d = stroke.d
    front, back = d.TOE[0], d.S(*d.FOOT)[0]
    track = [np.mean(d.Z[k]) for k in ("prop", "plate")]
    angles = np.deg2rad(np.arange(0, 360, 5))
    x, y = d.B[:, None] + d.CRANK * np.array([np.cos(angles), np.sin(angles)])
    knob_z = d.ZE + 1.6 + d.KNOB / 2
    half = np.interp(x, (front, back), track)
    margins = []
    for j, t in enumerate(d.TILTS):
        bottle, u, v = stroke.cases[stroke.worst[j]][j]
        own = stroke.mass * G
        weight = bottle + own
        centre = (bottle * d.world(u, v, t)[0] + own * stroke.centre(d.pose(t))[0]) / weight
        up = weight * np.interp(centre, (front, back), track)
        hand = 1.25 * stroke.high[j] / (EFFICIENCY * d.CRANK)
        fx, fy = hand * np.sin(angles), -hand * np.cos(angles)

        front_moment = weight * (centre - front) - (x - front) * fy + y * fx
        rear_moment = weight * (back - centre) + (x - back) * fy - y * fx
        edges = (front_moment, rear_moment, up - fy * (knob_z + half), up + fy * (knob_z - half))
        margins.append((float(np.min(edges)) / 1000, int(t)))
    margin, tilt = min(margins)
    rows = Results()
    rows.rule("raise", margin, ">", 0, "N m", f"1.25x effort, unassisted, {tilt:+d} deg")
    return rows


def manufacture(design: Any = None) -> Results:
    """Validate the saved nest using the same transforms as the order files."""
    d = resolve(design)
    rows = Results()
    pieces = sum(p["qty"] for p in d.PARTS if not p.get("tool"))
    rows.rule("pieces", pieces, "<=", 30, "pieces", "assembled wood")
    try:
        sheets = cut.nest(d)
    except (OSError, ValueError, KeyError) as err:
        rows.rule("nest", 0, "=", 1, "valid", str(err))
        return rows
    gap = min(
        a.outline.distance(b.outline)
        for s in sheets
        for i, a in enumerate(s.pieces)
        for b in s.pieces[:i]
    )
    rows.rule("nest", gap, ">=", GAP, "mm", "correct count, handedness and spacing")
    excess = max(a - b for s in sheets for a, b in zip(s.size, BED, strict=True))
    rows.rule("bed", excess, "<=", 0, "mm", "excess over laser bed")
    cost = cut.price(sheets)["usd"]
    bought = sum(h["price"] * h["qty"] for h in d.HARDWARE)
    rows.rule("price", cost + bought, "<", 300, "USD", f"cut {cost:.2f}, hardware {bought:.2f}")
    return rows


def evaluate(design: Any = None, *, slip: float = SLIP_NMM) -> Results:
    d = resolve(design)
    stroke = Stroke(d)
    rows = stroke.linkage()
    rows.extend(
        brake_checks(d.D_RATCHET, stroke.high.max(), stroke.low.min(), stroke.crank_weight(), slip)
    )
    rows.extend(stacks(d))
    rows.extend(strength(stroke, slip))
    rows.extend(fit_checks(d))
    rows.extend(access(d))
    rows.extend(folded(d))
    rows.extend(stability(stroke))
    rows.extend(manufacture(d))
    rows.rule("mass", stroke.mass, "<=", 6, "kg", "assembled, bottle off")
    lowest = min((r for r in rows if r.unit == "SF"), key=lambda r: r.value)
    rows.rule("strength", lowest.value, ">=", lowest.limit, "SF", lowest.name)
    return rows


def write_csv(rows: Results, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["name", "value", "relation", "limit", "unit", "case", "pass", "accepted"])
        for r in rows:
            writer.writerow(
                [r.name, r.value, r.relation, r.limit, r.unit, r.case, r.passed, r.accepted]
            )


def main() -> int:
    rows = evaluate()
    write_csv(rows, OUTPUT)
    for r in rows:
        status = "PASS" if r.passed else "MISS" if r.accepted else "FAIL"
        print(f"{status} {r.name:<36} {r.value:9.4g} {r.relation:2} {r.limit:g} {r.unit}  {r.case}")
        if r.accepted:
            print(f"     Accepted. {r.accepted}")
    return int(any(r.failed for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
