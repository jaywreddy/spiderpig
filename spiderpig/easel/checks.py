"""Evaluate the Easel and write a numeric ledger to build/easel/checks.csv.

Run with 'mise run easel'. A waived miss remains visibly failed. There is no
waiver for strength, slip, raising stability or interference. These are model
predictions. The friction pairs and slip spread still need a physical test.
"""

from __future__ import annotations

import csv
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
from shapely import Point, Polygon

from spiderpig.fork_ponoko import BED, GAP

from . import cut, hardware, shaft, stand
from .fit import access, fit_checks, folded, loaded_sweep
from .frames import G, pol, square
from .loads import (
    BAND,
    BEST_EFFICIENCY,
    EFFICIENCY,
    LINK_PEAK,
    PITCH_MM,
    PUSH,
    STICTION,
    TB,
    TC,
    Stroke,
    settings,
)
from .records import Results, resolve
from .strength import PAD_PAIR, TOP_LINK, crank_deflection, strength

WASHER_MM = 25.4 * 0.032
PLY_MM = (6.0, 6.2, 6.5)
WASHERS = {"P": (15, 15, 15), "A": (4, 3, 3), "K": (3, 3, 3), "post": (3, 3, 3)}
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
        "A": length("sp34_A") - length("ny18"),
        "K": length("sp1") - length("ny58"),
    }
    rows = Results()

    def float_mm(free, count):
        gap = free - count * WASHER_MM
        if gap > 1.10:
            # The .032 stock is 0.0128 mm above the old unit. Add one
            # 0.10 mm ring in the narrow transition to the next washer.
            gap -= 0.1
        return gap

    # Centre the reaction arm on the race by facing the lower nylon spacer.
    race = solids["sprag"][0]
    centre = (race["z0"] + race["z1"]) / 2
    base = solids["sp34_post"][0]["z0"] + sum(length(k) for k in ("ny58_post", "ny12", "fine_post"))

    # Measured from the plate face, both pinion flanges precede the race,
    # disc B and the crank. Only the outer half of the arm adds to that
    # shift at the post head. Disc C and the knob follow the whole crank.
    def sleeve_growth(ply: float) -> float:
        return 2.5 * (ply - d.T)

    for ply, n in zip(PLY_MM, table["post"], strict=True):
        shift = 2 * (ply - d.T)
        spacer = centre + shift - ply / 2 - base - n * WASHER_MM
        rows.rule("post_spacer", spacer, ">", 0, "mm", f"{ply:g} mm ply, lower nylon spacer")
        rows.rule(
            "post_sleeve",
            length("sp34_post") + sleeve_growth(ply),
            "<=",
            1.75 * 25.4,
            "mm",
            f"{ply:g} mm ply, finished length vs tube stock",
        )
        rows.rule(
            "post_head",
            d.Z["crank"][0] + shift - (solids["bolt_post"][0]["z1"] + sleeve_growth(ply)),
            ">",
            crank_deflection(d, ply),
            "mm",
            f"{ply:g} mm, 40 N axial knob push",
        )
    clearance = race["id"] - max(b["od"] for b in solids["bush"]) - hardware.LASER_TOL
    rows.rule("bush_fit", clearance, ">", 0, "mm", "nominal race bore, maximum laser OD")
    for key, space in room.items():
        gaps = []
        for ply in np.linspace(PLY_MM[0], PLY_MM[-1], 71):
            free = space - (2 if key == "A" else 1) * ply
            count = washer_counts(free)
            gaps.append(float_mm(free, count))
        for ply, count in zip(PLY_MM, table[key], strict=True):
            free = space - (2 if key == "A" else 1) * ply
            gaps.append(float_mm(free, count))
            rows.rule(
                f"washers_{key}",
                count,
                "=",
                washer_counts(free),
                ".032 in",
                f"{ply:g} mm ply",
            )
        rows.rule(f"float_{key}", min(gaps), ">=", 0.3 - 1e-9, "mm", "minimum side float")
        rows.rule(
            f"float_max_{key}",
            max(gaps),
            "<=",
            1.1,
            "mm",
            "maximum side float",
        )
    journal = min(
        solids["sprag"][0]["id"] - solids["jam"][0]["af"] / math.cos(math.pi / 6),
        solids["disc_BC"][0]["z0"] - solids["jam"][0]["z1"] - length("bush"),
        solids["disc_BC"][1]["z0"]
        - solids["disc_BC"][0]["z1"]
        - (d.T - min(PLY_MM))
        - length("bush"),
    )
    rows.rule("stacks", journal, ">", 0.5, "mm", "journal and bush clearance with thinnest ply")
    # The outer steel washers clamp the sleeves. They do not set running
    # float. Face the lip sleeve by the excess over the nominal washer pair.
    # On short hex bolts face the sleeve back by the measured bolt shortage
    # too. Take that much out of the head-side packing before setting float.
    short = 0.060 * 25.4
    for w in (1.30, 2.00):
        excess = w - hardware.W
        trim = max(0, 2 * excess)
        for key, space in room.items():
            gaps = []
            for t in np.linspace(PLY_MM[0], PLY_MM[-1], 101):
                room_at_t = space - (trim if key == "P" else 0) - t * (2 if key == "A" else 1)
                for loss in (0, short) if key == "P" else (0,):
                    free = room_at_t - loss
                    n = washer_counts(free)
                    gaps.append(float_mm(free, max(0, n)))
            rows.rule("float_" + key, min(gaps), ">=", 0.3 - 1e-9, "mm", f"SAE {w:g} mm")
            rows.rule(
                "float_max_" + key,
                max(gaps),
                "<=",
                1.1,
                "mm",
                f"SAE {w:g} mm",
            )
        for bolt, nut, layers, washers in (
            ("bolt_A", "nylock", 3, 1),
            ("bolt_K", "nylock_K", 2, 1),
            ("bolt_H", "nylock_H", 2, 2),
            ("bolt_tail", "nylock_tail", 2, 2),
        ):
            # Back the hinge and tail nuts off a quarter turn after snugging.
            float_allowance = PITCH_MM / 4 if bolt in ("bolt_H", "bolt_tail") else 0
            reach = (
                solids[bolt][1]["z1"]
                - solids[nut][0]["z1"]
                # Trimmed A/K lose .040 in to chamfer, stock bolts to length tolerance.
                - 0.040 * 25.4
                - float_allowance
                - (0.145 * 25.4 - hardware.HEAD)
                - (7.14 - hardware.NY)
                - layers * (max(PLY_MM) - d.T)
                - washers * excess
            )
            rows.rule(
                "thread_" + bolt,
                reach,
                ">=",
                PITCH_MM,
                "mm",
                f"past nylon, SAE {w:g} mm, thick stock",
            )
        for bolt, nut, sign, n, cutback in (
            ("bolt_P", "nylock_P", 1, 2, trim + short),
            ("bolt_post", "nylock_post", -1, 3, 0),
        ):
            end = "z1" if sign == 1 else "z0"
            growth = sleeve_growth(max(PLY_MM)) if bolt == "bolt_post" else 0
            reach = (
                sign * (solids[bolt][1][end] - solids[nut][0][end])
                - 2 * (max(PLY_MM) - d.T)
                - growth
                - n * excess
                - short
                + cutback
                - (7.14 - hardware.NY)
            )
            rows.rule(
                "thread_" + bolt,
                reach,
                ">=",
                PITCH_MM,
                "mm",
                f"short bolt, sleeve faced by {cutback:.3f} mm, SAE {w:g} mm",
            )
    for seat in solids["washer_pack"]:
        spring = solids["belleville"][0]
        rows.rule(
            "spring_seat",
            min(seat["od"] - spring["od"], 12.7 - seat["id"]),
            ">",
            0,
            "mm",
            "SAE 3/8",
        )
    height = sum(a["z1"] - a["z0"] for a in solids["belleville"])
    rows.rule(
        "spring_travel",
        min(height - hardware.SPRING_FLAT, hardware.SPRING_FREE - height),
        ">",
        0,
        "mm",
        "four opposed pairs",
    )
    rows.extend(shaft.checks(d, (min(PLY_MM), max(PLY_MM))))
    for key, pt in (
        ("plate", d.B_S),
        ("plate2", d.B_S),
        ("sickle", (0, 0)),
        ("rib", (0, 0)),
        ("reaction", (math.dist(d.POST, d.B), 0)),
        ("wheel", (0, 0)),
        ("link", (d.LC, 0)),
    ):
        bore = next(r for r in d.PART[key]["outline"].interiors if Polygon(r).contains(Point(pt)))
        diameter = 2 * Point(pt).distance(bore)
        rows.rule(
            "sleeve_raw",
            diameter - 0.507 * 25.4,
            ">",
            0,
            "mm",
            key + " diametral, before dressing",
        )
        rows.rule(
            "sleeve",
            diameter - max(d.S12, solids["sp34"][0]["od"]),
            ">=",
            0.1,
            "mm",
            key + " diametral, tube dressed to 12.70 mm",
        )
    rows.extend(arc_checks(d))
    width = d.PART["gauge"]["outline"].bounds
    gauge = width[3] - width[1]
    rows.rule(
        "gap", round(d.Z["flange_out"][0] - d.Z["flange_in"][1], 6), "=", gauge, "mm", "inner faces"
    )
    # Outer face may sit up to 0.10 mm below the end. Count that against the inner inset.
    inset = length("sp54") - gauge - 2 * max(PLY_MM) - 0.10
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
    rows.rule("clevis", solids["disc_A"][0]["z0"] - pin["z1"], ">", 0, "mm", "pin end to disc A")
    gap = head["z1"] + 22.8 + shift - length("clip") / 2 - solids["shim_C"][0]["z1"]
    rows.rule("clip", gap, ">", 0, "mm", "minimum grip, clip to shim")
    rows.rule("clip_offset", abs(shift - d.CLIP_SHIFT_MM), "<", 0.01, "mm", "installed wire")
    # The outside lock handle misses these heads in z. The shank runs
    # between them on the inner face at both ends of the prop travel.
    lock = solids["pin_lock"][1]["od"]
    for bolt, pitch in (("bolt_H", d.PLG), ("bolt_tail", d.TAIL - d.PLG)):
        gap = pitch - (lock + solids[bolt][0]["od"]) / 2
        rows.rule("lock_heads", gap, ">", 0, "mm", f"lock shank to {bolt} head")
    return rows


def arc_checks(d: Any) -> Results:
    plate = d.PART["plate"]["outline"]
    neck = next(h for h in d.HARDWARE if h["key"] == "bolt_tail")["solids"][2]
    rows = Results()
    gap = min(
        plate.distance(square(d.H + pol(d.TAIL, a), max(stand.NECK_MAX, neck["af"]), a))
        for a in np.linspace(d.TAIL_OPEN, math.pi, 181)
    )
    rows.rule("arc_slot", gap, ">", 0, "mm", "square tail neck, including both locks")
    pin = next(h for h in d.HARDWARE if h["key"] == "pin_lock")["solids"][1]
    for a, state in ((d.TAIL_OPEN, "open"), (math.pi, "folded")):
        # Find contact from the actual polygon, including corner rotation
        # at the small neck limit. Hold the pin centred in the prop hole.
        lo, hi = 0.0, 0.1
        sign = -1 if state == "open" else 1
        for _ in range(32):
            x = (lo + hi) / 2
            theta = a + sign * x
            if plate.intersects(square(d.H + pol(d.TAIL, theta), stand.NECK_MIN, theta)):
                hi = x
            else:
                lo = x
        stopped = Point(d.H + pol(d.PLG, a + sign * hi))
        rows.rule(
            "lock_stop",
            plate.distance(stopped) - pin["od"] / 2,
            ">",
            0,
            "mm",
            state + " at smallest neck stop",
        )
        centre = Point(d.H + pol(d.PLG, a))
        clearance = min(
            plate.distance(centre), d.PART["prop"]["outline"].distance(Point(-d.PLG, 0))
        )
        rows.rule("arc_lock", clearance - pin["od"] / 2, ">", 0, "mm", state + " radial")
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
        edges = (
            front_moment,
            rear_moment,
            up + stroke.z_moment - fy * (knob_z + half),
            up - stroke.z_moment + fy * (knob_z - half),
        )
        margins.append((float(np.min(edges)) / 1000, int(t)))
    margin, tilt = min(margins)
    rows = Results()
    rows.rule("raise", margin, ">", 0, "N m", f"1.25x effort, unassisted, {tilt:+d} deg")
    return rows


def manufacture(design: Any = None) -> Results:
    """Validate the saved nest using the same transforms as the order files."""
    return _order(resolve(design))[0]


def _order(d: Any) -> tuple[Results, cut.Grain | None]:
    """Use the same validated placements for price, grain and both strength runs."""
    rows = Results()
    pieces = sum(p["qty"] for p in d.PARTS if not p.get("tool"))
    rows.rule("pieces", pieces, "<=", 30, "pieces", "assembled wood")
    try:
        sheets = cut.nest(d)
    except (OSError, ValueError, KeyError) as err:
        rows.rule("nest", 0, "=", 1, "valid", str(err))
        return rows, None
    gap = min(
        a.outline.distance(b.outline)
        for s in sheets
        for i, a in enumerate(s.pieces)
        for b in s.pieces[:i]
    )
    rows.rule("nest", gap, ">=", GAP, "mm", "correct count, handedness and spacing")
    excess = max(a - b for s in sheets for a, b in zip(s.size, BED, strict=True))
    rows.rule("bed", excess, "<=", 0, "mm", "excess over laser bed")
    for k, error in cut.grain_errors(sheets, d).items():
        rows.rule("grain", error, "<=", 15, "deg", k)
    cost = cut.price(sheets)["usd"]
    bought = cut.basket(d) + sum(d.SHIPPING.values())
    rows.rule(
        "price", cost + bought, "<", 300, "USD", f"cut {cost:.2f}, basket and shipping {bought:.2f}"
    )
    return rows, cut.Grain(sheets)


def evaluate(design: Any = None) -> Results:
    d = resolve(design)
    stroke = Stroke(d)
    rows = stroke.linkage()
    pushed = stroke.high + PUSH * stroke.x(577, -86) * stroke.ratio / d.RED
    rows.extend(settings(max(3690.0, stroke.high.max()), pushed.max()))
    rows.rule(
        "speed_limit",
        TOP_LINK,
        "<=",
        LINK_PEAK / 1000,
        "N m",
        f"6 L at 1 rev/s into +30 stop and throughout lowering ({PAD_PAIR:g} N on pads)",
    )
    # Scale readings at breakaway, before the bottle is installed.
    empty = stroke.high + (stroke.empty - stroke.maximum) * stroke.ratio / d.RED
    for name, force, low, high in (
        ("crank_scale", TC / d.CRANK, 35, 42.5),
        ("lower_scale", (TB - empty.min()) / d.CRANK, 27, 32.5),
        ("lower_scale", (TB - empty.max()) / d.CRANK, 27, 32.5),
    ):
        rows.rule(name, force, ">=", low, "N", "minimum at knob")
        rows.rule(name, force, "<=", high, "N", "maximum at knob")
    rows.extend(stacks(d))
    for eta in (BEST_EFFICIENCY, EFFICIENCY):
        rows.rule(
            "hand",
            stroke.high.max() / (eta * d.CRANK),
            "<",
            TC * (1 - BAND) / STICTION / d.CRANK,
            "N",
            f"raising at {eta:g} efficiency",
        )
    order, grain = _order(d)
    if grain is None:
        rows.rule("strength_section", 0, "=", 1, "valid", "missing grain from invalid nest")
    else:
        for ply in (PLY_MM[0], d.T):
            try:
                case = stroke if ply == d.T else Stroke(SimpleNamespace(**{**vars(d), "T": ply}))
                rows.extend(replace(r, case=f"{ply:g} mm, {r.case}") for r in strength(case, grain))
            except AssertionError as exc:
                rows.rule(
                    "strength_section", 0, "=", 1, "valid", f"{ply:g} mm, part and load {exc}"
                )
                break
    rows.extend(fit_checks(d))
    rows.extend(loaded_sweep(d))
    rows.extend(access(d))
    rows.extend(folded(d))
    rows.extend(stability(stroke))
    rows.extend(order)
    rows.rule("mass", stroke.mass, "<=", 4.2, "kg", "assembled, bottle off")
    if not any(r.name == "strength_section" for r in rows):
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
