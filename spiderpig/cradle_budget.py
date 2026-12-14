"""The fixed-mouth plywood pourer, a design study independent of the production BOM.

The load envelope, bearing friction and plywood properties are assumptions for
choosing a prototype. Dimensions are mm. No CAD, fastener or safety validation.
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import replace
from decimal import ROUND_HALF_UP, Decimal
from itertools import pairwise
from pathlib import Path

from rectpack import SORT_AREA, GuillotineBssfSas
from rectpack.packer import PackerBBF

from spiderpig import cradle_budget_clearance as clearance
from spiderpig import cradle_budget_drive as bd

DOCS = Path(__file__).resolve().parents[1] / "docs" / "agentlib" / "pourer"
OUT = Path("build/cradle_budget/design")
GEOMETRY = bd.Geometry(240, 430, 25, -159)
DRIVE = replace(bd.PULL_DRIVE, crank_radius_mm=36, stub_mm=104, nut_length_mm=12.7,
                tail_margin_mm=58, collar_mu=0.015)
LAYOUT = replace(clearance.RECOMMENDED, box_u=(0, 108), box_v=(-175, -58), receiver_x=-75)
FUNNEL = replace(LAYOUT, receiver_d=200, receiver_h=300)
SCREW_Z, HAND_RADIUS = 245.0, 35.0
SHEET, GAP, TRIM = 1524, 4, 8
# Two sides of each box are between its skins. Heel, neck and rear V blanks are reused.
# (name, number, width, height) before shaping. Rotation allowed for cross-ply stock.
BLANKS = (
    ("Base", 1, 760, 510), ("Drive tower", 1, 490, 572), ("Far tower", 1, 410, 572),
    ("Tray side", 2, 627, 235), ("Box skin", 2, 262, 108), ("Box web", 2, 262, 81),
    ("Body V", 2, 262, 108), ("Heel", 1, 262, 100), ("Neck V", 1, 262, 64),
    ("Foot rail", 2, 286, 56), ("Gusset pair", 2, 115, 115),
    ("Wheel and ratchet", 2, 148, 148), ("Bearing blocks", 8, 80, 72),
    ("Hinge doublers", 4, 82, 78), ("Fork cheeks", 4, 85, 112),
    ("Fork bridges", 2, 165, 50), ("Guard face", 1, 510, 225),
    ("Guard returns", 2, 510, 155), ("Guard end", 1, 190, 155),
    ("Pawl and hub", 1, 75, 112),
)


def stock(side: int = SHEET) -> list[dict]:
    """A rectangular guillotine nest. The extra gap at the far edges is unused."""
    # rectpack infers only the default class as a type, but accepts any algorithm.
    pack = PackerBBF(GuillotineBssfSas, SORT_AREA)  # pyright: ignore[reportArgumentType]
    pack.add_bin(side - 2 * TRIM + GAP, side - 2 * TRIM + GAP)
    for name, qty, width, height in BLANKS:
        for i in range(qty):
            pack.add_rect(width + GAP, height + GAP, (name, i + 1))
    pack.pack()
    rows = [{"name": name, "copy": i, "x": x + TRIM, "y": y + TRIM,
             "width": w - GAP, "height": h - GAP}
            for _, x, y, w, h, (name, i) in pack.rect_list()]
    if len(rows) != sum(qty for _, qty, _, _ in BLANKS):
        raise ValueError("All blanks must fit on one sheet")
    return rows


def budget(cart: Path = DOCS / "target.csv", tax_rate: str = "0.07") -> dict:
    """Sum whole purchases in cents. Tax includes freight, excludes local travel."""
    groups: dict[str, int] = {}
    status: dict[str, int] = {}
    with cart.open(newline="") as f:
        for line in csv.DictReader(f):
            cents = int(Decimal(line["UnitUSD"]) * 100) * int(line["Qty"])
            for totals, key in ((groups, line["Group"]), (status, line["Status"])):
                totals[key] = totals.get(key, 0) + cents
    taxable = sum(groups.values()) - groups["Travel"]
    groups["Tax"] = round_cent(Decimal(taxable) * Decimal(tax_rate))
    total = sum(groups.values())
    return {"groups": groups, "basis_before_tax": status, "total_cents": total,
            "remaining_cents": 30000 - total, "tax_rate": tax_rate}


def round_cent(value: Decimal) -> int:
    return int(value.to_integral_value(rounding=ROUND_HALF_UP))


def project(u: float, v: float, deg: float) -> tuple[float, float]:
    a = math.radians(deg)
    return (u * math.cos(a) - v * math.sin(a),
            550 + u * math.sin(a) + v * math.cos(a))


def tray_estimate(density: float = 750) -> dict:
    """Estimate wood weight from shaped sides and other moving part blanks.

    Include half the bearing blocks at the nut, two of four hinge doublers and
    750 g for fittings, straps and light. Station estimates for unshaped parts
    are used for sizing, not for cutting.
    """
    edge = LAYOUT.cheek_edge
    ring = [(-35, 40), *edge, (592, 40), (-35, 40)]
    area = mx = my = 0.0
    for (x, y), (u, v) in pairwise(ring):
        a = (x * v - y * u) / 2
        area += a
        mx += a * (x + u) / 3
        my += a * (y + v) / 3
    stations = {"Box skin": (54, -116.5, 0), "Box web": (54, -116.5, 0), "Heel": (582, -8, 0),
                "Body V": (440, -67, 0), "Neck V": (51, -26, 0), "Hinge doublers": (0, 0, 0),
                "Fork cheeks": (25, -140, 215), "Fork bridges": (25, -94, 226),
                "Bearing blocks": (25, -159, SCREW_Z)}
    scale = 18e-9 * density
    items = [(2 * area * scale, mx / area, my / area, 0), (0.75, 240, -10, 50)]
    for name, q, w, h in BLANKS:
        if name in stations:
            n = q // 2 if name in {"Hinge doublers", "Fork bridges", "Bearing blocks"} else q
            items.append((n * w * h * scale, *stations[name]))
    kg = sum(p[0] for p in items)
    return {"kg": round(kg, 3), "density": density,
            "centre_mm": [round(sum(p[0] * p[i] for p in items) / kg, 2) for i in (1, 2, 3)]}


# Rounded load case from the high density estimate. The physical tray must be weighed.
TRAY_KG, TRAY_U, TRAY_V, TRAY_Z = 7.8, 212, -70, 35


def gravity(kg: float, centre: float, deg: float, tray_kg: float = TRAY_KG) -> float:
    """Resisting N m. Tray mass and CG are a design allowance, to be weighed."""
    return 9.81 * (kg * project(centre, 0, deg)[0]
                   + tray_kg * project(TRAY_U, TRAY_V, deg)[0]) / 1000


def check_frame(force: float | None = None) -> dict:
    """Full 6 L bottle. A jam is simulated by a resisting couple, no net stop force.

    The near tower carries both the near pin and the rear trunnion. Compute its
    signed base moment about the front bolt, including both vertical components.
    No credit for tower weight. Two through bolts at x=177,420, pins at z=±150.
    """
    maxima: dict[str, float] = {}
    for deg in bd.angles(GEOMETRY, 0.25):
        _, arm, _, (ex, ey) = bd.kinematics(GEOMETRY, deg)
        torque = gravity(11.1, 390, deg)
        f = force if force is not None else torque * 1000 / abs(arm)
        # On the *tray*, the nut is pulled toward A. Split the reaction by z.
        sx, sy = -f * ex, -f * ey
        for side, fraction in (("near", (150 + SCREW_Z) / 300), ("far", (150 - SCREW_Z) / 300)):
            # On each tower at P, opposite of its pin force on the tray.
            tray_share = 0.5 + (1 if side == "near" else -1) * TRAY_Z / 300
            weight = (11.1 / 2 + tray_share * TRAY_KG) * 9.81
            px, py = sx * fraction, sy * fraction - weight
            ax, ay = (-sx, -sy) if side == "near" else (0.0, 0.0)
            first = 177 if side == "near" else 105
            moment = -first * py - 532 * px + (GEOMETRY.x - first) * ay - (GEOMETRY.y - 18) * ax
            rear = -moment / 243
            front = -py - ay - rear
            values = {
                f"{side}_pin_n": math.hypot(px, py),
                f"{side}_bolt_uplift_n": max(0, -front, -rear),
                f"{side}_foot_shear_n": abs(px + ax),
                f"{side}_bearing_mpa": math.hypot(px, py) / (12.7 * 36),
                f"{side}_foot_moment_nm": abs(moment) / 1000,
            }
            for k, value in values.items():
                maxima[k] = max(maxima.get(k, 0), value)
        maxima["tension_n"] = max(maxima.get("tension_n", 0), f)
        maxima["compression_n"] = max(maxima.get("compression_n", 0), -f)
        maxima["drive_nm"] = max(maxima.get("drive_nm", 0), abs(arm * f / 1000))
        maxima["torque_nm"] = max(maxima.get("torque_nm", 0), torque)
    # Bredt shear flow in the closed box between sides. Full gravity torque shared.
    maxima["half_gravity_box_shear_mpa"] = maxima["torque_nm"] * 500 / (2 * 90 * 99 * 18)
    # Estimate transferring half the drive couple across the tray, not a stop load case.
    maxima["half_drive_box_shear_mpa"] = maxima["drive_nm"] * 500 / (2 * 90 * 99 * 18)
    maxima["trunnion_bearing_mpa"] = max(maxima["tension_n"], maxima["compression_n"]) / (
        2 * 9.525 * 18)
    # Use the original panel centres, ignoring the eccentricity reduction
    # from the added laminations. Credit only two extra plies at the fork,
    # one extra at the tower. These depend on full-area glue transfer.
    peak = max(maxima["tension_n"], maxima["compression_n"])
    maxima["fork_root_nm"] = peak * (SCREW_Z - 140) / 1000
    maxima["fork_bending_mpa"] = maxima["fork_root_nm"] * 6000 / (100 * 54**2)
    maxima["tower_root_nm"] = peak * (SCREW_Z - 161) / 1000
    maxima["tower_bare_mpa"] = maxima["tower_root_nm"] * 6000 / (130 * 18**2)
    maxima["tower_doubled_mpa"] = maxima["tower_bare_mpa"] / 4
    if maxima["compression_n"] > 0:
        length = bd.kinematics(GEOMETRY, GEOMETRY.theta_lo)[0]
        ei = DRIVE.screw_spec().root_inertia * bd.MATERIALS[DRIVE.material].e_mpa
        maxima["euler_factor"] = math.pi**2 * ei / length**2 / maxima["compression_n"]
    return {k: round(v, 3) for k, v in maxima.items()}


def side_gaps(g: bd.Geometry = GEOMETRY) -> dict:
    """Separations in projection at the two places where parts cross layers.

    The moving fork is represented by a 37 mm radius hub, a bridge and the
    convex hull joining them. The screw passes between the two cheeks. The
    bridge must clear even the stop hardware (15 mm radius limit). Outside the
    tower the guard and rear handwheel have their own keep-out regions.
    """
    limits: dict[str, float] = {}
    for deg in bd.angles(g, 0.25):
        _, _, (x, y), (ex, ey) = bd.kinematics(g, deg)
        bridge = [project(g.r + i, g.offset + j, deg)
                  for i in (-20, 20) for j in (56, 74)]
        left = min(x - 37, *(p[0] for p in bridge))
        right = max(x + 37, *(p[0] for p in bridge))
        high = max(y + 37, *(p[1] for p in bridge))
        low = min(y - 37, *(p[1] for p in bridge))
        # The bridge stays above the shaft in the screw's own coordinates.
        distance = min((u - x) * ey - (v - y) * ex for u, v in bridge)
        vals = {"bridge_to_stop_mm": distance - 15, "fork_to_header_mm": 510 - high,
                "fork_to_tower_mm": 155 - right, "fork_to_front_mm": left + 192,
                "fork_to_ceiling_mm": 512 - high, "fork_to_floor_mm": low - 323}
        for k, value in vals.items():
            limits[k] = min(limits.get(k, math.inf), value)
    drive = bd.evaluate_pull(g, drive=DRIVE, step_deg=0.25)
    left, low, _, high = drive["tail_box_mm"]
    limits["tip_to_guard_mm"] = min(left + 192, low - 323, 512 - high) - 15
    # Bound the 46 mm disc and 10 mm spinner by its hub radius plus the grip.
    # The right tower ends at x=285 above y=265. Hood ends at x=300.
    reach = DRIVE.crank_radius_mm + 10
    limits["wheel_to_guard_mm"] = drive["wheel_box_mm"][0] - 300 - 10 - 9
    limits["wheel_to_tray_mm"] = SCREW_Z - reach - 149
    limits["hand_to_tray_mm"] = SCREW_Z - DRIVE.crank_radius_mm - HAND_RADIUS - 149
    # Spinner centre is an extra 52 mm past the wheel centre along the
    # crank axis. Subtract a hand sphere at that station and round down.
    limits["hand_to_guard_mm"] = drive["wheel_box_mm"][0] + 52 * 0.98 - HAND_RADIUS - 300
    return {k: round(v, 2) for k, v in limits.items()}


def limiter(torque_nm: float) -> dict:
    """If the input slips at this torque, what axial load could a jam cause?

    For a resisting obstruction in either direction the thread raises against
    that resistance. A descending load assisting rotation is a different case.
    No credit for thrust bearing drag, a brake, or self-locking.
    """
    screw = DRIVE.screw_spec()
    return {str(mu): round(torque_nm / screw.thread_torque(1, mu, True))
            for mu in (0, 0.05, 0.08, 0.1, 0.15, 0.2)}


def flight(speed: float, height: float = 318, centre: float = -75, radius: float = 100) -> dict:
    """Point stream leaving parallel to the bottle at speed in m/s.

    Vary the start from the bore axis to the low lip. This is a speed
    sensitivity, not a prediction of when flow starts, glugging or wetting.
    """
    hits = []
    for deg in bd.angles(GEOMETRY, 0.25):
        theta = math.radians(deg)
        vx, vy = -speed * math.cos(theta), -speed * math.sin(theta)
        for r in range(25):
            x, y = project(0, -r, deg)
            t = (vy + math.sqrt(vy**2 + 2 * 9.81 * (y - height) / 1000)) / 9.81
            hits.append(x + 1000 * vx * t)
    margin = radius - max(abs(min(hits) - centre), abs(max(hits) - centre))
    return {"speed_m_s": speed, "x_min": round(min(hits), 1),
            "x_max": round(max(hits), 1), "margin_mm": round(margin, 1)}


def tipping() -> dict:
    """Quasi-static screen of the board, two towers and rotating masses.

    Assume 4.7 kg board, 2 kg per tower, 1.4 kg drive, 4 kg guard. Exclude
    the removable receiver. Approximate the half-width by the full support
    footprint. Weigh and recheck with the real wood, guards and feet.
    """
    margins = []
    for kg, centre in ((0, 0), (1.3, 192), (11.1, 390)):
        for theta in bd.angles(GEOMETRY, 0.25):
            masses = [(4.7, 170, 35), (2, 260, 160), (2, 210, -160), (1.4, 200, SCREW_Z),
                      (4, 45, 285), (TRAY_KG, project(TRAY_U, TRAY_V, theta)[0], TRAY_Z),
                      (kg, project(centre, 0, theta)[0], 0)]
            total = sum(m for m, _, _ in masses)
            x = sum(m * p for m, p, _ in masses) / total
            z = sum(m * p for m, _, p in masses) / total
            margin = min(210 + x, 550 - x, 220 + z, 290 - z)
            margins.append((margin, margin * total * 9.81 / 530))
    return {"edge_mm": round(min(p[0] for p in margins), 1),
            "horizontal_tip_n_at_530mm": round(min(p[1] for p in margins), 1)}


def report() -> dict:
    layout = stock()
    area = sum(p["width"] * p["height"] for p in layout)
    full = bd.Load(tuple((a, -gravity(11.1, 390, a)) for a in bd.angles(GEOMETRY, 0.25)))
    old = replace(GEOMETRY, x=400)
    capacity_ratio = (bd.kinematics(old, -50)[0] / bd.kinematics(GEOMETRY, -50)[0])**2
    return {"buckling_gain": round(capacity_ratio, 3),
            # Within the tower blank, x=-45..155, y=18..510 is an offcut.
            "tower_doubler": {"stock": "Drive tower cutout", "usable_mm": (200, 492),
                              "doubler_mm": (130, 450), "kerf_mm": GAP},
            "tray": tray_estimate(), "clearance": clearance.sweep(LAYOUT),
            "funnel_clearance": clearance.sweep(FUNNEL),
            "flight": [flight(v) for v in (0, 0.25, 0.5, 0.65, 0.7, 0.8, 1)],
            "bare_neck": flight(0.5, 243, 0, 37),
            "side_gaps": side_gaps(), "tipping": tipping(), "limit_1_2nm": limiter(1.2),
            "limit_1_4nm": limiter(1.4),
            "budget": budget(), "count": len(layout), "area_m2": area / 1e6,
            "drive_60nm": bd.evaluate_pull(GEOMETRY, drive=DRIVE, step_deg=0.25),
            "drive_6l": bd.evaluate_pull(GEOMETRY, full, DRIVE, step_deg=0.25),
            "short_arm_60nm": bd.evaluate_pull(drive=DRIVE, step_deg=0.25),
            "working": check_frame(), "jam_pull_1400n": check_frame(1400),
            "jam_push_1400n": check_frame(-1400), "jam_pull_2000n": check_frame(2000),
            "jam_push_2000n": check_frame(-2000)}


def main() -> None:
    data = report()
    OUT.mkdir(exist_ok=True, parents=True)
    with (OUT / "stock.csv").open("w", newline="") as f:
        rows = stock()
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    text = json.dumps(data, indent=2, allow_nan=False)
    (OUT / "study.json").write_text(text + "\n")
    cost, drive = data["budget"], data["drive_6l"]
    print(f"DIY estimate ${cost['total_cents'] / 100:.2f}, "
          f"balance against $300 ${cost['remaining_cents'] / 100:.2f}")
    print(f"{len(rows)} blanks on {SHEET} × {SHEET} × 18 mm birch")
    print(f"6 L at {drive['turns']:.1f} turns, peak {drive['worst_tension_n']} N tension, "
          f"{drive['worst_handle_n']} N hand force")
    print("Receiver and funnel clearance screens",
          data["clearance"]["cylinder_pass"], data["funnel_clearance"]["cylinder_pass"])
    print(f"Prototype only. Verify delivered prices, stiffness, holding, jam forces and flow. "
          f"Details in {OUT}/study.json and {OUT}/stock.csv")


if __name__ == "__main__":
    main()
