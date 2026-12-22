"""Axial stack, measured at the two ends of the dry-assembled drive.

The journal jam and trimmed spline nest inside the sprag and crank.
Measure the finished stack at the actual spring setting before sawing.
"""

from __future__ import annotations

from typing import Any

from .hardware import SPRING_FLAT, SPRING_FREE
from .loads import PITCH_MM
from .records import Results

CHAMFER = 1.0
PLAY = 0.4
CUT_ERROR = 0.5
SET_ERROR = 0.5
EXTRA = 21.5  # from coupling mouth to last nut plus this allowance
STOCK = 36 * 25.4
B_PACK = (1.85, 1.95)  # assembled, including fine rings
JAM = (0.210 * 25.4, 0.227 * 25.4)
FENDER = (0.047 * 25.4, 1.6)  # grind down thick ones, measure thinner ones
DISC = (3.0, 3.35)
COUPLING = (44.0, 45.0)  # incoming inspection, no tolerance listed


def checks(d: Any, ply_limits: tuple[float, float]) -> Results:
    rows = Results()
    metal = {h["key"]: h["solids"] for h in d.HARDWARE}

    def width(key: str, i: int = 0) -> float:
        s = metal[key][i]
        return s["z1"] - s["z0"]

    def limits(key: str, bounds: tuple[float, float], i: int = 0) -> tuple[float, float]:
        return min(width(key, i), bounds[0]), max(width(key, i), bounds[1])

    rod, coupler = metal["rod"][0], metal["coupling"][0]
    nut = metal["jam"][-1]
    # Nominal drawing establishes the two independent jig settings. The
    # builder remeasures the span, not these allowances, on every machine.
    proud = rod["z1"] - nut["z1"]
    insert = -rod["z0"] - coupler["z0"]
    allowance = EXTRA
    plate_span = 2 * d.ZIN
    gauge = d.PART["gauge"]["outline"].bounds
    cage = gauge[3] - gauge[1]
    inward = width("sp34") + width("sp54")
    bedding = metal["disc_A"][0]["z0"] - d.Z["flange_out"][1]
    coupled = limits("coupling", COUPLING)
    gap = metal["disc_BC"][1]["z1"] - metal["spline"][0]["z1"]
    rows.rule("shaft_recess", gap, ">=", 0.5, "mm", "spline below outer face of C")
    rows.rule(
        "spline_engagement",
        limits("disc_BC", DISC, 1)[0] - gap,
        ">=",
        1,
        "mm",
        "hex engagement in C",
    )
    rows.rule(
        "spline_stock",
        width("spline") + ply_limits[1] - d.T,
        "<",
        coupled[0],
        "mm",
        "trim right coupling",
    )
    pack = limits("nyw_B", B_PACK)
    for i, case in enumerate(("short stack", "long stack")):
        t = ply_limits[i]
        side = plate_span / 2 + 4 * t + pack[i] + PLAY / 2 + cage + i * 0.1
        mouth = side - inward - coupled[1 - i]
        right = (
            side
            + bedding
            + limits("disc_A", DISC)[i]
            + sum(limits("disc_BC", DISC, j)[i] for j in range(2))
            + 2 * limits("carbon", (0.70, 0.82))[i]
            + 2 * limits("carbon_crank", (0.70, 0.82))[i]
            + limits("sprag", (14.9, 15.1))[i]
            + t
            + 2 * limits("washer_pack", (1.3, 2.0))[i]
            + (SPRING_FLAT, SPRING_FREE)[i]
            + limits("nylock_pack", (6.7, 7.14))[i]
            + limits("jam", JAM, 1)[i]
        )
        span = right + mouth
        cut = span + allowance
        rows.rule("rod_cut", cut, "<=", STOCK - CUT_ERROR, "mm", case)
        # Locate on the end nut first. An oversize projection consumes
        # coupling depth, and a short saw cut comes out of that same end.
        rows.rule("rod_nut", proud - SET_ERROR - CHAMFER, ">=", PITCH_MM, "mm", case)
        rows.rule(
            "rod_engagement",
            min(insert, cut - span - proud) - CUT_ERROR - SET_ERROR - CHAMFER,
            ">=",
            1.5 * d.D38,
            "mm",
            case,
        )
        left = (
            width("bolt_left", 1)
            - (1 - i) * 0.060 * 25.4
            - inward
            - limits("fender2_left", FENDER)[1 - i]
        )
        rows.rule("left_engagement", left - CHAMFER, ">=", 1.5 * d.D38, "mm", case + ", left bolt")
        rows.rule(
            "coupling_gap",
            coupled[0] - left - max(insert, cut - span - proud) - CUT_ERROR - SET_ERROR,
            ">",
            0,
            "mm",
            case + ", bolt to rod tips",
        )
    free = (
        plate_span
        + 8 * ply_limits[0]
        + 2 * (pack[0] + cage - inward)
        + PLAY
        - coupled[1]
        - limits("jam_left", JAM)[1]
        - limits("nut_in", (8.128, 8.56))[1]
    )
    rows.rule("shaft_inner", free, ">", 0, "mm", "right hex nut to coupling locknut")
    rows.rule(
        "rod_drawing",
        abs(width("rod") - nut["z1"] - coupler["z0"] - EXTRA),
        "<=",
        CUT_ERROR,
        "mm",
        "drawing vs dry-fit allowance",
    )
    return rows
