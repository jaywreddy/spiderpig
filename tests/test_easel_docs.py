"""Check the published tables directly against the design, without a prior export."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence

import pytest

from spiderpig.easel import checks, cut, loads
from spiderpig.easel import design as d
from spiderpig.easel.render import OUT, PLATES

pytestmark = pytest.mark.construction
README = (OUT / "README.md").read_text()
BUILD = (OUT / "BUILD.md").read_text()
HARDWARE = {h["key"]: h for h in d.HARDWARE}
INCH = 25.4
LBF = 4.4482216152605
Table = list[list[str]]


def tables(text: str) -> list[Table]:
    """Keep the header, so the washer thicknesses are checked as well."""
    result = []
    for block in re.findall(r"(?:^\|.*\|$\n?)+", text, re.MULTILINE):
        rows = [[c.strip() for c in line.strip("|").split("|")] for line in block.splitlines()]
        header, divider, *body = rows
        assert all(re.fullmatch(r":?-+:?", c) for c in divider)
        assert all(len(row) == len(header) for row in body)
        result.append([header, *body])
    return result


ORDER, FIT, WASHERS, ROOM, PINION, DRIVE, HANDLE, SCALE, LOCATIONS, SEATS = tables(BUILD)


def numbers(table: Table, expected: dict[str, Sequence[float]]) -> None:
    """Check every entry at its displayed precision, including paired dimensions."""
    assert [row[0] for row in table[1:]] == list(expected)
    for name, *cells in table[1:]:
        values = re.findall(r"[-+]?\d+(?:\.\d+)?", " ".join(cells))
        for token, value in zip(values, expected[name], strict=True):
            precision = len(token.partition(".")[2])
            assert float(token) == round(float(value), precision), (name, token, value)


def length(key: str) -> float:
    solid = HARDWARE[key]["solids"][0]
    return solid["z1"] - solid["z0"]


@pytest.fixture(scope="module")
def stroke() -> loads.Stroke:
    return loads.Stroke()


def test_design_record(stroke: loads.Stroke) -> None:
    (table,) = tables(README)
    peak = stroke.high.max()
    brake = loads.Brake(d.D_RATCHET)
    rows = loads.brake_checks(d.D_RATCHET, peak, stroke.low.min(), stroke.crank_weight())
    ratios = {row.name: row.value for row in rows}
    bottle, stream, _ = checks.access()
    folded = checks.folded()[0]
    dims = [float(v) for v in folded.case.removesuffix(" mm").split(" x ")]
    sheets = cut.nest(d)
    wood = cut.price(sheets)["usd"]
    bought = sum(h["price"] * h["qty"] for h in d.HARDWARE)
    total = wood + bought
    hand = loads.SLIP_NMM / d.CRANK
    numbers(
        table,
        {
            "Lip pivot above the table, mm": [d.P[1]],
            "Tilt at rest and full pour, degrees": [int(min(d.TILTS)), int(max(d.TILTS))],
            "Arm and link between pins, mm": [d.RARM, d.LC],
            "Arm swing, degrees": [math.degrees(d.STROKE)],
            "Shaft turns per full turn of the arm": [d.RED],
            "Crank turns over the stroke": [d.STROKE * d.RED / math.tau],
            "Smallest transmission angle, degrees": [stroke.linkage()[0].value],
            "Peak moment at tray and shaft, N m": [stroke.maximum.max() / 1000, peak / 1000],
            "Peak hand force up and down, N": [
                peak / (loads.EFFICIENCY * d.CRANK),
                brake.lowering(peak) / d.CRANK,
            ],
            "Slip at knob, nominal and strongest, N": [hand, hand * loads.STRONG],
            "Hold factor, new and glazed with dry thread": [ratios["hold_built"], ratios["hold"]],
            "Weak slip divided by effort up, down and down dry": [
                ratios["slip"],
                ratios["lower"],
                ratios["lower_dry"],
            ],
            "Nearest bottle and stream clearances, mm": [bottle.value, stream.value],
            "Folded box, mm": dims,
            "Folded volume, L": [folded.value],
            "Mass without bottle, kg": [stroke.mass],
            "Birch thickness, mm": [d.T],
            "Sheets and installed wood pieces": [len(sheets), len(d.PLACED)],
            "Cut and bought parts, USD": [wood, bought],
            "One machine before and after estimated shipping, USD": [
                total,
                total + sum(d.SHIPPING.values()),
            ],
            "Each of a pair before shipping, USD": [cut.price(sheets, 2)["usd"] / 2 + bought],
        },
    )


def test_shopping_and_float() -> None:
    # Catalogue punctuation can differ from the order sheet.
    def words(s: str) -> list[str]:
        return re.findall(r"[\w./-]+", s)

    assert [(qty, words(item), source) for qty, item, source in ORDER[1:]] == [
        (str(h["qty"]), words(h["name"]), h["vendor"]) for h in d.HARDWARE if h["qty"]
    ]
    assert list(map(float, WASHERS[0][1:])) == list(checks.PLY_MM)
    numbers(
        WASHERS,
        {
            "P lip": checks.WASHERS["P"],
            "A arm": checks.WASHERS["A"],
            "K link": checks.WASHERS["K"],
            "Post": checks.WASHERS["post"],
        },
    )
    # The K drawing rounds its nylon spacer to tenths. Use the same bought
    # spacer at the post for its exact length, as checks.stacks does.
    numbers(
        ROOM,
        {
            "P": [length("sp34_P")],
            "A": [length("sp1") - length("ny38")],
            "K": [length("sp1_K") - length("ny58_post")],
            "Post": [length("sp34_post") - length("ny58_post") - length("ny12")],
        },
    )


def both(mm: float) -> list[float]:
    return [mm, mm / INCH]


def test_fit_sample() -> None:
    def bores(key: str) -> list[float]:
        return sorted(r.bounds[2] - r.bounds[0] for r in d.PART[key]["outline"].interiors)

    coupon = cut.coupon(d).pieces[0].outline
    slots = sorted(r.bounds[3] - r.bounds[1] for r in coupon.interiors if len(r.coords) == 5)
    assert f"{slots[1] - slots[0]:.2f} mm" in BUILD
    numbers(
        FIT,
        {
            "Coupon centre slot": both(slots[1]),
            "Panel tab slot": both(
                min(r.bounds[3] - r.bounds[1] for r in d.PART["plate"]["outline"].interiors)
            ),
            "Sleeve bore in pinion flange": both(max(bores("flange"))),
            "Running bore in tray rib": both(
                max(
                    r.bounds[2] - r.bounds[0]
                    for r in d.PART["rib"]["outline"].interiors
                    if r.bounds[0] < 0 < r.bounds[2]
                )
            ),
            "Clevis bore in wheel": both(min(bores("wheel"))),
            "Clevis bore in link": both(min(bores("link"))),
            "Elevator bolt square": both(min(bores("hub"))),
            "Hub nut square": both(max(bores("hub"))),
        },
    )
    assert f"{d.HEAD_OD:.1f} mm" in BUILD
    assert f"{checks.WASHER_MM:.3f} mm" in BUILD
    assert f"{d.RW - d.PIND / 2 - d.RROOT:.2f} mm" in BUILD
    lip = HARDWARE["nyw"]["solids"][-1]
    units = (lip["z1"] - lip["z0"]) / checks.WASHER_MM
    assert f"Start with {units:.0f} units" in BUILD


def test_drive_settings() -> None:
    rows = {row.name: row for row in checks.stacks()}
    # Recover the allowed recess from the thick-stock inset check.
    recess = length("sp54") + d.SHIM - d.GAUGE - 2 * max(checks.PLY_MM) - rows["inset"].value
    numbers(
        PINION,
        {
            "Steel sleeve length": both(length("sp54")),
            "Shim on inside end": both(d.SHIM),
            "Between inner faces": both(d.GAUGE),
            "Maximum outer recess": both(recess),
            "Minimum inner inset with shim": both(rows["inset"].limit),
        },
    )
    space = length("sp54") + d.SHIM - d.GAUGE
    for ply in (min(checks.PLY_MM), max(checks.PLY_MM)):
        assert f"{space - 2 * ply:.2f} mm" in BUILD
    assert f"falls to {space - 2 * max(checks.PLY_MM) - d.SHIM:.2f} mm" in BUILD
    assert f"{rows['float_P'].limit:.2f} mm" in BUILD
    assert f"{rows['float_max_P'].limit:.2f} mm" in BUILD
    end = HARDWARE["rod"]["solids"][0]["z1"]
    jam = HARDWARE["jam"]["solids"][0]["z1"]
    numbers(
        DRIVE,
        {
            "C head underside to hole centre, minimum": both(rows["clevis_min"].limit),
            "C head underside to hole centre, maximum": both(rows["clevis_max"].limit),
            "C cross-hole diameter": both(d.C_HOLE_MM),
            "C clip wire diameter": both(length("clip")),
            "Wire centre outward of hole centre": both(d.CLIP_SHIFT_MM),
            "Maximum clip radius from pin axis": both(d.CLIP_RADIUS_MM),
            "Right rod end to outer face of journal jam nut": both(end - jam),
        },
    )
    numbers(
        HANDLE,
        {
            "Shaft to elbow, mm": [d.ELB],
            "Elbow to knob, mm": [d.CRANK - d.ELB],
            "Shaft to knob, mm": [d.CRANK],
            "Finger ahead of elbow anticlockwise, degrees": [
                math.degrees(d.DOG_FREE + d.FING_TOUCH)
            ],
            "Free return to first contact, degrees": [math.degrees(d.DOG_FREE)],
            "Free arc at elbow, mm": [d.ELB * d.DOG_FREE],
        },
    )
    assert f"{length('belleville'):.1f} mm ({length('belleville') / INCH:.3f} in)" in BUILD
    assert f"{d.OPENING:.1f}°" in BUILD
    assert f"{d.P[1]:g} mm ({d.P[1] / INCH:.2f} in)" in BUILD


def test_clamp_and_proof(stroke: loads.Stroke) -> None:
    # Preload and nut factor are workshop assumptions in the record, outside the solver.
    assumption = re.search(r"([\d.]+) kN preload and a nut factor of ([\d.]+)\.", README)
    assert assumption
    preload, factor = map(float, assumption.groups())
    torque = preload * factor * d.D38
    assert f"{torque:.0f} N m ({torque / (LBF * INCH * 12 / 1000):.0f} lb ft)" in " ".join(
        BUILD.split()
    )
    proof = BUILD.split("## 15.")[1].split("## Loading")[0]
    assert proof.count(f"{d.TILTS[stroke.high.argmax()]}°") == 2
    assert f"{max(d.TILTS):+d}°" in proof
    assert f"tray down at {min(d.TILTS)}°" in BUILD


def test_slip_scale() -> None:
    target = loads.SLIP_NMM / d.CRANK
    # Round acceptance limits inward before converting the scale readings.
    low = math.ceil(target * loads.WEAK * 10) / 10
    high = math.floor(target * loads.STRONG * 10) / 10

    def readings(force: float) -> list[float]:
        return [force, force / d.G, force / LBF]

    numbers(
        SCALE,
        {
            "Must hold": readings(low),
            "Aim for first slip": readings(target),
            "Must slip by": readings(high),
        },
    )
    elbow = target * (d.CRANK - d.ELB) / 1000
    assert f"{elbow:.2f} N m at the elbow" in BUILD
    assert f"{loads.SLIP_NMM / 1000:.2f} N m at the shaft" in BUILD
    assert f"below {low:.1f} N" in BUILD


def test_seat_settings(stroke: loads.Stroke) -> None:
    numbers(
        LOCATIONS,
        {
            "Fixed neck V centre": both(d.NECKV.centroid.x),
            "Light centre": both(d.LED.centroid.x),
            "Rest pad centres along plate": both(HARDWARE["pads"]["position"][0][0]),
            "Front strap slot start": both(d.STRAP[0][0]),
            "Rear strap slot start": both(d.STRAP[-1][0]),
        },
    )
    # strength.seats checks bending, so recover the tension from its force balance.
    seats = {}
    for key, bottle in d.BOTTLES.items():
        friction = 0.4 / math.cos(d.F6 if key in d.SIX else d.FL)
        weight = stroke.cases[key, 20][:, 0]
        tension = weight * (1.5 * stroke.sin - friction * stroke.cos) / (2 * (friction + 0.25))
        seats[key.title()] = [
            bottle.length,
            2 * bottle.r,
            d.RV_U[key],
            d.APEX[key],
            d.heel_u(key),
            d.HEEL_SEAT[key],
            max(tension),
        ]
    numbers(SEATS, seats)
    assert f"{d.SINK:.1f} mm" in BUILD
    heel = d.PART["heel"]["outline"]
    ear = [y for x, y in heel.exterior.coords if x == heel.bounds[2]]
    assert f"ears are {max(ear) - min(ear):g} mm" in BUILD
    assert f"edge {min(ear) - heel.bounds[1]:g} mm" in BUILD
    assert f"edge {heel.bounds[3] - max(ear):g} mm" in BUILD


def test_all_pictures() -> None:
    used = set()
    for document in (README, BUILD):
        for target in re.findall(r"\]\(([^)]+)\)", document):
            path = target.partition("#")[0]
            if path:
                assert (OUT / path).is_file(), target
            if path.endswith((".webp", ".svg")):
                used.add(path)
    assert used == {p.name for p in OUT.iterdir() if p.suffix in {".webp", ".svg"}}
    assert [f"{name}.webp" for name in PLATES if name.startswith("step-")] == re.findall(
        r"!\[.*?\]\((step-\d+\.webp)\)", BUILD
    )
