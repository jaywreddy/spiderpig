"""Check the published tables directly against the design, without a prior export."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence

import pytest

from spiderpig.easel import checks, cut, hardware, loads, shaft, stand, straps
from spiderpig.easel import design as d
from spiderpig.easel.render import OUT, PLATES
from spiderpig.easel.strength import PAD_PAIR, TOP_LINK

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


(
    ORDER,
    FIT,
    WASHERS,
    ROOM,
    PAD,
    PINION,
    DRIVE,
    PACK,
    HANDLE,
    POST,
    SCALE,
    LOCATIONS,
    SEATS,
    LOOPS,
) = tables(BUILD)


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
    rows = loads.settings(
        peak, max(stroke.high + loads.PUSH * stroke.x(577, -86) * stroke.ratio / d.RED)
    )
    ratios = {row.name: row.value for row in rows}
    bottle, stream, bay = checks.access()
    assert f"at {bay.value:g} mm" in README
    assert f"{d.TILTS[stroke.high.argmax()]}°" in README
    folded = checks.folded()[0]
    dims = [float(v) for v in folded.case.removesuffix(" mm").split(" x ")]
    sheets = cut.nest(d)
    wood = cut.price(sheets)["usd"]
    bought = cut.basket(d)
    total = wood + bought
    assert f"from {len(d.SHIPPING)} shops" in README
    used = sum(h["qty"] * h["price"] for h in d.HARDWARE if not h["supply"])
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
            "Peak raising force, N": [
                peak / (eta * d.CRANK) for eta in (loads.BEST_EFFICIENCY, loads.EFFICIENCY)
            ],
            "Brake and crank breakaway, N m": [loads.TB / 1000, loads.TC / 1000],
            "Weak kinetic brake and clutch, N m": [
                ratios["hold"] / 1000,
                ratios["raise_clutch"] / 1000,
            ],
            "Crank to brake ratio with disc flex": loads.ratio_bounds(),
            "Minimum lowering ratio": [ratios["lower"]],
            "Nearest bottle and stream clearances, mm": [bottle.value, stream.value],
            "Peak load on both rest pads together, N": [PAD_PAIR],
            "Peak shaft torque at the upper stop, N m": [TOP_LINK],
            "Folded box, mm": dims,
            "Folded volume, L": [folded.value],
            "Mass without bottle, kg": [stroke.mass],
            "Birch thickness, mm": [d.T],
            "Sheets and installed wood pieces": [len(sheets), len(d.PLACED)],
            "Wood cut, USD": [wood],
            "Bought parts used, USD": [used],
            "Whole packs without and with supplies, USD": [cut.basket(d, False), bought],
            "Shipping allowance, USD": [sum(d.SHIPPING.values())],
            "One machine before and after shipping, USD": [
                total,
                total + sum(d.SHIPPING.values()),
            ],
        },
    )


def test_shopping_and_float() -> None:
    assert [row[1:] for row in ORDER[1:]] == [
        [str(h["qty"]), str(h["packs"]), f"{h['vendor']} {h['part_number']}"]
        for h in d.HARDWARE
        if h["qty"]
    ]
    for table in (WASHERS, POST):
        assert tuple(map(float, table[0][1:])) == checks.PLY_MM
    numbers(
        WASHERS,
        {
            "P lip": checks.WASHERS["P"],
            "A arm": checks.WASHERS["A"],
            "K link": checks.WASHERS["K"],
            "Post": checks.WASHERS["post"],
        },
    )
    spacers = [row.value for row in checks.stacks() if row.name == "post_spacer"]
    numbers(POST, {"Trimmed spacer, mm": spacers})
    numbers(
        ROOM,
        {
            "P": [length("sp34_P")],
            "A": [length("sp34_A") - length("ny18")],
            "K": [length("sp1") - length("ny58")],
        },
    )


def both(mm: float) -> list[float]:
    return [mm, mm / INCH]


def test_fit_sample() -> None:
    def bores(key: str) -> list[float]:
        return sorted(r.bounds[2] - r.bounds[0] for r in d.PART[key]["outline"].interiors)

    coupon = cut.coupon(d).pieces[0].outline
    slots = sorted(r.bounds[3] - r.bounds[1] for r in coupon.interiors if len(r.coords) == 5)
    assert slots[4] == pytest.approx(min(bores("rib2"), key=lambda w: abs(w - 9.7)))
    assert slots[-2] == pytest.approx(stand.ARC_WIDTH)
    assert f"{stand.NECK_MIN:.2f}–{stand.NECK_MAX:.2f} mm" in BUILD
    assert f"{checks.PLY_MM[0]:.1f} to {checks.PLY_MM[-1]:.1f} mm" in BUILD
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
            "Elevator bolt square": both(slots[4]),
            "Prop arc width": both(slots[-2]),
            "Crank bore": both(max(bores("crank"))),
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
    recess = length("sp54") - d.GAUGE - 2 * max(checks.PLY_MM) - rows["inset"].value
    numbers(
        PINION,
        {
            "Steel sleeve length": both(length("sp54")),
            "Between inner faces": both(d.GAUGE),
            "Maximum outer recess": both(recess),
            "Minimum inner inset": both(rows["inset"].limit),
        },
    )
    space = length("sp54") - d.GAUGE
    for ply in (min(checks.PLY_MM), max(checks.PLY_MM)):
        assert f"{space - 2 * ply:.2f} mm" in BUILD
    assert f"{rows['float_P'].limit:.2f} to {rows['float_max_P'].limit:.2f} mm" in BUILD
    numbers(
        DRIVE,
        {
            "C head underside to hole centre, minimum": both(rows["clevis_min"].limit),
            "C head underside to hole centre, maximum": both(rows["clevis_max"].limit),
            "C cross-hole diameter": both(d.C_HOLE_MM),
            "C clip wire diameter": both(length("clip")),
            "Wire centre outward of hole centre": both(d.CLIP_SHIFT_MM),
            "Maximum clip radius from pin axis": both(d.CLIP_RADIUS_MM),
            "Shaft packing each side": both(length("nyw_B")),
            "Total shaft end play": both(shaft.PLAY),
        },
    )
    rod = HARDWARE["rod"]["solids"][0]
    jam = HARDWARE["jam"]["solids"][-1]
    numbers(
        HANDLE,
        {
            "Shaft to knob": [d.CRANK],
            "Right coupling as drawn": [length("spline")],
            "Recess below C": [rows["shaft_recess"].value],
            "Springs free": [hardware.SPRING_FREE],
            "Springs as drawn": [hardware.SPRING_SET],
            "Springs flat": [hardware.SPRING_FLAT],
            "Rod cut range in model": [r.value for r in checks.stacks() if r.name == "rod_cut"],
            "Add to measured span": [shaft.EXTRA],
            "Rod past final jam nut": [rod["z1"] - jam["z1"]],
        },
    )
    assert f"at least {rows['rod_engagement'].limit:.2f} mm" in BUILD
    assert f"{d.OPENING:.1f}°" in BUILD
    assert f"{d.P[1]:g} mm ({d.P[1] / INCH:.2f} in)" in BUILD


def test_pack_and_pads() -> None:
    def ring(key: str) -> list[float]:
        pieces = HARDWARE[key]["solids"]
        for solid in pieces:
            assert solid["od"] == pieces[0]["od"]
            assert solid["z1"] - solid["z0"] == pytest.approx(length(key))
        first = pieces[0]
        return [first.get("hex_id", first.get("id")), first["od"], length(key)]

    numbers(
        PACK,
        {
            "Disc A, round": ring("disc_A"),
            "Discs B and C, hex": ring("disc_BC"),
            "Both bushes, hex": ring("bush"),
            "Bearing": ring("sprag"),
            "Carbontex on race": ring("carbon"),
            "Carbontex on crank": ring("carbon_crank"),
        },
    )
    pad = HARDWARE["pads"]["solids"][0]
    numbers(
        PAD,
        {
            "Length × width × thickness": [pad["w"], length("pads"), pad["h"]],
            "Centre from P": [HARDWARE["pads"]["position"][0][0]],
            "Centre either side": [(pad["z0"] + pad["z1"]) / 2],
        },
    )
    assert f"{hardware.W * 2:.2f} mm" in BUILD
    assert f"{length('fine_post'):.2f} mm" in BUILD
    assert HARDWARE["belleville"]["part_number"] in BUILD.split("## 12.")[1]


def test_setting_and_proof(stroke: loads.Stroke) -> None:
    inner, outer = loads.RACE_FACE
    area = math.pi * (outer**2 - inner**2) / 4
    for document in (BUILD, README):
        assert f"{loads.clamp(0.11) / area:.2f} MPa" in document
    assert f"{loads.face_radius(loads.RACE_FACE):.2f} mm" in BUILD
    assert f"{loads.STICTION:g} times" in BUILD
    springs = [r.value for r in loads.settings(stroke.high.max(), 0) if r.name == "spring_setting"]
    assert f"{min(springs):,.0f}–{max(springs):,.0f} N" in BUILD
    low, high = loads.ratio_bounds()
    assert f"{low:.3f}–{high:.3f}" in BUILD
    settings = {r.name: r for r in loads.settings(stroke.high.max(), 0)}
    assert f"{settings['hold'].limit / 1000:.2f} N m" in BUILD
    assert f"{loads.DIFFERENTIAL:.0%} of the nominal {loads.TC / loads.TB:.2f}" in BUILD
    lower = settings["lower"]
    assert f"{lower.limit:.2f} / {1 - loads.DIFFERENTIAL:.2f}" in BUILD
    assert f"{loads.TC / 1000:.2f} N m crank slip and {loads.TB / 1000:.2f} N m brake" in BUILD
    proof = BUILD.split("## 15.")[1].split("## Loading")[0]
    assert proof.count(f"{d.TILTS[stroke.high.argmax()]}°") == 2
    assert f"{max(d.TILTS):+d}°" in proof
    assert f"tray down at {min(d.TILTS)}°" in BUILD


@pytest.mark.slow
def test_slip_scale(stroke: loads.Stroke) -> None:
    # The raw scale bands are ledger limits. The ratio also needs the tray's own pull.
    rows = checks.evaluate()
    speed = next(row for row in rows if row.name == "speed_limit")
    assert "6 L at 1 rev/s" in speed.case
    assert "one crank turn a second throughout" in " ".join(README.split())
    assert "one crank turn a second anywhere" in " ".join(BUILD.split())
    bounds = {(r.name, r.relation): r.limit for r in rows if r.name.endswith("_scale")}
    empty = stroke.high + (stroke.empty - stroke.maximum) * stroke.ratio / d.RED
    correction = empty[d.TILTS == 0].item() / d.CRANK
    assert f"{correction:.2f} N" in BUILD

    def readings(force: float) -> list[float]:
        return [force, force / d.G, force / LBF]

    numbers(
        SCALE,
        {
            "Slip minimum": readings(bounds["crank_scale", ">="]),
            "Slip target": readings(loads.TC / d.CRANK),
            "Slip maximum": readings(bounds["crank_scale", "<="]),
            "Lowering minimum": readings(bounds["lower_scale", ">="]),
            "Lowering target at level": readings(loads.TB / d.CRANK - correction),
            "Lowering maximum": readings(bounds["lower_scale", "<="]),
        },
    )


def test_seat_settings() -> None:
    numbers(
        LOCATIONS,
        {
            "Fixed neck V centre": both(d.NECKV.centroid.x),
            "Light centre": both(d.LED.centroid.x),
            "Front horn slot, closed end": both(d.STRAP[0][0]),
            "Rear horn slot, closed end": both(d.STRAP[-1][0]),
        },
    )
    seats, loops = {}, {}
    for key, bottle in d.BOTTLES.items():
        seats[key.title()] = [
            bottle.length,
            2 * bottle.r,
            d.RV_U[key],
            d.APEX[key],
            d.heel_u(key),
            d.HEEL_SEAT[key],
        ]
        paths = [straps.band(d, key, route) for route in straps.routes(key)]
        loops[key.title()] = [paths[0].aft, *(path.length for path in paths)]
    numbers(SEATS, seats)
    numbers(LOOPS, loops)
    for document in (BUILD, README):
        assert f"{straps.MAX_COLLAR:g} mm" in document
    assert f"{straps.LONG_NECK_N:g} N on a doubled end" in BUILD
    assert f"{straps.LONG_NECK_N / 2:g} N per" in BUILD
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
