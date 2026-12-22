"""Independent calculations and adverse inputs for the Easel engineering rules."""

from __future__ import annotations

import csv
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from shapely import Point

from spiderpig.easel import checks, design
from spiderpig.easel.fit import Sweep, overlap_check
from spiderpig.easel.frames import statics
from spiderpig.easel.loads import LINK_PEAK, POST_PEAK, Stroke, settings
from spiderpig.easel.records import ACCEPTED, Check, Results

pytestmark = pytest.mark.strength


def test_two_body_frame() -> None:
    # A 300 mm horizontal beam is stayed at its tip by a pin-ended 3:4:5
    # diagonal up to (0,400). A 40 N load halfway along needs 20 N upward
    # at each end. The diagonal has 25 N tension and pulls 15 N left.
    pins, couples, residual, deficiency = statics(
        ["beam", "stay"],
        [
            ("A", "beam", "ground", (0, 0)),
            ("B", "beam", "stay", (300, 0)),
            ("C", "stay", "ground", (0, 400)),
        ],
        forces=[("beam", (150, 0), (0, -40))],
    )
    assert pins["A"] == pytest.approx((15, 20))
    assert pins["B"] == pytest.approx((-15, 20))
    assert pins["C"] == pytest.approx((-15, 20))
    assert couples == {}
    assert residual < 1e-9
    assert deficiency == 0


def test_disc_flex() -> None:
    from spiderpig.easel.frames import CRANK_FACE, DISC, RACE_FACE
    from spiderpig.easel.loads import face_radius, ratio_bounds
    from spiderpig.easel.plates import radii

    flat = face_radius(CRANK_FACE), face_radius(RACE_FACE)
    assert radii(500, 1000, 10 * DISC) == pytest.approx(flat, rel=0.0001)
    assert ratio_bounds() == pytest.approx((1.213, 1.254), rel=0.005)


def test_settings() -> None:
    rows = settings(3690, 9260)
    assert all(r.passed for r in rows)
    assert [r.value for r in rows if r.name == "spring_setting"] == pytest.approx(
        [1746.97, 640.56], abs=0.01
    )
    assert next(r.value for r in rows if r.name == "lower") == pytest.approx(1.1282, abs=0.0001)
    assert next(r.value for r in rows if r.name == "hold") == pytest.approx(4368.82, abs=0.01)
    assert sum(r.name == "ratio" for r in rows) == 2
    for tb, tc, expected in (
        (5300, 7000, "hold"),
        (5600, 6400, "raise_clutch"),
        (5800, 6800, "lower"),
        (6000, 7000, "spring_setting"),
        (5600, 7700, "ratio"),
    ):
        assert expected in {r.name for r in settings(3690, 9260, tb, tc) if r.failed}
    assert {r.name for r in settings(3690, 11341) if r.failed} == {"held_push"}


def test_release() -> None:
    from spiderpig.easel.letgo import sweep

    peak = sweep(Stroke(), single=True)["release", 1.0]
    assert peak.link == pytest.approx(6.41, rel=0.05)
    assert peak.post == pytest.approx(5.55, rel=0.05)


@pytest.mark.slow
@pytest.mark.parametrize("mode", ["release", "stop", "pads", "top"])
def test_let_go_envelope(mode: str) -> None:
    from spiderpig.easel.letgo import sweep
    from spiderpig.easel.strength import PAD_PAIR, TOP_LINK

    peaks = sweep(Stroke(), modes=(mode,))
    assert len(peaks) == 4
    for (_, speed), peak in peaks.items():
        if mode == "top" and speed > 1:
            assert peak.link > LINK_PEAK / 1000
            continue
        assert peak.link <= LINK_PEAK / 1000
        assert peak.post <= POST_PEAK / 1000
    if mode == "pads":
        assert PAD_PAIR - 1 < peaks[mode, 1.0].six_litre <= PAD_PAIR
        assert peaks[mode, 1.5].six_litre > PAD_PAIR
    if mode == "top":
        assert TOP_LINK - 0.01 < peaks[mode, 1.0].link <= TOP_LINK


def test_landing_envelope() -> None:
    from spiderpig.easel.strength import landing

    stroke = Stroke()
    rows = Results()
    landing(stroke, rows)
    sf = {r.name: r.value for r in rows}
    assert sf["tray rib / pad landing pressure"] == pytest.approx(40 * 124 / (676 * 0.52))
    assert sf["6 L V / landing bending at point"] == pytest.approx(1.477, abs=0.001)
    assert sf["6 L V / landing tab shear"] == pytest.approx(1.498, abs=0.001)
    assert sf["6 L V / landing doubler glue shear"] == pytest.approx(1.802, abs=0.001)
    assert sf["6 L V / landing bending at doubler end"] == pytest.approx(5.538, abs=0.001)
    # At the same impulse, a centre closer to the heel increases the rear load.
    stroke.cases["imperial", 21][0, 1] = 450
    adverse = Results()
    landing(stroke, adverse)
    rear = "6 L V / landing bending at point"
    assert next(r.value for r in adverse if r.name == rear) < sf[rear]


def test_pad_order() -> None:
    from spiderpig.easel.strength import pad_order

    rows = Results()
    pad_order(design, rows, 0.019)
    assert all(r.passed for r in rows)
    assert [r.value for r in rows] == pytest.approx([0, 0.681, 0.843], abs=0.001)
    bad = Results()
    pad_order(design, bad, 0.01)
    assert [r.name for r in bad if r.failed] == ["pad_rim"]


def test_float_table() -> None:
    assert all(r.passed for r in checks.stacks())
    for key in ("P", "A", "K"):
        values = checks.WASHERS[key]
        table = {**checks.WASHERS, key: tuple(count + 1 for count in values)}
        failures = {r.name for r in checks.stacks(table=table) if r.failed}
        assert f"float_{key}" in failures
        assert f"washers_{key}" in failures


def test_post_spacer_follows_the_ply() -> None:
    rows = checks.stacks()
    lengths = [r.value for r in rows if r.name == "post_spacer"]
    assert lengths == pytest.approx([4.8966, 5.1966, 5.6466])
    # Build both paths from the outer plate face, without using drawing z coordinates.
    for t, spacer in zip(checks.PLY_MM, lengths, strict=True):
        flange = 1.90 + 0.40 / 2 + t + 18.6 + t
        race = flange + 0.025 + 3.175 + 0.76 + 15 / 2
        nylon = 15.875 + 12.70 + 3 * 0.032 * 25.4 + 0.40 + spacer
        assert 2 * 1.6 + 1.65 + nylon + t / 2 == pytest.approx(race)
    table = {**checks.WASHERS, "post": (3, 3, 10)}
    assert [r.name for r in checks.stacks(table=table) if r.failed] == ["post_spacer"]


def test_thick_post_grip_and_clearance() -> None:
    rows = checks.stacks()
    sleeve = max(r.value for r in rows if r.name == "post_sleeve")
    assert sleeve == pytest.approx(43.66)
    assert sleeve < 1.75 * 25.4
    reach = min(r.value for r in rows if r.name == "thread_bolt_post")
    assert reach == pytest.approx((3 - 0.060) * 25.4 - sleeve - 2 * 6.5 - 3 * 2 - 3.2 - 7.14)
    assert reach > 25.4 / 16
    gaps = [r.value for r in rows if r.name == "post_head"]
    assert gaps == pytest.approx([2.945, 2.845, 2.695])


def test_bush_at_maximum_laser_od() -> None:
    from copy import deepcopy

    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = deepcopy(design.HARDWARE)
    solids = {h["key"]: h["solids"] for h in fake.HARDWARE}
    assert solids["coupling"][0]["af"] == solids["spline"][0]["af"] == 9 / 16 * 25.4
    assert next(r.value for r in checks.stacks() if r.name == "bush_fit") == pytest.approx(0.123)
    solids["bush"][0]["od"] = 24.90
    assert [r.name for r in checks.stacks(fake) if r.failed] == ["bush_fit"]


def test_interference_in_a_thin_layer() -> None:
    # Old fixed-step z samples could miss a head intruding between sections.
    q = design.fold_pose(1)
    panel = next(p for p in design.PLACED if p["part"] == "panel")
    fake = SimpleNamespace(**vars(design))
    obstacle = ("test_head", 1, "metal", Point(design.S(380, -109)).buffer(2), 121.1, 121.35)
    fake.solids = lambda q, skip: [("panel", 0, "board", panel, None, None), obstacle]
    hits = Sweep(fake).interference(q)
    assert ("panel", "test_head") in hits
    assert overlap_check(hits, "folded").failed


def test_only_named_misses_are_accepted(tmp_path: Path) -> None:
    rows = Results(
        [
            Check("pieces", 32, "<=", 30, "pieces", "build"),
            Check("lower", 1, ">=", 1.15, "x", "bad brake"),
        ]
    )
    assert rows[0].accepted
    assert not rows[0].failed
    assert rows[1].failed
    output = tmp_path / "checks.csv"
    checks.write_csv(rows, output)
    with output.open(newline="") as stream:
        a, b = csv.DictReader(stream)
    assert a["pass"] == "False"
    assert a["accepted"] == ACCEPTED["pieces"]
    assert b["accepted"] == ""


@pytest.mark.slow
def test_complete_ledger() -> None:
    rows = checks.evaluate()
    assert not [r for r in rows if r.failed]
    assert {r.name for r in rows if r.accepted} == {"price", "bay", "pieces", "folded_aim"}
    by_name = {r.name: r for r in rows}
    assert by_name["lower"].value == pytest.approx(1.1282, abs=0.001)
    assert by_name["raise_clutch"].value == pytest.approx(6300 / 1.15)
    assert by_name["raise"].value == pytest.approx(1.796, abs=0.001)
    assert by_name["mass"].value == pytest.approx(4.1738, abs=0.001)
    assert by_name["mass"].value <= 4.2
    assert by_name["speed_limit"].value == 8.03
    assert by_name["disc B / hex bearing"].value == pytest.approx(1.679, abs=0.001)
    assert by_name["disc C / hex bearing"].value == pytest.approx(2.070, abs=0.001)
    assert by_name["pinion / pinion clamp"].value == pytest.approx(1.693, abs=0.001)
    assert by_name["pad_panel"].passed
    assert by_name["pad_rim"].passed
    assert by_name["strength"].value == pytest.approx(1.429, abs=0.001)
    assert np.isfinite([row.value for row in rows]).all()
    for ply in ("6 mm", "6.2 mm"):
        cases = [r for r in rows if r.case.startswith(ply + ", ")]
        for mode in (
            "reaction post root",
            "rolling shear",
            "304 dish",
            "landing tab shear",
            "landing bending at doubler end",
            "landing doubler glue shear",
            "hex bearing",
        ):
            assert any(mode in r.name for r in cases)


def test_spacer_extension_is_necessary() -> None:
    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = [
        dict(row, solids=[{"z0": 132.15, "z1": 163.9}]) if row["key"] == "sp54" else row
        for row in design.HARDWARE
    ]
    assert {r.name for r in checks.stacks(fake) if r.failed} == {"inset"}


def test_wrong_clevis_hole_position() -> None:
    fake = SimpleNamespace(**vars(design))
    fake.C_GRIP_MM = 21.0
    failures = {r.name for r in checks.stacks(fake) if r.failed}
    assert {"clevis_min", "clip_bore"} <= failures


def test_lock_pin_between_bolt_heads() -> None:
    gaps = [r.value for r in checks.stacks() if r.name == "lock_heads"]
    assert gaps == pytest.approx([0.775, 0.775])
    fake = SimpleNamespace(**vars(design))
    fake.PLG += 1
    failures = [r.case for r in checks.stacks(fake) if r.failed]
    assert failures == [
        "open at smallest neck stop",
        "open radial",
        "folded at smallest neck stop",
        "folded radial",
        "lock shank to bolt_tail head",
    ]


def test_old_brake_face_dishes() -> None:
    from spiderpig.easel.strength import dish

    stress = dish(1689.0, 6.35, 21.563, 1.6)
    assert stress == pytest.approx(884, abs=2)
    assert stress > 390
    assert dish(1689.0, 6.35, 21.563, 3.175) < 390 / 1.4


def test_rectangle_torsion() -> None:
    from spiderpig.easel.stiffness import torsion

    # Tabulated isotropic J/(b t³) and the equal mid-edge stresses of a square.
    j, face, edge = torsion(1, 1, 1)
    assert j == pytest.approx(0.1406, abs=0.00005)
    assert face == pytest.approx(edge)
    assert torsion(2, 1, 1)[0] / 2 == pytest.approx(0.229, abs=0.0005)
    # Independent finite-difference stress function, 3155 N mm.
    _, face, edge = torsion(22, 12.4, 0.52)
    assert (face * 3155, edge * 3155) == pytest.approx((4.59451, 2.46753), abs=0.0005)


@pytest.mark.parametrize(
    ("old", "new", "plies", "torque"), [(21.6, 35, 2, 3155), (24, 36, 1, 50 * 20.575)]
)
def test_rolling_shear_rejects_original_arms(old, new, plies, torque) -> None:
    from spiderpig.easel.strength import strip, twist

    for ply in (6.0, 6.2):
        for width, grain, passes in ((old, 0, False), (new, 20, True), (new, 21, False)):
            rows = Results()
            twist(rows, "arm", strip(width, plies * ply, torque, grain))
            assert rows[0].passed
            assert rows[1].passed == passes


def test_twist_envelope_retains_the_weak_grain() -> None:
    from spiderpig.easel.strength import strip, twist

    # The larger torque governs panel shear. The smaller, cross-grain
    # torque has the lower rolling shear factor, even if processed first.
    stress = strip(36, 6, 800, 90)
    stress.twist(36, 6, 1000, 0)
    rows = Results()
    twist(rows, "plate", stress, "let-go")
    assert rows[0].value == pytest.approx(4.7 / strip(36, 6, 1000, 0).face)
    assert rows[1].value == pytest.approx(1.25 * 1.78 / 3.20 / strip(36, 6, 800, 90).edge)


def test_window_webs_share_torque_but_have_separate_edges() -> None:
    from shapely import box

    from spiderpig.easel.strength import rib_twist, strip

    # Two 35 mm rails, each carrying half the torque. Combining their
    # widths into a single solid rectangle would understate edge stress.
    rib = box(-1, 0, 11, 80).difference(box(2, 35, 8, 45))
    stress = rib_twist(rib, 0, 10, 12, 6000, 0)
    assert stress.edge == pytest.approx(strip(35, 12, 3000, 0).edge)
    assert stress.edge > strip(70, 12, 6000, 0).edge


def test_old_round_ended_arc_cannot_lock() -> None:
    from shapely import LineString

    from spiderpig.easel import stand

    fake = SimpleNamespace(**vars(design))
    old = LineString(
        [
            stand.H + design.pol(stand.TAIL, a)
            for a in np.linspace(stand.TAIL_OPEN, stand.TAIL_FOLD, 60)
        ]
    ).buffer(4.95)
    plate = design.beam_poly().union(stand.tail_slot()).difference(old)
    fake.PART = {**design.PART, "plate": {"outline": plate}}
    assert checks.arc_checks(design)[0].passed
    assert checks.arc_checks(fake)[0].failed


def test_body_band_alone_fails_without_friction() -> None:
    from spiderpig.easel import straps

    for key in design.BOTTLES:
        weight = design.bottle_load(key, -50, 20)[0]
        assert all(r.passed for r in straps.restraints(design, key, weight, straps.routes(key)))
        old = [straps.Route(int(key in design.SIX), 0)]
        assert "shoulder_capture" in {
            r.name for r in straps.restraints(design, key, weight, old) if r.failed
        }


def test_two_inch_elevators_miss_nylon() -> None:
    from copy import deepcopy

    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = deepcopy(design.HARDWARE)
    for h in fake.HARDWARE:
        if h["key"] in ("bolt_A", "bolt_K"):
            h["solids"][1]["z1"] -= 6.35
    assert {r.name for r in checks.stacks(fake) if r.failed} == {"thread_bolt_A", "thread_bolt_K"}


@pytest.mark.slow
def test_bad_section_names_the_load(monkeypatch: pytest.MonkeyPatch) -> None:
    def bad(*args):
        raise AssertionError(("tray rib", [(800, 42)]))

    monkeypatch.setattr(checks, "strength", bad)
    failed = [r for r in checks.evaluate() if r.failed]
    assert len(failed) == 1
    assert "tray rib" in failed[0].case
    assert "800" in failed[0].case


def test_cut_rod_and_left_bolt_require_independent_engagement() -> None:
    from copy import deepcopy

    from spiderpig.easel import shaft

    rows = shaft.checks(design, (6.0, 6.5))
    assert all(r.passed for r in rows)
    assert [r.value for r in rows if r.name == "rod_cut"] == pytest.approx([306.787, 320.5496])
    assert min(r.value for r in rows if r.name == "left_engagement") == pytest.approx(14.426)
    assert min(r.value for r in rows if r.name == "rod_engagement") == pytest.approx(16.0)
    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = deepcopy(design.HARDWARE)
    metal = {h["key"]: h["solids"] for h in fake.HARDWARE}
    metal["rod"][0]["z1"] -= 2
    metal["rod"][0]["z0"] += 4
    metal["bolt_left"][1]["z0"] += 6.35
    failures = {r.name for r in shaft.checks(fake, (6.0, 6.5)) if r.failed}
    assert {"rod_nut", "rod_engagement", "left_engagement", "rod_drawing"} <= failures


def test_small_neck_reaches_the_flat_before_the_lock_pin() -> None:
    from shapely import Point

    from spiderpig.easel import stand

    fake = SimpleNamespace(**vars(design))
    plate = design.PART["plate"]["outline"]
    for angle in (design.TAIL_OPEN, stand.TAIL_FOLD):
        centre = Point(design.H + design.pol(design.PLG, angle))
        plate = plate.union(centre.buffer(3.7)).difference(centre.buffer(3.3))
    fake.PART = {**design.PART, "plate": {"outline": plate}}
    assert [r.name for r in checks.arc_checks(fake) if r.failed] == ["lock_stop", "lock_stop"]


def test_journal_and_sleeve_are_measured_on_the_mating_parts() -> None:
    from copy import deepcopy

    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = deepcopy(design.HARDWARE)
    metal = {h["key"]: h["solids"] for h in fake.HARDWARE}
    metal["sprag"][0]["id"] = 0.649 * 25.4
    metal["sp34"][0]["od"] = 0.507 * 25.4
    fake.PART = {**design.PART, "link": {"outline": design.PART["link"]["outline"].buffer(0.05)}}
    failures = {r.name for r in checks.stacks(fake) if r.failed}
    assert {"stacks", "sleeve", "sleeve_raw"} <= failures


def test_closed_loop_limits(monkeypatch: pytest.MonkeyPatch) -> None:
    from dataclasses import replace

    from spiderpig.easel import straps
    from spiderpig.easel.loads import corked

    key = "methuselah"
    weight = corked(key, 30)[0]
    trial = straps.long_neck(design)
    route = straps.Route(0, 1)
    for ply in (6.0, 6.2):
        trial.T = ply
        rows = straps.retention(trial, key, weight, route, long=True)
        assert all(r.passed for r in rows)
        assert next(r for r in rows if r.name == "collar_aft").value == pytest.approx(148.0)
        assert any("cork 300 N / horn combined" in r.name for r in rows)
    trial.BOTTLES[key] = replace(trial.BOTTLES[key], neck=153, shoulder=256)
    rows = straps.retention(trial, key, weight, route, long=True)
    assert {"collar_aft", "methuselah neck +20 mm cork 300 N / web tension"} <= {
        r.name for r in rows if r.failed
    }
    monkeypatch.setattr(straps, "WEB", 3.0)
    monkeypatch.setattr(straps, "CAM", (190.0, 35.0, 18.0))
    monkeypatch.setattr(straps, "WORKING_N", 30.0)
    monkeypatch.setattr(straps, "MAX_STRAIN", 0.20)
    failed = {r.name for r in straps.retention(design, "standard", 16.15, route) if r.failed}
    assert {
        "cam_space",
        "horn_open",
        "standard neck strap / shoulder climb",
        "standard neck cork 300 N / web tension",
    } <= failed
