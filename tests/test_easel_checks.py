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
from spiderpig.easel.loads import Brake, brake_checks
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


def test_brake_by_hand() -> None:
    # Uniform pressure on r=17.2..25.4 gives mean radius 21.5631.
    # A 1.5875 mm lead on r=4.25 gives a 3.40 degree helix.
    # For mu=.15, adding/subtracting the helix gives thread levers
    # 0.99907 and 0.47854 mm. A 120 N mm load therefore takes 143.38
    # to release, leaving 33.38 after 110 from the handle's own weight.
    brake = Brake(34.4)
    assert brake.hold_factor == pytest.approx(5.3958, abs=0.0001)
    assert brake.lowering(3600) == pytest.approx(4301.4, abs=0.1)
    assert brake.release(120, 110) == pytest.approx(33.38, abs=0.01)
    assert Brake(34.4, thread=0.20).lowering(3600) == pytest.approx(4708.0, abs=0.1)
    assert Brake(34.4, 0.10, 0.20).hold_factor == pytest.approx(1.7232, abs=0.0001)


@pytest.mark.parametrize(
    ("setting", "failed"),
    [
        (7000, set()),
        (6900, {"lower_dry"}),
        (6300, {"lower", "lower_dry"}),
        (5500, {"lower", "lower_dry", "slip"}),
    ],
)
def test_failed_slip_settings(setting: float, failed: set[str]) -> None:
    rows = brake_checks(34.4, 3629.6, 120, 110, setting)
    assert {r.name for r in rows if r.failed} == failed


def test_oversize_crank_weight() -> None:
    assert {r.name for r in brake_checks(34.4, 3629.6, 120, 150) if r.failed} == {"light"}


def test_float_table() -> None:
    assert all(r.passed for r in checks.stacks())
    for key, values in checks.WASHERS.items():
        table = {**checks.WASHERS, key: tuple(count + 1 for count in values)}
        failures = {r.name for r in checks.stacks(table=table) if r.failed}
        assert f"float_{key}" in failures
        assert f"washers_{key}" in failures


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
    assert by_name["lower"].value == pytest.approx(1.211, abs=0.001)
    assert by_name["lower_dry"].value == pytest.approx(1.106, abs=0.001)
    assert by_name["raise"].value > 3
    assert by_name["pawl_gap"].value >= 2
    assert by_name["strength"].value == pytest.approx(1.417, abs=0.001)
    assert np.isfinite([row.value for row in rows]).all()


def test_spacer_extension_is_necessary() -> None:
    fake = SimpleNamespace(**vars(design))
    fake.HARDWARE = [
        dict(row, solids=[{"z0": 132.15, "z1": 132.15}]) if row["key"] == "shim" else row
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
    assert failures == ["lock shank to bolt_tail head"]


def test_old_brake_face_dishes() -> None:
    from spiderpig.easel.strength import dish

    stress = dish(1689.0, 6.35, 21.563, 1.6)
    assert stress == pytest.approx(884, abs=2)
    assert stress > 390
    assert dish(1689.0, 6.35, 21.563, 3.175) < 390 / 1.4
