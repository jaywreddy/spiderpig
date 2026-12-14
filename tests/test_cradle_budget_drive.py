"""The budget pourer's leadscrew screen (spiderpig/cradle_budget_drive.py): pure Python,
each test well under a second but the push grid search (~2 s)."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from spiderpig import cradle_budget_drive as bd


def test_default_geometry_numbers():
    g = bd.Geometry()
    assert (g.x, g.y, g.r, g.offset, g.pivot) == (0.0, 50.0, 150.0, 0.0, (0.0, 550.0))
    length, arm, b, _ = bd.kinematics(g, 0.0)
    assert b == pytest.approx((150.0, 550.0))
    assert length == pytest.approx(math.hypot(150.0, 500.0))
    assert arm == pytest.approx(500.0 * 150.0 / length)


@pytest.mark.parametrize("g", [bd.Geometry(), bd.Geometry(120.0, 300.0, 90.0, -40.0),
                               bd.Geometry(-80.0, 200.0, 200.0, 60.0)])
def test_arm_is_dl_dtheta(g):
    eps = 1e-4
    for deg in (-50.0, -10.0, 30.0):
        lp = bd.kinematics(g, deg + math.degrees(eps))[0]
        lm = bd.kinematics(g, deg - math.degrees(eps))[0]
        assert bd.kinematics(g, deg)[1] == pytest.approx((lp - lm) / (2 * eps), rel=1e-6)


def test_virtual_work_balances():
    rep = bd.evaluate(step_deg=0.25)
    # The screw's work over its travel is the load's over the sweep: 60 N·m x 80°.
    assert rep["work_j"] == pytest.approx(60.0 * math.radians(80.0), rel=1e-3)


def test_default_report_and_its_failures():
    rep = bd.evaluate()
    assert rep["checks"]["monotone_length"]
    assert rep["checks"]["compressive"]
    assert rep["worst_push_n"] == pytest.approx(60000.0 / rep["arm_mm"][0], rel=1e-3)
    # The tail of a top-cranked screw anchored 50 mm up runs through the table.
    assert not rep["checks"]["tail_above_table"]
    assert rep["tail_lowest_y_mm"] < 0
    assert rep["screw_total_mm"] > rep["length_mm"][1]
    assert rep["turns"] == pytest.approx(rep["travel_mm"] / 2.54, abs=0.1)


def test_euler_pin_pin_by_hand():
    s = bd.SCREWS["1/2-10 acme"]
    assert s.root_mm == 9.3
    p = bd._column(s, bd.MATERIALS["steel"], 1.0, 589.5)
    assert p == pytest.approx(math.pi ** 2 * 200000.0 * math.pi * 9.3 ** 4 / 64 / 589.5 ** 2)
    # Fixed-free is four times weaker; a short column is held to Johnson under yield.
    assert bd._column(s, bd.MATERIALS["steel"], 2.0, 589.5) == pytest.approx(p / 4)
    assert bd._column(s, bd.MATERIALS["steel"], 1.0, 20.0) < s.root_area * 250.0


def test_self_hold_threshold():
    s = bd.SCREWS["1/2-10 acme"]
    assert math.degrees(s.lead_angle) == pytest.approx(4.05, abs=0.01)
    mu0 = s.self_hold_mu()
    assert 0.06 < mu0 < 0.075
    assert s.thread_torque(500.0, mu0, raising=False) == pytest.approx(0.0, abs=1e-9)
    assert s.thread_torque(500.0, mu0 - 0.01, raising=False) < 0   # back-drives
    assert bd.SCREWS["1/2-8 acme 2-start"].self_hold_mu() > 0.15     # a 2-start never holds


def test_reverse_moment_is_tension_and_fails():
    load = bd.Load(((-50.0, 40.0), (30.0, 40.0)))
    rep = bd.evaluate(load=load)
    assert not rep["checks"]["compressive"]
    assert rep["worst_pull_n"] < 0


def test_load_interpolation_and_parse():
    load = bd.Load.parse("-50:-30,0:-60,30:-45")
    assert load.at(-25.0) == pytest.approx(-45.0)
    assert load.at(15.0) == pytest.approx(-52.5)
    with pytest.raises(ValueError, match="undefined"):
        load.at(40.0)
    with pytest.raises(ValueError, match="increasing"):
        bd.Load(((0.0, 1.0), (-10.0, 2.0)))


def test_bottom_crank_moves_the_tail():
    top = bd.evaluate()
    bottom = bd.evaluate(drive=bd.Drive(crank="bottom"))
    assert bottom["tail_lowest_y_mm"] > top["tail_lowest_y_mm"]
    assert bottom["crank_end_path_mm"] < top["crank_end_path_mm"]


def test_screw_table_covers_the_catalogue():
    rows = bd.screw_table()
    assert len(rows) == len(bd.SCREWS)
    fast = {r["screw"]: r["turns"] for r in rows}
    assert fast["1/2-8 Acme, 2 start"] < fast["1/2-10 Acme, 1 start"]


def test_search_finds_passes_and_ranks_them():
    grid = bd.Grid(x=(50.0, 125.0, 25.0), y=(240.0, 320.0, 20.0), r=(140.0, 180.0, 20.0),
                   offset=(0.0, 40.0, 20.0))
    res = bd.search(grid=grid)
    assert res["passed"] > 0
    best = res["best"]
    assert all(rep["ok"] for rep in best)
    fewest = min(rep["turns"] for rep in best)
    near = [rep for rep in best if rep["turns"] <= fewest + 2.0]
    assert [rep["tilt_deg_max"] for rep in near] == sorted(rep["tilt_deg_max"] for rep in near)
    handles = [rep["worst_handle_n"] for rep in res["pareto"]]
    assert handles == sorted(handles, reverse=True)
    # Deterministic.
    assert bd.search(grid=grid)["best"] == best


def test_recommended_geometry_passes():
    rep = bd.evaluate(bd.Geometry(100.0, 280.0, 160.0, 20.0))
    assert rep["ok"], rep["failed"]


def test_cli_runs(capsys):
    assert bd.main(["--moments=-50:-40,30:-60", "--screws"]) == 0
    assert "Tr16x4" in capsys.readouterr().out
    assert bd.main(["--x", "100", "--y", "280", "--r", "160", "--offset", "20"]) == 0
    assert "PASS" in capsys.readouterr().out


def test_stiffer_mount_allows_shorter_travel():
    g = bd.Geometry(75.0, 160.0, 80.0, 20.0)
    soft = bd.evaluate(g)
    stiff = bd.evaluate(g, drive=replace(bd.Drive(), mount_k_n_per_mm=2000.0))
    assert not soft["checks"]["stiffness"]
    assert stiff["checks"]["stiffness"]


def test_pull_layout_geometry_and_tension():
    g = bd.PULL_GEOMETRY
    assert (g.x, g.y, g.r, g.offset) == (375.0, 430.0, 0.0, -125.0)
    length, arm, b, e = bd.kinematics(g, 0.0)
    assert b == pytest.approx((0.0, 425.0))           # 125 mm straight under the lip
    assert arm == pytest.approx(-125.0 * 375.0 / length)
    assert e[0] < -0.99                                # A -> B runs forward, near horizontal
    rep = bd.evaluate_pull()
    assert rep["mode"] == "pull"
    assert rep["crank"] == "bottom"
    assert rep["checks"]["tensile"]
    assert "compressive" not in rep["checks"]
    assert rep["worst_push_n"] == 0.0
    assert rep["worst_tension_n"] > 0
    assert rep["tilt_deg_max"] < 10.0                  # from horizontal
    assert rep["screw_swing_deg"] < 10.0               # no wrap at 180°
    # Pure tension: no column, Euler N/A (None), its check not counted against the screen.
    assert rep["euler_sf"] is None
    assert rep["checks"]["euler"]
    assert rep["work_j"] == pytest.approx(60.0 * math.radians(80.0), rel=2e-3)


def test_pull_reverse_moment_fails_tension():
    rep = bd.evaluate_pull(load=bd.Load(((-50.0, 40.0), (30.0, 40.0))))
    assert not rep["checks"]["tensile"]
    assert not rep["ok"]


def test_self_hold_is_a_check_in_both_modes():
    for evaluate in (bd.evaluate, bd.evaluate_pull):
        slick = evaluate(drive=replace(bd.PULL_DRIVE if evaluate is bd.evaluate_pull
                                       else bd.Drive(), mu_hold=0.05))
        assert not slick["checks"]["self_hold"]
        assert not slick["ok"]
        assert slick["least_hold_torque_nm"] < 0
        assert "PASS" not in bd._summary(slick)
        assert "BACK-DRIVES" in bd._summary(slick)
    # A two-start Acme back-drives at any plausible friction.
    rep = bd.evaluate(bd.Geometry(100.0, 280.0, 160.0, 20.0),
                      drive=bd.Drive(screw="1/2-8 acme 2-start"))
    assert "self_hold" in rep["failed"]


def test_steel_on_steel_defaults():
    d = bd.Drive()
    assert (d.mu_raise, d.mu_hold, d.nut_p_allow_mpa) == (0.20, 0.10, 10.0)
    assert bd.SCREWS[d.screw].self_hold_mu() < d.mu_hold
    assert bd.evaluate()["lock_required"]


def test_mount_stiffness_needed_is_the_threshold():
    rep = bd.evaluate_pull()
    need = rep["mount_k_needed_n_per_mm"]
    assert need > bd.PULL_DRIVE.mount_k_n_per_mm
    assert not rep["checks"]["stiffness"]
    at = bd.evaluate_pull(drive=replace(bd.PULL_DRIVE, mount_k_n_per_mm=need * 1.01))
    assert at["checks"]["stiffness"]
    under = bd.evaluate_pull(drive=replace(bd.PULL_DRIVE, mount_k_n_per_mm=need * 0.97))
    assert not under["checks"]["stiffness"]


def test_wheel_envelope_follows_radius_and_elbow_room():
    small = bd.evaluate_pull()
    big = bd.evaluate_pull(drive=replace(bd.PULL_DRIVE, crank_radius_mm=100.0))
    elbow = bd.evaluate_pull(drive=replace(bd.PULL_DRIVE, elbow_room_mm=200.0))
    hs, hb = (b[3] - b[1] for b in (small["wheel_box_mm"], big["wheel_box_mm"]))
    assert hb - hs == pytest.approx(80.0, abs=6.0)    # 2 x 40 mm more, near vertical disc
    assert small["wheel_box_mm"][0] > bd.PULL_GEOMETRY.x   # out behind A, toward +x
    assert elbow["wheel_box_mm"][2] == pytest.approx(small["wheel_box_mm"][2] + 80.0, abs=1.0)
    assert big["worst_handle_n"] == pytest.approx(small["worst_handle_n"] * 0.6, abs=0.1)


def test_pull_search_and_cli_json(capsys):
    grid = bd.Grid(x=(425.0, 450.0, 25.0), y=(460.0, 470.0, 10.0), r=(40.0, 40.0, 20.0),
                   offset=(-150.0, -150.0, 25.0))
    res = bd.search(drive=bd.PULL_DRIVE, limits=bd.PULL_LIMITS, grid=grid)
    assert res["passed"] > 0
    assert all(rep["mode"] == "pull" for rep in res["best"])
    assert all(rep["euler_sf"] is None for rep in res["best"])
    assert bd.main(["--pull", "--json"]) == 0
    rep = json.loads(capsys.readouterr().out, parse_constant=lambda c: pytest.fail(c))
    assert rep["euler_sf"] is None
    assert rep["crank_radius_mm"] == 60.0
    assert bd.main(["--pull", "--mount-k", "1000"]) == 0
    out = capsys.readouterr().out
    assert "Euler SF N/A" in out
    assert "screen PASS" in out
