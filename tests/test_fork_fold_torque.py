"""Both trip limits must work at the adverse corner of the loaded collar."""
import pytest

from spiderpig import fork_fold_torque as torque

pytestmark = pytest.mark.construction


def test_self_lock_has_an_oil_limit():
    assert pytest.approx(.0471, abs=.0001) == torque.SELF_LOCK
    assert torque.lowering(torque.SELF_LOCK, 0.) == pytest.approx(0.)
    assert torque.lowering(.055, 0.) > 0 > torque.lowering(.04, 0.)


def test_actual_collar_spread():
    r = torque.report()
    assert r["corners"]["high"]["screen_nm"] == pytest.approx(1.24659, abs=.0001)
    assert r["single_1.3"]["torque_margin"] < 1.05
    assert r["stock"]["min_force_n"] < torque.SCREEN
    assert r["stock"]["max_force_n"] > torque.CAP


def test_release_requires_a_qualified_drive():
    r = torque.report()["qualified_only"]
    assert r["force_margin"] >= 1.15
    assert r["max_force_n"] < torque.CAP
    assert r["max_force_n"] == pytest.approx(1.34 * 1000 / 1.40)
    with pytest.raises(ValueError, match="Invalid torque"):
        torque.envelope((1., 2.), (2., 1.))


def test_lot_screen_keeps_directions_separate_and_never_qualifies_a_drive():
    from functools import partial

    from spiderpig.fork_fold_release import lot_screen as screen

    knob = [4.38] * 10
    lot_screen = partial(screen, knob_forward=knob, knob_reverse=knob)

    stable = [0.412] * 10
    result = lot_screen(stable, stable)
    assert result["eligible_for_bench"]
    assert result["release"] == "HOLD"
    assert result["trials"]["forward"]["mean_nm"] == pytest.approx(.412 * 9.80665 * .3)
    assert not lot_screen(stable, stable, knob_reverse=[4.8] * 10)["eligible_for_bench"]
    for bad in ([.425] * 10, [.404, .422] * 5, [*stable[:9], .45]):
        assert not lot_screen(stable, bad)["eligible_for_bench"]
    with pytest.raises(ValueError, match="ten positive"):
        lot_screen(stable, stable[:5])
    with pytest.raises(ValueError, match="ten positive"):
        lot_screen(stable, [*stable[:9], float("nan")])
    with pytest.raises(ValueError, match="drilled"):
        lot_screen(stable, stable, radius=31.5)


def test_guarded_release_rejects_rounding_down_and_bypass():
    assert not torque.release_gate(1500.)["faults"]
    assert torque.release_gate(1500., parallel_nm=.01)["faults"]
    assert torque.release_gate(1500., parallel_nm=.19)["required_cap_n"] > 1500.
    with pytest.raises(ValueError, match="additional parallel torque"):
        torque.release_gate(1500., parallel_nm=float("nan"))
    assert torque.release_gate(1350.)["faults"]
    assert torque.release_gate(1500., (1.10, 1.53))["faults"]
    assert torque.release_gate(1500., (1., 1.34))["faults"]
