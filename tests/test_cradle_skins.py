"""The doubled acrylic strip (spiderpig/cradle_skins.py): its references, limits, symmetry
and the pin-only sliding mode."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from spiderpig import cradle_skins as cs

pytestmark = pytest.mark.no_fabricate

STRIP = cs.Strip(L=369.0, b=88.0)
STIFF = cs.Connector(EA=1e9, EI=1e9)


def test_strut_is_b_outer_o2_o():
    s = cs.strut()
    assert abs(s.L - 369.0) < 1.0
    assert s.b == 88.0
    assert s.E == 3200.0


@pytest.mark.parametrize("bays", [2, 4, 8])
def test_single_skin_is_exact(bays):
    r = cs.case(STRIP, 1 / 8, 25.0, bays, "single")
    assert r.deflection == pytest.approx(cs.analytic(STRIP, r.t, 25.0)["single"], rel=1e-10)
    assert not r.slide


@pytest.mark.parametrize("joint", ["pin", "none"])
def test_sliding_mode_is_found_exactly_and_pinned(joint):
    m = cs.build(STRIP, 1 / 4 * cs.INCH, 32.0, 4, joint, STIFF)
    # the mode: skin 2 sliding as a whole strains nothing, to round-off
    assert np.linalg.norm(m.K @ m.slide) <= 1e-12 * np.abs(m.K).max()
    assert np.linalg.matrix_rank(m.K) == m.K.shape[0] - 1
    u, has = cs.solve(m)
    assert has
    assert u[m.free] @ m.slide == pytest.approx(0.0, abs=1e-12)
    # every solution: u + c phi is one too (the residual unchanged)
    r0 = m.K @ u[m.free] - m.f
    r1 = m.K @ (u[m.free] + 7.0 * m.slide) - m.f
    assert np.allclose(r0, 0.0, atol=1e-9)
    assert np.allclose(r1, 0.0, atol=1e-9)


def test_load_on_the_sliding_mode_raises():
    m = cs.build(STRIP, 3.175, 25.0, 4, "pin")
    m.f = m.f + m.slide
    with pytest.raises(ValueError, match="sliding mode"):
        cs.solve(m)


@pytest.mark.parametrize("bays", [2, 8])
def test_pin_posts_are_two_independent_skins(bays):
    r = cs.case(STRIP, 1 / 8, 25.0, bays, "pin", conn=STIFF)
    assert r.slide
    assert r.deflection == pytest.approx(cs.analytic(STRIP, r.t, 25.0)["independent"], rel=1e-6)
    assert r.eta == pytest.approx(0.0, abs=1e-6)
    assert r.post_axial == pytest.approx(0.5, rel=1e-5)     # half the load to skin 2
    assert r.skin_compression == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("t_in", cs.THICKNESSES_IN)
@pytest.mark.parametrize("joint", cs.JOINTS)
def test_between_the_bounds(t_in, joint):
    for s in (25.0, 40.0):
        for n in (2, 8):
            r = cs.case(STRIP, t_in, s, n, joint)
            ref = cs.analytic(STRIP, r.t, s)
            # With just the middle post transferring load, R=k*d_single*(1-2R).
            # More pin stations can only reduce deflection. The other connections
            # in this sweep also stay below that two-bay pin reference.
            kd = cs.stock().EA / s * ref["single"]
            transfer = kd / (1 + 2 * kd)
            upper = ref["single"] * (1 - transfer)
            assert ref["composite"] * (1 - 1e-9) <= r.deflection <= upper * (1 + 1e-8)
            if joint == "pin" and n == 2:
                assert r.deflection == pytest.approx(upper, rel=1e-8)
                assert r.post_axial == pytest.approx(transfer, rel=1e-8)
            if joint != "pin":
                assert 0 <= r.eta <= 1.0


@pytest.mark.slow
def test_limits_reach_the_bounds():
    # stiff connectors at many stations: fully composite
    for joint in ("rigid", "truss"):
        etas = [cs.case(STRIP, 1 / 8, 25.0, n, joint, conn=STIFF).eta for n in (8, 32, 128)]
        assert etas == sorted(etas)
        assert etas[-1] > 0.98


def test_spring_reaches_pin_and_rigid_limits():
    rigid = cs.case(STRIP, 1 / 8, 25.0, 8, "rigid")
    pin = cs.case(STRIP, 1 / 8, 25.0, 8, "pin")
    hard = cs.case(STRIP, 1 / 8, 25.0, 8, "spring", k_r=1e10, k_a=math.inf)
    soft = cs.case(STRIP, 1 / 8, 25.0, 8, "spring", k_r=0.0, k_a=math.inf)
    assert hard.deflection == pytest.approx(rigid.deflection, rel=1e-4)
    assert soft.deflection == pytest.approx(pin.deflection, rel=1e-9)
    nominal = cs.case(STRIP, 1 / 8, 25.0, 8, "spring")
    assert rigid.deflection < nominal.deflection < pin.deflection
    # compliant joints soften the truss
    assert cs.case(STRIP, 1 / 8, 25.0, 8, "truss").eta > cs.case(
        STRIP, 1 / 8, 25.0, 8, "truss_soft").eta


@pytest.mark.parametrize("joint", ["rigid", "spring", "truss", "truss_soft"])
def test_mirror_symmetric(joint):
    m = cs.build(STRIP, 3.175, 32.0, 8, joint)
    u, _ = cs.solve(m)
    nn = len(m.xs)
    for k in (0, 1):
        w = u[[3 * (k * nn + i) + 1 for i in range(nn)]]
        th = u[[3 * (k * nn + i) + 2 for i in range(nn)]]
        assert np.allclose(w, w[::-1], atol=1e-12)
        assert np.allclose(th, -th[::-1], atol=1e-12)
    f = cs.forces(m, u)
    for kind in ("post", "diag"):
        q = [abs(v[0]) for e, v in f if e.kind == kind]
        assert np.allclose(q, q[::-1], rtol=1e-8, atol=1e-12)


def test_truss_diagonal_takes_the_shear():
    # thin skins carry little shear: the end bay's diagonal holds V / sin(theta)
    s, n = 25.0, 8
    r = cs.case(STRIP, 1 / 16, s, n, "truss")
    a = STRIP.L / n
    assert r.diag_tension == pytest.approx(0.5 * math.hypot(a, s) / s, rel=0.03)
    assert r.diag_compression == 0.0        # Pratt: the diagonals in tension, posts pushed


def test_skin_buckling_reference():
    r = cs.case(STRIP, 1 / 4, 32.0, 4, "truss")
    a, t = STRIP.L / 4, 0.25 * cs.INCH
    p_euler = math.pi ** 2 * STRIP.E * STRIP.b * t ** 3 / (12 * a ** 2)
    assert r.p_cr_skin == pytest.approx(p_euler / r.skin_compression)
    assert r.p_cr_connector < math.inf


def test_build_refuses():
    with pytest.raises(ValueError, match="even"):
        cs.build(STRIP, 3.0, 25.0, 3, "pin")
    with pytest.raises(ValueError, match="overlap"):
        cs.build(STRIP, 12.7, 12.0, 2, "pin")


@pytest.mark.parametrize("args", [
    ["--thickness", "-0.1"], ["--spacing", "nan"], ["--spacing", "1"],
    ["--thickness", "0"], ["--bays", "3"],
])
def test_cli_refuses_impossible_trials(tmp_path, args):
    with pytest.raises(SystemExit) as exc:
        cs.main(["--out", str(tmp_path), *args])
    assert exc.value.code == 2
    assert not list(tmp_path.iterdir())


def test_cli_writes(tmp_path, capsys):
    assert cs.main(["--out", str(tmp_path), "--thickness", "0.125", "--spacing", "25",
                    "--bays", "2", "4"]) == 0
    out = capsys.readouterr().out
    assert "not the strut's or the machine's strength" in out
    data = json.loads((tmp_path / "skins.json").read_text())
    assert len(data["rows"]) == 2 * len(cs.JOINTS)
    assert (tmp_path / "skins.txt").read_text().startswith("Cradle B")
