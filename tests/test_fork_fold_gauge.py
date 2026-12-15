"""fork_fold_gauge: the sheet-gauge study on the working folded Fork."""
import pytest

from spiderpig import fork_fold_gauge as gauge

pytestmark = [pytest.mark.construction, pytest.mark.slow]


@pytest.fixture(scope="module")
def res():
    return gauge.evaluate(gauge.working(), 100.0)


def test_twelve_mm_is_the_ledger(res):
    g = res["options"]["12mm"]
    assert g.min_sf >= 1.4
    assert not g.fails
    assert g.glue_lines == 0


def test_thin_singles_fail(res):
    for name in ("3mm-single", "6mm-single"):
        assert res["options"][name].min_sf < 1.0
        assert res["options"][name].fails


def test_stacks_never_pass_without_review(res):
    for name in ("3mm-stack", "6mm-stack"):
        g = res["options"][name]
        assert g.needs_review
        assert g.glue_lines > 0
    assert res["options"]["3mm-stack"].min_sf < res["options"]["6mm-stack"].min_sf


def test_mixed_flags_its_thin_parts(res):
    g = res["options"]["mixed"]
    thin = [k for k, t in g.t_of.items() if t < 12]
    assert len(g.needs_review) >= len(thin)


def test_does_not_mutate():
    v = gauge.working()
    before = [(p.key, p.qty, round(p.poly.area)) for p in v.profiles]
    gauge.evaluate(v, 0.0)
    assert [(p.key, p.qty, round(p.poly.area)) for p in v.profiles] == before
