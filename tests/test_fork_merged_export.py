"""The merged Fork release gate and its purchasing assumptions."""
from decimal import Decimal

import pytest

from spiderpig import fork_merged_export as export
from spiderpig.fork_thin import Check

pytestmark = pytest.mark.construction


def test_gate_rejects_absent_load_cases_and_bad_values(monkeypatch):
    work = Check("tenon", "bearing", "work", 5, 15)
    jam = Check("tenon", "bearing", "jam", 10, 14)
    assert not export.screen([work, jam])
    assert export.screen([work])
    assert export.screen([jam])
    for demand in (10.00001, float("nan"), -1):
        bad = Check("pin", "bending", "jam", demand, 14)
        assert export.screen([work, jam, bad])
    monkeypatch.setattr(export, "write", lambda _: {"faults": ["jam failure"]})
    assert export.main([]) != 0


def test_cost_counts_all_packs_and_prices_the_longer_path():
    skus, pieces, total = export.basket(export.DOCS / "hardware.csv")
    assert skus > 0
    assert pieces >= skus
    base = export.prices(30.5, total)
    assert base["scaled_wood_usd"] == [100, 145]
    assert base["scaled_total_usd"][-1] == base["fixed_145_total_usd"]
    assert export.prices(61, total)["scaled_wood_usd"] == [166.67, 241.67]
    ceiling = Decimal(str(base["wood_ceiling_usd"]))
    assert (ceiling + total) * export.TAX <= 300 < (ceiling + total + export.CENT) * export.TAX
