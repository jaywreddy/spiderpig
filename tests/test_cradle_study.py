"""``cradle_study --acrylic``: solid clear acrylic frames for cradle B."""

from __future__ import annotations

import math
from copy import copy

import pytest

from spiderpig import cradle_study as study
from spiderpig.config import BuildConfig
from spiderpig.hardware import catalog
from spiderpig.materials import sheet
from tests import cache


@pytest.fixture
def own_catalog(monkeypatch):
    """Trial sheets registered in a copy of the catalog, dropped after the test."""
    monkeypatch.setattr(catalog, "CATALOG", copy(catalog.CATALOG))


def _doc(buckling: dict, outer: tuple, inner: tuple, spigot: dict) -> tuple[dict, dict]:
    rows = [{"joint": f"frame:{name}", "walk": {"safety": w}, "jam": {"safety": j}}
            for name, (w, j) in (("outer", outer), ("inner", inner))]
    return {"rated": rows, "stiffness": {"sway_mm": 3.0, "elastic_mm": 0.37},
            "buckling": {k: {"factor": v} for k, v in buckling.items()}}, {
                k: {"diameter_mm": v} for k, v in spigot.items()}


def test_acrylic_screen_drops_figures_past_buckling_or_at_a_zero_factor():
    ok = study.acrylic_screen(*_doc({"walk": 17.0, "jam": 1.77}, (0.71, 1.35), (0.69, 0.92),
                                   {"walk": 24.0, "jam": 30.0}))
    assert ok["walk"] == {"buckling": 17.0, "stable": True, "outer": 0.71, "inner": 0.69,
                          "insert_mm": 24.0}
    assert ok["jam"]["stable"]
    assert ok["jam"]["insert_mm"] == 30.0
    # The jam past its critical load; the walk with a factor rounded to nothing.
    bad = study.acrylic_screen(*_doc({"walk": 5.0, "jam": 0.77}, (0.0, 0.08), (0.5, 0.12),
                                    {"walk": 43.0, "jam": 334.0}))
    for tag in study.CASES:
        assert not bad[tag]["stable"]
        assert bad[tag]["outer"] is bad[tag]["inner"] is bad[tag]["insert_mm"] is None
    assert bad["jam"]["buckling"] == 0.77
    assert "--" in study.acrylic_line({"mm": 9.525, "stiffness": 1.0, **bad})
    # Exactly critical is not stable either.
    edge = study.acrylic_screen(*_doc({"walk": 1.0, "jam": 2.0}, (1, 1), (1, 1), {}))
    assert not edge["walk"]["stable"]
    assert edge["jam"]["stable"]
    assert edge["jam"]["insert_mm"] is None
    assert "  --/ n/a" in study.acrylic_line({"mm": 9.525, "stiffness": 1.0, **edge})


@pytest.mark.usefixtures("own_catalog")
def test_a_soft_trial_sheet_halves_only_its_moduli():
    plain = sheet(study.trial_sheet("Clear Acrylic", 12.7))
    soft = sheet(study.trial_sheet("Clear Acrylic", 12.7, 0.5))
    assert soft.key != plain.key
    assert soft.thickness == plain.thickness
    assert soft.modulus_gpa == plain.modulus_gpa / 2
    assert soft.shear_gpa == plain.shear_gpa / 2
    assert (soft.yield_mpa, soft.sustained_mpa, soft.bearing_mpa) == (
        plain.yield_mpa, plain.sustained_mpa, plain.bearing_mpa)
    for bad in (0, -1, math.inf, math.nan):
        with pytest.raises(ValueError, match="stiffness"):
            study.trial_sheet("Clear Acrylic", 12.7, bad)
        with pytest.raises(ValueError, match="thickness"):
            study.trial_sheet("Clear Acrylic", bad)
    assert 12.7 in study.ACRYLIC_MM
    assert 19.05 in study.ACRYLIC_MM


@pytest.mark.slow
@pytest.mark.usefixtures("own_catalog")
def test_solid_acrylic_frames_screen_against_the_probe():
    """12.7 mm: the probe's figures (``rate`` worst of one crank sense, 16 mm bores); 9.525 mm
    buckles at the jam; softer sheets sway more and buckle sooner, strength unchanged."""
    cfg = BuildConfig(linkage="decanter_rcm")
    base = study.study.drawn(cfg, mech=cache.cached_product(cfg, 1.0))
    solid = study.acrylic_trial(base, 12.7)
    assert solid["walk"]["stable"]
    assert solid["jam"]["stable"]
    assert solid["walk"]["o2_net"] == pytest.approx(0.39, abs=0.01)
    assert solid["jam"]["o2_net"] == pytest.approx(0.50, abs=0.01)
    assert (solid["walk"]["outer"], solid["jam"]["outer"]) == pytest.approx((0.71, 1.35), abs=0.02)
    assert (solid["walk"]["inner"], solid["jam"]["inner"]) == pytest.approx((0.69, 0.92), abs=0.02)
    assert solid["jam"]["buckling"] == pytest.approx(1.77, abs=0.02)
    assert solid["sway_mm"] == pytest.approx(4.05, abs=0.05)
    assert solid["walk"]["insert_mm"] == pytest.approx(29.78, abs=0.1)
    assert solid["jam"]["insert_mm"] == pytest.approx(33.49, abs=0.1)
    thin = study.acrylic_trial(base, 9.525)
    assert thin["jam"]["buckling"] < 1
    assert thin["jam"]["insert_mm"] is thin["jam"]["o2_net"] is None
    assert thin["walk"]["stable"]
    soft = study.acrylic_trial(base, 12.7, study.SOFT_FACTOR)
    assert soft["sway_mm"] > solid["sway_mm"]
    assert soft["jam"]["buckling"] < solid["jam"]["buckling"]


def test_pivot_strip_sensitivity_checks_the_bore_at_the_reported_root():
    end = {"member": "O2-D1 at D1 (out of the plate, with its in-plane stress)",
           "at_mm": 50.9, "width_mm": 24.0, "axial_n": -402.1,
           "inplane_nm": 6.91, "moment_nm": 0.36, "twist_nm": 0.45}
    member = {"member": "O2-D1", "length_mm": 50.9}
    assert study._o2_net([member, end], 19.05, 5.0) == pytest.approx(0.57, abs=0.01)
    assert study._o2_net([member, {**end, "at_mm": 20.0}], 19.05, 5.0) is None
