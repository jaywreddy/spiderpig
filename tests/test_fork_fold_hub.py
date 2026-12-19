"""The shear-pin handwheel hub: router rules, the release band, the scene hooks."""
from types import SimpleNamespace

import numpy as np
import pytest
from shapely import Polygon

from spiderpig import fork_fold_hub as hub
from spiderpig import fork_merged_scene_parts as sp
from spiderpig import fork_thin as th

pytestmark = pytest.mark.no_fabricate


def test_router_rules_and_spinner_smallest():
    for poly in (hub.disc(), hub.free_wheel()):
        assert hub._wall(poly) >= hub.ROUTER["wall"]
    holes = sorted((Polygon(r) for r in hub.free_wheel().interiors), key=lambda h: h.area)
    assert holes[0].centroid.distance(hub._spinner().centroid) < 0.1
    assert max(np.hypot(*np.asarray(hub.disc().exterior.coords).T)) <= hub.R + 1e-6


def test_cap_and_no_nuisance_trip():
    assert hub.BAND[1] / hub.K[0] * 1000 <= hub.CAP
    assert hub.BAND[0] / hub.K[1] * 1000 >= hub.SCREEN


def test_trimmer_line_rejected_ptfe_reachable():
    assert hub.single_pin_min("trimmer065") > hub.BAND[1]
    lo, hi = hub.torque(hub.pattern_for(sum(hub.pin_force()) / 2))
    assert lo < hub.BAND[1]
    assert hi > hub.BAND[0]


def test_accept_tight_lot_and_reject_loose():
    w = hub.lot_window()
    assert w is not None
    mid = sum(w) / 2
    ok, _ = hub.accept([mid - 0.005, mid, mid + 0.005, mid - 0.002, mid + 0.003])
    bad, _ = hub.accept([mid - 0.05, mid, mid + 0.05, mid, mid + 0.02])
    assert ok
    assert not bad
    with pytest.raises(ValueError, match="screen"):
        hub.accept([mid] * 3)


def test_stack_order():
    assert hub.DISC_S[1] < hub.WHEEL_S[0] < hub.BEAR_S[0] < hub.BEAR_S[1] <= hub.WHEEL_S[1]
    assert hub.SHIM1_S[0] == hub.SAE_S[1]
    assert hub.NUT_S[0] == hub.SHIM2_S[1]


def test_apply_and_update():
    old = th.Profile("drive-wheel", "w", Polygon(), 1)
    v = SimpleNamespace(profiles=[old], place={})
    hub.apply(v)
    hub.apply(v)
    assert [p.key for p in v.profiles] == ["drive-wheel", "hub-disc"]
    assert v.place["drive-wheel"](v)[0][1:3] == hub.WHEEL_S
    spin = sp.Solid("h:x#1", "s", "s", "hardware", "x", "drive", "screw", "steel", "zinc",
                    "drive", [], np.eye(4), item="x", where="handwheel spinner")
    model = SimpleNamespace(hardware=[spin])
    hub.update(v, model, pattern=(1, 1))
    assert spin.place[0, 3] == pytest.approx(hub.SHIFT)
    items = {s.item for s in model.hardware}
    assert items >= set(hub.ITEMS.values())
    assert {r["item"] for r in hub.supplies()} >= set(hub.ITEMS.values())


def test_checks_rows():
    rows = hub.checks()
    assert all(isinstance(r, th.Check) for r in rows)
    sf = {r.check: r.sf for r in rows}
    assert sf["router: least web (mm)"] >= 1
