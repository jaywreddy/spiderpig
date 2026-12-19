"""Fork fold fuse: the sheared-pin axial disconnect at N and the hold study."""
from __future__ import annotations

import copy
import json
import math

import numpy as np
import pytest

from spiderpig import fork_fold_fuse as ff
from spiderpig import fork_thin as th

pytestmark = pytest.mark.construction
slow = pytest.mark.slow          # these build the merged variant (a few seconds each)


def test_band_sits_in_the_window_and_only_the_selected_option_does():
    lo, hi = ff.band()
    assert ff.FLOOR <= lo < hi <= ff.CAP
    assert lo / th.F_CASE["work"] >= 1.4
    rows = {r["key"]: r for r in ff.compare()}
    assert [k for k, r in rows.items() if r["in_window"]] == [ff.SELECTED]
    assert rows["nylon"]["ratio"] > 2.0          # makers disagree 2:1 before moisture
    assert rows["ply"]["ratio"] > rows[ff.SELECTED]["ratio"]


def test_pins_balance_so_no_face_friction_shares_the_screw_force():
    b = ff.balance(1000.0)
    assert b["P_out"] == pytest.approx(500.0)
    assert b["P_in"] == pytest.approx(500.0)
    assert b["M_z"] == pytest.approx(0.0, abs=1e-9)
    assert b["M_y"] == pytest.approx(0.0, abs=1e-9)
    pins = ff.pins()
    assert pins["out"]["plane"] > th.SCREW_Z > pins["in"]["plane"]


def test_placements_put_the_flipped_bushings_antisymmetric():
    """The second cartridge ply and the inner cover are the same parts flipped about s:
    their bushing holes must land at y' -E_PIN on the inner plane."""
    pl = ff.placements()
    hole = np.array([ff.S_PIN, ff.E_PIN, 0.0, 1.0])
    seen = {}
    for key in ("fold-cartridge", "fold-cover"):
        for _ax, lo, hi, body, _g, pre in pl[key]:
            assert body == "nut"
            y = (pre @ hole)[1]
            z = sorted((pre[2, 2] * lo, pre[2, 2] * hi))
            seen.setdefault(key, []).append((round(y, 3), round(z[0], 2), round(z[1], 2)))
    assert sorted(seen["fold-cartridge"]) == [(-ff.E_PIN, -ff.T, 0.0), (ff.E_PIN, 0.0, ff.T)]
    cov = sorted(seen["fold-cover"])
    assert cov[0][0] == -ff.E_PIN
    assert cov[0][2] == -ff.T - ff.GAP
    assert cov[1][0] == ff.E_PIN
    assert cov[1][1] == ff.T + ff.GAP


def test_cartridge_and_u_never_share_a_z_range():
    """The released cartridge cannot bear on the covers whatever it does."""
    ci, co = ff.z_world("cover_in"), ff.z_world("cover_out")
    lo, hi = ff.z_world("cart_in")[0], ff.z_world("cart_out")[1]
    assert ci[1] < lo
    assert hi < co[0]
    assert ff.Z_BELL["cheek"][1] < ci[0]
    assert co[1] < ff.Z_BELL["outer_bell"][0]


def test_parts_obey_router_rules_and_fit():
    assert ff.fabrication_faults() == {}
    assert ff.fit_faults() == []
    ft = ff.fit()
    assert ft["fender_covers_pin_head"]
    assert ft["spares_captive"]
    assert ft["pin_retreat_before_keeper_mm"] < ft["pin_in_cartridge_bushing_mm"] - 3.0
    assert {p.qty for p in ff.profiles()} == {2}


def test_axial_bridge_fails_at_fold_rolling_rating():
    cks = ff.checks()
    assert {c.case for c in cks} == {"jam", "work"}
    bad = [(c.part, c.check, c.case, round(c.sf, 2)) for c in cks if c.sf < 1.4]
    assert [(part, case) for part, _, case, _ in bad] == [("Fold bridge", "jam")]
    assert 1.2 < bad[0][3] < 1.3
    assert all(math.isfinite(c.sf) for c in cks)


def test_quick_report_records_bridge_failure():
    rep = ff.report(slow=False)
    json.dumps(rep, default=float)
    assert len(rep["faults"]) == 1
    assert "Fold bridge" in rep["faults"][0]
    md = ff.render(rep)
    assert "Recoil unknown" in md
    assert "First-batch protocol" in md
    assert "Interface notes" in md


def test_hardware_removes_the_old_fuse_and_swivel():
    add, remove = ff.hardware()
    gone = " ".join(h["item"] for h in remove)
    assert "fuse-washer" in gone
    assert "swivel-plate" in gone
    pins = next(h for h in add if h["item"].startswith("MS20470AD2"))
    assert pins["qty"] == 2 + ff.SPARES


@slow
def test_swivel_clears_the_sweep():
    gaps = ff.sweep(step=8)
    assert min(g for g, _ in gaps.values()) >= 3.0


@slow
def test_drop_lands_frame_side_and_the_free_cartridge_stays_clear():
    d = ff.drop(step_deg=1.0, idx=[0, 40, 80])
    for _deg, _what, body, dn, _lift in d.values():
        assert body not in ff.TRAY_SIDE
        assert dn >= 12.0
    assert min(ff.after_drop(d).values()) >= 3.0


@slow
def test_hold_study_gravity_one_way_and_drag_infeasible():
    hs = ff.hold_study()
    assert not hs["gravity_reverses"]
    assert hs["least_gravity_Nm"] > 1.0
    assert not hs["symmetric_drag_feasible"]
    assert hs["hold_needed_Nm"] > hs["drag_room_raise_Nm"]
    assert hs["trip_low_over_gravity"] >= 1.4


@slow
def test_apply_swaps_the_parts_in_a_merged_variant():
    from spiderpig import fork_merged as m
    v = ff.apply(copy.deepcopy(ff._merged()[1]))
    keys = {p.key for p in v.profiles}
    assert not keys & set(ff.DROPPED)
    assert {"fold-cartridge", "fold-cover", "fold-bridge"} <= keys
    placed = {k for k, *_ in m.pieces(v)}
    assert {"fold-cartridge", "fold-cover", "fold-bridge"} <= placed
    n = len(v.profiles)
    ff.apply(v)
    assert len(v.profiles) == n
