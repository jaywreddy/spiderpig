"""The flat pack keeps every non-glass mesh, moves each module rigidly and keeps modules
apart by the clearance over their axis-aligned boxes."""

from __future__ import annotations

import copy
import functools
import itertools
import json
import random
from collections import Counter

import numpy as np
import pytest

from spiderpig import cradle_forms as forms
from spiderpig import cradle_forms_pack as fp

pytestmark = pytest.mark.construction

EXISTING = ("relay", "crescent", "orbit", "pantograph", "panel")
OPEN = tuple(k for k in fp.VARIANTS if k in forms.OPTIONS)
SCHEMA = {"name", "material", "role", "vertices", "faces"}


@functools.cache
def parts(key):
    return forms.build(key).parts


@functools.cache
def packed(key):
    return fp.pack(key, parts(key))


def kept(key):
    return [p for p in parts(key) if p["role"] not in fp.GLASS]


def at(part, row):
    v = np.asarray(part["vertices"], float).reshape(-1, 3)
    if part.get("poses") is None or row is None:
        return v
    x, y, z, deg = part["poses"][row]
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return v @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (x, y, z)


def box(vs):
    v = np.vstack(vs)
    return v.min(0), v.max(0)


@pytest.mark.parametrize("key", EXISTING + OPEN)
def test_every_mesh_static_whole_and_apart(key):
    out, m = packed(key)
    src = kept(key)
    json.dumps(m)
    assert len(out) == len(src)
    assert all(p["role"] not in fp.GLASS for p in out)
    sig = [(p["name"], p["material"], p["role"], len(p["vertices"]), tuple(p["faces"]))
           for p in src]
    assert Counter(sig) == Counter((p["name"], p["material"], p["role"], len(p["vertices"]),
                                    tuple(p["faces"])) for p in out)
    for p in out:
        assert set(p) == SCHEMA
        v = np.asarray(p["vertices"]).reshape(-1, 3)
        assert np.isfinite(v).all()
        assert min(p["faces"]) >= 0
        assert max(p["faces"]) < len(v)
    lo, hi = box([np.reshape(p["vertices"], (-1, 3)) for p in out])
    assert lo[1] == pytest.approx(0, abs=1e-3)
    assert lo[0] + hi[0] == pytest.approx(0, abs=0.01)
    assert lo[2] + hi[2] == pytest.approx(0, abs=0.01)
    assert [m["packed_mm"][a] for a in "xyz"] == pytest.approx(hi - lo, abs=0.06)
    assert m["packed_l"] <= m["assembled_l"]
    # The modules partition the parts and clear each other by the clearance.
    indices = sorted(i for mod in m["modules"] for i in mod["part_indices"])
    assert indices == list(range(len(out)))
    boxes = [box([np.reshape(out[i]["vertices"], (-1, 3)) for i in mod["part_indices"]])
             for mod in m["modules"]]
    for a, b in itertools.combinations(boxes, 2):
        gap = max(np.max(b[0] - a[1]), np.max(a[0] - b[1]))
        assert gap >= m["clearance_mm"] - 1e-3
    assert m["min_gap_mm"] >= m["clearance_mm"] - 1e-3
    assert m["module_count"] == len(m["modules"])


@pytest.mark.parametrize("key", EXISTING + OPEN)
def test_modules_move_rigidly_from_a_reached_pose(key):
    out, m = packed(key)
    src = kept(key)
    rng = np.random.default_rng(0)
    for mod in m["modules"]:
        groups = [[i] for i in mod["part_indices"]] if mod["name"] == "pins" \
            else [mod["part_indices"]]
        for idx in groups:
            before = np.vstack([at(src[i], mod["storage_row"]) for i in idx])
            after = np.vstack([np.reshape(out[i]["vertices"], (-1, 3)) for i in idx])
            pick = rng.choice(len(before), size=min(len(before), 300), replace=False)
            d0 = np.linalg.norm(before[pick, None] - before[None, pick], axis=-1)
            d1 = np.linalg.norm(after[pick, None] - after[None, pick], axis=-1)
            np.testing.assert_allclose(d1, d0, atol=0.02)


@pytest.mark.parametrize("key", EXISTING)
def test_glued_tray_and_preassembled_halves(key):
    out, m = packed(key)
    names = {mod["name"]: mod for mod in m["modules"]}
    assert set(names) == {"plinth", "tray", "left-frame", "right-frame", "pins"}
    role = {mod["name"]: Counter(out[i]["role"] for i in mod["part_indices"])
            for mod in m["modules"]}
    # Links, feet and the plinth stay where they were built.
    assert role["left-frame"]["link"] + role["right-frame"]["link"] \
        == sum(p["role"] == "link" for p in out)
    assert sum(role[n]["base"] for n in ("left-frame", "right-frame")) >= 2   # the soles
    assert {out[i]["name"] for i in names["plinth"]["part_indices"]} >= {"Plinth"}
    assert role["tray"]["cradle"] == sum(p["role"] == "cradle" for p in out)
    # About 300 deep (the screw fork rides on the direct-screw trays) and under 270 high.
    assert names["tray"]["size_mm"][1] < 270
    assert 290 <= sorted(names["tray"]["size_mm"])[1] <= 460
    # The tray comes off its frames: every undone pin joins it to a frame half.
    assert len(m["undo"]) >= 2
    for u in m["undo"]:
        assert "tray" in u["joins"]
        assert set(u["joins"]) & set(fp.FRAMES)
    undone = {u["joint"] for u in m["undo"]}
    assert not undone & {"K", "J", "J2", "M", "O", "O1", "O2", "Thrust"}
    assert undone & {"Lip", "G", "X", "Y"}
    assert m["unbolt"] == [{"name": "Floor bolt", "count": 4,
                            "action": "unscrew from the plinth"}]


@pytest.mark.parametrize("key", OPEN)
def test_open_forms_split_tray_keep_side_pins(key):
    out, m = packed(key)
    names = {mod["name"]: mod for mod in m["modules"]}
    assert {"plinth", "left-frame", "right-frame", "front", "rear", "heel", "straps"} \
        <= set(names)
    assert "tray" not in names
    assert "pins" not in names
    assert names["left-frame"]["merged"] == ["rib-left"]
    assert names["right-frame"]["merged"] == ["rib-right"]
    assert m["undo"] == []
    assert {r["module"] for r in m["quick_releases"]} == {"front", "rear", "heel"}
    plinth = {out[i]["name"] for i in names["plinth"]["part_indices"]}
    assert {"Plinth", "Landing"} <= plinth
    assert m["mechanism"] == fp.VARIANTS[key]


@pytest.mark.skipif(not OPEN, reason="no open form in the builder")
def test_unpinned_ribs_and_untagged_variant():
    key = OPEN[0]
    _, m = fp.pack(key, parts(key), pinned_ribs=False)
    names = set(m["module_names"])
    assert {"rib-left", "rib-right", "pins"} <= names
    assert any(set(u["joins"]) == {"rib-left", "left-frame"} for u in m["undo"])
    bare = [{k: v for k, v in p.items() if k != "pack_group"} for p in parts(key)]
    _, m = fp.pack(key, bare)
    assert "tray" in m["module_names"]
    assert any("no pack_group" in n for n in m["notes"])


def test_input_untouched_and_bad_poses_refused():
    src = parts("relay")
    before = copy.deepcopy(src)
    fp.pack("relay", src)
    assert src == before
    broken = copy.deepcopy(src)
    moving = next(p for p in broken if p.get("poses"))
    moving["poses"] = moving["poses"][:-1]
    with pytest.raises(ValueError, match="pose rows"):
        fp.pack("relay", broken)


def test_maxrects_stays_inside_without_overlap():
    rng = random.Random(4)
    rects = [(i, rng.uniform(20, 300), rng.uniform(20, 300)) for i in range(30)]
    placed = fp._maxrects(rects, 600, 500)
    assert len(placed) > 5
    spans = []
    for rid, w, d in rects:
        if rid in placed:
            x, z, rot = placed[rid]
            a, b = (d, w) if rot else (w, d)
            assert min(x, z) >= 0
            assert x + a <= 600 + 1e-6
            assert z + b <= 500 + 1e-6
            spans.append((x, z, x + a, z + b))
    for p, q in itertools.combinations(spans, 2):
        assert p[2] <= q[0] + 1e-6 or q[2] <= p[0] + 1e-6 or p[3] <= q[1] + 1e-6 \
            or q[3] <= p[1] + 1e-6
