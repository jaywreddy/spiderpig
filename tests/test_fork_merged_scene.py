"""The merged Fork scene: every piece once, at its place, nothing sharing volume."""
from __future__ import annotations

import json
from collections import Counter

import numpy as np
import pytest

from spiderpig import fork_merged_scene as S
from spiderpig import fork_merged_scene_pack as pk
from spiderpig import fork_merged_scene_parts as sp

pytestmark = pytest.mark.construction


@pytest.fixture(scope="module")
def scene():
    return S.build()


@pytest.fixture(scope="module")
def variant(scene):
    return scene.variant


@pytest.fixture(scope="module")
def framed(scene):
    return S.frames_for(scene)


def test_every_cut_piece_once(scene, variant):
    want = Counter({p.key: p.qty for p in variant.profiles})
    got = Counter(s.key for s in scene.wood)
    assert got == want
    ids = [s.id for s in scene.solids]
    assert len(ids) == len(set(ids))
    assert all(s.placed for s in scene.wood), [s.id for s in scene.wood if not s.placed]


def test_hardware_is_the_basket(scene):
    got = Counter(s.item for s in scene.hardware)
    assert got == Counter(sp.basket())


def test_pockets_are_cut(scene, variant):
    for key, pockets in (variant.pockets or {}).items():
        if not pockets:
            continue
        for s in (w for w in scene.wood if w.key == key):
            assert len(s.prisms) >= 2, s.id
            depth = max(q.depth for q in pockets)
            assert any(abs((p.hi - p.lo) - depth) < 1e-6 for p in s.prisms), s.id


def test_meshes(scene):
    for s in scene.solids:
        v, f = s.own_mesh()
        assert len(v), s.id
        assert len(f), s.id
        assert f.max() < len(v), s.id
        assert np.isfinite(v).all(), s.id


def test_rigid_places(scene):
    for s in scene.solids:
        r = s.place[:3, :3]
        assert np.allclose(r @ r.T, np.eye(3), atol=1e-9), s.id
        assert np.linalg.det(r) > 0, s.id


def test_drive_blocks_clear_at_hero(scene):
    """The two routed blocks, their pins, clamps, nuts and the screw share no volume."""
    b = sp.bodies(sp.tilt_index(S.HERO))
    near = [s for s in scene.solids if s.placed and s.prisms and s.body in ("nut", "shaft")]
    assert len(near) > 20
    assert pk.clashes([(s, b[s.body]) for s in near]) == []


@pytest.mark.slow
def test_export(scene, framed, tmp_path):
    frames, anim, info = framed
    meta = S.metrics(scene, frames, info["pack"], info["table"])
    data = json.loads(json.dumps(S.export(scene, frames, anim, meta, {})))
    assert [s["name"] for s in data["steps"]] == S.NAMES
    assert data["steps"][S.NAMES.index("hero")]["tilt_deg"] == 16
    for p in data["parts"]:
        assert len(p["frames"]) == len(S.NAMES)
        for fr in p["frames"]:
            assert abs(np.linalg.norm(fr[3:7]) - 1) < 1e-5
        for k, seq in p.get("sweep", {}).items():
            assert len(seq) == len(S.SWEEP), (p["id"], k)
    kit = S.NAMES.index("kit")
    shown = {p["id"] for p in data["parts"] if p["frames"][kit][7]}
    assert {s.id for s in scene.wood} <= shown
    assert {s.id for s in scene.hardware} <= shown
    drive = S.NAMES.index("drive")
    assert {p["key"] for p in data["parts"]
            if p["group"] == "guard" and p["frames"][drive][7]} == {"shoe"}
    # the bundle: as measured, every packed piece inside the box
    lo = np.array(data["steps"][S.NAMES.index("packed")]["bounds"]["min"])
    assert lo[1] == pytest.approx(0.0, abs=0.05)
    assert meta["packed_litres"] > 0
    rep = S.check(scene, frames)
    assert all(f"step{i}" in rep for i in range(1, 12))
    for name, clashes in rep.items():
        assert not clashes, name


@pytest.mark.slow
def test_setup_order(scene, framed):
    """The drive half stands first; the plain half lies down until the landing bridge is on
    the drive side; step4 stands both halves apart on their own runners (the balance frame);
    nothing floats or shares volume on the way; steps 4-11 zoom on what they change."""
    frames, anim, _info = framed
    lvl = S.assembled(scene, S.LEVEL, bottle=False, pins_in=True)
    plain = [s for s in scene.wood if s.group == "plain"]
    drive = [s for s in scene.wood if s.group == "drive"]
    landing = [s for s in scene.wood if S.half(s) == "landing"]

    def at(n, s):
        return frames[f"step{n}"][s.id]

    def same(a, b):
        return a is not None and b is not None and np.allclose(a, b, atol=1e-6)

    for n in range(1, 12):
        assert all(same(at(n, s), lvl[s.id]) for s in drive), n
    in_ten = sp.mat4(None, (0.0, 0.0, -10.0))
    for n in (1, 2, 3):
        assert not any(same(at(n, s), lvl[s.id]) for s in plain), n
    assert not any(same(at(2, s), lvl[s.id]) for s in landing)
    assert all(same(at(3, s), lvl[s.id]) for s in landing)
    for n in (4, 5, 6):
        assert all(same(at(n, s), in_ten @ lvl[s.id]) for s in plain), n
    assert all(same(at(7, s), lvl[s.id]) for s in plain)
    # nothing left in the air once the drive half is out: the plain half lies on the table
    for n in (1, 2):
        v = np.vstack([sp.apply(s.own_mesh()[0], at(n, s) @ s.place) for s in plain])
        assert v[:, 1].min() == pytest.approx(0.0, abs=0.05), n
    data = S.export(scene, frames, anim, {}, {})
    radius = {st["name"]: st["camera"]["radius"] for st in data["steps"]}
    for n in range(4, 12):
        assert S.FOCUS_MIN_R <= radius[f"step{n}"] < 0.75 * radius["step3"], n


@pytest.mark.slow
def test_indexed_wheel_and_flat_pawl_tip_share_the_same_frame(scene):
    """Check the placed wheel, including its sketch axes, throughout the swing."""
    from shapely import box
    from shapely.affinity import affine_transform

    from spiderpig import fork_merged_drive as drive

    wheel = next(p for p in scene.wood if p.key == "drive-wheel")
    knob = next(p for p in scene.wood if p.key == "spinner-knob")
    spin, _, _ = scene.wheel
    assert knob.place[1:3, 3] == pytest.approx(spin, abs=0.01)
    assert np.linalg.norm(spin) == pytest.approx(drive.SPINNER_R, abs=0.01)
    radius = drive.PAWL["d"] / 2
    tip = np.array([[*drive.pawl_point(), drive.pawl()["tip_z"]]])
    for angle in range(-50, 31):
        bodies = sp.bodies(sp.tilt_index(angle), S.phase(scene, angle))
        to_shaft = np.linalg.inv(bodies["shaft"])
        transform = to_shaft @ bodies["screw"] @ wheel.place
        # The sketch is perpendicular to the shaft. Project both parts onto its yz plane.
        assert np.allclose(transform[0, :2], 0)
        profile = affine_transform(wheel.prisms[0].poly,
                                   [*transform[1, :2], *transform[2, :2], *transform[1:3, 3]])
        _, y, z = sp.apply(tip, to_shaft)[0]
        pawl = box(y - radius, z, y + radius, z + 2 * radius)
        assert profile.distance(pawl) > 0.5, angle
