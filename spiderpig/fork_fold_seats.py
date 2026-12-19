"""Change bottle sizes with the sides joined. No part of this is field setup.

The plain rib runs on a free plain shank. The driven lip alone locates the
tray axially. The idle bearing gets both its plies on the outside of the
19 mm service space. Release the six seat screws on a supported, empty tray
and slide the idle rib outward. Now both 8 mm tenons can clear at once.
"""
from __future__ import annotations

import math

from shapely import LineString, Point, Polygon, box, unary_union

from spiderpig import fork_merged as merged
from spiderpig import fork_mounts as mounts
from spiderpig import fork_onetool as one
from spiderpig import fork_thin as thin

POST = (-198., -174.)
TRAVEL = 17.5
REAR_TAB = 31.
HEAD = -131. + 2.46
LENGTH = 4.5 * 25.4


def apply(v):
    """Make one continuous outer facing, preserving the lip and screw window."""
    d = v.dims["checks"]
    d["z"]["plain_post"] = POST
    d["pivots"]["plain_lip"].update(head_z=HEAD, note="24 + 19 free + 24 mm")
    # Keep both tenon roots and the contact shoulder. The narrower waist
    # feeds an unbroken double thickness from below the window to the foot.
    limit = Polygon([(-50, -10), (160, -10), (160, 90), (42, 235),
                     (42, 450), (85, 510), (85, 605), (-50, 605)])
    post = v.shapes["tower"].intersection(limit).buffer(5).buffer(-5)
    v.shapes["tower"] = post
    merged._set(v, "frame-a", "Plain tower, seat access window", thin.frame_tabs(
        post, "tower"), 1)
    facing = post.intersection(box(-50, 14, 90, 610))
    v.ply2["tower"] = merged._set(v, "frame-a-dbl", "Plain tower, continuous outer ply",
                                   facing, 1).poly
    merged._drop(v, "tower-inner")
    # Clip over the plain shank during shop fitting. Retain with a tape
    # bridge across the mouth. Removable only for a bottle-size change.
    x, y = thin.LIP_XY
    mouth = Point(x, y).buffer(7).union(box(x - 7, y - 32, x + 7, y))
    clip = Point(x, y).buffer(23).difference(mouth)
    merged._set(v, "seat-keeper", "Plain pivot service keeper", clip, 1)
    v.place["seat-keeper"] = lambda _: [("z", -171., -159., "frame", "plain", None)]
    # A single deeper V takes taller tenons, staying in the forward half
    # of the former saddle. Its line contact still needs a glass test.
    v.plies = {**v.plies, "rear_v": 1}
    v.rear_deepen = 31.
    v_shape = thin.deepen(thin.poly_of("Rear V"), v.rear_deepen)
    rear_bank = thin.lean_stations()[1]
    v.dims["rear_tab"] = REAR_TAB
    rear = one.tenoned(v_shape, rear_bank[-1][1], d={**one.DIMS, "tenon_h": REAR_TAB})
    for key in ("rib-a", "rib-b"):
        p = merged._profile(v, key)
        assert p is not None
        slots = [thin.dog_rect(u, w, thin.LEAN_DIMS["mortise_w"], REAR_TAB + .4)
                 for u, w in rear_bank]
        keep = [r for r in p.poly.interiors if not any(Polygon(r).contains(Point(u, w))
                for u, w in rear_bank)]
        raw = Polygon(p.poly.exterior, keep).difference(unary_union(slots))
        merged._set(v, key, p.part, raw, p.qty)
    rib = merged._profile(v, "rib-b")
    assert rib is not None
    v.shapes["rib"] = rib.poly
    merged._set(v, "saddle-rear-a", "Rear saddle, deep single V", rear, 1)
    merged._drop(v, "saddle-rear-b")


def service(v):
    """Clearance for both ends, with 0.2 mm per tenon and 0.5 mm lost travel."""
    tips = max(max(abs(p.poly.bounds[i]) for i in (0, 2)) for p in v.profiles
               if p.key in ("saddle-neck", "saddle-rear-a", "heel-rest"))
    inner = abs(v.dims["checks"]["z"]["plain_rib"][1])
    return {
        "gap_at_lip": abs(POST[1]) - 155.,
        "travel": TRAVEL,
        "nominal_keeper_play": abs(POST[1]) - 155. - v.t,
        "lip_clearance": abs(POST[1]) - 155. - TRAVEL - 0.5,
        "tip_clearance_each_end": (TRAVEL - 0.5) / 2 - (tips - inner) - 0.2,
        "plain_grip_margin": LENGTH - 1.25 * 25.4 - (HEAD - POST[0]),
        "beyond_insert": LENGTH - (HEAD - POST[0]) - 15 / 16 * 25.4 - 2.46 - 15.06,
    }


def checks(v, cap):
    """Screen the shorter bottle levers too, retaining the blocked-base assumption.

    Take the contact at the centre of the V for bending (zero lateral
    offset) and the lowest measured section through its apex. A jam
    against the actual bottle is a structural case only. No strength is
    assigned to the glass or to its contact patch.
    """
    rows = []
    saddle = next(p for p in v.profiles if p.key == "saddle-rear-a")
    depth = saddle.poly.intersection(LineString([(0., -250.), (0., 0.)])).length
    max_torque = abs(thin.statics("jam")["torque"]).max() * cap / thin.F_CASE["jam"]
    # The 12 mm saddle sits forward of its old centre by 6 mm. At a
    # taper take the whole load on its forward edge, another 6 mm in.
    for name, (center, _) in zip(mounts.WINE_L, thin.lean_stations()[1], strict=True):
        length = mounts._bottle(name).length
        gravity = mounts.loads(name)["rear_max_n"]
        load = gravity + max_torque / length * (length - 61.) / (center - 6. - 61.)
        rc = load / 2
        stress = 6 * rc * 131. / (v.t * depth**2)
        stress += rc * math.tan(math.radians(30)) / (v.t * depth)
        prong = (v.dims["rear_tab"] - v.dims["slot"]) / 2
        rows += [
            thin.Check("Rear saddle", f"{name} blocked base, bending plus axial, "
                       f"{depth:.2f} mm below V", "jam", float(stress), 30.),
            thin.Check("Seat tenon", f"{name} rear tenon shear at slot", "jam",
                       float(rc / (prong * v.t)), 7.),
            thin.Check("Seat tenon", f"{name} rear tenon bending at slot", "jam",
                       float(rc * 4 * 6 / (v.t * prong**2)), 30.),
            thin.Check("Seat tenon", f"{name} rear tenon in bearing", "jam",
                       float(rc / (8 * v.t)), 40.),
        ]
    return rows
