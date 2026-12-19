"""Fork fold: a radial detent torque limiter in the handwheel (an alternative hub, checked only).

Concept (the owner's second hub option): a ply **hub core**, hex-keyed over the rod's outer
keyed nut like the merged wheel, carries ``N`` radial through-slots. In each a stock
stainless dowel pin (1/4 x 1/2 in, axis along the screw) is pushed outward by a small
compression spring into a V notch on the bore of a 12 mm ply **ring**, the part the user
grips (the merged wheel's rim, its ten pawl notches and spinner, moved outward). A ply
**cover** bolted to the core overlaps the ring's bore to keep ring, dowels and springs in,
a 1/2 x 3 in fender washer does the same on the inner face. Over the trip torque the
notch flanks cam the dowels in and the ring ratchets round the hub. With free pin travel,
the screw sees no more
than the trip torque however hard the hand pulls.

What is computed (no viewer, no export): the wedge torque of a dowel on a flank with flank
and slot friction (`trip_torque`), its peak over the climb with the spring's rise, the
static breakaway, the spread over spring tolerances and friction states (greased, dry,
humid, sticking), the dynamic overshoot of a spun wheel into a stop, the screw force the
band admits at the target effective radius and at the merged drive's dry and oiled corners
(`fork_merged_drive.torque_per_n`, the collar included) against the 496 N screen and the
1.50 kN jam, the ply contact and wear, the tray hold after a trip, parts and cost.

The headline (see `report()` and build/fork/fold/detent.md): the mechanism sizes and the
band can be met **only** if the screw's installed effective radius is held to 1.40-1.84 mm
per N and the detent's own friction is held greased; at the merged corners (1.04-2.51 mm)
the proposed trip band fails the 496 N screen at the dry corner and a greased detent can exceed
the limit
at the low one.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, replace

from spiderpig import fork_merged_drive as drive

# ---- targets -------------------------------------------------------------------------------
TRIP_BAND = (1.10, 1.34)        # N m, installed dynamic trip at the wheel
EFFECTIVE = (1.40, 1.84)        # mm of wheel torque per N of screw force (N m / kN)
SCREEN = 496.0                  # N, must never trip
WORK = 415.0                    # N
JAM = 1500.0                    # N, the structure's design jam
JAM_SF = 1.4                    # the ledger's minimum factor
PLY_BEARING = 40.0              # MPa, PLASTIC_RATING bearing (short term)

# ---- friction states (flank mu, slot mu): steel dowel on birch ply edge -------------------
# Recalled handbook ranges, not measured: steel on dry hardwood 0.25-0.45 kinetic, static
# about 1.2x; waxed or greased 0.10-0.18; a damp or fuzzed edge 0.45-0.6. HOLD: measure.
FRICTION = {
    "greased": (0.12, 0.12),
    "greased_worst": (0.18, 0.18),
    "dry": (0.30, 0.30),
    "dry_worst": (0.45, 0.45),
    "humid_fuzzed": (0.55, 0.55),
}
STATIC_OVER_KINETIC = 1.2


@dataclass(frozen=True)
class Detent:
    n: int = 3                  # dowels at 120 deg
    r_bore: float = 30.0        # mm, ring bore = hub core radius (notch base)
    depth: float = 2.0          # mm, notch depth = dowel climb
    ramp: float = 30.0          # deg, flank normal from radial (0 flat, 90 a radial wall)
    dowel_d: float = 6.35       # 1/4 in stainless dowel pin
    dowel_l: float = 12.7       # 1/2 in
    slot_w: float = 6.5         # router minimum, 0.15 mm clearance
    hex_corner: float = 19.55 / math.sqrt(3)   # keyed nut pocket corner radius
    web_min: float = 5.0        # router rule
    k: float = 1.6              # N/mm spring rate (nominal)
    preload: float = 12.4       # N at the notch floor (nominal)
    k_tol: float = 0.10         # +-10 % rate
    free_tol: float = 0.4       # +-mm free length
    ring_out: float = 41.5      # the merged wheel's rim
    ply_t: float = 12.0
    notches: int = 12           # ring detent positions (30 deg per click)

    @property
    def r_contact(self) -> float:
        """Radius of the dowel-flank contact, mid-climb."""
        return self.r_bore + self.depth / 2

    def spring_space(self) -> dict:
        """The slot from the hex web to the dowel: room for the spring at rest and tripped."""
        floor = self.hex_corner + self.web_min
        dowel_in = self.r_bore + self.depth - self.dowel_d     # inner edge at rest
        return {"slot_floor_r": floor, "installed_len": dowel_in - floor,
                "tripped_len": dowel_in - self.depth - floor}


def wedge(ramp_deg: float, mu_flank: float, mu_slot: float) -> float:
    """Tangential force at the contact per N of spring force, or inf if it locks.

    Ring flank normal at ``ramp`` from radial; the dowel slides inward in its slot, pressed
    sideways on the slot wall by the tangential component (slot friction resists it)."""
    a = math.radians(ramp_deg)
    tang = math.sin(a) + mu_flank * math.cos(a)
    drive_in = math.cos(a) - mu_flank * math.sin(a) - mu_slot * tang
    return math.inf if drive_in <= 0 else tang / drive_in


def trip_torque(d: Detent, mu_flank: float, mu_slot: float, *, k=None, preload=None,
                static=False) -> float:
    """N m to ratchet: kinetic peak at the top of the climb (spring at preload + k h), or
    the static breakaway at the floor (preload only, static mu)."""
    k = d.k if k is None else k
    p = d.preload if preload is None else preload
    if static:
        g = wedge(d.ramp, mu_flank * STATIC_OVER_KINETIC, mu_slot * STATIC_OVER_KINETIC)
        f, r = p, d.r_bore + d.depth - d.dowel_d / 2 + d.dowel_d / 2 * math.cos(
            math.radians(d.ramp))
    else:
        g = wedge(d.ramp, mu_flank, mu_slot)
        f, r = p + k * d.depth, d.r_bore + d.dowel_d / 2 * (math.cos(math.radians(d.ramp)) - 1)
    return d.n * f * g * r / 1000


def trip(d: Detent, mu=(0.12, 0.12), **kw) -> float:
    """The installed trip: the larger of breakaway and kinetic peak."""
    return max(trip_torque(d, *mu, **kw), trip_torque(d, *mu, static=True, **kw))


def spring_corners(d: Detent):
    """Preload/rate corners from the rate and free-length tolerances."""
    x0 = d.preload / d.k
    for kf in (1 - d.k_tol, 1 + d.k_tol):
        for dx in (-d.free_tol, d.free_tol):
            k = d.k * kf
            yield k, k * (x0 + dx)


def spread(d: Detent, state="greased") -> tuple[float, float]:
    lo, hi = FRICTION[state][0], FRICTION[state + "_worst"][0] if state + "_worst" in FRICTION \
        else FRICTION[state][0]
    ts = [trip(d, (m, m), k=k, preload=p) for m in (lo, hi) for k, p in spring_corners(d)]
    return min(ts), max(ts)


def tune(d: Detent, mu=(0.15, 0.15), target=None) -> Detent:
    """Set the preload so the nominal spring at ``mu`` trips mid-band (the shop's adjustment
    is the spring choice; the design point is greased mid-range)."""
    target = sum(TRIP_BAND) / 2 if target is None else target
    p = d.preload
    for _ in range(30):                      # trip is near-affine in preload
        p *= target / trip(replace(d, preload=p), mu)
    return replace(d, preload=p)


def force_band(trips, radii) -> dict:
    """Screw force at trip over every trip and effective-radius corner (mm per N)."""
    fs = [t / (r / 1000) for t in trips for r in radii]
    return {"min_N": min(fs), "max_N": max(fs)}


def merged_corners() -> dict:
    """The merged drive's dry and oiled corners, thread and collar, in mm per N."""
    out = {}
    for name, (mu, collar) in drive.FRICTION.items():
        raising = drive.torque_per_n(mu, collar) * 1000
        slope = drive.LEAD / (math.pi * drive.PITCH_D)
        fr = mu / math.cos(math.pi / 6)
        lowering = drive.PITCH_D / 2 * (fr - slope) / (1 + fr * slope) + collar
        out[name] = {"raise_mm": raising, "lower_mm": lowering}
    return out


def back_drive_max(force: float) -> float:
    """Worst back-driving torque at the wheel with zero friction (vibration), N m."""
    return force * drive.PITCH_D / 2 * drive.LEAD / (math.pi * drive.PITCH_D) / 1000


def dynamic_overshoot(omega=2 * math.pi * 3, k_axial=2000.0) -> dict:
    """A wheel spun into a stop: only the hub side's inertia passes the detent. Torsional
    stiffness of the screw path from an assumed axial structure stiffness (N/mm)."""
    rho = 680e-9                                     # kg/mm^3 birch ply
    hub_r, t = 36.0, 24.0                            # core + cover
    m_hub = rho * math.pi * hub_r ** 2 * t
    j_hub = 0.5 * m_hub * (hub_r / 1000) ** 2
    j_rod = 0.5 * 0.30 * (6.35e-3) ** 2 + 4 * 0.017 * (9e-3) ** 2  # rod + nuts
    j = j_hub + j_rod
    k_t = k_axial * 1000 * (drive.LEAD / 1000 / (2 * math.pi)) ** 2
    dt = omega * math.sqrt(j * k_t)
    return {"J_kgm2": j, "k_t_Nm_per_rad": k_t, "omega_rad_s": omega, "overshoot_Nm": dt}


def contact(d: Detent, t_trip: float) -> dict:
    """Dowel on the ply flank: normal force per dowel and its projected bearing stress."""
    a = math.radians(d.ramp)
    tang = t_trip * 1000 / d.r_contact / d.n
    normal = tang / (math.sin(a) + 0.12 * math.cos(a))
    stress = normal / (d.dowel_d * min(d.dowel_l, d.ply_t))
    # Line-contact Hertz with the ply's elastic modulus across the edge (about 0.5 GPa
    # bearing-crush modulus on an edge, recalled), steel rigid.
    e_ply = 500.0
    b = math.sqrt(4 * normal / min(d.dowel_l, d.ply_t) * (d.dowel_d / 2) / (math.pi * e_ply))
    peak = 2 * normal / min(d.dowel_l, d.ply_t) / (math.pi * b)
    return {"normal_N": normal, "projected_MPa": stress, "hertz_peak_MPa": peak,
            "half_width_mm": b, "sf_projected": PLY_BEARING / stress,
            "sf_hertz": PLY_BEARING / peak}


def faults(d: Detent) -> list[str]:
    out = []
    s = d.spring_space()
    if s["tripped_len"] < 5.0:
        out.append(f"spring tripped length {s['tripped_len']:.2f} mm under a 5 mm solid height")
    if d.slot_w < 6.5 or d.slot_w - d.dowel_d > 0.3:
        out.append("slot width outside the router rule or too loose for the dowel")
    if d.ring_out - d.r_bore - d.depth < d.web_min:
        out.append("ring wall under 5 mm behind the notch")
    if math.isinf(wedge(d.ramp, *FRICTION["humid_fuzzed"])):
        out.append("the flank locks at the humid friction: no trip at all")
    return out


def report(d: Detent | None = None) -> dict:
    d = tune(d or Detent())
    states = {}
    for s, mu in FRICTION.items():
        ts = [trip(d, mu, k=k, preload=p) for k, p in spring_corners(d)]
        states[s] = {"mu": mu, "trip_min": min(ts), "trip_max": max(ts),
                     "kinetic_nom": trip_torque(d, *mu),
                     "static_nom": trip_torque(d, *mu, static=True)}
    greased = [states["greased"]["trip_min"], states["greased_worst"]["trip_max"]]
    dyn = dynamic_overshoot()
    corners = merged_corners()
    lo_r, hi_r = corners["low"]["raise_mm"], corners["high"]["raise_mm"]
    target = force_band(TRIP_BAND, EFFECTIVE)
    target_dyn = force_band((TRIP_BAND[0], TRIP_BAND[1] + dyn["overshoot_Nm"]), EFFECTIVE)
    merged = force_band(TRIP_BAND, (lo_r, hi_r))
    # Needed band at the merged corners: pass the screen at the high corner, cap the jam
    # at the low corner.
    need_lo = SCREEN * hi_r / 1000
    need_hi = JAM * lo_r / 1000
    return {
        "detent": d.__dict__ | {"r_contact": d.r_contact},
        "spring_space": d.spring_space(),
        "faults": faults(d),
        "states": states,
        "greased_band_Nm": greased,
        "greased_in_band": TRIP_BAND[0] <= greased[0] and greased[1] <= TRIP_BAND[1],
        "dynamic": dyn,
        "target_force": target,
        "target_force_dynamic": target_dyn,
        "target_screen_ok": target["min_N"] > SCREEN,
        "target_jam_sf": JAM_SF * JAM / target_dyn["max_N"],
        "merged_corners_mm": corners,
        "merged_force": merged,
        "merged_screen_ok": merged["min_N"] > SCREEN,
        "merged_needed_band_Nm": (need_lo, need_hi),
        "merged_feasible": need_lo < need_hi,
        "contact_greased": contact(d, states["greased_worst"]["trip_max"]),
        "contact_hand_8Nm": contact(d, drive.HAND_ON_PAWL),
        "hold": {"back_drive_496_Nm": back_drive_max(SCREEN),
                 "back_drive_jam_Nm": back_drive_max(JAM),
                 "under_trip": back_drive_max(JAM) < TRIP_BAND[0],
                 "self_locking_low": corners["low"]["lower_mm"] > 0},
        "clicks_per_rev": d.notches,
        "wear_slide_mm_per_click_per_dowel": 2 * d.depth / math.sin(math.radians(d.ramp)),
    }


def main() -> int:
    print(json.dumps(report(), indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
