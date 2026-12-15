"""Torque limits at the nut, with the sliding collar on the loaded side.

Numbers in the acceptance window are limits for an instrumented test. They
are not claims about a particular lubricant, bag of pins or assembled hub.
"""

from __future__ import annotations

import math

from spiderpig import fork_merged_drive as screw

SLOPE = screw.LEAD / (math.pi * screw.PITCH_D)
COS = math.cos(math.pi / 6)
SELF_LOCK = SLOPE * COS
# Test K over the stroke in both directions, for both collars. Include
# instrument and dynamic uncertainty IN these limits. Units: N mm per N.
K_TEST = (1.40, 1.84)
TRIP = (1.10, 1.34)
SCREEN = 496.
CAP = 1000.
OILED_CAP = 1500.
PARASITIC = 0.04  # N m, maximum accepted starting drag in addition to load


def raising(mu, collar_mm):
    return screw.torque_per_n(mu, collar_mm) * 1000


def lowering(mu, collar_mm):
    """Positive = external torque needed to lower a supported load."""
    f = mu / COS
    return screw.PITCH_D / 2 * (f - SLOPE) / (1 + f * SLOPE) + collar_mm


def corner(mu, collar_mm):
    return {"thread_mu": mu, "collar_mm": collar_mm,
            "raising_mm": raising(mu, collar_mm), "lowering_mm": lowering(mu, collar_mm),
            "thread_only_lowering_mm": lowering(mu, 0),
            "screen_nm": raising(mu, collar_mm) * SCREEN / 1000}


def envelope(torque, k, drag=0.):
    """Round no corners in comparing trip and screen.

    Highest force takes zero bearing drag. Earliest nuisance trip takes
    maximum drag. A trapped external load needs its own test.
    """
    if not (0 < k[0] <= k[1] and 0 <= drag < torque[0] <= torque[1]):
        raise ValueError("Invalid torque or friction bounds")
    need = SCREEN * k[1] / 1000 + drag
    return {"k_mm": list(k), "trip_nm": list(torque), "drag_nm": drag,
            "dry_screen_nm": need, "min_force_n": (torque[0] - drag) * 1000 / k[1],
            "max_force_n": torque[1] * 1000 / k[0], "torque_margin": torque[0] / need,
            "force_margin": (torque[0] - drag) * 1000 / k[1] / SCREEN}


def report(trip=TRIP):
    old = tuple(raising(*screw.FRICTION[c]) for c in ("low", "high"))
    return {
        "self_lock_mu": SELF_LOCK,
        "corners": {k: corner(*pair) for k, pair in {
            **screw.FRICTION, "over_oiled": (.04, 0.), "frictionless": (0., 0.),
            "test_min": (.09, .54), "test_max": (.12, .72)}.items()},
        "stock": envelope(trip, old, PARASITIC),
        "single_1.3": envelope((1.3, 1.3), old),
        "qualified_only": envelope(trip, K_TEST, PARASITIC),
        "conditional_jam_n": CAP, "design_jam_n": OILED_CAP,
        "lubricated": envelope(trip, (old[0], K_TEST[1]), PARASITIC),
    }


def release_gate(cap, trip=TRIP, *, parallel_nm=0.):
    """Compare test limits with the design input, separately from material safety factors.

    No added parallel drive path is permitted. Challenge it through the installed
    spinner, and count all sources of transmitted torque in the measurements.
    """
    if not math.isfinite(parallel_nm) or parallel_nm < 0 or not math.isfinite(cap) or cap <= 0:
        raise ValueError("Invalid cap or additional parallel torque")
    r = report(trip)["lubricated"]
    peak = r["max_force_n"] * 1.045 + parallel_nm * 1000 / r["k_mm"][0]
    faults = []
    if parallel_nm:
        faults.append("Additional torque bypasses the release")
    if peak >= cap:
        faults.append("Guarded trip reaches the design jam load")
    if r["force_margin"] < 1.15:
        faults.append("Earliest trip has less than 15 percent screen margin")
    return {"required_cap_n": peak, "design_n": cap, "headroom_n": cap - peak,
            "minimum_n": r["min_force_n"], "screen_ratio": r["force_margin"],
            "faults": faults, "physical_qualification": "HOLD"}
