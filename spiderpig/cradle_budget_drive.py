"""A budget pourer's hand-cranked leadscrew drive: a standalone screening study.

The tray turns about a fixed pivot at the bottle's mouth, ``P`` (default ``(0, 550)`` mm
above the table, x horizontal, y up). One leadscrew runs outside the stand from a fixed
trunnion ``A = (x, y)`` (absolute, mm) to a pin ``B`` on the tray at ``r`` mm along the tray
and ``offset`` mm perpendicular to it (the tray's own frame: ``u`` along, ``n = u`` turned
+90°). The tray turns from ``theta_lo`` to ``theta_hi`` (default -50° to +30°, CCW positive).
Pure Python (``math`` only), no CAD and nothing from the fabrication pipeline: a design aid
for picking the screw's geometry. For the integrated 240 mm rear anchor, shorter hand
crank, larger cross box and cost, use the cradle-budget task instead.

Equations (lengths mm, forces N, moments N·m; ``theta`` in radians where differentiated)::

    u = (cos t, sin t)          n = (-sin t, cos t)
    B(t) = P + r u + offset n   d = B - A          L = |d|
    h(t) = dL/dt = d . (r n - offset u) / L        (the screw's moment arm about P, mm)
    F(t) = -M(t) / h(t) * 1000                     (virtual work; F > 0 compression)

``M(t)`` is the signed load moment about ``P`` (gravity and anything else), positive when it
would turn the tray toward +theta. ``h`` keeping one sign over the sweep is the same as the
screw length being monotone (each turn of the crank moves the tray one way); ``F > 0``
everywhere means the screw only ever pushes.

The screw (:class:`Screw`): lead ``l``, pitch diameter ``dp``, thread half-angle ``a``, root
``dr``; ``tan an = tan a cos lam`` with ``tan lam = l / (pi dp)``::

    T_raise = F dp/2 (mu sec an + tan lam) / (1 - mu sec an tan lam) + F mu_c r_c
    T_lower = F dp/2 (mu sec an - tan lam) / (1 + mu sec an tan lam) + F mu_c r_c
    self-holding (thread alone) iff mu >= tan lam cos an
    handle force = T_raise / R_crank            turns = |L(hi) - L(lo)| / l
    P_cr = pi^2 E I / (K L)^2, I = pi dr^4 / 64 (Johnson's parabola below the transition)
    nut bearing p = F / (pi dp (P/2) (L_nut / P))
    k_theta = h^2 / (L/(E A_r) + 1/k_mount)     backlash play = b / h

``K`` is explicit (:data:`END_K`): both ends on trunnions is pin-pin, ``K = 1``, the default
and the only honest one for this layout (a nut's length gives some fixity, not counted).

Where the crank goes (``crank``): ``"top"`` puts the thrust bearing and the crank at the
tray pin ``B`` and the nut in the trunnion at ``A``; the screw's tail runs out past ``A``
by ``L_max - L(t)`` plus the nut and a margin (:func:`evaluate` reports where its end goes:
under the table is a failed layout). ``"bottom"`` puts the thrust and crank at ``A`` and the
nut at ``B``; the tail then runs out past the tray pin. The crank is a handwheel of radius
``crank_radius_mm`` on a stub past its bearing, its disc square to the screw; the report
boxes the wheel (and ``elbow_room_mm`` for the hand behind it) and the tail's end over the
sweep in the side view (x, y), the wheel's disc reaching ``crank_radius_mm`` out of plane.

Two modes (``Limits.mode``): ``"push"``, the screw under the tray, near vertical (tilt from
vertical), only ever compressed and checked for buckling; ``"pull"``, the screw near
horizontal (tilt from horizontal), only ever in tension: no column, so no Euler factor
(reported ``None``, "N/A"). :data:`PULL_GEOMETRY` / :data:`PULL_DRIVE` / :data:`PULL_LIMITS`
(:func:`evaluate_pull`) are the initial short-arm trial: wheel at ``A = (375, 430)``
pointing +x, the nut on the side cheek's tail 125 mm under the lip (``r=0, offset=-125``);
there a load moment toward -theta (gravity's sign here) puts the screw in tension. Both modes
check self-holding: the thread at ``mu_hold`` must not back-drive under the load, and a pass
is only the screen's; a positive lock (pin or brake) is still required, since vibration
takes a thread's friction near zero.

``python -m spiderpig.cradle_budget_drive`` evaluates one geometry (the default
``x=0 y=50 r=150 offset=0`` unless given; ``--pull`` the initial pull trial's) and ``--search``
screens a grid; ``--moments deg:Nm,...`` feeds the cradle's own signed moment curve,
``--json`` prints the dicts (strict JSON: a non-finite number is ``null``).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass, replace
from itertools import pairwise

PIVOT = (0.0, 550.0)
"""The bottle mouth's pivot above the table (mm): the tray turns about it."""
THETA_LO, THETA_HI = -50.0, 30.0
SCREEN_MOMENT = 60.0
"""The nominal worst gravity moment (N·m) for the first screening, held constant over the
sweep and acting toward -theta; feed the cradle's own curve (:class:`Load`) once known."""

END_K = {"pin-pin": 1.0, "fixed-pin": 0.7, "fixed-fixed": 0.5, "fixed-free": 2.0}
"""Euler's effective length factors (theoretical; AISC's recommended design values are
1.0, 0.8, 0.65, 2.1). Two trunnions are pin-pin."""


@dataclass(frozen=True)
class Material:
    name: str
    e_mpa: float
    sy_mpa: float     # a conservative yield (the lowest common condition)


MATERIALS = {
    "steel": Material("1018/12L14 steel", 200000.0, 250.0),
    "stainless": Material("303/304 stainless", 193000.0, 205.0),
    "aluminium": Material("6061-T6 aluminium", 69000.0, 240.0),
}


@dataclass(frozen=True)
class Screw:
    """A leadscrew's thread. ``root_mm`` is the conservative minor diameter the column and
    the stress are taken on (below the standard's nominal minor)."""

    name: str
    major_mm: float
    pitch_mm: float
    starts: int
    pitch_dia_mm: float
    root_mm: float
    half_angle_deg: float = 14.5    # Acme 29° included; trapezoidal 30°
    material: str = "steel"

    @property
    def lead_mm(self) -> float:
        return self.pitch_mm * self.starts

    @property
    def lead_angle(self) -> float:
        return math.atan(self.lead_mm / (math.pi * self.pitch_dia_mm))

    @property
    def normal_angle(self) -> float:
        return math.atan(math.tan(math.radians(self.half_angle_deg)) * math.cos(self.lead_angle))

    @property
    def root_area(self) -> float:
        return math.pi * self.root_mm ** 2 / 4.0

    @property
    def root_inertia(self) -> float:
        return math.pi * self.root_mm ** 4 / 64.0

    def self_hold_mu(self) -> float:
        """The least thread friction that holds the load with no collar friction."""
        return math.tan(self.lead_angle) * math.cos(self.normal_angle)

    def thread_torque(self, f: float, mu: float, raising: bool) -> float:
        """N·m on the thread alone for an axial load ``f`` (N); ``raising`` against it."""
        tl, sec = math.tan(self.lead_angle), 1.0 / math.cos(self.normal_angle)
        if raising:
            k = (mu * sec + tl) / (1.0 - mu * sec * tl)
        else:
            k = (mu * sec - tl) / (1.0 + mu * sec * tl)
        return f * self.pitch_dia_mm / 2.0 * k / 1000.0


# Inch Acme (ASME B1.5, 2G): minor = major - (P + 0.020 in); the roots here sit a further
# ~0.3 mm under that (rolled screws, wear). Trapezoidal (DIN 103): d3 as listed.
SCREWS = {
    "1/2-10 acme": Screw("1/2-10 Acme, 1 start", 12.7, 2.54, 1, 11.43, 9.3),
    "1/2-8 acme 2-start": Screw("1/2-8 Acme, 2 start", 12.7, 3.175, 2, 11.11, 8.8),
    "3/8-12 acme": Screw("3/8-12 Acme, 1 start", 9.525, 2.117, 1, 8.47, 6.6),
    "5/8-8 acme": Screw("5/8-8 Acme, 1 start", 15.875, 3.175, 1, 14.29, 11.8),
    "Tr12x3": Screw("Tr12x3, 1 start", 12.0, 3.0, 1, 10.5, 8.3, 15.0),
    "Tr12x6(P3)": Screw("Tr12x6 (P3), 2 start", 12.0, 3.0, 2, 10.5, 8.3, 15.0),
    "Tr16x4": Screw("Tr16x4, 1 start", 16.0, 4.0, 1, 14.0, 11.3, 15.0),
}
DEFAULT_SCREW = "1/2-10 acme"


@dataclass(frozen=True)
class Drive:
    """Everything round the screw that is not geometry. Defaults are conservative."""

    screw: str = DEFAULT_SCREW
    material: str = "steel"
    end: str = "pin-pin"
    crank: str = "top"              # "top": thrust + crank at B; "bottom": at A
    crank_radius_mm: float = 75.0
    # A mild steel Acme screw in a steel nut (Shigley table 8-5: steel on steel 0.15-0.25
    # dry, 0.11-0.17 oiled):
    mu_raise: float = 0.20          # oiled turned to dry: the effort's worst
    mu_hold: float = 0.10           # oiled, under the table's low end: the holding check's
    collar_mu: float = 0.0          # 0: a thrust ball bearing; ~0.15 a plain washer
    collar_radius_mm: float = 8.0
    nut_length_mm: float = 25.4
    nut_p_allow_mpa: float = 10.0   # steel on steel galls: well under bronze's 17 (Shigley
    #                                 8-4, hand operated); a plastic nut: its vendor's rating
    tail_margin_mm: float = 15.0    # past the nut, for an end stop
    stub_mm: float = 40.0           # the wheel's hub past the thrust bearing
    elbow_room_mm: float = 120.0    # behind the wheel, for its spinner handle and the hand
    mount_k_n_per_mm: float = 500.0  # the two trunnions and the stand in series (acrylic: low)
    backlash_mm: float = 0.25

    def screw_spec(self) -> Screw:
        return replace(SCREWS[self.screw], material=self.material)


@dataclass(frozen=True)
class Limits:
    """What a geometry must meet to pass the screen; ``mode`` is ``"push"`` or ``"pull"``."""

    mode: str = "push"
    min_arm_mm: float = 25.0
    euler_sf: float = 3.0
    stress_sf: float = 2.0
    max_handle_n: float = 50.0
    max_deflection_deg: float = 0.5
    max_tilt_deg: float = 30.0      # the screw from vertical (push) / horizontal (pull)
    table_clearance_mm: float = 10.0  # the tail's end above the table
    min_anchor_y_mm: float = 20.0


@dataclass(frozen=True)
class Load:
    """The signed load moment about the pivot (N·m, + toward +theta) at tray angles (deg),
    linearly interpolated. The default: the screening moment toward -theta, constant."""

    points: tuple[tuple[float, float], ...] = ((THETA_LO, -SCREEN_MOMENT),
                                               (THETA_HI, -SCREEN_MOMENT))

    def __post_init__(self):
        if len(self.points) < 1:
            raise ValueError("a load needs at least one point")
        degs = [d for d, _ in self.points]
        if degs != sorted(degs) or len(set(degs)) != len(degs):
            raise ValueError("load angles must be strictly increasing")

    def at(self, deg: float) -> float:
        pts = self.points
        if len(pts) == 1:
            return pts[0][1]
        if deg < pts[0][0] - 1e-9 or deg > pts[-1][0] + 1e-9:
            raise ValueError(f"load undefined at {deg:.2f}°: covers {pts[0][0]}..{pts[-1][0]}")
        for (d0, m0), (d1, m1) in pairwise(pts):
            if deg <= d1 + 1e-9:
                s = (deg - d0) / (d1 - d0)
                return m0 + s * (m1 - m0)
        return pts[-1][1]

    @classmethod
    def parse(cls, text: str) -> Load:
        """``"-50:-42,0:-60,30:-51"`` (deg:Nm pairs)."""
        pts = []
        for item in text.split(","):
            d, m = item.split(":")
            pts.append((float(d), float(m)))
        return cls(tuple(pts))


@dataclass(frozen=True)
class Geometry:
    x: float = 0.0
    y: float = 50.0
    r: float = 150.0
    offset: float = 0.0
    pivot: tuple[float, float] = PIVOT
    theta_lo: float = THETA_LO
    theta_hi: float = THETA_HI


def kinematics(g: Geometry, deg: float) -> tuple[float, float, tuple[float, float], tuple]:
    """``(L, h, B, unit A->B)`` at a tray angle (deg): the length and arm in mm."""
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    bx = g.pivot[0] + g.r * c - g.offset * s
    by = g.pivot[1] + g.r * s + g.offset * c
    dx, dy = bx - g.x, by - g.y
    length = math.hypot(dx, dy)
    # dB/dt = r n - offset u
    vx = -g.r * s - g.offset * c
    vy = g.r * c - g.offset * s
    arm = (dx * vx + dy * vy) / length
    return length, arm, (bx, by), (dx / length, dy / length)


def angles(g: Geometry, step_deg: float = 1.0) -> list[float]:
    n = max(1, round((g.theta_hi - g.theta_lo) / step_deg))
    return [g.theta_lo + (g.theta_hi - g.theta_lo) * i / n for i in range(n + 1)]


MODES = ("push", "pull")


def _tilt(e: tuple[float, float], mode: str) -> float:
    """The screw's angle (deg) from vertical (push) or horizontal (pull)."""
    ex, ey = abs(e[0]), abs(e[1])
    return math.degrees(math.atan2(ex, ey) if mode == "push" else math.atan2(ey, ex))


def _right_sign(f: float, mode: str) -> bool:
    """Compression for a push screw, tension for a pull screw."""
    return f > 0 if mode == "push" else f < 0


def _finite(obj):
    """``obj`` with every non-finite float as ``None`` (strict JSON)."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: _finite(v) for k, v in obj.items()}
    if isinstance(obj, list | tuple):
        return [_finite(v) for v in obj]
    return obj


def _column(screw: Screw, mat: Material, k: float, length: float) -> float:
    """Critical load (N): Euler, or Johnson's parabola below the transition slenderness."""
    gyr = screw.root_mm / 4.0
    slender = k * length / gyr
    trans = math.sqrt(2.0 * math.pi ** 2 * mat.e_mpa / mat.sy_mpa)
    if slender >= trans:
        return math.pi ** 2 * mat.e_mpa * screw.root_inertia / (k * length) ** 2
    return screw.root_area * mat.sy_mpa * (1.0 - mat.sy_mpa * slender ** 2
                                           / (4.0 * math.pi ** 2 * mat.e_mpa))


def evaluate(g: Geometry | None = None, load: Load | None = None, drive: Drive | None = None,
             limits: Limits | None = None, step_deg: float = 1.0) -> dict:
    """One geometry over the sweep: the screen's verdict and every number behind it
    (``None``: each argument's default)."""
    g, load = g or Geometry(), load or Load()
    drive, limits = drive or Drive(), limits or Limits()
    mode = limits.mode
    if mode not in MODES:
        raise ValueError(f"mode {mode!r}: one of {MODES}")
    screw, mat = drive.screw_spec(), MATERIALS[drive.material]
    k_end = END_K[drive.end]
    rows = []
    for deg in angles(g, step_deg):
        length, arm, b, e = kinematics(g, deg)
        m = load.at(deg)
        force = -m / arm * 1000.0 if abs(arm) > 1e-9 else math.inf
        rows.append({"deg": deg, "L": length, "arm": arm, "B": b, "e": e, "M": m, "F": force})
    lengths = [row["L"] for row in rows]
    arms = [row["arm"] for row in rows]
    forces = [row["F"] for row in rows]
    l_min, l_max = min(lengths), max(lengths)
    travel = abs(lengths[-1] - lengths[0])
    one_sign = all(a > 0 for a in arms) or all(a < 0 for a in arms)
    min_arm = min(abs(a) for a in arms)
    right_sign = all(_right_sign(f, mode) for f in forces)
    diffs = [b - a for a, b in pairwise(arms)]
    arm_monotone = all(d >= -1e-9 for d in diffs) or all(d <= 1e-9 for d in diffs)
    tilts = [_tilt(row["e"], mode) for row in rows]
    e0 = rows[0]["e"]       # the screw's angle from its first direction (no wrap at 180°)
    swing = [math.degrees(math.atan2(e0[0] * row["e"][1] - e0[1] * row["e"][0],
                                     e0[0] * row["e"][0] + e0[1] * row["e"][1])) for row in rows]

    # The column and the thread at each angle (compressed length A to B either way).
    worst_euler, worst_stress, worst_handle, worst_p, worst_defl = math.inf, math.inf, 0.0, 0.0, 0.0
    worst_play, k_min, mount_need = 0.0, math.inf, 0.0
    hold_margin = math.inf
    defl_lim = math.radians(limits.max_deflection_deg)
    worst_push = max(0.0, max(forces))
    for row in rows:
        f = row["F"]
        fa = abs(f)
        t_raise = screw.thread_torque(fa, drive.mu_raise, True) \
            + fa * drive.collar_mu * drive.collar_radius_mm / 1000.0
        t_hold = screw.thread_torque(fa, drive.mu_hold, False) \
            + fa * drive.collar_mu * drive.collar_radius_mm / 1000.0
        hold_margin = min(hold_margin, t_hold)
        worst_handle = max(worst_handle, t_raise / (drive.crank_radius_mm / 1000.0))
        if f > 0:
            worst_euler = min(worst_euler, _column(screw, mat, k_end, row["L"]) / f)
        sigma = fa / screw.root_area
        tau = 16.0 * t_raise * 1000.0 / (math.pi * screw.root_mm ** 3)
        vm = math.sqrt(sigma ** 2 + 3.0 * tau ** 2)
        worst_stress = min(worst_stress, mat.sy_mpa / vm if vm > 0 else math.inf)
        n_threads = drive.nut_length_mm / screw.pitch_mm
        worst_p = max(worst_p, fa / (math.pi * screw.pitch_dia_mm * screw.pitch_mm / 2.0
                                     * n_threads))
        compliance_screw = row["L"] / (mat.e_mpa * screw.root_area)     # mm/N
        k_axial = 1.0 / (compliance_screw + 1.0 / drive.mount_k_n_per_mm)
        k_theta = k_axial * row["arm"] ** 2 / 1000.0          # N·mm/rad -> N·m/rad
        k_min = min(k_min, k_theta)
        # The mount stiffness that just meets the deflection limit here (inf: the screw alone
        # is too soft).
        need_axial = abs(row["M"]) * 1000.0 / (defl_lim * row["arm"] ** 2)
        room = 1.0 / need_axial - compliance_screw if need_axial > 0 else math.inf
        mount_need = max(mount_need, 1.0 / room if room > 0 else math.inf)
        worst_defl = max(worst_defl, math.degrees(abs(row["M"]) / k_theta))
        worst_play = max(worst_play, math.degrees(drive.backlash_mm / abs(row["arm"])))

    # Lengths for the guards and the ends' paths.
    nut_half = drive.nut_length_mm / 2.0
    tail_max = l_max - l_min + nut_half + drive.tail_margin_mm
    total_len = l_max + nut_half + drive.tail_margin_mm + drive.stub_mm
    tail_ends, crank_ends = [], []
    for row in rows:
        (bx, by), (ex, ey) = row["B"], row["e"]
        tail = l_max - row["L"] + nut_half + drive.tail_margin_mm
        if drive.crank == "top":
            tail_ends.append((g.x - ex * tail, g.y - ey * tail))
            crank_ends.append((bx + ex * drive.stub_mm, by + ey * drive.stub_mm))
        else:
            tail_ends.append((bx + ex * tail, by + ey * tail))
            crank_ends.append((g.x - ex * drive.stub_mm, g.y - ey * drive.stub_mm))
    crank_path = sum(math.dist(a, b) for a, b in pairwise(crank_ends))
    tail_low = min(p[1] for p in tail_ends)
    # The handwheel in the side view: its disc (square to the screw) a segment of 2 R across
    # the screw at the stub's end, the elbow room behind it along the stub.
    wheel_pts = []
    for row, (cx, cy) in zip(rows, crank_ends, strict=True):
        ex, ey = row["e"]
        ox, oy = (ex, ey) if drive.crank == "top" else (-ex, -ey)     # out along the stub
        px, py = -oy * drive.crank_radius_mm, ox * drive.crank_radius_mm
        wheel_pts += [(cx + ox * back + side * px, cy + oy * back + side * py)
                      for back in (0.0, drive.elbow_room_mm) for side in (1.0, -1.0)]
    wheel_box = (min(p[0] for p in wheel_pts), min(p[1] for p in wheel_pts),
                 max(p[0] for p in wheel_pts), max(p[1] for p in wheel_pts))
    tail_box = (min(p[0] for p in tail_ends), min(p[1] for p in tail_ends),
                max(p[0] for p in tail_ends), max(p[1] for p in tail_ends))
    turns = travel / screw.lead_mm
    work_j = sum((rows[i + 1]["F"] + rows[i]["F"]) / 2.0
                 * (rows[i + 1]["L"] - rows[i]["L"]) / 1000.0 for i in range(len(rows) - 1))

    checks = {
        "anchor_y": g.y >= limits.min_anchor_y_mm,
        "monotone_length": one_sign,
        "min_arm": min_arm >= limits.min_arm_mm,
        # push: compression throughout; pull: tension throughout (the key kept for push)
        "compressive" if mode == "push" else "tensile": right_sign,
        # a pull screw in tension throughout has no column to buckle
        "euler": True if mode == "pull" else worst_euler >= limits.euler_sf,
        "self_hold": hold_margin > 0,
        "stress": worst_stress >= limits.stress_sf,
        "nut_pressure": worst_p <= drive.nut_p_allow_mpa,
        "handle": worst_handle <= limits.max_handle_n,
        "stiffness": worst_defl <= limits.max_deflection_deg,
        "tilt": max(tilts) <= limits.max_tilt_deg,
        "tail_above_table": tail_low >= limits.table_clearance_mm,
        "wheel_above_table": wheel_box[1] >= limits.table_clearance_mm,
    }
    euler = None if mode == "pull" or not math.isfinite(worst_euler) else round(worst_euler, 2)
    return {
        "mode": mode,
        "geometry": asdict(g),
        "screw": screw.name,
        "material": mat.name,
        "end": f"{drive.end} (K={k_end})",
        "crank": drive.crank,
        "ok": all(checks.values()),
        "checks": checks,
        "failed": [k for k, v in checks.items() if not v],
        "length_mm": (round(l_min, 1), round(l_max, 1)),
        "travel_mm": round(travel, 1),
        "turns": round(turns, 1),
        "arm_mm": (round(min(arms), 1), round(max(arms), 1)),
        "arm_monotone": arm_monotone,
        "worst_push_n": round(worst_push, 1),
        "worst_pull_n": round(min(0.0, min(forces)), 1),
        "worst_handle_n": round(worst_handle, 1),
        "crank_radius_mm": drive.crank_radius_mm,
        "work_j": round(work_j, 2),
        "euler_sf": euler,              # None: N/A (pull, tension throughout) or no push
        "worst_tension_n": round(max(0.0, -min(forces)), 1),
        "stress_sf": round(worst_stress, 2),
        "nut_pressure_mpa": round(worst_p, 2),
        "self_hold_mu": round(screw.self_hold_mu(), 4),
        "mu_hold": drive.mu_hold,
        "self_holds_at_mu_hold": hold_margin > 0,
        "least_hold_torque_nm": round(hold_margin, 3),
        "lock_required": True,          # vibration takes the thread's friction near zero
        "k_theta_min_nm_per_rad": round(k_min, 0),
        "mount_k_n_per_mm": drive.mount_k_n_per_mm,
        "mount_k_needed_n_per_mm": round(mount_need, 0) if math.isfinite(mount_need) else None,
        "deflection_deg": round(worst_defl, 3),
        "backlash_play_deg": round(worst_play, 3),
        "tilt_deg_max": round(max(tilts), 1),
        "screw_swing_deg": round(max(swing) - min(swing), 1),
        "screw_total_mm": round(total_len, 1),
        "tail_guard_mm": round(tail_max, 1),
        "tail_lowest_y_mm": round(tail_low, 1),
        "crank_end_path_mm": round(crank_path, 1),
        "elbow_room_mm": drive.elbow_room_mm,
        "wheel_box_mm": tuple(round(v, 1) for v in wheel_box),    # x0, y0, x1, y1
        "tail_box_mm": tuple(round(v, 1) for v in tail_box),
    }


def _frange(lo: float, hi: float, step: float) -> list[float]:
    n = round((hi - lo) / step)
    return [lo + i * step for i in range(n + 1)]


@dataclass(frozen=True)
class Grid:
    x: tuple[float, float, float] = (-200.0, 250.0, 25.0)
    y: tuple[float, float, float] = (20.0, 420.0, 20.0)
    r: tuple[float, float, float] = (60.0, 260.0, 20.0)
    offset: tuple[float, float, float] = (-100.0, 100.0, 20.0)


def search(load: Load | None = None, drive: Drive | None = None,
           limits: Limits | None = None, grid: Grid | None = None, coarse_deg: float = 5.0,
           top: int = 10, base: Geometry | None = None, turn_slack: float = 2.0) -> dict:
    """Screen the grid at ``coarse_deg``, re-check every pass at 1°, and rank: first the
    passes within ``turn_slack`` turns of the fewest (the smallest swept screw travel the
    limits allow), most vertical screw first, then the rest by turns. Returns the ranked
    passes and the turns-vs-effort Pareto front."""
    load, drive, limits = load or Load(), drive or Drive(), limits or Limits()
    grid, base = grid or Grid(), base or Geometry()
    passed = []
    tried = 0
    for x in _frange(*grid.x):
        for y in _frange(*grid.y):
            for r in _frange(*grid.r):
                for off in _frange(*grid.offset):
                    tried += 1
                    g = replace(base, x=x, y=y, r=r, offset=off)
                    if not _cheap_ok(g, load, limits, coarse_deg):
                        continue
                    rep = evaluate(g, load, drive, limits, coarse_deg)
                    if rep["ok"]:
                        passed.append(g)
    fine = [evaluate(g, load, drive, limits, 1.0) for g in passed]
    fine = [rep for rep in fine if rep["ok"]]
    fine.sort(key=lambda rep: (rep["turns"], rep["tilt_deg_max"], rep["worst_handle_n"]))
    front, best_handle = [], math.inf
    for rep in fine:
        if rep["worst_handle_n"] < best_handle - 1e-9:
            front.append(rep)
            best_handle = rep["worst_handle_n"]
    if fine:
        cut = fine[0]["turns"] + turn_slack
        near = sorted((rep for rep in fine if rep["turns"] <= cut),
                      key=lambda rep: (rep["tilt_deg_max"], rep["turns"]))
        fine = near + [rep for rep in fine if rep["turns"] > cut]
    return {"tried": tried, "passed": len(fine), "best": fine[:top], "pareto": front}


def _cheap_ok(g: Geometry, load: Load, limits: Limits, step: float) -> bool:
    """The kinematic checks alone (arm sign and size, compression, tilt), before the rest."""
    if g.y < limits.min_anchor_y_mm:
        return False
    sign = 0
    for deg in angles(g, step):
        _, arm, _, e = kinematics(g, deg)
        if abs(arm) < limits.min_arm_mm:
            return False
        s = 1 if arm > 0 else -1
        if sign and s != sign:
            return False
        sign = s
        if not _right_sign(-load.at(deg) / arm, limits.mode):
            return False
        if _tilt(e, limits.mode) > limits.max_tilt_deg:
            return False
    return True


PULL_GEOMETRY = Geometry(x=375.0, y=430.0, r=0.0, offset=-125.0)
"""The rear thrust trunnion ``A`` and the nut on the side cheek's tail 125 mm under the lip."""
PULL_DRIVE = Drive(crank="bottom", crank_radius_mm=60.0)
"""Thrust and handwheel at ``A`` (its hub out toward +x), the nut moving with the tray."""
PULL_LIMITS = Limits(mode="pull")
PULL_GRID = Grid(x=(300.0, 450.0, 25.0), y=(380.0, 480.0, 10.0), r=(-40.0, 40.0, 20.0),
                 offset=(-150.0, -100.0, 25.0))
"""Round the initial pull trial: the trunnion behind the stand, the nut low on the cheek."""


def evaluate_pull(g: Geometry | None = None, load: Load | None = None,
                  drive: Drive | None = None, limits: Limits | None = None,
                  step_deg: float = 1.0) -> dict:
    """:func:`evaluate` with the initial pull trial's defaults (any argument overrides; ``limits``
    is forced to the pull mode)."""
    return evaluate(g or PULL_GEOMETRY, load, drive or PULL_DRIVE,
                    replace(limits or PULL_LIMITS, mode="pull"), step_deg)


def screw_table(g: Geometry | None = None, load: Load | None = None,
                drive: Drive | None = None, limits: Limits | None = None) -> list[dict]:
    """Turns against effort for every catalogued screw on one geometry."""
    drive = drive or Drive()
    out = []
    for key in SCREWS:
        rep = evaluate(g, load, replace(drive, screw=key), limits)
        out.append({k: rep[k] for k in ("screw", "turns", "worst_handle_n", "euler_sf",
                                        "self_hold_mu", "self_holds_at_mu_hold",
                                        "nut_pressure_mpa", "ok", "failed")})
    return out


def _summary(rep: dict) -> str:
    g = rep["geometry"]
    euler = "N/A (tension)" if rep["euler_sf"] is None else rep["euler_sf"]
    hold = "holds" if rep["self_holds_at_mu_hold"] else "BACK-DRIVES"
    need = rep["mount_k_needed_n_per_mm"]
    verdict = ("screen PASS (positive lock still required)" if rep["ok"]
               else "FAIL " + ", ".join(rep["failed"]))
    lines = [
        f"{rep['mode']}: A=({g['x']:.0f}, {g['y']:.0f}) r={g['r']:.0f} offset="
        f"{g['offset']:.0f}  {rep['screw']}, {rep['material']}, {rep['end']}, crank "
        f"{rep['crank']}",
        f"  {verdict}",
        f"  L {rep['length_mm'][0]}-{rep['length_mm'][1]} mm, travel {rep['travel_mm']} mm = "
        f"{rep['turns']} turns; arm {rep['arm_mm'][0]}..{rep['arm_mm'][1]} mm"
        f" (monotone arm: {rep['arm_monotone']})",
        f"  push {rep['worst_push_n']} N, tension {rep['worst_tension_n']} N, handle "
        f"{rep['worst_handle_n']} N at {rep['crank_radius_mm']:.0f} mm, work {rep['work_j']} J",
        f"  Euler SF {euler}, stress SF {rep['stress_sf']}, nut "
        f"{rep['nut_pressure_mpa']} MPa, deflection {rep['deflection_deg']}°, backlash "
        f"{rep['backlash_play_deg']}°",
        f"  mount {rep['mount_k_n_per_mm']:.0f} N/mm (needed for the deflection limit: "
        f"{'unreachable' if need is None else f'{need:.0f}'} N/mm)",
        f"  self-hold: {hold} at thread mu {rep['mu_hold']} (needs >= {rep['self_hold_mu']}, "
        f"least hold {rep['least_hold_torque_nm']} N·m)",
        f"  tilt <= {rep['tilt_deg_max']}°, swing {rep['screw_swing_deg']}°, screw "
        f"{rep['screw_total_mm']} mm, tail guard {rep['tail_guard_mm']} mm (lowest y "
        f"{rep['tail_lowest_y_mm']}), crank end path {rep['crank_end_path_mm']} mm",
        f"  wheel + {rep['elbow_room_mm']:.0f} mm elbow box {rep['wheel_box_mm']}, tail end "
        f"box {rep['tail_box_mm']} (x0, y0, x1, y1 mm)",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m spiderpig.cradle_budget_drive",
                                 description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--pull", action="store_true",
                    help="the initial short-arm pull trial (A=(375,430), nut r=0 offset=-125, "
                    "wheel at A, 60 mm radius); the other options override it")
    ap.add_argument("--x", type=float)
    ap.add_argument("--y", type=float)
    ap.add_argument("--r", type=float)
    ap.add_argument("--offset", type=float)
    ap.add_argument("--pivot", type=float, nargs=2, default=list(PIVOT))
    ap.add_argument("--theta", type=float, nargs=2, default=[THETA_LO, THETA_HI])
    ap.add_argument("--moments", help="signed deg:Nm pairs, + toward +theta, as "
                    "--moments=-50:-40,30:-60 "
                    f"(default -{SCREEN_MOMENT:.0f} constant)")
    ap.add_argument("--screw", choices=sorted(SCREWS), default=DEFAULT_SCREW)
    ap.add_argument("--material", choices=sorted(MATERIALS), default="steel")
    ap.add_argument("--end", choices=sorted(END_K), default="pin-pin")
    ap.add_argument("--crank", choices=("top", "bottom"))
    ap.add_argument("--crank-radius", type=float, help="the handwheel's radius (mm)")
    ap.add_argument("--elbow-room", type=float, default=Drive.elbow_room_mm)
    ap.add_argument("--mount-k", type=float, default=Drive.mount_k_n_per_mm)
    ap.add_argument("--max-handle", type=float, default=Limits.max_handle_n)
    ap.add_argument("--search", action="store_true")
    ap.add_argument("--screws", action="store_true", help="every screw on this geometry")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    base_g, base_d = (PULL_GEOMETRY, PULL_DRIVE) if a.pull else (Geometry(), Drive())

    def pick(value, default):
        return default if value is None else value

    g = Geometry(pick(a.x, base_g.x), pick(a.y, base_g.y), pick(a.r, base_g.r),
                 pick(a.offset, base_g.offset), tuple(a.pivot), a.theta[0], a.theta[1])
    load = Load.parse(a.moments) if a.moments else Load(((g.theta_lo, -SCREEN_MOMENT),
                                                         (g.theta_hi, -SCREEN_MOMENT)))
    drive = Drive(screw=a.screw, material=a.material, end=a.end,
                  crank=pick(a.crank, base_d.crank),
                  crank_radius_mm=pick(a.crank_radius, base_d.crank_radius_mm),
                  elbow_room_mm=a.elbow_room, mount_k_n_per_mm=a.mount_k)
    limits = Limits(mode="pull" if a.pull else "push", max_handle_n=a.max_handle)
    if a.search:
        res = search(load, drive, limits, grid=PULL_GRID if a.pull else None, base=g)
        if a.json:
            print(json.dumps(_finite(res), indent=1, allow_nan=False))
        else:
            print(f"{res['passed']} of {res['tried']} pass")
            for rep in res["best"]:
                print(_summary(rep))
            print("turns vs effort (Pareto):")
            for rep in res["pareto"]:
                gg = rep["geometry"]
                print(f"  {rep['turns']:6.1f} turns  {rep['worst_handle_n']:6.1f} N  "
                      f"A=({gg['x']:.0f},{gg['y']:.0f}) r={gg['r']:.0f} off={gg['offset']:.0f}")
        return 0
    if a.screws:
        rows = screw_table(g, load, drive, limits)
        print(json.dumps(_finite(rows), indent=1, allow_nan=False) if a.json else "\n".join(
            f"{r['screw']:24s} {r['turns']:6.1f} turns {r['worst_handle_n']:6.1f} N  "
            f"Euler {'N/A' if r['euler_sf'] is None else format(r['euler_sf'], '.2f'):>5}  "
            f"hold mu>={r['self_hold_mu']:.3f}  "
            f"{'ok' if r['ok'] else ','.join(r['failed'])}" for r in rows))
        return 0
    rep = evaluate(g, load, drive, limits)
    print(json.dumps(_finite(rep), indent=1, allow_nan=False) if a.json else _summary(rep))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
