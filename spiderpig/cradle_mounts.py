"""Reversal of the lower pivot on the 15 mm acrylic wine pourer study.

The metal pad and the locating pilot act on the sheet in parallel. The pad
is a spring with a friction slider. The pilot begins to bear after reaching
the edge of its clearance. Bedding is only credited in compression. The
shaft-to-socket fit is in series with that interface. We report both the
plate motion and an allowance for traversing the entire metal clearance.
The integral post eliminates that second clearance on the inner side.

Shear and axial demands are rounded from the two-end side model. Fully
reversing the peak in one direction is a sensitivity, not the actual pose
history. The probe omits bending, angular play, creep, impact, journal play,
and the change in preload with temperature. The cone is compared separately
in CRADLE-MOUNTS.md because it also has to resist a moment.

All lengths are in mm. The CAD pilots end 0.5 mm shy of the outside face.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from spiderpig.hardware.mass import CTE_UM_PER_M_K, MODULUS_GPA
from spiderpig.hardware.sheet_catalog import PLASTIC_RATING

_SHORT, _LONG, _BORE, _ = PLASTIC_RATING["acrylic"]
SUSTAINED_MPA = _BORE * _LONG / _SHORT
TRANSIENT_MPA = _BORE / 1.3     # projected bearing criterion after the regular jam margin
T_ASSEMBLY = 20.0       # deg C at reaming, bedding and clamping
TEMPS = (0.0, 10.0, 20.0, 35.0, 45.0)   # indoor use 10-35, storage and transport to 0 / 45


@dataclass(frozen=True)
class Demand:
    """A load case at the seat: in-plane shear and axial separation (N)."""
    name: str
    shear: float
    axial: float
    transient: bool


DEMANDS = (Demand("pour", 222.0, 8.0, False),            # 222 / 8 N
           Demand("forward jam", 1113.0, 77.0, True),    # 1,113 / 77 N
           Demand("reverse jam", 1072.0, 62.0, True))    # 1,072 / 62 N


@dataclass(frozen=True)
class Plate:
    t: float = 15.0                                   # mm
    e: float = MODULUS_GPA["acrylic"] * 1000.0        # MPa
    nu: float = 0.37
    alpha: float = CTE_UM_PER_M_K["acrylic"] * 1e-6
    c: float = 2.0      # bearing compliance: k = E t / C (swept 1-4)


@dataclass(frozen=True)
class Face:
    """The clamped pad. ``state``: "nominal", "low" (15% scatter, 5% loss) or "lost"."""
    clamp: float = 4000.0     # N
    mu: float = 0.2
    k: float = 20000.0        # N/mm tangential, the local model's 20.3 kN/mm (swept 0.2-50)
    state: str = "low"

    def friction(self, axial: float) -> float:
        n = {"nominal": self.clamp, "low": self.clamp * 0.85 * 0.95, "lost": 0.0}[self.state]
        return self.mu * max(0.0, n - axial)


AL_E = MODULUS_GPA["aluminium"] * 1000.0
AL_ALPHA = CTE_UM_PER_M_K["aluminium"] * 1e-6
FILLER_E = 3000.0       # MPa, a filled epoxy bedding (3-6 GPa)
FILLER_ALPHA = 40e-6    # filled epoxy, 30-60e-6


@dataclass(frozen=True)
class Mount:
    name: str
    hole: float                  # mm, the diameter bearing on the PMMA (hole or relief)
    shaft: float = 12.7
    bushing: float = 0.0         # bushing OD, 0 for none
    metal_fit: float = 0.0       # shaft-to-bushing diametral clearance
    shrink: float = 0.0          # filler's diametral cure gap
    setback: float = 0.0       # pilot ends short of the plate surface

    def depth(self, plate: Plate) -> float:
        """Axial length actually available for bearing."""
        if plate.t <= self.setback:
            raise ValueError("the pilot needs a positive bearing depth")
        return plate.t - self.setback

    @property
    def filler(self) -> float:   # radial filler thickness
        return (self.hole - self.bushing) / 2 if self.bushing else 0.0

    def fit(self, plate: Plate, temp: float = T_ASSEMBLY) -> float:
        """Diametral clearance at the PMMA (negative: interference), at ``temp``."""
        dt = temp - T_ASSEMBLY
        if not self.bushing:
            return self.hole * (1 + plate.alpha * dt) - self.shaft * (1 + AL_ALPHA * dt)
        return self.shrink + dt * (self.hole * plate.alpha - self.bushing * AL_ALPHA
                                   - 2 * self.filler * FILLER_ALPHA)

    def gap(self, plate: Plate, temp: float = T_ASSEMBLY) -> float:
        """Total free stroke including the sliding metal fit, if present."""
        return max(0.0, self.fit(plate, temp)) + self.metal_fit

    def stiffness(self, plate: Plate) -> float:
        """The bearing path once in contact (N/mm): PMMA hole, then filler, in series."""
        depth = self.depth(plate)
        k = plate.e * depth / plate.c
        if self.bushing:
            k_fill = FILLER_E * math.pi / 4 * (self.bushing + self.filler) * depth / self.filler
            k = 1 / (1 / k + 1 / k_fill)
        return k

    def bearing(self, plate: Plate, force: float, temp: float = T_ASSEMBLY) -> dict:
        """Nominal projected pressure on the PMMA and a range for its peak (MPa)."""
        diameter = self.hole if self.bushing else self.shaft
        nominal = force / (diameter * self.depth(plate))
        lo = 4 / math.pi * nominal
        hi = lo
        c = self.fit(plate, temp)
        if not self.bushing and c > 0:            # pin in a clearance hole: Hertz line contact
            r1, r2 = self.shaft / 2, (self.shaft + c) / 2
            r = 1 / (1 / r1 - 1 / r2)
            e_star = 1 / ((1 - plate.nu ** 2) / plate.e + (1 - 0.33 ** 2) / AL_E)
            hi = max(lo, math.sqrt(force / self.depth(plate) * e_star / (math.pi * r)))
        out = {"nominal": nominal, "peak_lo": lo, "peak_hi": hi}
        if self.bushing:
            out["filler"] = force / (self.bushing * self.depth(plate))
        return out


MOUNTS = {
    "clearance": Mount("clearance shoulder", hole=12.9),
    "close": Mount("close shoulder", hole=12.75),
    "dry": Mount("dry socket", hole=16.04, shaft=16., metal_fit=.02, setback=.5),
    "bushing": Mount("bedded socket", hole=18., bushing=16., metal_fit=.02,
                     shrink=.005, setback=.5),
    "integral": Mount("integral flanged post", hole=18., bushing=16., shrink=.005, setback=.5),
}


def hoop_mpa(mount: Mount, plate: Plate, temp: float) -> float:
    """Hoop tension at the PMMA bore from interference (a rigid insert in a wide plate)."""
    d = max(0.0, -mount.fit(plate, temp))
    return plate.e * d / ((1 + plate.nu) * mount.hole)


def cycle(force: float, friction: float, k_face: float, gap: float, k_bear: float,
          cycles: int = 2) -> dict:
    """The spring-slider face beside the deadband shoulder under fully reversing ``force``."""
    if not all(math.isfinite(x) for x in (force, friction, k_face, gap, k_bear)):
        raise ValueError("the cycle parameters must be finite")
    if min(force, k_face, k_bear) <= 0 or min(gap, friction) < 0 or cycles < 1:
        raise ValueError("invalid force, stiffness, gap, friction or cycle count")
    half = gap / 2

    def shoulder(u):
        return k_bear * (u - half if u > half else u + half if u < -half else 0.0)

    def face(u, s):
        return max(-friction, min(friction, k_face * (u - s)))

    def leg(s0, target):
        hi = abs(s0) + half + abs(target) / min(k_bear, k_face) + 1.0
        lo = -hi
        for _ in range(100):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if face(mid, s0) + shoulder(mid) < target else (lo, mid)
        u = (lo + hi) / 2
        s = s0
        if k_face * (u - s) > friction:
            s = u - friction / k_face
        elif k_face * (u - s) < -friction:
            s = u + friction / k_face
        sense = 1.0 if target > 0 else -1.0
        start = s0 + sense * friction / k_face        # where the face begins to slide
        a, b = sorted((start, u))
        slides = (u - start) * sense > 0
        takeup = max(0.0, min(b, half) - max(a, -half)) if slides else 0.0
        return u, s, takeup

    u, s, _ = leg(0.0, force)
    u_lo, s_lo, takeup = u, s, 0.0
    for _ in range(cycles):
        u_lo, s_lo, _ = leg(s, -force)
        u, s, takeup = leg(s_lo, force)
    travel = u - u_lo
    return {"travel": travel, "takeup": takeup, "elastic": travel - takeup, "slip": s - s_lo,
            "peak": u, "share": shoulder(u) / force}


def assess(mount: Mount, demand: Demand, plate: Plate | None = None, face: Face | None = None,
           temp: float = T_ASSEMBLY) -> dict:
    """One joint under one load case: the movement per reversal and the PMMA's pressures."""
    plate, face = plate or Plate(), face or Face()
    friction = face.friction(demand.axial)
    gap = mount.gap(plate, temp)
    pilot_gap = max(0., mount.fit(plate, temp))
    kb = mount.stiffness(plate)
    r = cycle(demand.shear, friction, face.k, pilot_gap, kb)
    # At breakaway the face has stretched by friction / k. The pilot bears
    # over the remaining displacement, if already beyond the radial gap.
    breakaway = friction + kb * max(0., friction / face.k - pilot_gap / 2)
    # A separate clearance at the metal joint can be crossed even if the face sticks.
    # This is a geometric allowance. The cylindrical socket is otherwise rigid.
    travel = r["travel"] + mount.metal_fit
    limit = TRANSIENT_MPA if demand.transient else SUSTAINED_MPA
    shoulder = mount.bearing(plate, r["share"] * demand.shear, temp)
    full = mount.bearing(plate, demand.shear, temp)        # the whole load, no friction
    return dict(mount=mount.name, demand=demand.name, temp=temp, clamp=face.state,
                friction=friction, gap=gap, k_bear=kb, breakaway=breakaway, **r,
                metal_fit=mount.metal_fit, total=travel,
                peak_mpa=shoulder["peak_hi"], full_nominal=full["nominal"],
                full_peak=(full["peak_lo"], full["peak_hi"]), filler=full.get("filler"),
                limit=limit, ratio=full["nominal"] / limit, hoop=hoop_mpa(mount, plate, temp))


def study(plate: Plate | None = None, temp: float = T_ASSEMBLY) -> list[dict]:
    """Every joint, load case and clamp state at one temperature."""
    return [assess(m, d, plate, Face(state=st), temp)
            for m in MOUNTS.values() for d in DEMANDS for st in ("nominal", "low", "lost")]


FITS = (0.0, 0.02, 0.05, 0.1, 0.2, 0.3)   # diametral clearance swept on the plain pin


def fit(clearance: float) -> Mount:
    """The plain shoulder pin at ``clearance`` (mm, diametral)."""
    return replace(MOUNTS["clearance"], name=f"pin +{clearance:.2f}", hole=12.7 + clearance)


def sweeps(demand: Demand = DEMANDS[1]) -> dict:
    """Sensitivities on the jam at the low clamp: fit, temperature, stiffness, friction."""
    base = Plate()
    clearance, bush = MOUNTS["clearance"], MOUNTS["bushing"]

    def each(**kw):
        return {k: assess(m, demand, **kw) for k, m in MOUNTS.items()}

    return {
        "fit": [(c, assess(fit(c), demand)) for c in FITS],
        "temp": [(t, each(temp=t)) for t in TEMPS],
        "bearing_c": [(c, each(plate=replace(base, c=c))) for c in (1.0, 2.0, 4.0)],
        "modulus": [(f, assess(bush, demand, replace(base, e=base.e * f))) for f in (0.5, 1.0)],
        "face_k": [(k, {n: assess(MOUNTS[n], demand, face=Face(k=k))
                        for n in ("clearance", "integral")})
                   for k in (200.0, 2000.0, 20000.0, 50000.0)],
        "mu": [(mu, assess(clearance, demand, face=Face(mu=mu))) for mu in (0.0, 0.1, 0.2, 0.3)],
        "plate": [(t, each(plate=replace(base, t=t))) for t in (12.7, 15.0)],
    }


def _row(r: dict) -> str:
    def um(x):
        return f"{x * 1000:6.0f}"
    return (f"{r['mount']:22s} {r['demand']:12s} {r['clamp']:8s} {r['friction']:5.0f}"
            f" {um(r['gap'])} {um(r['metal_fit'])} {um(r['total'])} {um(r['travel'])}"
            f" {um(r['takeup'])} {um(r['elastic'])}"
            f" {um(r['slip'])} {r['share']:5.2f} {r['full_nominal']:5.1f}"
            f" {r['full_peak'][0]:5.1f}-{r['full_peak'][1]:<5.1f} {r['ratio']:5.2f}")


def main() -> None:
    print("Microns per reversal. Total = pad movement + full metal clearance allowance.")
    print("Slip overlaps pad travel. Pressures assume zero friction. Ratio uses nominal MPa.")
    print(f"{'joint':22s} {'case':12s} {'clamp':8s} {'mu N':>5s} {'gap':>6s}"
          f" {'metal':>6s} {'total':>6s} {'pad':>6s}"
          f" {'takeup':>6s} {'elast':>6s} {'slip':>6s} {'share':>5s} {'p_nom':>5s}"
          f" {'p_peak':>11s} {'/lim':>5s}")
    for r in study():
        print(_row(r))
    print("\nForce at onset of sliding at the acrylic face, low clamp, forward jam")
    for key, mount in MOUNTS.items():
        print(f"{key:12s} {assess(mount, DEMANDS[1])['breakaway']:.1f} N")
    s = sweeps()
    print("\nfit sweep, forward jam, low clamp (clearance shoulder):")
    for c, r in s["fit"]:
        print(f"  {c:4.2f} mm: travel {r['total'] * 1000:4.0f} um, takeup"
              f" {r['takeup'] * 1000:4.0f}, peak {r['full_peak'][1]:4.1f} MPa")
    print("\ntemperature, forward jam, low clamp: gap um / takeup um / hoop MPa")
    for t, rows in s["temp"]:
        print(f"  {t:4.0f} C: " + "  ".join(
            f"{k} {r['gap'] * 1000:3.0f}/{r['takeup'] * 1000:3.0f}/{r['hoop']:3.1f}"
            for k, r in rows.items()))
    print("\nbearing compliance C (k = E t / C), forward jam: travel um")
    for c, rows in s["bearing_c"]:
        print(f"  C {c:3.1f}: " + "  ".join(f"{k} {r['total'] * 1000:4.0f}"
                                           for k, r in rows.items()))
    print("\nplate thickness, forward jam: travel um / no-friction peak MPa")
    for t, rows in s["plate"]:
        print(f"  {t:4.1f} mm: " + "  ".join(
            f"{k} {r['total'] * 1000:4.0f}/{r['full_peak'][1]:4.1f}" for k, r in rows.items()))
    jam = assess(MOUNTS["bushing"], DEMANDS[1], face=Face(state="lost"))
    print(f"\nbedding, forward jam, no friction: filler {jam['filler']:.1f} MPa nominal on the"
          f" bushing, PMMA relief {jam['full_nominal']:.1f}; cold hoop at 0 C"
          f" {hoop_mpa(MOUNTS['bushing'], Plate(), 0.0):.1f} MPa")
    print("\nface stiffness, forward jam: travel / slip um")
    for k, rows in s["face_k"]:
        print(f"  {k / 1000:5.1f} kN/mm: " + "  ".join(
            f"{n} {r['total'] * 1000:4.0f}/{r['slip'] * 1000:4.0f}" for n, r in rows.items()))


if __name__ == "__main__":
    main()
