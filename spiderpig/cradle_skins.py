"""A second acrylic skin on one strip: cradle B's outer strut O2-O doubled, as a small plane
frame (simplification round 4's question "what does a second skin buy?", 2026-12-13).

This is a local benchmark, not the side's rating: one strip, isolated, simply supported at its
two pins (O2 and O), a unit load across it at mid-span, out of the sheets' plane, elastic. It
says how much of the fully composite stiffness each way of joining two skins recovers, what a
connector carries per newton across the strip and where the first thing could buckle. It says
nothing about the machine's strength: the strut in the side carries end moments, axial force
and twist from its neighbours (:mod:`spiderpig.cradle_structure` rates those), which this
strip doesn't see. Each 8 mm post engages the whole 88 mm strip width as a rigid line.
Local flex across that width can reduce the gain, especially on thin sheet.

The model (x along the strip, z across the sheets, the load along -z on skin 1):

* **Skins**: two Euler-Bernoulli frame elements' lines (axial + bending, 3 dofs a node) at
  ``z = +s/2`` and ``-s/2`` (``s`` the skins' centre spacing), ``EA = E b t``,
  ``EI = E b t^3 / 12``; ``b`` the strip's width, ``t`` a skin's thickness. Cubic elements
  are exact at their nodes under nodal loads, so the mesh needs no refinement for the
  deflection; :data:`SUBDIV` elements a bay only to sample the skins' forces.
* **Stations**: ``n`` equal bays (``n`` even: a station at mid-span, under the load), a
  connector at each of the ``n + 1`` stations, the strip's ends included.
* **Supports**: both skins held in z at both ends (the pins through both), skin 1 held in x at
  O2 (one end; the other slides, a roller).
* **Connectors** (:data:`JOINTS`), the posts between the skins' mid-planes, length ``s``:
  ``pin`` a pin-ended bar (axial only, ``EA_p``); ``rigid`` a beam (``EA_p``, ``EI_p``)
  sharing the skins' rotations; ``spring`` the beam on rotational springs ``k_r`` at its ends
  (a clamped standoff's face rocking on acrylic, :func:`face_rocking`) and axial springs
  ``k_a`` (:func:`bearing`); ``truss`` pin-ended posts and a pin-ended diagonal a bay,
  falling toward mid-span (mirror symmetric: Pratt), ``truss_soft`` the same with each bar's
  two joints' bearing in series (:func:`bearing`).

The analytic references (unit load ``P`` at mid-span, span ``L``):

* single skin: ``d = P L^3 / (48 E I_1)``, ``I_1 = b t^3 / 12``;
* two independent skins deflecting alike have ``I = 2 I_1``. A pin-ended post's finite axial
  compliance lets the loaded skin deflect a little farther than this reference.
* fully composite (plane sections across both): ``I_c = 2 I_1 + 2 b t (s/2)^2``, the upper
  bound of every connector in this model (no shear deformation, rigid connection);
  the composite efficiency ``eta = (I_eff - 2 I_1) / (I_c - 2 I_1)``, ``I_eff = P L^3 / (48 E d)``.

**The sliding mode.** With pin-ended posts only (and with no shear connection at all), skin 2
translating along x as a whole while every post tilts by ``u / s`` strains nothing: ``K`` is
singular. The load (along z) does no work on that mode, so the problem has solutions, all of
them differing only by the slide. :func:`solve` finds the mode exactly (skin 2's x dofs at 1,
every other dof 0; ``K phi`` checked to round-off), checks the load is orthogonal to it and
pins it with a Lagrange multiplier (``phi^T u = 0``), then checks the constrained system has
no other null direction (any other mechanism raises). The answer is unique and its forces are
the forces of every solution.

**Buckling, as caveats** (ideal elastic, per unit load, so ``P_cr`` is the applied load at
which it first could buckle): a diagonal or post in compression as a pinned Euler column
(``pi^2 E I / l^2``); the compressed skin between two stations as a pinned column of width
``b`` (``pi^2 E b t^3 / (12 a^2)``, ``a`` the bay; the connectors' end restraint raises it up
to 4 x, the plate's ``1 / (1 - nu^2)`` 14 %). Not modelled: lateral-torsional buckling, the
connectors' hole clearance (a slack joint is a pin until it takes up), time-dependent creep
and the strut's in-plane loads.

``python -m spiderpig.cradle_skins`` (``mise run cradle-skins``) prints the table and writes
``build/acrylic/skins/`` (``skins.txt``, ``skins.json``).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from spiderpig.cradle_structure import _local_k, _rot
from spiderpig.hardware.mass import MODULUS_GPA

INCH = 25.4
THICKNESSES_IN = (1 / 16, 1 / 8, 1 / 4, 3 / 8, 1 / 2)
"""Cast acrylic sheet sizes (in)."""
SPACINGS = (25.0, 32.0, 40.0)
"""Skins' centre-to-centre spacing (mm)."""
BAYS = (2, 4, 8)
JOINTS = ("pin", "rigid", "spring", "truss", "truss_soft")
SUBDIV = 2
"""Skin elements per bay (sampling only: the nodal deflection is exact with one)."""

E_ACRYLIC = MODULUS_GPA["acrylic"] * 1000  # N/mm^2
NU_ACRYLIC = 0.35
E_ALUMINIUM = MODULUS_GPA["aluminium"] * 1000
CONNECTOR_D = 8.0
"""A connector's round section (mm): an 8 mm aluminium standoff or rod (an M5 standoff's
hex is 8 across flats; its tapped bore ignored)."""
FACE_D = 10.0
"""A standoff's clamped end face on the skin (mm): its rocking stiffness, :func:`face_rocking`."""


@dataclass(frozen=True)
class Strip:
    """The strut as a strip: its span ``L`` (pin to pin), width ``b`` (mm), sheet ``E``."""
    L: float
    b: float
    E: float = E_ACRYLIC


@dataclass(frozen=True)
class Connector:
    """A connector's section and joints: ``EA``, ``EI`` (N, N mm^2), rotational joint
    springs ``k_r`` (N mm/rad, ``inf`` rigid) and axial joint springs ``k_a`` (N/mm per joint,
    ``inf`` rigid), its Euler ``EI`` for buckling."""
    EA: float
    EI: float
    k_r: float = math.inf
    k_a: float = math.inf


def stock(d: float = CONNECTOR_D, E: float = E_ALUMINIUM) -> Connector:
    """A round connector ``d`` mm across in a material of modulus ``E``."""
    return Connector(EA=E * math.pi * d ** 2 / 4, EI=E * math.pi * d ** 4 / 64)


def face_rocking(face_d: float = FACE_D, E: float = E_ACRYLIC, nu: float = NU_ACRYLIC) -> float:
    """A rigid circular face rocking on an elastic half-space (Johnson, *Contact Mechanics*,
    §5.2: ``M = 4/3 E* a^3 theta``, ``E* = E / (1 - nu^2)``): the clamped standoff's end on the
    acrylic, while its preload keeps the whole face in contact (past that it is a pin)."""
    a = face_d / 2
    return 4.0 / 3.0 * E / (1 - nu ** 2) * a ** 3


def bearing(t: float, E: float = E_ACRYLIC) -> float:
    """A pin's bearing in an acrylic hole, per joint (N/mm): ``E t``, the order of
    Huth's and Tate-Rosenfeld's single-lap formulas for a soft plate on a stiff pin (the
    plate's bearing and shear-out govern). An estimate to show the trend, not a datum."""
    return E * t


def strut() -> Strip:
    """Cradle B's outer strut O2-O: the span from the linkage's pivots (``decanters.RCM``:
    O2 = L + r2 along the ray, O the crank's centre at the origin), the width the outer plate's
    member there (``cradle.STANDS["decanter_rcm"].wide``, a half-width)."""
    from spiderpig.construction.cradle import STANDS
    from spiderpig.linkages.decanters import RCM

    ray = math.radians(float(RCM["ray"]))
    o2 = (float(RCM["lx"]) + float(RCM["r2"]) * math.cos(ray),
          float(RCM["ly"]) + float(RCM["r2"]) * math.sin(ray))
    return Strip(L=math.hypot(*o2), b=2 * STANDS["decanter_rcm"].wide[("O2", "O")])


# --- the frame -----------------------------------------------------------------------------

def _frame_k(EA: float, EI: float, L: float, c: float, s: float) -> np.ndarray:
    """A plane frame element's global stiffness (dofs ``u, w, theta`` at each end), direction
    cosines ``c, s``."""
    T = _rot(c, s)
    return T.T @ _local_k(L, EA, EI) @ T


@dataclass
class _Elem:
    kind: str           # "skin1" | "skin2" | "post" | "diag"
    dofs: list[int]     # 6 (frame) or 4 (bar: u, w at each end)
    EA: float
    EI: float
    L: float
    c: float
    s: float
    station: int = -1


@dataclass
class Model:
    """An assembled frame: ``K`` (free dofs), the load, the elements and the dof map."""
    strip: Strip
    t: float
    spacing: float
    bays: int
    joint: str
    K: np.ndarray
    f: np.ndarray
    elems: list[_Elem]
    springs: list[tuple[int, int, float, int, str]]   # dof a, dof b, k, station, "rot" | "ax"
    free: np.ndarray        # the free dofs among all
    ndof: int
    mid: int                # skin 1's mid-span node's w dof (all-dof numbering)
    slide: np.ndarray       # the sliding mode over all dofs (skin 2's u)
    xs: np.ndarray          # skin nodes' x


def build(strip: Strip, t: float, spacing: float, bays: int, joint: str,
          conn: Connector | None = None, k_r: float | None = None,
          k_a: float | None = None) -> Model:
    """The doubled strip's frame: two skins ``t`` thick at centre spacing ``spacing``, ``bays``
    bays, connectors of kind ``joint`` (:data:`JOINTS`, or ``"none"``: no connectors; the
    two skins then each carry what they're loaded with). ``k_r`` / ``k_a`` override the
    ``spring`` / ``truss_soft`` joints' springs."""
    if bays < 2 or bays % 2:
        raise ValueError(f"bays {bays}: an even number >= 2 (a station under the load)")
    if not all(0 < value < math.inf for value in (strip.b, strip.L, strip.E, t, spacing)):
        raise ValueError("strip dimensions, modulus and spacing must be positive and finite")
    if spacing <= t:
        raise ValueError(f"spacing {spacing} mm: the skins ({t:.3f} mm) would overlap")
    if joint not in (*JOINTS, "none", "single"):
        raise ValueError(f"joint {joint!r}: one of {JOINTS}")
    conn = conn or stock()
    E, b, L = strip.E, strip.b, strip.L
    nn = bays * SUBDIV + 1
    xs = np.linspace(0.0, L, nn)
    skins = 1 if joint == "single" else 2
    ndof = 3 * nn * skins

    def node(k, i):         # skin k (0, 1), node i -> its first dof
        return 3 * (k * nn + i)

    elems: list[_Elem] = []
    springs: list[tuple[int, int, float, int, str]] = []
    EA_s, EI_s = E * b * t, E * b * t ** 3 / 12
    for k in range(skins):
        for i in range(nn - 1):
            d0, d1 = node(k, i), node(k, i + 1)
            elems.append(_Elem(f"skin{k + 1}", [d0, d0 + 1, d0 + 2, d1, d1 + 1, d1 + 2],
                               EA_s, EI_s, xs[i + 1] - xs[i], 1.0, 0.0))
    stations = range(0, nn, SUBDIV)
    # a post runs from skin 2 (z = -s/2) up to skin 1: direction (0, 1)
    soft = joint in ("spring", "truss_soft")
    ka = (k_a if k_a is not None else bearing(t, E)) if soft else conn.k_a
    kr = k_r if k_r is not None else face_rocking(E=E)
    for j, i in enumerate(stations) if skins == 2 else ():
        top, bot = node(0, i), node(1, i)
        # (a spring joint with no rotational stiffness is a pin: the post's own rotations
        # would be a mechanism of their own besides the slide)
        if joint in ("pin", "truss", "truss_soft") or (joint == "spring" and kr == 0):
            EA = _series(conn.EA / spacing, ka / 2) * spacing
            elems.append(_Elem("post", [bot, bot + 1, top, top + 1], EA, conn.EI,
                               spacing, 0.0, 1.0, j))
        elif joint == "rigid":
            elems.append(_Elem("post", [bot, bot + 1, bot + 2, top, top + 1, top + 2],
                               conn.EA, conn.EI, spacing, 0.0, 1.0, j))
        elif joint == "spring":
            EA = _series(conn.EA / spacing, ka / 2) * spacing
            rb, rt = ndof, ndof + 1         # the post's own end rotations
            ndof += 2
            elems.append(_Elem("post", [bot, bot + 1, rb, top, top + 1, rt],
                               EA, conn.EI, spacing, 0.0, 1.0, j))
            springs += [(bot + 2, rb, kr, j, "rot"), (top + 2, rt, kr, j, "rot")]
    if joint in ("truss", "truss_soft"):
        for j in range(bays):
            i0, i1 = j * SUBDIV, (j + 1) * SUBDIV
            # Pratt: each diagonal falls toward mid-span, from skin 1 at the outer station to
            # skin 2 at the inner (mirror symmetric about mid-span)
            if j < bays // 2:
                a, bb = node(0, i0), node(1, i1)
                dx = xs[i1] - xs[i0]
            else:
                a, bb = node(0, i1), node(1, i0)
                dx = xs[i0] - xs[i1]
            ld = math.hypot(dx, spacing)
            EA = _series(conn.EA / ld, ka / 2) * ld
            # from a (skin 1, z = +s/2) to bb (skin 2, z = -s/2)
            elems.append(_Elem("diag", [a, a + 1, bb, bb + 1], EA, conn.EI, ld,
                               dx / ld, -spacing / ld, j))

    K = np.zeros((ndof, ndof))
    for e in elems:
        if len(e.dofs) == 6:
            ke = _frame_k(e.EA, e.EI, e.L, e.c, e.s)
        else:
            ke = _bar_k(e.EA, e.L, e.c, e.s)
        K[np.ix_(e.dofs, e.dofs)] += ke
    for a, bb, kk, _, _ in springs:
        K[np.ix_([a, bb], [a, bb])] += kk * np.array([[1, -1], [-1, 1.0]])

    fixed = {node(0, 0), node(0, 0) + 1, node(0, nn - 1) + 1}
    if skins == 2:
        fixed |= {node(1, 0) + 1, node(1, nn - 1) + 1}
    free = np.array([d for d in range(ndof) if d not in fixed])
    mid = node(0, nn // 2) + 1
    f = np.zeros(ndof)
    f[mid] = -1.0
    slide = np.zeros(ndof)
    if skins == 2:
        slide[[node(1, i) for i in range(nn)]] = 1.0
    return Model(strip, t, spacing, bays, joint, K[np.ix_(free, free)], f[free], elems,
                 springs, free, ndof, mid, slide[free], xs)


def _series(*k: float) -> float:
    return 1.0 / sum(1.0 / x for x in k if x != math.inf) if any(x != math.inf for x in k) \
        else math.inf


def _bar_k(EA: float, L: float, c: float, s: float) -> np.ndarray:
    v = np.array([-c, -s, c, s])
    return EA / L * np.outer(v, v)


def solve(m: Model) -> tuple[np.ndarray, bool]:
    """The displacements (all dofs) and whether the sliding mode was present (and pinned).

    The mode is taken exactly (skin 2's u, :func:`build`'s ``slide``); it is a null vector of
    ``K`` when ``K phi`` vanishes to round-off. The load must then be orthogonal to it; the
    augmented system ``[[K, phi], [phi^T, 0]]`` gives the solution with no slide. Any other
    null direction (a mechanism the model doesn't expect) raises."""
    K, f = m.K, m.f
    scale = np.abs(K).max()
    phi = m.slide
    has = bool(phi.any() and np.linalg.norm(K @ phi) <= 1e-12 * scale * np.linalg.norm(phi))
    if has:
        if abs(f @ phi) > 1e-12 * np.linalg.norm(f) * np.linalg.norm(phi):
            raise ValueError("the load works on the sliding mode: no static solution")
        n = len(f)
        A = np.zeros((n + 1, n + 1))
        A[:n, :n], A[:n, n], A[n, :n] = K, phi, phi
        rhs = np.append(f, 0.0)
        Ar = A
    else:
        Ar, rhs, n = K, f, len(f)
    ev = np.abs(np.linalg.eigvalsh(Ar))      # symmetric (the augmented one indefinite)
    if ev.min() <= 1e-13 * ev.max():
        raise ValueError(f"{m.joint}: a mechanism besides the slide "
                         f"(cond {ev.max() / max(ev.min(), 1e-300):.2e})")
    x = np.linalg.solve(Ar, rhs)
    u = np.zeros(m.ndof)
    u[m.free] = x[:n]
    if has:
        # a slide-free answer: the multiplier (the reaction on the mode) must vanish
        assert abs(x[n]) <= 1e-9 * np.linalg.norm(f) + 1e-12, x[n]
    return u, has


@dataclass
class Result:
    """One case's answers per newton across the strip at mid-span."""
    t_in: float
    t: float
    spacing: float
    bays: int
    joint: str
    deflection: float       # mm/N at mid-span, skin 1
    ei_ratio: float         # I_eff / I_1 (one skin)
    eta: float              # composite efficiency: 0 independent, 1 fully composite
    slide: bool             # the sliding mode was present and pinned
    post_axial: float       # max |N| in a post, N/N
    post_shear: float       # max |V| across a post (its joints' shear), N/N
    post_moment: float      # max |M| at a post's end, N mm/N
    diag_tension: float     # max diagonal tension, N/N
    diag_compression: float  # max diagonal compression, N/N
    skin_compression: float  # max compressive axial force in a skin, N/N
    skin_stress: float      # max |sigma| in a skin's faces, MPa/N
    p_cr_connector: float   # applied load at a connector's Euler buckling, N
    p_cr_skin: float        # applied load at the compressed skin's buckling between stations, N


def forces(m: Model, u: np.ndarray) -> list[tuple[_Elem, np.ndarray]]:
    """Each element's local end forces ``(N1, V1, M1, N2, V2, M2)`` (frame) or ``N`` (bar,
    tension positive) from the displacements over all dofs."""
    out = []
    for e in m.elems:
        ue = u[e.dofs]
        if len(e.dofs) == 6:
            T = _rot(e.c, e.s)
            ul = T @ ue
            out.append((e, _local_k(e.L, e.EA, e.EI) @ ul))
        else:
            v = np.array([-e.c, -e.s, e.c, e.s])
            out.append((e, np.array([e.EA / e.L * (v @ ue)])))
    return out


def analytic(strip: Strip, t: float, spacing: float) -> dict[str, float]:
    """Midspan deflections (mm/N) and second moments (mm^4) for three idealizations."""
    I1 = strip.b * t ** 3 / 12
    Ic = 2 * I1 + 2 * strip.b * t * (spacing / 2) ** 2

    def d(second_moment):
        return strip.L ** 3 / (48 * strip.E * second_moment)

    return {"I1": I1, "Ic": Ic, "single": d(I1), "independent": d(2 * I1), "composite": d(Ic)}


def case(strip: Strip, t_in: float, spacing: float, bays: int, joint: str,
         conn: Connector | None = None, **kw) -> Result:
    """One case solved and read."""
    t = t_in * INCH
    conn = conn or stock()
    m = build(strip, t, spacing, bays, joint, conn, **kw)
    u, slid = solve(m)
    ref = analytic(strip, t, spacing)
    d = -u[m.mid]
    I_eff = strip.L ** 3 / (48 * strip.E * d)
    I1 = ref["I1"]
    eta = (I_eff - 2 * I1) / (ref["Ic"] - 2 * I1) if joint != "single" else 0.0
    pa = ps = pm = dt = dc = sc = ss = 0.0
    pcr_c = math.inf
    c_sec, c_I = t / 2, strip.b * t ** 3 / 12
    for e, q in forces(m, u):
        if e.kind == "post":
            # local x along the post: N = -q[0] at end 1 (tension positive)
            N = -q[0] if len(q) == 6 else q[0]
            pa = max(pa, abs(N))
            if len(q) == 6:
                ps = max(ps, abs(q[1]))
                pm = max(pm, abs(q[2]), abs(q[5]))
            if N < 0:
                pcr_c = min(pcr_c, math.pi ** 2 * conn.EI / e.L ** 2 / -N)
        elif e.kind == "diag":
            N = q[0]
            dt, dc = max(dt, N), max(dc, -N)
            if N < 0:
                pcr_c = min(pcr_c, math.pi ** 2 * conn.EI / e.L ** 2 / -N)
        else:
            N = -q[0]
            sc = max(sc, -N)
            for M in (q[2], q[5]):
                ss = max(ss, abs(N) / (strip.b * t) + abs(M) * c_sec / c_I)
    a = strip.L / bays
    p_skin = math.pi ** 2 * strip.E * strip.b * t ** 3 / (12 * a ** 2)
    return Result(t_in, t, spacing, bays, joint, float(d), float(I_eff / I1), float(eta), slid,
                  float(pa), float(ps), float(pm), float(dt), float(dc), float(sc), float(ss),
                  float(pcr_c), float(p_skin / sc) if sc > 1e-12 else math.inf)


def sweep(strip: Strip, thicknesses=THICKNESSES_IN, spacings=SPACINGS, bays=BAYS,
          joints=JOINTS) -> list[Result]:
    """Run each combination. Reject an impossible spacing instead of silently dropping it."""
    return [case(strip, t_in, s, n, j) for t_in in thicknesses for s in spacings
            for n in bays for j in joints]


def _fmt(x: float, nd: int = 3) -> str:
    if x == math.inf:
        return "-"
    return f"{x:.{nd}g}"


def report(strip: Strip, rows: list[Result]) -> str:
    """The table as text."""
    lines = [
        f"Cradle B's outer strut O2-O as an isolated doubled acrylic strip: span "
        f"{strip.L:.1f} mm, width {strip.b:.0f} mm, E {strip.E:.0f} MPa; simply supported at "
        f"its pins, 1 N across it at mid-span on skin 1. Connectors {CONNECTOR_D:.0f} mm "
        f"aluminium; 'spring' posts rock on a {FACE_D:.0f} mm face "
        f"({face_rocking():.3g} N mm/rad) with bearing E t a joint, as 'truss_soft'.",
        "A local benchmark of a second skin: not the strut's or the machine's strength "
        "(no end moments, axial force, twist, hole clearance or creep).",
        "",
        "eta: 0 two independent skins, 1 fully composite. Forces per newton across; P_cr the "
        "applied load at ideal elastic buckling (a connector as a pinned column; the "
        "compressed skin between stations as one).",
        "",
    ]
    hdr = (f"{'t in':>6} {'s mm':>5} {'bays':>4} {'joint':>10} {'d um/N':>8} {'I/I1':>7} "
           f"{'eta':>6} {'post N':>7} {'post V':>7} {'post M':>7} {'diag+':>6} {'diag-':>6} "
           f"{'skin N':>7} {'sig kPa':>7} {'Pcr conn':>9} {'Pcr skin':>9}")
    last = None
    for r in rows:
        key = (r.t_in, r.spacing)
        if key != last:
            ref = analytic(strip, r.t, r.spacing)
            lines += ["", f"t {_inch(r.t_in)} in ({r.t:.3f} mm), s {r.spacing:.0f} mm: single "
                      f"{ref['single'] * 1e3:.4g} um/N, independent "
                      f"{ref['independent'] * 1e3:.4g}, composite {ref['composite'] * 1e3:.4g} "
                      f"(I_c/I1 {ref['Ic'] / ref['I1']:.4g})", hdr]
            last = key
        joint = r.joint + ("*" if r.slide else "")
        lines.append(
            f"{_inch(r.t_in):>6} {r.spacing:>5.0f} {r.bays:>4} {joint:>10} "
            f"{r.deflection * 1e3:>8.4g} {r.ei_ratio:>7.4g} {r.eta:>6.3f} "
            f"{r.post_axial:>7.3g} {r.post_shear:>7.3g} {r.post_moment:>7.3g} "
            f"{r.diag_tension:>6.3g} {r.diag_compression:>6.3g} {r.skin_compression:>7.3g} "
            f"{r.skin_stress * 1e3:>7.3g} {_fmt(r.p_cr_connector, 4):>9} "
            f"{_fmt(r.p_cr_skin, 4):>9}")
    lines += ["", "* the zero-energy sliding mode (skin 2 sliding on pin-ended posts) was "
              "present and pinned exactly; it carries no load."]
    return "\n".join(lines) + "\n"


def _inch(x: float) -> str:
    from fractions import Fraction
    return str(Fraction(x).limit_denominator(64))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="cradle_skins",
                                 description="Compare paired skins on the outer O2-O strut.")
    ap.add_argument("--out", type=Path, default=Path("build/acrylic/skins"))
    ap.add_argument("--thickness", type=float, nargs="+", help="skins, in (default: all)")
    ap.add_argument("--spacing", type=float, nargs="+", help="centre spacing, mm")
    ap.add_argument("--bays", type=int, nargs="+")
    ap.add_argument("--joint", nargs="+", choices=JOINTS)
    a = ap.parse_args(argv)
    strip = strut()
    try:
        rows = sweep(strip, a.thickness or THICKNESSES_IN, a.spacing or SPACINGS,
                     a.bays or BAYS, a.joint or JOINTS)
    except ValueError as exc:
        ap.error(str(exc))
    text = report(strip, rows)
    print(text, end="")
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "skins.txt").write_text(text)
    data = {"strip": asdict(strip), "connector_d": CONNECTOR_D, "face_d": FACE_D,
            "k_rocking": face_rocking(),
            "rows": [{k: None if v == math.inf else v for k, v in asdict(r).items()}
                     for r in rows]}
    (a.out / "skins.json").write_text(json.dumps(data, indent=1, allow_nan=False))
    print(f"wrote {a.out / 'skins.txt'} and {a.out / 'skins.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
