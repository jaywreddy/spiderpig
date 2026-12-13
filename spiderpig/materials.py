"""What each laser-cut part is cut from: its sheet (material, thickness, service and the
service's cut rules), and the stock that fills a clearance gap.

Two materials (the user's direction of 2026-10-04): **acrylic** by default
(:attr:`config.BuildConfig.sheet`: the links, the spacer rings, the deck), **aluminium**
only where acrylic can't take the load: the frame plates and the robot's centre plates
(:attr:`config.BuildConfig.frame_sheet`, 5052, 0.125 in), the crank's plates
(:attr:`config.BuildConfig.crank_sheet`, 5052) and, on the Klann variants, the foot
links (6061-T6: 125-158 MPa at a jam, which no plastic survives) and ``klann_lego``'s
crank rider b1 (:func:`default_link_sheets`). A layer is as thick as the thickest plate in it
(:func:`stack.finalize`), so a 3.175 mm aluminium plate and 3.0 mm acrylic stack at
their own z.

A **clearance gap** (:attr:`stack.Placed.gap`) is one of the thin sheets' thicknesses
(:func:`gap_options`): an axle that crosses it carries a printed ring to that thickness
(:func:`construction.pivots.common.build_sleeves`; the round crankpin a stack of washers and
shims, :func:`washer_stack`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cache
from typing import cast

from spiderpig.hardware.catalog import get

DEFAULT_SHEET = "acrylic_3mm"
FRAME_SHEET = "al5052_3p2mm"      # (stage 1's; the defaults are now thinnest_sheet's)
CRANK_SHEET = "al5052_3p2mm"
FOOT_SHEET = "al6061_3p2mm"
THIN_SHEETS = ("acrylic_1mm", "acrylic_1p5mm", "acrylic_2mm", "al5052_1mm", "al5052_1p6mm",
               "al5052_2mm", "al5052_2p3mm", "al5052_2p5mm")


@dataclass(frozen=True)
class Sheet:
    """A sheet catalog item, as the build and the audit read it."""

    key: str
    name: str
    material: str          # "acrylic" | "aluminium" | "plywood"
    thickness: float
    density: float         # g/cm^3
    yield_mpa: float       # the allowable the strength check uses
    service: str
    min_hole: float        # mm
    edge_t: float          # least hole-to-edge distance, in thicknesses
    edge_mm: float         # ... and in mm (the least web the service cuts)
    min_part: tuple[float, float]   # the smallest part's (smaller, larger) side, mm
    corner_r: float        # an inside corner comes out this round (mm)
    metal: bool
    sheet_mm: tuple[float, float]
    modulus_gpa: float     # Young's modulus, GPa (the item's, else the material's)
    cte_um_per_m_k: float  # linear thermal expansion, um/m/K (the item's, else the material's)
    yield_min_mpa: float | None = None  # its alloy and temper's specified minimum yield in
    #                                     this gauge (None: none known): a product is rated
    #                                     on it (:func:`allowable_mpa`)
    shear_gpa: float = 0.0  # shear modulus, GPa (the item's, else the material's)
    sustained_mpa: float | None = None  # the stress it carries for as long as a load rests
    #                                     on it (a plastic's: under its crazing and creep
    #                                     rupture; None: its yield, a metal at room
    #                                     temperature): :func:`allowable_mpa`'s "walk"
    bearing_mpa: float | None = None    # what a pin's bore in it bears (projected area;
    #                                     None: its allowable, the cradles' rule so far)
    face_mpa: float | None = None       # what its face bears under a clamp that stays (a
    #                                     screwed post's end, a washer: through the thickness,
    #                                     for good; None: a metal's limiting surface pressure)

    @property
    def min_edge(self) -> float:
        """The least distance from a hole to an edge (or another hole) the service takes."""
        return max(self.edge_t * self.thickness, self.edge_mm)

    @property
    def label(self) -> str:
        """``"5052-H32 aluminium 3.175 mm (SendCutSend)"``."""
        d = get(self.key).dims
        alloy = d.get("alloy")
        what = f"{alloy} aluminium" if alloy else self.material
        by = self.service or (f"{d['home']}, at home" if d.get("home") else "")
        return f"{what} {self.thickness:g} mm ({by})"


def _pair(values) -> tuple[float, float]:
    """A catalog item's ``(x, y)`` dimension as floats."""
    return cast("tuple[float, float]", tuple(float(v) for v in values))  # the catalog's pairs


@cache
def sheet(key: str) -> Sheet:
    """The sheet ``key`` (a catalog ``sheet`` item; rules a plain item lacks: none)."""
    it = get(key)
    d = it.dims
    t = float(d["thickness"])
    material = d.get("material") or ("plywood" if "plywood" in key else "acrylic")
    from spiderpig.hardware.mass import CTE_UM_PER_M_K, DENSITY, MODULUS_GPA, SHEAR_GPA

    return Sheet(
        key=key, name=it.name, material=material, thickness=t,
        density=float(d.get("density", DENSITY.get(material, DENSITY["acrylic"]))),
        yield_mpa=float(d.get("yield_mpa", 50.0)), service=str(d.get("service", "")),
        min_hole=float(d.get("min_hole", 0.0)), edge_t=float(d.get("edge_t", 0.0)),
        edge_mm=float(d.get("edge_mm", 0.0)),
        min_part=_pair(d.get("min_part", (0.0, 0.0))),
        corner_r=float(d.get("corner_r", 0.0)), metal=bool(d.get("metal", False)),
        sheet_mm=_pair(d.get("sheet_mm", (300.0, 300.0))),
        modulus_gpa=_constant(d, "modulus_gpa", MODULUS_GPA, material, key),
        cte_um_per_m_k=_constant(d, "cte_um_per_m_k", CTE_UM_PER_M_K, material, key),
        yield_min_mpa=(float(d["yield_min_mpa"]) if d.get("yield_min_mpa") else None),
        shear_gpa=_constant(d, "shear_gpa", SHEAR_GPA, material, key),
        sustained_mpa=(float(d["sustained_mpa"]) if d.get("sustained_mpa") else None),
        bearing_mpa=(float(d["bearing_mpa"]) if d.get("bearing_mpa") else None),
        face_mpa=(float(d["face_mpa"]) if d.get("face_mpa") else None))


SUSTAINED_CASES = ("walk", "bottle")
"""The load cases a load rests in (a bottle in the cradle, for an evening): a sheet with a
sustained allowable (``Sheet.sustained_mpa``) is rated on it there; a jam is momentary."""


def allowable_mpa(config, key: str, case: str | None = None) -> float:
    """The yield a strength check rates sheet ``key`` at in ``config``'s build: a product's
    (a decanting cradle, parts ordered to carry a bottle) at its alloy's specified minimum in
    that gauge (``Sheet.yield_min_mpa``: design review round 3's M1, the cradles had been
    rated on 5052-H32's typical 193 MPa against ASTM B209's 159), a walker's at the typical
    value its rules and audits were set on (``Sheet.yield_mpa``). In a sustained ``case``
    (:data:`SUSTAINED_CASES`), a sheet that creeps or crazes on its lower sustained allowable
    (``Sheet.sustained_mpa``: the plastics')."""
    sh = sheet(key)
    if case in SUSTAINED_CASES and sh.sustained_mpa:
        return sh.sustained_mpa
    lk = getattr(config, "lk", None)
    if getattr(lk, "product", "") and sh.yield_min_mpa:
        return sh.yield_min_mpa
    return sh.yield_mpa


def modulus_mpa(key: str) -> float:
    """Sheet ``key``'s Young's modulus, MPa (a structure's stiffness, deflection and
    buckling: nothing there is aluminium by assumption)."""
    return sheet(key).modulus_gpa * 1000.0


def shear_mpa(key: str) -> float:
    """Sheet ``key``'s shear modulus, MPa (a strip's twist)."""
    return sheet(key).shear_gpa * 1000.0


def _constant(dims: dict, name: str, table: dict, material: str, key: str) -> float:
    """A sheet's material constant: its item's own, else its material's from the table
    (:mod:`hardware.mass`); a material the table lacks is an error, never acrylic's."""
    if name in dims:
        return float(dims[name])
    try:
        return float(table[material])
    except KeyError:
        raise KeyError(f"sheet {key!r}: no {name} for material {material!r} (add it to "
                       f"spiderpig.hardware.mass or to the item's dims)") from None


PALLETIZER_LINKS: dict[str, str] = {
    **dict.fromkeys(("b1", "b2", "b3", "b5", "b6", "b7", "b8"), "acrylic_5p4mm"),
    "b4": "al5052_3p2mm"}
"""The palletizer arms' links' sheets (both linkages share the links ``b1`` .. ``b8``)."""

LINK_SHEETS: dict[str, dict[str, str]] = {
    # the user's decision of 2026-10-04 (3): klann_lego's crank rider b1 jams past what
    # acrylic holds (strength.link_rows names 6061 for it), so it is cut from 6061 by default
    # (0.125 in, the user's allowance); its end grows round the hex crank's 8.8 mm bore to
    # 1 x t of web (plates.rider_bosses), the rest of it keeps Params.link_radius
    "klann_lego": {"b1": FOOT_SHEET},
    # the B cradle (2026-10-10, refined, slimmed; 2026-10-13, a 6 L's jam): the links sharing
    # a layer (b2 with b3, b4 with b5) both 0.187-0.190 in, so neither rides in a layer the
    # other made taller (a thin link there would slide on its pin); the arms b2, b3 and the
    # bar b4 in 7075 (cradle_report's jam: 6061 held 0.83); the 336 mm rod 0.250 in, alone
    # in its layer (Euler, at the cradle's 24 mm links: 1.6 x its jam force); the cradle
    # link b6, alone under the inner plate, 0.187 in 5052 (design review round 1,
    # 2026-10-14: rated in bending, its rear arm a cantilever off X, the 0.125 in held the
    # jam at SF 0.3; config.PRODUCT_CHORD_R widens that arm)
    # the A cradle's cradle link b2 0.187 in (2026-10-13: its 12 mm pillar G's hole leaves a
    # 0.125 in 5052 link at jam SF 1.13 under a 6 L's 69.3 N.m; the frame plates' sheet)
    "decanter_hinge": {"b2": "al5052_4p8mm"},
    # (design review round 3, 2026-10-20: b2 back to 0.187 in 5052, its worst stress at the
    # clutch's cap 36 MPa, SF 4.4 on 5052's minimum; its 8.2 mm holes at 1.66 t, under 7075's
    # 2 t "to prevent microcracks", the 2 t only guidance in 5052)
    # (simplification round 1, 2026-10-21: b4 in 0.187 in 5052, its chord X-K 28 mm wide,
    # config.PRODUCT_CHORD_R, inside the 335 x 28 blank its bosses already made: its jam is
    # the chord's buckling out of its plane, E t^3 x its width, not the alloy; b3 stayed
    # 7075, its bending at O1: wider in 5052 it meets b2 or K in their layer, no plan)
    # (simplification round 2, 2026-10-21: b3 in 6061-T6 0.187 in, its chords O1-J and
    # O1-J2 25 mm wide, config.PRODUCT_CHORD_R: cap SF 1.37 on 6061's minimum, walking 12.6;
    # SendCutSend quotes the pair USD 32.18 against 7075's 45.86, and 7075 leaves the order)
    "decanter_rcm": {"b1": "al5052_6p35mm", "b2": "al5052_4p8mm", "b3": "al6061_4p8mm",
                     "b4": "al5052_4p8mm", "b5": "al5052_4p8mm", "b6": "al5052_4p8mm"},
    # the user's arm (2026-10-13): every link 5.4 mm acrylic (stiff across the plane, its
    # bearings' seats inside it) but b4, the elbow's long lever, in 1/8 in 5052; the plain
    # palletizer's too since 2026-10-14 (the same links: its acrylic b4 broke at a crash at
    # the tool, jam SF 0.48)
    "palletizer_reach": PALLETIZER_LINKS,
    "palletizer": PALLETIZER_LINKS,
}
"""Per linkage: links cut from aluminium by default beyond a Klann variant's foot links
(:func:`default_link_sheets`); ``BuildConfig.link_sheets`` overrides the lot."""


def default_link_sheets(lk) -> dict[str, str]:
    """A linkage's links that aren't cut from the default sheet: a Klann variant's foot
    links (aluminium 6061-T6, the joinery plan of 2026-10-03) and :data:`LINK_SHEETS`."""
    out = {link: FOOT_SHEET for link, _ in lk.feet} if lk.family == "klann" else {}
    if getattr(lk, "product", "") == "cradle":      # every link aluminium: 6 kg on them
        out.update(dict.fromkeys(lk.links, CRADLE_LINK_SHEET))
        rod = [k for k, (js, _) in lk.links.items() if lk.crank[1] in js]
        out.update(dict.fromkeys(rod, CRADLE_ROD_SHEET))
    out.update(LINK_SHEETS.get(lk.key, {}))
    return out


CRADLE_LINK_SHEET = "al5052_3p2mm"
"""A decanting cradle's links (the user, 2026-10-09: aluminium first): 0.125 in 5052."""
CRADLE_ROD_SHEET = "al5052_6p35mm"
"""A decanting cradle's connecting rod (the link on the crankpin): 0.250 in 5052, so it
doesn't buckle at the jam case's (:mod:`spiderpig.cradle_report`: a firm push at the grip;
the 0.187 in held A's 6 L jam 0.83)."""


def link_sheets(config) -> dict[str, str]:
    """Link class (``b4``) -> its sheet, for the links not cut from ``config.sheet``."""
    out = default_link_sheets(config.lk)
    if config.link_sheets is not None:
        out = dict(config.link_sheets)
    return {k: v for k, v in out.items() if v != config.sheet}


def sheet_of(config, role: str, link: str | None = None) -> str:
    """The sheet a part is cut from: ``role`` "frame" (frame and centre plates), "crank",
    "link" (``link``: its class or name), else the default sheet (rings, the deck)."""
    if role == "frame":
        return config.frame_sheet
    if role == "crank":
        return config.crank_sheet
    if role == "link" and link is not None:
        from spiderpig.stack import body_class

        default: str = config.sheet
        return link_sheets(config).get(body_class(link), default)
    return config.sheet


def thickness(config, key: str) -> float:
    """A sheet's thickness in this build: the default sheet's may be measured
    (``config.thickness``)."""
    if key == config.sheet and config.thickness is not None:
        return float(config.thickness)
    return sheet(key).thickness


def gap_options() -> tuple[float, ...]:
    """The thicknesses a clearance gap may have: the thin sheets', thinnest first."""
    return tuple(sorted({sheet(k).thickness for k in THIN_SHEETS}))


WASHERS: dict[float, tuple[str, str]] = {
    3.0: ("ptfe_washer_3x6x0p5", "shim_din988_3x6"),
    4.0: ("ptfe_washer_4x8x0p5", "shim_din988_4x8"),
    6.0: ("ptfe_washer_6x12x0p5", "shim_din988_6x12"),
    8.0: ("ptfe_washer_8x14x0p5", "shim_din988_8x14"),     # a cradle's M6 Chicago barrel
    10.0: ("ptfe_washer_10x16x0p5", "shim_din988_10x16"),  # a cradle's 10 mm standoffs
    12.0: ("ptfe_washer_12x18x0p5", "shim_din988_12x18"),  # a cradle's 12 mm crankpin
    12.7: ("ptfe_washer_13x19x0p5", "shim_din988_13x19"),  # a cradle's 1/2 in pillar
}


def washer_family(shaft_d: float) -> tuple[str, str]:
    """(PTFE washer, DIN 988 shims) for a shaft of ``shaft_d`` mm (the nearest size not
    under it)."""
    for d in sorted(WASHERS):
        if d >= shaft_d - 1e-6:
            return WASHERS[d]
    raise ValueError(f"no washers for a {shaft_d:g} mm shaft")


def washer_od(shaft_d: float) -> float:
    ptfe, shim = washer_family(shaft_d)
    return max(float(get(ptfe).dims["od"]), float(get(shim).dims["od"]))


def washer_stack(shaft_d: float, t: float) -> tuple[list[tuple[str, float]], float]:
    """The washers that fill a ``t`` mm gap on a ``shaft_d`` shaft: one PTFE washer (the
    face a link turns on) when it fits, then DIN 988 shims thickest first; and the
    axial play left (under the smallest shim)."""
    ptfe, shim = washer_family(shaft_d)
    out: list[tuple[str, float]] = []
    left = round(t, 3)
    pt = float(get(ptfe).dims["t"])
    if left >= pt - 1e-6:
        out.append((ptfe, pt))
        left = round(left - pt, 3)
    from spiderpig.hardware.bom import stack

    shims, left = stack(left, get(shim).dims["t"])
    return out + [(shim, s) for s in shims], left


# -- the thinnest sheet each part may be cut from ----------------------------------------
#
# The user's rule of 2026-10-04: no weight budget, but every plate as thin as strength and
# the service's cut rules allow, per part, aluminium above all. Each role's checks below
# are simple, conservative and named; :func:`thinnest_sheet` takes the thinnest stock sheet
# of the material that passes them all (and the cut rules the role's holes need).

ROLE_LOAD_N = 155.0     # the most loaded family's jam pin load (strength.GENERIC_PIN_LOADS)
FRAME_SPAN = 84.0       # the longest pillar bay between the frame plates (the Strider quad)
FRAME_WIDTH = 27.0      # the plate width a pillar's clamped end bends (3 x its 9 mm washer)
WEB_SPAN = 24.0         # the longest crankpin between its webs
WEB_WIDTH = 14.0        # a crank web's width
ROLE_SF = 2.0           # against the sheet's yield
CRANK_TWIST_NM = 2.0 * 0.85   # a crankpin's jam twist: chord / radius 2 x the torque limit


@dataclass(frozen=True)
class RoleCheck:
    """One role's checks: the out-of-plane bending a part takes at a pin's clamped end
    (a fixed-fixed shaft's end moment ``F L / 8`` over the plate's ``b t^2 / 6``), and the
    holes it must hold (SendCutSend: a hole at least the thickness)."""

    name: str
    load_n: float
    span: float
    width: float
    smallest_hole: float      # the smallest hole the part has (mm)
    twist_nm: float = 0.0     # (the crank) the jam twist a hex crankpin's pocket must carry
    hex_af: float = 5.5       # ... the hex standoff's across-flats (M3)
    hex_recess: float = 0.3   # ... the most its end may stand inside the pocket
    #                           (construction.crank.BoltCrank.recess_max)

    def hex_nm(self, sh: Sheet) -> float:
        """The twist a hex in this sheet's pocket carries over the sheet's thickness less the
        recess: :func:`construction.crank.hex_bearing_nm` at the sheet's yield (the steel
        standoff, 300 MPa, is stronger), each flat short by 0.3 mm for the standoff's
        rounded corners."""
        a = self.hex_af / math.sqrt(3) - 0.3
        return 0.75 * min(sh.yield_mpa, 300.0) * a * a * (sh.thickness - self.hex_recess) / 1e3

    def why_not(self, sh: Sheet) -> str | None:
        t = sh.thickness
        if self.twist_nm > 0 and self.hex_nm(sh) / self.twist_nm < ROLE_SF:
            return (f"{self.name}: a {self.hex_af:g} AF hex pocket holds "
                    f"{self.hex_nm(sh):.2f} N·m against a {self.twist_nm:g} N·m jam twist, "
                    f"SF {self.hex_nm(sh) / self.twist_nm:.2f} under {ROLE_SF:g}")
        m = self.load_n * self.span / 8
        sigma = 6 * m / (self.width * t * t)
        if sh.yield_mpa / sigma < ROLE_SF:
            return (f"{self.name}: {sigma:.0f} MPa at a {self.load_n:g} N jam, SF "
                    f"{sh.yield_mpa / sigma:.2f} under {ROLE_SF:g}")
        if sh.min_hole > self.smallest_hole + 1e-6:
            return (f"{self.name}: its {self.smallest_hole:g} mm holes under {sh.service}'s "
                    f"{sh.min_hole:g} mm minimum")
        return None


ROLES = {
    # the servo's M2 screw holes (2.4 mm) are the frame plate's smallest
    "frame": RoleCheck("frame plate (a pillar's clamped end)", ROLE_LOAD_N, FRAME_SPAN,
                       FRAME_WIDTH, 2.4),
    # the horn screws' 3.4 mm holes and the stub screw's are the crank plates' smallest
    # and since 2026-10-04 (the hex standoff crankpin) the hex pockets: the jam twist of
    # two crankpins 180 deg apart (chord / radius 2, the Strider double and every quad) at
    # the STS3215's 0.85 N·m torque limit
    "crank": RoleCheck("crank web (a crankpin's clamped end)", ROLE_LOAD_N, WEB_SPAN,
                       WEB_WIDTH, 3.4, twist_nm=CRANK_TWIST_NM),
}


def aluminium_sheets(alloy: str = "5052") -> list[str]:
    """Every stock sheet of ``alloy`` in the catalog, thinnest first."""
    from spiderpig.hardware.catalog import CATALOG, _load

    _load()
    keys = [k for k, it in CATALOG.items() if it.category == "sheet"
            and it.dims.get("alloy") and str(it.dims["alloy"]).startswith(alloy)]
    return sorted(keys, key=lambda k: (sheet(k).thickness, str(get(k).dims.get("alloy"))))


ROLE_ALLOYS = {"crank": ""}
"""A role whose thinnest sheet may be of any aluminium (``""``: 5052 or 6061, the thinner;
5052 on a tie): the crank's hex pockets (2026-10-04), where 6061-T6's 276 MPa lets a plate
that fits its 3 mm layer (0.100 in) hold the jam twist 5052 needs 0.125 in for, which is
thicker than the layer and moves every pillar's column off the stock lengths."""


@cache
def thinnest_sheet(role: str, alloy: str | None = None) -> str:
    """The thinnest stock ``alloy`` sheet that passes ``role``'s checks (:data:`ROLES`;
    ``alloy`` None: the role's, :data:`ROLE_ALLOYS`, else 5052)."""
    if alloy is None:
        alloy = ROLE_ALLOYS.get(role, "5052")
    check = ROLES[role]
    for key in aluminium_sheets(alloy):
        if check.why_not(sheet(key)) is None:
            return key
    raise ValueError(f"no {alloy} sheet passes the {role} checks")


def role_report(role: str, alloy: str | None = None) -> list[dict]:
    """Each stock sheet of ``alloy`` against ``role``'s checks (for the docs and the audit)."""
    if alloy is None:
        alloy = ROLE_ALLOYS.get(role, "5052")
    return [{"sheet": k, "thickness_mm": sheet(k).thickness,
             "why_not": ROLES[role].why_not(sheet(k))} for k in aluminium_sheets(alloy)]
