"""Sheet stock by material and thickness, and the thin washers and shims that fill a
clearance gap (:mod:`spiderpig.materials` reads them).

Two materials, from two services (the user's direction of 2026-10-04): **cast acrylic** by
default, **aluminium** (5052-H32, or 6061-T6 where the stress needs it) only where acrylic
can't take the load: the frame plates, the crank's plates and the Klann variants' foot
links. Delrin is out. The plates go to SendCutSend: the aluminium, and the 3 mm acrylic
since 2026-10-08 (the user's decision: one service, its rules in
:data:`hardware.parts.SCS_RULES_ACRYLIC`); Ponoko cuts the thin acrylic and, selected,
the 3 mm (``acrylic_3mm_ponoko``).

Each sheet item's ``dims`` carry what the build and the audit read: ``thickness`` (mm, the
nominal), ``material`` (a :data:`hardware.mass.DENSITY` key), ``density`` (g/cm^3),
``yield_mpa`` (the allowable the strength check uses), ``service``, and the service's cut
rules: ``min_hole`` (mm), ``edge_t`` (least hole-to-edge distance in thicknesses),
``min_part`` (mm, the smaller and the larger side of the smallest part it cuts),
``edge_mm`` (the least web anywhere: Ponoko's minimum feature), ``corner_r`` (mm, how
round it cuts an inside corner), ``kerf_mm`` (the kerf the DXF compensates for:
:func:`layout.sheet_kerf`) and ``sheet_mm`` (the blank the DXF sheets are packed on); a
SendCutSend sheet also ``thickness_tol`` (mm, ``(over, under)`` the nominal: the sheet as it
arrives, which the pins' take-up must swallow: ``cradle_report.take_up``) and, where the
service's deburring is checked, ``deburr_mm`` (the smallest part it deburrs: a smaller one
arrives as cut, :func:`manufacture.part_issues`' ``deburr`` warning).

**SendCutSend's spec tables, fetched 2026-10-15** (:data:`SCS_TABLE`): each material page
(https://sendcutsend.com/materials/5052-aluminum/, ``/6061-aluminum/``, ``/7075-aluminum/``,
``/baltic-birch-plywood/``) loads its per-thickness table from
``https://app.sendcutsend.com/materials?sku=<SKU>&include_datasheet=true`` (ALU-187,
ALU7075-190, ALU6061-125, PLYWOODBIRCH-354, ...). Per thickness: its thickness tolerance,
cut tolerance +/- .005 in (laser and router alike), flatness +/- .030 in per foot before
cutting, the min and max part (min .25 x .375 in up to .125 in, **.50 x .75 in for 5052
at .187 and .250 in** and 6061 at .250 in, .50 x .50 in for 7075 .190 and 6061 .187 in; max
44 x 30 in),
"Min deburring part size 1 x 3 in", "Max deburring part size 36 x 46 in", anodizing 1 x 3
to 23 x 23 in, tumbling .5 x 1.5 to 4 x 7 in. Its deburring page
(https://sendcutsend.com/services/deburring-services/, the old ``/services/deburring/``
redirects there; fetched 2026-10-15): "Min part size 1 x 3 in", "Max part size 24 x 46 in
or 36 x 46 in (varies per material)", min thickness .048 in, "precision linear deburring",
"Some edges will be sharp", and "Selecting Unfinished at order delivers parts in their
as-cut state". The 5052 page: "Thicker gauges (.250-.500 in): some dross may appear"; the
7075 page: "Edge clearance: at least 2x material thickness to prevent microcracks. Avoid
tight internal corners". The radius a laser leaves in an inside corner: none on those
pages (re-checked 2026-10-15), but its sheet-cutting guidelines (fetched 2026-10-20) say
"Approximately the kerf width (very small)" (:data:`SCS_LASER_CORNER_R`: a cradle's parts;
:data:`SCS_RULES_AL`'s 0.8 mm, the joinery plan's figure, stays the walkers').

Fetched 2026-10-04:

* SendCutSend 5052-H32 aluminium (sendcutsend.com/materials/5052-aluminum): .040, .063,
  .080, .090, .100, .125 in (and thicker); "Minimum hole size: Equal to material
  thickness"; "leave at least 2x thickness between a hole and an edge"; min part .25 x
  .375 in; max 30 x 44 in. 6061-T6: the same rules (its page lists .125 in for laser).
  (The page's .25 x .375 in is its thin sheets': the spec tables above say .50 x .75 in
  from .187 in, 2026-10-15.)
* SendCutSend acrylic (sendcutsend.com/materials/acrylic): .063, .118 (3.0 mm) in and up;
  min part .187 x .375 in; "at least 1.5x the material thickness between a hole and the
  nearest edge"; cutting tolerance +/- .009 in. Its .118 in spec table (rendered
  2026-10-08): min hole .047 in, min bridge .053 in, min hole to edge .035 in
  (:data:`hardware.parts.SCS_RULES_ACRYLIC`).
* Ponoko clear acrylic (ponoko.com/materials/clear-acrylic): 1.0, 1.5, 2.0, 3.0 mm and up;
  min part 6.0 mm; min hole / feature 1.0 mm; kerf 0.2 mm ("Kerf width: 0.20mm", one
  figure for every thickness, page re-read 2026-10-04); Ponoko's laser follows the line
  in acrylic (its help page "How much material does the laser burn away?": no offset
  except on metal), so the DXF compensates: ``kerf_mm`` 0.2.
* SendCutSend compensates for the kerf itself (its FAQ "Do I need to compensate for kerf
  in my design?": no, draw the part at size; a compensated file comes back off size), so
  its sheets' ``kerf_mm`` is 0.

The inside-corner radius SendCutSend cuts in aluminium: the walkers' rules keep the joinery
plan's 0.8 mm, a cradle's parts are judged on the guidelines' kerf
(:data:`SCS_LASER_CORNER_R`, 2026-10-20); the laser's in acrylic is about its kerf (0.1 mm).
Neither service publishes a price table (a DXF upload quotes): a sheet SendCutSend cuts is
priced as its cutting, the material included (``cut_fixed_usd``, ``cut_usd_cm2``,
``cut_usd_cm``, ``cut_min_usd``, ``cut_qty_factors``: :data:`CUT_RATES`,
:func:`hardware.bom.cut_estimate`, fitted on its live quotes), a decanting cradle's cutting a
fit of its own on live quotes (:data:`hardware.bom.CRADLE_CUT_FITS`); an offer's
``price_usd`` is an estimate per 300 x 300 mm blank.

``shim_din988_3x6`` / ``shim_din988_6x12`` and ``ptfe_washer_3x6x0p5`` join the 4 mm ones
(:mod:`hardware.fastener_catalog`) and the 6 mm PTFE washer (:mod:`hardware.crank_catalog`)
as the washer families of :data:`materials.WASHERS`: their ODs size what an axle carries
through a clearance gap (a printed ring on the pivots and the hex crank:
:func:`construction.pivots.common.build_sleeves`; bought washers and shims only on the round
or M6 crankpins, :func:`materials.washer_stack`) and the clamped shims are bought per
thickness (:mod:`hardware.shims`).
"""

from __future__ import annotations

from spiderpig.hardware.catalog import Item, Offer, register

IN = 25.4
SCS_AL = "https://sendcutsend.com/materials/5052-aluminum/"
SCS_6061 = "https://sendcutsend.com/materials/6061-aluminum/"
SCS_ACRYLIC = "https://sendcutsend.com/materials/acrylic/"
PONOKO_ACRYLIC = "https://www.ponoko.com/materials/clear-acrylic"
FETCHED = "service rules fetched 2026-10-04; price an estimate (quote by DXF upload)"

SCS_RULES_AL = {"service": "SendCutSend", "min_part": (0.25 * IN, 0.375 * IN),
                "edge_t": 2.0, "corner_r": 0.8, "metal": True, "kerf_mm": 0.0}
PONOKO_RULES_ACRYLIC = {"service": "Ponoko", "min_hole": 1.0, "min_part": (6.0, 6.0),
                        "edge_t": 0.0, "edge_mm": 1.0, "corner_r": 0.1, "metal": False,
                        "kerf_mm": 0.2}


SCS_MAX_MM = (44.0 * IN, 30.0 * IN)
"""SendCutSend's largest part (44 x 30 in): a decanting cradle's frame plates and links are
bigger than the 300 x 300 mm the walkers' sheets are drawn on; SendCutSend prices per part,
so the sheet a layout draws is only a page."""

SCS_SPEC_URL = "https://app.sendcutsend.com/materials?sku={sku}&include_datasheet=true"
SCS_DEBURR_URL = "https://sendcutsend.com/services/deburring-services/"
SCS_DEBURR_MM = (0.995 * IN, 3.0 * IN)
"""SendCutSend deburrs (by default, at USD 1.47 a part: its live quotes of 2026-10-21 with and
without it, :data:`hardware.bom.CRADLE_CUT_FITS`) only a part at least 0.995 x 3 in: its quoting
app's limit (the spec API's ``deburring`` operation, ``min_length`` 0.995 and
``min_length_max`` 3.0 in on every aluminium SKU, fetched 2026-10-20 by design review round
3's laser-cut parts review), which its spec tables and deburring page round to "1 x 3 in"
(fetched 2026-10-15). A narrower or shorter part arrives as cut, its exit face's dross on
it."""
SCS_LASER_CORNER_R = 0.3
"""The radius SendCutSend's laser leaves in an inside corner: "Approximately the kerf width
(very small)" (its sheet-cutting guidelines, https://sendcutsend.com/guidelines/sheet-cutting/,
fetched 2026-10-20: the router's ".063 in", the waterjet's ".032 in"), the kerf there being
the gap common-nested parts get, ".006 to .012 in depending on material": 0.3 mm, the larger.
A decanting cradle's laser-cut parts are judged on it, every tangent break of a cut-out read
as a corner (:func:`manufacture.inside_corners`: a keyway's square end on its round bore had
passed on the bore's arc); the walkers' aluminium keeps :data:`SCS_RULES_AL`'s 0.8 mm and the
arcs-only reading until a walker change of its own (their audits are the identity gate's
baseline, as :data:`DEBURR_CHECKED`)."""
SCS_DEBURR_MAX_MM = (36.0 * IN, 46.0 * IN)
"""... and at most 36 x 46 in in aluminium (the tables; the page: "24 x 46 in or 36 x 46 in
(varies per material)")."""
SCS_ANODIZE_MM = ((1.0 * IN, 3.0 * IN), (23.0 * IN, 23.0 * IN))
"""Its anodizing, the smallest and the largest part (the tables, 2026-10-15). Nothing here is
anodized (the cradles' scope)."""
SCS_FLATNESS_IN_FT = 0.030
"""Its sheets' flatness before cutting, +/- in per foot (every table, 2026-10-15): about
+/- 1.7 mm over a cradle's 682 mm base board."""

SCS_TABLE: dict[tuple[str, float], dict] = {
    # (alloy, inch): its spec table (SCS_SPEC_URL, fetched 2026-10-15): the SKU, thickness
    # over and under (in), the smallest part (in)
    ("5052", 0.040): {"sku": "ALU-040", "tol": (0.004, 0.004), "min_part": (0.25, 0.375)},
    ("5052", 0.063): {"sku": "ALU-063", "tol": (0.004, 0.004), "min_part": (0.25, 0.375)},
    ("5052", 0.080): {"sku": "ALU-080", "tol": (0.005, 0.005), "min_part": (0.25, 0.375)},
    ("5052", 0.090): {"sku": "ALU-090", "tol": (0.0, 0.005), "min_part": (0.25, 0.375)},
    ("5052", 0.100): {"sku": "ALU-100", "tol": (0.006, 0.006), "min_part": (0.25, 0.375)},
    ("5052", 0.125): {"sku": "ALU-125", "tol": (0.006, 0.006), "min_part": (0.25, 0.375)},
    ("5052", 0.187): {"sku": "ALU-187", "tol": (0.009, 0.009), "min_part": (0.50, 0.75)},
    ("5052", 0.250): {"sku": "ALU-250", "tol": (0.027, 0.027), "min_part": (0.50, 0.75)},
    ("6061", 0.063): {"sku": "ALU6061-063", "tol": (0.004, 0.004), "min_part": (0.25, 0.375)},
    ("6061", 0.080): {"sku": "ALU6061-080", "tol": (0.004, 0.004), "min_part": (0.25, 0.375)},
    ("6061", 0.100): {"sku": "ALU6061-100", "tol": (0.006, 0.006), "min_part": (0.25, 0.375)},
    ("6061", 0.125): {"sku": "ALU6061-125", "tol": (0.006, 0.005), "min_part": (0.25, 0.375)},
    ("6061", 0.187): {"sku": "ALU6061-187", "tol": (0.009, 0.009), "min_part": (0.50, 0.50)},
    ("6061", 0.250): {"sku": "ALU6061-250", "tol": (0.027, 0.027), "min_part": (0.50, 0.75)},
    ("7075", 0.190): {"sku": "ALU7075-190", "tol": (0.007, 0.007), "min_part": (0.50, 0.50)},
}
"""SendCutSend's per-thickness spec tables (the module docstring) for the aluminium in the
catalog. Each sheet's ``thickness_tol`` and ``min_part`` are its row's (the thin sheets' .25 x
.375 in is the value they had); 0.040 in 5052 has no deburring row (it is under .048 in)."""

DEBURR_CHECKED = frozenset({"al5052_3p2mm", "al5052_4p8mm", "al5052_6p35mm", "al6061_4p8mm",
                            "al6061_6p35mm", "al7075_4p8mm"})
"""The sheets whose parts :func:`manufacture.part_issues` checks against the deburring
minimum (``deburr_mm``): a decanting cradle's. Every SendCutSend aluminium from .048 in
has it (the tables), but the walkers' sheets (``al5052_1p6mm`` ... ``al6061_3p2mm``) don't
carry it yet: their crank plates are under 1 x 3 in, and the warning would change their
audits (the identity gate's baseline): a decision for a walker change of its own."""


CUT_RATES = {
    "5052": {"cut_fixed_usd": 0.0, "cut_usd_cm2": 0.076, "cut_usd_cm": 0.104,
             "cut_min_usd": 2.70,
             "cut_qty_factors": ((1, 1.0), (2, 0.78), (10, 0.57), (50, 0.44))},
    "6061": {"cut_fixed_usd": 3.20, "cut_usd_cm2": 0.138, "cut_usd_cm": 0.0,
             "cut_min_usd": 3.20,
             "cut_qty_factors": ((1, 1.0), (2, 0.79), (10, 0.67), (50, 0.48))},
}
"""SendCutSend's cutting of an aluminium part, the material included, by alloy (the thickness
hardly matters: 5052 0.080 and 0.125 in quoted within 4 % on the same part): per part at one
off a fixed charge, a rate per cm^2 of the part and one per cm of its cut length (every
contour, holes included: :func:`hardware.bom.cut_length_cm`), fitted by
:func:`hardware.bom.cut_estimate`'s docstring (2026-10-14: 5052 pays for its cut length;
6061's eight prices don't support a cut rate, so it keeps its area fit of 2026-10-12)."""


ALLOYS = {
    # alloy: (temper, its page, density g/cm^3, yield MPa (typical))
    "5052": ("H32", SCS_AL, 2.68, 193.0),
    "6061": ("T6", SCS_6061, 2.70, 276.0),
    # SendCutSend's datasheet (materials?sku=ALU7075-190, fetched 2026-10-13): .125, .190,
    # .250 in; yield 69 ksi, 81 ksi ultimate, 7.9 % elongation, 176.26 lb/ft^3; no walker
    # cut rate in CUT_RATES (a cradle's 7075 is priced by hardware.bom.CRADLE_CUT_FITS: live
    # quotes of 2026-10-14)
    "7075": ("T6", "https://sendcutsend.com/materials/7075-aluminum/", 2.82, 476.0),
}
"""Each alloy's temper, page, density and **typical** yield: the walkers' strength rules and
audits were set on these (``yield_mpa``; the identity gate holds them)."""

KSI = 6.894757
B209 = "https://jahanayegh.com/home/images/standard/B-209.pdf"
MIN_YIELD: dict[str, tuple[tuple[float, float, float], ...]] = {
    # alloy: (from in, to in, the specified minimum yield in that band, MPa)
    "5052": ((0.017, 2.000, 23.0 * KSI),),          # H32: 0.114-0.249 and 0.250-0.499, 23.0
    "6061": ((0.010, 2.000, 35.0 * KSI),),          # T6 0.065-0.249, T651 0.250-0.499: 35.0
    "7075": ((0.126, 0.249, 69.0 * KSI), (0.250, 0.499, 67.0 * KSI)),   # T6; T651 plate
}
"""Each alloy's **specified minimum** yield by gauge (ASTM B209-14 Tables 2 and 3, the inch
edition, :data:`B209`, fetched 2026-10-20; long transverse for the heat-treatable ones):
5052-H32 "0.114-0.249 31.0 38.0 23.0" and "0.250-0.499 31.0 38.0 23.0" ksi (tensile min, max,
yield min); 6061-T6 "0.065-0.128 ... 42.0 ... 35.0", "0.129-0.249 ... 35.0", T651 "0.250-0.499
... 35.0"; 7075-T6 "0.188-0.249 ... 80.0 ... 69.0", "0.126-0.187 ... 69.0", T651 "0.250-0.499
... 78.0 ... 67.0". The metric edition (B209M-14) says 160, 240 and 475 MPa. MIL-HDBK-5J's
S-basis gives 5052-H32 22 ksi across the grain (23 along it): B209's single 23.0 is the bar,
a laser-cut part's grain unknown (``docs/agentlib/DECISIONS.md``, 2026-10-20). A product (a
decanting cradle) is rated on these (:func:`materials.allowable_mpa`; design review round 3's
M1: 5052's typical 193 MPa had been taken)."""


def min_yield(alloy: str, inch: float) -> float | None:
    """The specified minimum yield (MPa) of ``alloy`` at ``inch`` (:data:`MIN_YIELD`)."""
    for lo, hi, mpa in MIN_YIELD.get(alloy, ()):
        if lo - 1e-9 <= inch <= hi + 1e-9:
            return round(mpa, 1)
    return None


def _al(key: str, inch: float, alloy: str = "5052", price: float | None = None,
        sheet_mm: tuple[float, float] = (300.0, 300.0)) -> Item:
    t = round(inch * IN, 3)
    name = f"{alloy} aluminium sheet {inch:.3f} in ({t:g} mm), laser cut"
    temper, url, density, yield_mpa = ALLOYS[alloy]
    spec = SCS_TABLE[(alloy, inch)]
    small = (spec["min_part"][0] * IN, spec["min_part"][1] * IN)
    over, under = (round(v * IN, 3) for v in spec["tol"])
    return Item(
        key, name, "sheet",
        (Offer("SendCutSend", url, note=f"{alloy}-{temper} {inch:.3f} in; {FETCHED}",
               price_usd=price),),
        dims={"thickness": t, "material": "aluminium", "alloy": f"{alloy}-{temper}",
              "density": density, "yield_mpa": yield_mpa,
              "yield_min_mpa": min_yield(alloy, inch),
              "min_hole": t, "sheet_mm": sheet_mm, **SCS_RULES_AL, "min_part": small,
              "thickness_tol": (over, under), "sku": spec["sku"],
              **({"deburr_mm": SCS_DEBURR_MM} if key in DEBURR_CHECKED else {}),
              # the cutting, material included (hardware.bom.cut_estimate, fitted on
              # SendCutSend's live quotes of 2026-10-08 and 2026-10-12): per part at one off
              # fixed + per cm^2 of part + per cm of cut, at least the least; the
              # quantity breaks (a cradle's: hardware.bom.CRADLE_CUT_FITS)
              **CUT_RATES.get(alloy, {})},
        notes=f"{alloy}-{temper}: yield {yield_mpa:g} MPa typical "
              f"({'SendCutSend' if alloy == '7075' else 'ASM'}), "
              f"{min_yield(alloy, inch) or yield_mpa:g} MPa minimum (ASTM B209); "
              "minimum hole = thickness, "
              f"2 t hole-to-edge, min part {small[0]:g} x {small[1]:g} mm, thickness "
              f"+{over:g}/-{under:g} mm, deburred from 1 x 3 in (SendCutSend's {spec['sku']} "
              "spec table, 2026-10-15).",
    )


def _acrylic(key: str, t: float, price: float | None = None) -> Item:
    return Item(
        key, f"{t:g} mm clear cast acrylic sheet, laser cut", "sheet",
        (Offer("Ponoko", PONOKO_ACRYLIC, verified=True, price_usd=price,
               note=f"{t:g} mm clear acrylic (1.0, 1.5, 2.0, 3.0 mm listed); {FETCHED}"),),
        dims={"thickness": t, "material": "acrylic", "density": 1.19, "yield_mpa": 50.0,
              "sheet_mm": (300.0, 300.0), **PONOKO_RULES_ACRYLIC},
        notes="Thin acrylic for clearance-gap fillers (a plate stack the gap splits).",
    )


SCS_PLY = "https://sendcutsend.com/materials/baltic-birch-plywood/"


def _plywood(key: str, inch: float, mm: float, rated: bool = False) -> Item:
    """SendCutSend's Baltic birch plywood, CNC routed (its 9.0 and 12.0 mm; the 3.2 and 6.3
    mm are lasered). Its routed rules from the material's spec table (the page's
    ``materials?sku=`` data, PLYWOODBIRCH-354; fetched 2026-10-10, unchanged 2026-10-15):
    cut tolerance +-.005 in (the page's header says "CNC routed +/- .009 in"), thickness
    +.016/-.024 in (9 mm), flatness +/-.030 in per foot before cutting, min hole .125 in (the
    bit), hole to edge .106 in, min bridge .354 in, min part 1 x 2 in, max 44 x 44 in (the
    routing guideline says 44 x 30: drawn on that); a routed inside corner is the bit's
    .063 in radius (no figure is published: half the least hole; the page: "Add fillets to
    internal corners"). Grade B/BB, identical faces; 43.2 lb/ft^3. No price is published (a
    DXF upload quotes): the cradles' cutting fit prices it (:data:`hardware.bom.CRADLE_CUT_FITS`,
    live quotes of 2026-10-14)."""
    return Item(
        key, f"Baltic birch plywood {mm:g} mm ({inch:.3f} in), CNC routed", "sheet",
        (Offer("SendCutSend", SCS_PLY,
               note=f"Baltic birch, grade B/BB, {inch:.3f} in routed; rules fetched "
                    "2026-10-10; no published price: quote at upload"),),
        dims={"thickness": mm, "material": "plywood", "density": 0.692,
              # (its strength isn't checked: a base board on the table, no link)
              "yield_mpa": 30.0, "service": "SendCutSend", "process": "CNC router",
              "min_hole": 0.125 * IN, "edge_t": 0.106 * IN / mm, "edge_mm": 0.354 * IN,
              "corner_r": 0.063 * IN, "min_part": (1.0 * IN, 2.0 * IN), "metal": False,
              "kerf_mm": 0.0, "sheet_mm": SCS_MAX_MM, "sku": f"PLYWOODBIRCH-{round(inch * 1000)}",
              # (its table's +.016/-.024 in is the .354 in's: the one registered)
              "thickness_tol": (round(0.016 * IN, 3), round(0.024 * IN, 3)),
              # a structure in it (``rated``: PLASTIC_RATING's plywood; a part is cut at any
              # angle to the face grain, so its stiffness is the weaker direction's: 6.8 GPa
              # across against 10.7 along, the Handbook of Finnish Plywood's 12 mm birch)
              **({"sustained_mpa": PLASTIC_RATING["plywood"][1],
                  "bearing_mpa": PLASTIC_RATING["plywood"][2],
                  "face_mpa": PLASTIC_RATING["plywood"][3], "modulus_gpa": 6.8}
                 if rated else {})},
        notes="Baltic birch plywood (SendCutSend: 'not weather-proof'; routed edges may show "
              "witness marks and light burning: sand and oil it).",
    )


SCS_PC = "https://sendcutsend.com/materials/polycarbonate/"
SCS_ACRYLIC_THICK = {"acrylic_4p5mm": 0.177, "acrylic_9p5mm": 0.375,
                     "acrylic_12p7mm": 0.500}
"""SendCutSend's cast acrylic a structure is rated in (its .177, .375 and .500 in, laser
cut): a decanting cradle's stand and links rated in acrylic (simplification round 4,
2026-12-13)."""
PLASTIC_RATING = {
    # material: (short-term allowable MPa, sustained MPa, a pin bore's bearing MPa, its face's
    # under a clamp that stays MPa)
    "acrylic": (27.0, 5.0, 40.0, 5.0),
    "polycarbonate": (62.0, 14.0, 62.0, 14.0),
    "plywood": (30.0, 15.0, 40.0, 5.0),
}
"""What a structure is rated on in each non-metal sheet (handbook figures, none measured
here):

- **cast acrylic**: tensile strength 70-76 MPa (ISO 527, Röhm PLEXIGLAS GS), brittle: a
  pin bore's stress concentration (about 2.6 on the net section) is not yielded away as in
  a metal, so a momentary load is rated at 70 / 2.6 = 27 on the net section the checks
  take; a load that rests on it at 5 MPa (Röhm's design guidance for continuous load
  indoors is 5-10 MPa, over it PMMA crazes; the lower end here: a laser-cut edge carries
  tensile residual stress and crazes sooner where alcohol wets it, and a decanting cradle
  is wetted with wine); a bore's bearing 40;
- **polycarbonate**: yield 62 MPa (ISO 527, Makrolon), ductile; a resting load at 14 MPa (the
  usual long-term limit at room temperature in air; notch sensitive, so inside corners are
  filleted);
- **Baltic birch plywood**: characteristic bending strength 43 MPa along the face grain, 33
  across it at 12 mm (Handbook of Finnish Plywood, birch; a part is cut at any angle, so the
  weaker), rated at 30 for a short load and half of it for a resting one (EN 1995's k_mod
  0.9 and 0.6 over its material factor); a dowel's embedment 0.11 (1 - 0.01 d) rho = 64 MPa
  characteristic at 8 mm and 630 kg/m^3 (EN 1995-1-1 8.3), rated at 40.

The fourth figure is a face's, through the thickness under a screwed post's end or a washer
(``Sheet.face_mpa``, :func:`spiderpig.cradle_report.post_joints`): the clamp never lets go,
so a plastic's is its sustained allowable, and the plywood's its compression across the plies
(about 9 MPa characteristic for birch, a figure recalled by the council's structures review,
2026-12-13, **unverified**) at the resting load's k_mod 0.6: 5. A bore's embedment is in the
plane and momentary, and was wrongly used for the faces until that review.
"""


def _plastic(key: str, name: str, material: str, t: float, url: str, note: str,
             rules: dict, cut: dict, density: float) -> Item:
    """A plastic sheet a structure is rated in (:data:`PLASTIC_RATING`), cut by SendCutSend."""
    short, sustained, bearing, face = PLASTIC_RATING[material]
    return Item(key, name, "sheet", (Offer("SendCutSend", url, note=note),),
                dims={"thickness": t, "material": material, "density": density,
                      "yield_mpa": short, "sustained_mpa": sustained, "bearing_mpa": bearing,
                      "face_mpa": face,
                      "sheet_mm": SCS_MAX_MM, **rules, **cut},
                notes=f"Rated at {short:g} MPa momentary, {sustained:g} MPa under a resting "
                      f"load, {bearing:g} MPa in a pin's bore, {face:g} MPa on a clamped face "
                      "(handbook figures: "
                      "sheet_catalog.PLASTIC_RATING).")


def _thick_acrylic(key: str, inch: float) -> Item:
    """SendCutSend's thick cast acrylic. Its rules: the 3 mm table's
    (``hardware.parts.SCS_RULES_ACRYLIC``) with the least hole and web at half the thickness
    (no table read for these gauges: an assumption on the safe side of its 3 mm's 0.4 t).
    Its price is an **estimate, no quote**: the 5.4 mm fit's rate per area scaled by the
    thickness (2.6 + 0.097 USD / cm^2 at 5.4 mm, ``hardware.parts``), +-35 %."""
    from spiderpig.hardware.parts import CUT_ACRYLIC, SCS_RULES_ACRYLIC

    t = round(inch * IN, 2)
    rules = {**SCS_RULES_ACRYLIC, "min_hole": round(t / 2.0, 2), "edge_mm": round(t / 2.0, 2)}
    cut = {**CUT_ACRYLIC, "cut_fixed_usd": 2.6, "cut_usd_cm2": round(0.097 * t / 5.4, 3),
           "cut_min_usd": 2.6}
    return _plastic(key, f"{t:g} mm ({inch:.3f} in) cast acrylic sheet, cut by SendCutSend",
                    "acrylic", t, SCS_ACRYLIC,
                    f"its {inch:.3f} in cast acrylic; price an estimate scaled from the "
                    "5.4 mm quotes (no quote of this gauge)", rules, cut, 1.19)


def _polycarbonate(key: str, inch: float) -> Item:
    """SendCutSend's polycarbonate (its .118, .177 and .220 in, read 2026-12-13 by the council's
    cost review; the .220 in CNC routed: a routed inside corner is the bit's .063 in). Its
    price is an **estimate, no quote**: about 1.55 x the 5.4 mm acrylic's rate per area (the
    council's router budget, +-50 %)."""
    t = round(inch * IN, 2)
    rules = {"service": "SendCutSend", "process": "CNC router", "min_hole": 0.125 * IN,
             "edge_t": 0.0, "edge_mm": round(t, 2), "corner_r": 0.063 * IN,
             "min_part": (1.0 * IN, 2.0 * IN), "metal": False, "kerf_mm": 0.0}
    cut = {"cut_qty_factors": ((1, 1.0), (2, 0.70), (10, 0.56), (50, 0.45)), "cut_usd_cm": 0.0,
           "cut_fixed_usd": 4.0, "cut_usd_cm2": 0.150, "cut_min_usd": 4.0}
    return _plastic(key, f"{t:g} mm ({inch:.3f} in) polycarbonate sheet, routed by "
                    "SendCutSend", "polycarbonate", t, SCS_PC,
                    f"its {inch:.3f} in polycarbonate, CNC routed; price an estimate (no "
                    "quote)", rules, cut, 1.20)


WOODCRAFT_BB = ("https://www.woodcraft.com/products/woodcraft-woodshop-baltic-birch-plywood"
                "?variant=44190127980682")
CARVERA_BED = (360.0, 240.0)
"""The Makera Carvera's work area (mm, x by y: 360 x 240 x 140, the user's machine)."""
CARVERA_PANEL = (300.0, 235.0)
"""What a 12 x 12 in panel nests parts on, on the Carvera (mm): the panel (Woodcraft: 305 mm
+-1/8 in) sawn to about 238 mm wide to go under the bed's 240, taped down over its whole face
(no clamp at its edges); the packer keeps every part 3 mm in from the nest's edges
(``layout.pack``'s margin)."""


def _carvera_panel() -> Item:
    """Woodcraft's 3/8 in (9 mm) Baltic birch, 12 x 12 in, for the parts cut at home on the
    Carvera (simplification round 1, 2026-10-21, the user's choice: a decanting cradle's cleats
    and riser locator, off SendCutSend's routed birch): no service cuts it, so its panels are
    bought like any part (``hardware.bom.cut_by``) and its files are the Carvera's
    (``dims["home"]``)."""
    return Item(
        "birch_3_8_panel", "Baltic birch plywood 3/8 in (9 mm), 12 x 12 in panel (cut at home "
        "on the Carvera)", "sheet",
        (Offer("Woodcraft", WOODCRAFT_BB, "131140", price_usd=3.97, verified=True,
               note="Woodcraft Woodshop Baltic Birch Plywood, item #131140, 3/8 in (9 mm) x 12 "
                    "x 12 in, 7 plies, USD 3.97 (was 6.99; the page rendered 2026-10-21); "
                    "dimensions nominal, +-1/8 in, \"may be slightly undersized\"; standard "
                    "shipping USD 13.99 to 94103 for one panel (its cart's rates, 2026-10-21)"),),
        dims={"thickness": 9.0, "material": "plywood", "density": 0.692, "yield_mpa": 30.0,
              "home": "Carvera", "process": "Makera Carvera, a 1/8 in single-flute end mill",
              "min_hole": 0.125 * IN, "corner_r": 0.0625 * IN, "metal": False,
              "kerf_mm": 0.0, "sheet_mm": CARVERA_PANEL, "edge_mm": 0.354 * IN},
        notes="Cut at home on the Carvera (its CAM offsets the bit: the files are nominal "
              "size); a saw cut first takes each panel under the bed's 240 mm.")


AL_THIN: dict[str, float] = {"al5052_1mm": 0.040, "al5052_1p6mm": 0.063,
                             "al5052_2mm": 0.080, "al5052_2p3mm": 0.090,
                             "al5052_2p5mm": 0.100}
ACRYLIC_THIN: dict[str, float] = {"acrylic_1mm": 1.0, "acrylic_1p5mm": 1.5, "acrylic_2mm": 2.0}
AL6061_THIN: dict[str, float] = {"al6061_1p6mm": 0.063, "al6061_2mm": 0.080,
                                 "al6061_2p5mm": 0.100}
"""SendCutSend's thinner 6061-T6 (its 6061 page lists .040, .063, .080, .100, .125 in and up;
no .090), for the crank's hex-pocket plates (2026-10-04); price an estimate."""

register(
    # a decanting cradle's frame and links, and its connecting rod (its buckling): parts
    # up to SendCutSend's largest
    _al("al5052_3p2mm", 0.125, price=28.0, sheet_mm=SCS_MAX_MM),
    _al("al5052_4p8mm", 0.187, price=40.0, sheet_mm=SCS_MAX_MM),
    # its gearbox's riser discs, and its keyed crank arm
    _al("al5052_6p35mm", 0.250, price=55.0, sheet_mm=SCS_MAX_MM),
    _al("al6061_6p35mm", 0.250, alloy="6061", price=60.0, sheet_mm=SCS_MAX_MM),
    # the B cradle's most loaded levers
    _al("al6061_4p8mm", 0.187, alloy="6061", price=45.0, sheet_mm=SCS_MAX_MM),
    _al("al7075_4p8mm", 0.190, alloy="7075", sheet_mm=SCS_MAX_MM),
    _al("al6061_3p2mm", 0.125, alloy="6061", price=32.0),
    # a decanting cradle's base board (2026-10-13, the user's "the bottom board in wood")
    _plywood("birch_9mm", 0.354, 9.0),
    # a structure in plastic or plywood (simplification round 4, 2026-12-13: a decanting
    # cradle's stand and links rated in them; SendCutSend's 12 mm birch is routed as its 9)
    _plywood("birch_12mm", 0.472, 12.0, rated=True),
    *(_thick_acrylic(k, v) for k, v in SCS_ACRYLIC_THICK.items()),
    _polycarbonate("pc_4p5mm", 0.177),
    _polycarbonate("pc_5p6mm", 0.220),
    # its cleats and riser locator, cut at home (simplification round 1, the user's choice)
    _carvera_panel(),
    *(_al(k, v, price=18.0) for k, v in AL_THIN.items()),
    *(_al(k, v, alloy="6061", price=21.0) for k, v in AL6061_THIN.items()),
    *(_acrylic(k, v, price=9.0) for k, v in ACRYLIC_THIN.items()),
    Item("epoxy_2part", "Two-part slow-cure structural epoxy (e.g. J-B Weld Original or "
         "Loctite EA E-30CL), 2 x 25 ml", "adhesive",
         (Offer("Amazon", "https://www.amazon.com/s?k=two+part+slow+cure+epoxy",
                note="search; any slow (30 min+) two-part structural epoxy; unverified"),),
         dims={"shear_mpa": 10.0},
         notes="Bonds aluminium to aluminium or acrylic (abrade both faces first); about "
               "10 MPa lap shear on abraded aluminium (estimate; the TDS says 15-25 MPa "
               "on etched steel). Slow cure: 24 h before load."),
    Item("shim_din988_3x6", "DIN 988 shim ring 3 x 6 mm (0.1 / 0.2 / 0.3 / 0.5 / 1.0 mm)",
         "washer",
         (Offer("Accu", "https://accu-components.com/us/shim-washers/",
                note="DIN 988 shim rings 3 x 6; part number per thickness not confirmed"),),
         dims={"id": 3.0, "od": 6.0, "t": (0.1, 0.2, 0.3, 0.5, 1.0)},
         notes="Clamped shims: under a horn screw's head, at a one-piece pillar's or a frame "
               "tie's end (ordered per thickness; the 1.0 and 0.5 mm as stock 0.5 mm washers, "
               "bom.SHIM_AS). Its OD also sizes the printed gap rings on a 3 mm shaft."),
    Item("ptfe_washer_3x6x0p5", "PTFE flat washer 3.2 x 6 x 0.5 mm", "washer",
         (Offer("McMaster-Carr", "https://www.mcmaster.com/products/ptfe-washers/",
                note="PTFE washers for M3, 0.5 mm; part number not confirmed"),),
         dims={"id": 3.2, "od": 6.0, "t": 0.5}),
    Item("shim_din988_6x12", "DIN 988 shim ring 6 x 12 mm (0.1 / 0.2 / 0.3 / 0.5 / 1.0 mm)",
         "washer",
         (Offer("Accu", "https://accu-components.com/us/shim-washers/",
                note="DIN 988 shim rings 6 x 12; part number per thickness not confirmed"),
          Offer("McMaster-Carr", "https://www.mcmaster.com/products/shims/",
                note="ring shims for 6 mm shafts")),
         dims={"id": 6.0, "od": 12.0, "t": (0.1, 0.2, 0.3, 0.5, 1.0)},
         notes="Gap washers on a round 6 mm crankpin (--crank bolt_round, the acrylic M6 "
               "crank); the default hex crank and the pillars print theirs (its OD sizes "
               "them, materials.WASHERS)."),
)
