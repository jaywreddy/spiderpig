"""Materials and exact mass properties of fabricated parts: every density in one place.

What a body is made of follows ``Body.fab`` and its catalog item
(:func:`material_of`): laser-cut sheet at the sheet's density, printed parts
at the filament's (100 % infill), the servo at its datasheet mass, an item whose catalog
entry lists ``mass_g`` (the deck's electronics and nylon hardware) at that mass, a horn
aluminium or a plastic, heat-set inserts brass, other purchased parts steel.
:func:`part_props` reads a part's exact B-rep invariants once; the walking
model, the MuJoCo model and the bake share them.
"""

from __future__ import annotations

import math
import weakref
from dataclasses import dataclass

import numpy as np

from spiderpig import fabmethods
from spiderpig.hardware.catalog import get
from spiderpig.stack import body_class

# g/cm^3
DENSITY = {
    "acrylic": 1.19,      # cast PMMA (ISO 1183; Röhm PLEXIGLAS GS: 1.19)
    "plywood": 0.68,      # Baltic birch plywood (typical 650-720 kg/m^3)
    "pla": 1.24,          # solid PLA, when no filament item says otherwise
    "steel": 7.85,        # carbon / alloy steel fasteners (EN 10025 / ISO 898)
    "brass": 8.5,         # heat-set inserts (CuZn39Pb3 free-cutting brass: 8.47)
    "aluminium": 2.70,    # 6061-T6 (ASM handbook)
    "plastic": 1.41,      # acetal, a plastic horn
    "ptfe": 2.2,          # PTFE washers and tube liners
    "nylon": 1.14,        # PA66 standoffs, screws and nuts
    "UHMWPE": 0.97,       # Dyneema fibre (DSM: 0.97-0.98)
    "polycarbonate": 1.20,  # PC (Makrolon: 1.20)
    "stainless": 8.0,     # 300-series stainless (304: 7.9-8.0)
}
SERVO_BOX_DENSITY = 1.5   # g/cm^3 of a servo's body box, when its spec has no weight

# Young's modulus, GPa (room temperature, handbook typicals: the stiffness and precision
# models read these; a sheet or stock item may carry its own ``modulus_gpa``)
MODULUS_GPA = {
    "acrylic": 3.2,       # cast PMMA (Röhm PLEXIGLAS GS: 3.3; 3.1-3.3 typical)
    "polycarbonate": 2.35,  # PC (Makrolon: 2.35)
    "plywood": 9.0,       # Baltic birch along the face grain (7-12)
    "pla": 3.5,           # printed PLA, along the layers (2.7-4.1)
    "steel": 200.0,       # carbon / alloy steel
    "stainless": 193.0,   # 300-series stainless
    "brass": 97.0,        # CuZn39Pb3
    "aluminium": 69.0,    # 5052 70.3, 6061 68.9 (ASM handbook): the same stiffness
    "plastic": 2.9,       # acetal (POM: 2.8-3.1)
    "ptfe": 0.5,
    "nylon": 2.8,         # PA66, dry
    "UHMWPE": 100.0,      # Dyneema fibre along its length (DSM SK75: 109-132; a braid less)
}

# Shear modulus, GPa (a sheet's twist: the cradles' plates and links out of their plane,
# cradle_structure's grillages; ``E / 2 (1 + nu)`` for the isotropic ones)
SHEAR_GPA = {
    "aluminium": 26.0,    # 5052 25.9, 6061 26.0 (ASM handbook)
    "acrylic": 1.2,       # cast PMMA, nu 0.35-0.37
    "polycarbonate": 0.85,  # PC, nu 0.38
    "plastic": 1.05,      # acetal, nu 0.37
    "plywood": 0.6,       # Baltic birch in the panel's plane (0.6-0.7: the plies crossed)
    "steel": 77.0,
    "stainless": 74.0,
}

# Linear thermal expansion, micrometre per metre per kelvin (20-100 °C typicals)
CTE_UM_PER_M_K = {
    "acrylic": 70.0,      # PMMA 70-77
    "polycarbonate": 65.0,
    "plywood": 6.0,       # along the face grain
    "pla": 68.0,
    "steel": 12.0,
    "stainless": 17.3,
    "brass": 20.5,
    "aluminium": 23.6,    # 6061 23.6, 5052 23.8
    "plastic": 110.0,     # acetal
    "ptfe": 120.0,
    "nylon": 80.0,
    "UHMWPE": -12.0,      # Dyneema fibre along its length: it shortens warming (DSM)
}


def sheet_density(sheet: str) -> float:
    """g/cm^3 of a sheet catalog item (its ``density``, else by name; acrylic by default)."""
    try:
        dens = get(sheet).dims.get("density")
    except KeyError:
        dens = None
    if dens:
        return float(dens)
    return next((DENSITY[k] for k in ("acrylic", "plywood") if k in sheet), DENSITY["acrylic"])


def filament_density(filament: str | None) -> float:
    """g/cm^3 of a filament catalog item (PLA when ``None`` or unknown)."""
    try:
        return float(get(filament or "pla_filament").dims.get("density", DENSITY["pla"]))
    except KeyError:
        return DENSITY["pla"]


def servo_mass_g(spec) -> float:
    """A servo's mass: its spec's ``weight_g``, else its body box at :data:`SERVO_BOX_DENSITY`."""
    if spec.weight_g:
        return float(spec.weight_g)
    return SERVO_BOX_DENSITY * math.prod(spec.body) / 1000.0


def _category(bom_key: str | None) -> str | None:
    if not bom_key:
        return None
    try:
        return get(bom_key).category
    except KeyError:
        return None


def _fixed_mass(bom_key: str | None) -> float | None:
    """A catalog item's ``mass_g`` (grams per piece), if it lists one."""
    if not bom_key:
        return None
    try:
        m = get(bom_key).dims.get("mass_g")
    except KeyError:
        return None
    return float(m) if m else None


def item_material(bom_key: str | None) -> str | None:
    """The material of a purchased item when it isn't steel: its ``dims["material"]``,
    else what its name says (aluminium or brass standoffs, PTFE washers, nylon hardware;
    a nylon-*insert* lock nut is steel); ``None``: the default (steel)."""
    if not bom_key:
        return None
    try:
        item = get(bom_key)
    except KeyError:
        return None
    if item.dims.get("material"):
        return str(item.dims["material"])
    name = item.name.lower()
    for word, material in (("alumin", "aluminium"), ("brass", "brass"), ("ptfe", "ptfe")):
        if word in name:
            return material
    if "nylon" in name.replace("nylon-insert", ""):
        return "nylon"
    return None


def material_of(body, sheet: str, filament: str | None, servo) -> tuple[str, float, float | None]:
    """``(material, density g/cm^3, fixed mass g)`` of a fabricated body.

    A fixed mass (the servo's) replaces volume x density. ``sheet`` and
    ``filament`` are the build's catalog items; ``servo`` its spec. A laser-cut body
    cut from another sheet than the build's default names it (``Body.sheet``: the frame
    plates' aluminium).
    """
    cls = body_class(body.name)
    category = _category(body.bom_key)
    made_of = fabmethods.stock(body.fab)
    if made_of == "sheet":
        return "sheet", sheet_density(getattr(body, "sheet", None) or sheet), None
    if made_of == "filament":
        return "printed", filament_density(filament), None
    if body.fab == fabmethods.DISPLAY:   # drawn only (a cradle's bottle and decanter): no mass
        return "display", 0.0, 0.0
    if body.fab != fabmethods.PURCHASED:
        raise ValueError(f"body {body.name!r} has a part but no known fabrication ({body.fab!r})")
    if category == "servo" or cls == "servo":
        return "servo", 0.0, servo_mass_g(servo)
    fixed = _fixed_mass(body.bom_key)
    if fixed is not None:       # a part catalogued by its mass (the deck's electronics)
        return ({"electronics": "electronics", "bearing": "steel"}.get(str(category), "nylon"),
                0.0, fixed)
    if category == "horn" or cls.startswith("servo_horn"):
        alu = "alumin" in servo.horn.name.lower()
        return ("aluminium", DENSITY["aluminium"], None) if alu else ("plastic", DENSITY["plastic"],
                                                                     None)
    material = item_material(body.bom_key)        # what the item says it is, first
    if material in DENSITY:
        return material, DENSITY[material], None
    if category == "insert":
        return "brass", DENSITY["brass"], None
    return "steel", DENSITY["steel"], None


@dataclass(frozen=True)
class PartProps:
    """Exact B-rep invariants of a part (mm): volume, surface area, the volume and surface
    centroids, the inertia tensor about the volume centroid at unit density, its z extent."""

    volume: float
    area: float
    com: np.ndarray
    surf_com: np.ndarray
    inertia: np.ndarray
    z_range: tuple[float, float]


# -- the integrals, once per part ---------------------------------------------------------
#
# A part's volume and surface integrals (``BRepGProp``) are the costly half of its mass
# properties, and every consumer of a fabricated mechanism wants them: the BOM's grouping
# (``bom._sig``), the walking model, ``api.attach_build``, the bake, the MJCF. They are a
# pure function of the B-rep (no side effect on it; the exact geometry, not a mesh), so
# they are measured once per part and shared: keyed on the part object itself (a weak
# reference, so an entry goes with its part) and valid while its shape is the one measured
# (the same TShape, location and orientation: ``TopoDS_Shape.IsEqual`` against a copy of
# the handle taken then, so a part moved in place is measured again). The bounding box is
# not kept: ``bounding_box()`` also strips a part's mesh, which later meshing depends on.


class _Measured:
    __slots__ = ("ref", "shape", "surf", "vol", "volume")

    def __init__(self, ref, shape) -> None:
        self.ref, self.shape = ref, shape
        self.vol = self.surf = self.volume = None


_MEASURED: dict[int, _Measured] = {}


def _measured(part) -> _Measured | None:
    """``part``'s entry (a fresh one when it has none or its shape changed); ``None`` for a
    part that can't be weakly referenced (measured every time)."""
    key = id(part)
    m = _MEASURED.get(key)
    if m is not None and m.ref() is part and m.shape.IsEqual(part.wrapped):
        return m

    def gone(ref, key=key) -> None:
        e = _MEASURED.get(key)
        if e is not None and e.ref is ref:
            del _MEASURED[key]

    try:
        ref = weakref.ref(part, gone)
    except TypeError:
        return None
    w = part.wrapped
    m = _MEASURED[key] = _Measured(ref, w.Oriented(w.Orientation()))
    return m


def volume_props(part):
    """``BRepGProp.VolumeProperties_s`` of ``part`` (a ``GProp_GProps``: read it, don't
    change it), integrated once per part."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    m = _measured(part)
    if m is not None and m.vol is not None:
        return m.vol
    vol = GProp_GProps()
    BRepGProp.VolumeProperties_s(part.wrapped, vol)
    if m is not None:
        m.vol = vol
    return vol


def surface_props(part):
    """``BRepGProp.SurfaceProperties_s`` of ``part``, integrated once per part."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    m = _measured(part)
    if m is not None and m.surf is not None:
        return m.surf
    surf = GProp_GProps()
    BRepGProp.SurfaceProperties_s(part.wrapped, surf)
    if m is not None:
        m.surf = surf
    return surf


def volume(part) -> float:
    """build123d's ``part.volume``, measured once per part: a ``Solid``'s is its volume
    integral's mass (``Shape.compute_mass``: the same ``VolumeProperties_s`` call, so the
    one :func:`volume_props` keeps), a compound's the sum of its solids' (build123d's own)."""
    from build123d import Solid
    from OCP.TopAbs import TopAbs_SOLID

    m = _measured(part)
    if m is not None and m.volume is not None:
        return m.volume
    if type(part).volume is Solid.volume and part.wrapped.ShapeType() == TopAbs_SOLID:
        v = volume_props(part).Mass()
    else:
        v = part.volume
    if m is not None:
        m.volume = v
    return v


def part_props(part) -> PartProps:
    """``part``'s :class:`PartProps` (its integrals shared with every other consumer:
    :func:`volume_props`, :func:`surface_props`; its bounding box measured now)."""
    vol, surf = volume_props(part), surface_props(part)
    c, sc = vol.CentreOfMass(), surf.CentreOfMass()
    m = vol.MatrixOfInertia()
    bb = part.bounding_box()
    return PartProps(
        volume=vol.Mass(), area=surf.Mass(),
        com=np.array([c.X(), c.Y(), c.Z()]), surf_com=np.array([sc.X(), sc.Y(), sc.Z()]),
        inertia=np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]),
        z_range=(bb.min.Z, bb.max.Z),
    )
