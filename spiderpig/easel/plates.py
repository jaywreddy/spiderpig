"""Axisymmetric bending of discs C and B under unit clamp load. Units mm and MPa."""

from functools import cache

import numpy as np

from .frames import CARBON, CRANK_FACE, DISC, RACE_FACE, T


@cache
def radii(ply_mpa: float, carbon_mpa: float, thickness: float = DISC) -> tuple[float, float]:
    """Pressure-weighted radii on the crank pair and the race side of B."""
    # Cubic Hermite rings from the hex bore to the rim. Each node has
    # a deflection and a slope. Integrate each ring at four Gauss points.
    n = 72
    h = (22 - 7.6) / n
    x, w = np.polynomial.legendre.leggauss(4)
    s = np.tile((x + 1) / 2, n)
    element = np.repeat(np.arange(n), 4)
    r = 7.6 + (element + s) * h
    area = np.pi * r * h * np.tile(w, n)

    def basis(a, b, c, d):
        matrix = np.zeros((len(r), 2 * (n + 1)))
        columns = 2 * element[:, None] + np.arange(4)
        matrix[np.arange(len(r))[:, None], columns] = np.column_stack((a, h * b, c, h * d))
        return matrix

    shape = basis(1 - 3 * s**2 + 2 * s**3, s - 2 * s**2 + s**3, 3 * s**2 - 2 * s**3, s**3 - s**2)
    radial = basis(12 * s - 6, 6 * s - 4, 6 - 12 * s, 6 * s - 2) / h**2
    hoop = basis(6 * s**2 - 6 * s, 1 - 4 * s + 3 * s**2, 6 * s - 6 * s**2, 3 * s**2 - 2 * s) / (
        h * r[:, None]
    )
    nu = 0.29
    rigidity = 193000 * thickness**3 / (12 * (1 - nu**2))
    plate = rigidity * (
        (radial.T * area) @ (radial + nu * hoop) + (hoop.T * area) @ (hoop + nu * radial)
    )
    # The SAE washer loads C from the bore out to 10.3 mm.
    load = shape.T @ (area * (r <= 10.3))
    force = np.concatenate((load / load[::2].sum(), np.zeros_like(load)))
    # C presses on B through carbon, ply and carbon. B bears on the rigid race.
    spring = np.stack(
        [
            ((2 * r >= inner) & (2 * r <= outer)) / compliance
            for (inner, outer), compliance in (
                (CRANK_FACE, 2 * CARBON / carbon_mpa + T / ply_mpa),
                (RACE_FACE, CARBON / carbon_mpa),
            )
        ]
    )
    active = spring > 0
    for _ in range(60):
        crank, race = (shape.T * (area * spring * active)[:, None, :]) @ shape
        system = np.block([[plate + crank, -crank], [-crank, plate + crank + race]])
        c, b = np.split(np.linalg.solve(system, force), 2)
        pressure = spring * np.stack((shape @ (c - b), shape @ b))
        if np.array_equal(active, pressure > 0):
            weights = np.maximum(pressure, 0) * area
            totals = weights.sum(axis=1)
            assert np.allclose(totals, 1, atol=0.01), "disc force balance"
            rc, rb = weights @ r / totals
            return float(rc), float(rb)
        active = pressure > 0
    raise ValueError("disc contact did not converge")
