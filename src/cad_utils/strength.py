"""Hand-calculation formulas for printed parts. Units: N, mm, MPa.

These are first-order estimates. They ignore stress concentrations, print
defects and creep, which the required safety factors have to cover.
"""

from dataclasses import dataclass
from math import pi, sqrt

GRAVITY = 9.81  # m/s^2, so kg * GRAVITY gives N


@dataclass(frozen=True)
class Material:
    name: str
    strength_xy: float  # tensile strength along the layers
    strength_z: float  # tensile strength between layers, the weak direction
    modulus: float

    @property
    def shear_strength(self) -> float:
        """Von Mises estimate from the weakest direction."""
        return self.strength_z / sqrt(3)


# Data sheet values minus their quoted spread (34 +/- 4, 23 +/- 4, 1810 +/- 190).
PETG_HF = Material("Bambu PETG HF", strength_xy=30.0, strength_z=19.0, modulus=1620.0)


@dataclass(frozen=True)
class Check:
    name: str
    stress: float
    strength: float
    required: float  # safety factor

    @property
    def safety_factor(self) -> float:
        return self.strength / self.stress

    @property
    def ok(self) -> bool:
        return self.safety_factor >= self.required


def shear_out(force: float, diameter: float, depth: float) -> float:
    """Stress when a round insert or screw head tears a plug out of the plastic."""
    return force / (pi * diameter * depth)


def bearing(force: float, diameter: float, thickness: float) -> float:
    """Pressure of a screw or insert against the side of its hole."""
    return force / (diameter * thickness)


def tube_bending(force: float, height: float, outer: float, inner: float) -> float:
    """Stress at the root of a round stand-off pushed sideways at its tip."""
    section_modulus = pi * (outer**4 - inner**4) / (32 * outer)
    return force * height / section_modulus


def two_point_bending(
    force: float, span: float, inset: float, width: float, thickness: float
) -> float:
    """Stress in a strip on two supports, with `force` applied `inset` from each."""
    if not 0 < inset <= span / 2:
        raise ValueError("inset must be between 0 and half the span")
    return force * inset / (width * thickness**2 / 6)


def two_point_deflection(
    force: float,
    span: float,
    inset: float,
    width: float,
    thickness: float,
    modulus: float,
) -> float:
    """Deflection under each force, for the same strip."""
    if not 0 < inset <= span / 2:
        raise ValueError("inset must be between 0 and half the span")
    inertia = width * thickness**3 / 12
    return force * inset**2 * (3 * span - 4 * inset) / (6 * modulus * inertia)


def tilt_force(moment: float, rows: list[tuple[float, int]], index: int) -> float:
    """Pull on one fastener in row `index` when a moment tips a rigid part.

    Each row is (distance from the pivot, number of fasteners). The pull grows
    linearly with the distance.
    """
    return moment * rows[index][0] / sum(n * d**2 for d, n in rows)
