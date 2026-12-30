"""Check the formulas against numerical integration and force balance."""

import numpy as np
import pytest

from cad_utils import strength as s


def integrate(y: np.ndarray, x: np.ndarray) -> np.ndarray:
    steps = np.diff(x) * (y[1:] + y[:-1]) / 2
    return np.concatenate([[0.0], np.cumsum(steps)])


@pytest.mark.parametrize("inset", [21.0, 40.0, 73.5])
def test_two_point_beam(inset):
    force, span, width, thickness, modulus = 24.5, 147.0, 50.0, 2.5, 1620.0
    x = np.linspace(0, span, 20001)
    moment = force * np.minimum(np.minimum(x, span - x), inset)
    inertia = width * thickness**3 / 12
    sag = integrate(integrate(moment / (modulus * inertia), x), x)
    sag -= x * sag[-1] / span  # both ends stay on their supports

    assert s.two_point_bending(force, span, inset, width, thickness) == pytest.approx(
        moment.max() * (thickness / 2) / inertia, rel=1e-3
    )
    assert s.two_point_deflection(
        force, span, inset, width, thickness, modulus
    ) == pytest.approx(-np.interp(inset, x, sag), rel=1e-3)


def test_two_point_beam_rejects_bad_inset():
    with pytest.raises(ValueError):
        s.two_point_bending(1, 100, 60, 10, 2)


def test_tube_bending():
    outer, inner, height, force = 8.0, 4.0, 3.0, 5.0
    y = np.linspace(-outer / 2, outer / 2, 200001)
    chord = 2 * np.sqrt(np.clip((outer / 2) ** 2 - y**2, 0, None))
    chord -= 2 * np.sqrt(np.clip((inner / 2) ** 2 - y**2, 0, None))
    inertia = integrate(chord * y**2, y)[-1]
    expected = force * height * (outer / 2) / inertia
    assert s.tube_bending(force, height, outer, inner) == pytest.approx(
        expected, rel=1e-3
    )


def test_areas():
    # A 10 mm circumference, 2 mm deep, is 20 mm2 of wall
    assert s.shear_out(40, 10 / np.pi, 2) == pytest.approx(2.0)
    assert s.bearing(40, 4, 5) == pytest.approx(2.0)


def test_tilt_forces_balance_the_moment():
    rows = [(259.0, 2), (154.0, 2), (34.0, 1)]
    pulls = [s.tilt_force(785.0, rows, i) for i in range(len(rows))]
    assert sum(n * d * f for (d, n), f in zip(rows, pulls, strict=True)) == (
        pytest.approx(785.0)
    )
    assert pulls[0] / pulls[1] == pytest.approx(259 / 154)


def test_check():
    assert s.Check("x", stress=10, strength=30, required=3).ok
    assert not s.Check("x", stress=10.1, strength=30, required=3).ok
