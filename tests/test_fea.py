"""Check the CalculiX analysis against beams with known answers."""

import shutil

import numpy as np
import pytest
from build123d import Align, Box

pytest.importorskip("gmsh", exc_type=ImportError)
fea = pytest.importorskip("cad_utils.fea")
if not shutil.which("ccx"):
    pytest.skip("needs CalculiX (ccx)", allow_module_level=True)

LENGTH, WIDTH, THICKNESS, MODULUS, FORCE = 60.0, 10.0, 3.0, 2000.0, 5.0
PROP = LENGTH - 1  # inner edge of the strip that can rest on something
EI = MODULUS * WIDTH * THICKNESS**3 / 12


def at(position):
    return lambda x: np.isclose(x[0], position)


def middle_strip(x):
    return np.isclose(x[2], THICKNESS) & (abs(x[0] - LENGTH / 2) < 1.01)


@pytest.fixture(scope="module")
def mesh():
    bar = Box(LENGTH, WIDTH, THICKNESS, align=(Align.MIN, Align.CENTER, Align.MIN))
    edges = tuple(
        ((x, -WIDTH / 2, THICKNESS), (x, WIDTH / 2, THICKNESS))
        for x in (LENGTH / 2 - 1, LENGTH / 2 + 1)
    ) + (((PROP, -WIDTH / 2, 0), (PROP, WIDTH / 2, 0)),)
    return fea.make_mesh(bar, 1.5, edges)


def bend(mesh, where, force, contact=None):
    return fea.solve(
        mesh, MODULUS, 0.3, [(where, (0, 0, force))], [(at(0), (0, 1, 2))], contact
    )


def tip_strip(x):
    return (x[0] > PROP - 1e-6) & np.isclose(x[2], 0)


def prop_edge(x):
    return np.isclose(x[0], PROP) & np.isclose(x[2], 0)


def test_cantilever(mesh):
    result = bend(mesh, at(LENGTH), -FORCE)
    expected = FORCE * LENGTH**3 / (3 * EI)
    assert -result.deflection(at(LENGTH), 2) == pytest.approx(expected, rel=0.03)
    assert result.force(at(0)) == pytest.approx([0, 0, FORCE], abs=0.01 * FORCE)
    # Stress halfway along, in the outermost elements
    c = result.centres
    outer = (abs(c[0] - LENGTH / 2) < 3) & (abs(c[2] - THICKNESS / 2) > 1.0)
    distance = abs(c[2, outer] - THICKNESS / 2)
    expected = FORCE * (LENGTH - c[0, outer]) * distance / (EI / MODULUS)
    assert result.von_mises[outer].mean() == pytest.approx(expected.mean(), rel=0.05)


def test_contact_holds_when_pushed_down(mesh):
    result = bend(mesh, middle_strip, -FORCE, tip_strip)
    # Cantilever with a prop: the end turns up, so it rests on the strip's inner edge
    a = LENGTH / 2
    lever = a**2 * (3 * PROP - a)
    prop_force = FORCE * lever / (2 * PROP**3)
    expected = (FORCE * a**3 / 3 - prop_force * lever / 6) / EI
    assert -result.deflection(middle_strip, 2) == pytest.approx(expected, rel=0.04)
    assert result.deflection(prop_edge, 2) == pytest.approx(0, abs=0.01)


def test_contact_lets_go_when_lifted(mesh):
    free = bend(mesh, middle_strip, FORCE)
    resting = bend(mesh, middle_strip, FORCE, tip_strip)
    assert resting.deflection(tip_strip, 2) == pytest.approx(
        free.deflection(tip_strip, 2), rel=1e-3
    )
    assert resting.deflection(tip_strip, 2) > 0
