"""Check how the pump's weight is shared between its screws."""

import numpy as np
import pytest

pytest.importorskip("gmsh", exc_type=ImportError)
fea = pytest.importorskip("pump_bracket_cad.fea")


@pytest.mark.parametrize("force", np.eye(3))
def test_screw_forces_balance_the_pump(force):
    points = np.array([(*p, fea.b.strip_z) for p in fea.strip_screws])
    shares = fea.share_load(points, force, fea.pump_centre)
    assert shares.sum(axis=0) == pytest.approx(force)
    turning = np.cross(points - fea.pump_centre, shares).sum(axis=0)
    assert turning == pytest.approx(np.zeros(3), abs=1e-9)
